"""Optional exact largest public component of an immutable PBF index.

Only main-network membership persists. Build outside the HA event loop,
using a disk-backed dense union-find, not a regional Python graph.
The optional phase cannot change normal tile extraction or GPS policy.
"""
from contextlib import closing
from dataclasses import dataclass
import logging
import mmap
import os
import shutil
import struct
import tempfile
import time
import zlib

from .cancellation import check_cancelled
from .driving import car_blocked,car_restriction
from .pbf_network import potential_public_way,PUBLIC_INVENTORY_POLICY
from .routing import distance

_LOGGER=logging.getLogger(__name__)
COMPONENT_POLICY=1
BUCKET_BITS=12
BUCKET_BYTES=1<<(BUCKET_BITS-3)
# Every positive eligible binary64 length is >1e-5, hence is an
# exact integer multiple of 2^-70 metres. A 128-bit sum suffices
# under the explicit segment budget, even for antipodal arcs.
_SCALE=70
_RECORD=struct.Struct('<qQQ')
_PARENT=struct.Struct('<q')
_MASK=(1<<64)-1


class ComponentWorkLimit(Exception):
    pass


@dataclass(frozen=True,slots=True)
class ComponentBudget:
    max_slots: int=20_000_000
    max_segments: int=40_000_000
    max_seconds: float=600.


class DenseComponents:
    """Zero-initialised mmap; signed parent/size + exact unsigned mass.

    Parent 0 means unseen, positive is parent slot + 1, negative is
    root size. Child mass is ignored. Union by size and path halving.
    No Python objects proportional to regional edge count are retained.
    """
    def __init__(self,buffer,n):
        self.buffer=buffer;self.n=n

    def parent(self,i):return _PARENT.unpack_from(self.buffer,i*_RECORD.size)[0]

    def _set_parent(self,i,p):_PARENT.pack_into(self.buffer,i*_RECORD.size,p)

    def find(self,i):
        p=self.parent(i)
        if not p:return None
        while p>0:
            j=p-1;q=self.parent(j)
            if q>0:self._set_parent(i,q)
            i=j;p=q
        return i

    def _root(self,i):
        j=self.find(i)
        if j is None:self._set_parent(i,-1);return i
        return j

    def add(self,u,v,length):
        a,b=self._root(u),self._root(v)
        pa,al,ah=_RECORD.unpack_from(self.buffer,a*_RECORD.size)
        mass=(ah<<64)|al
        if a!=b:
            pb,bl,bh=_RECORD.unpack_from(self.buffer,b*_RECORD.size)
            if pa>pb:
                a,b=b,a;pa,pb=pb,pa
            mass+=((bh<<64)|bl)
            self._set_parent(b,a+1)
            pa+=pb
        num,den=length.as_integer_ratio()
        shift=_SCALE-(den.bit_length()-1)
        if shift<0 or length<=1e-5:raise ValueError('Invalid component length')
        mass+=num<<shift
        if mass>>128:raise ComponentWorkLimit('component_mass')
        _RECORD.pack_into(self.buffer,a*_RECORD.size,pa,mass&_MASK,mass>>64)

    def largest(self,check):
        best=None;mass=0;tie=False
        for i,(p,lo,hi) in enumerate(_RECORD.iter_unpack(self.buffer)):
            if i&4095==0:check()
            if p>=0:continue
            value=(hi<<64)|lo
            if value>mass:best=i;mass=value;tie=False
            elif value==mass:tie=True
        return None if tie else best


def _allocate(file,size,check):
    # Allocate real disk blocks before mapping; avoid SIGBUS on a sparse
    # mapping when the volume runs out of space. Portable fallback.
    if hasattr(os,'posix_fallocate'):
        try:
            os.posix_fallocate(file.fileno(),0,size)
            return
        except OSError:
            pass
    file.seek(0)
    zero=bytes(min(size,1024*1024))
    left=size
    while left:
        check();n=min(left,len(zero));file.write(zero[:n]);left-=n
    file.flush()


def build_public_components(db,directory,*,cancel=None,budget=ComponentBudget()):
    """Optional phase of a new base index; old indices need no migration.

    Source metadata is written LAST. Incomplete/tied/budget-exhausted
    work publishes no certificate. All large working tables are TEMP.
    A malformed via-only relation prevents additive road invariance;
    refuse this source instead of silently omitting that restriction.
    """
    from .pbf import decode_json,unpack_refs,node_row
    start=time.monotonic()
    cursor=None
    def check():
        check_cancelled(cancel)
        if time.monotonic()-start>=budget.max_seconds:raise ComponentWorkLimit('time')
    try:
        check()
        if db.execute('SELECT 1 FROM incomplete_space LIMIT 1').fetchone():return 'incomplete'
        limit=db.execute('SELECT policy,unparented_via FROM public_network_limits').fetchone()
        if limit!=(PUBLIC_INVENTORY_POLICY,0):return 'inventory_unavailable'
        n=db.execute('SELECT count(*) FROM nodes').fetchone()[0]
        if not n:return 'empty'
        if n>budget.max_slots:return 'slot_budget'
        size=n*_RECORD.size
        # Reserve space for the mmap plus a conservative working SQL
        # margin. This is a soft resource guard, not a RAM allocation.
        if shutil.disk_usage(directory).free<size+n*32+16*1024*1024:return 'disk_budget'
        db.execute('CREATE TEMP TABLE component_slots(id INTEGER PRIMARY KEY,slot INTEGER NOT NULL)')
        db.execute('CREATE TEMP TABLE component_excluded(id INTEGER PRIMARY KEY)')
        db.execute('CREATE TEMP TABLE component_buckets(id INTEGER PRIMARY KEY,bits BLOB NOT NULL)')
        cursor=db.execute('SELECT id FROM nodes ORDER BY id')
        pos=0
        while rows:=cursor.fetchmany(4096):
            check()
            db.executemany('INSERT INTO component_slots VALUES (?,?)',((r[0],pos+i) for i,r in enumerate(rows)))
            pos+=len(rows)
        cursor.close();cursor=None
        if pos!=n:raise ValueError('Changed node inventory')
        with closing(db.execute('SELECT raw FROM relations')) as relations:
            for (raw,) in relations:
                check()
                _,excluded,via_only,_=car_restriction(decode_json(raw))
                if via_only:return 'unparented_via_restriction'
                db.executemany('INSERT OR IGNORE INTO component_excluded VALUES (?)',((i,) for i in excluded))
        with tempfile.TemporaryFile(dir=directory) as file:
            try:_allocate(file,size,check)
            except OSError:return 'disk_budget'
            with mmap.mmap(file.fileno(),size) as buffer:
                union=DenseComponents(buffer,n);segments=0
                cursor=db.execute('SELECT id,refs,tags FROM ways WHERE id NOT IN (SELECT id FROM component_excluded)')
                while rows:=cursor.fetchmany(256):
                    check()
                    decoded=[unpack_refs(blob) for _,blob,tags in rows if potential_public_way(decode_json(tags))]
                    ids=set(v for refs in decoded for v in refs)
                    found={}
                    ids=list(ids)
                    for off in range(0,len(ids),500):
                        check();part=ids[off:off+500]
                        query='SELECT n.id,n.lat,n.lon,n.tags,s.slot FROM nodes n JOIN component_slots s ON n.id=s.id WHERE n.id IN ('+','.join('?' for _ in part)+')'
                        for ident,lat,lon,tags,slot in db.execute(query,part):
                            _,lat,lon,tags=node_row((ident,lat,lon,tags))
                            found[ident]=(slot,(lat,lon),car_blocked(decode_json(tags) if tags is not None else {}))
                    if len(found)!=len(ids):return 'incomplete'
                    for refs in decoded:
                        for i,(u,v) in enumerate(zip(refs,refs[1:])):
                            if i&255==0:check()
                            if u==v:continue
                            a,p,blocked=found[u];b,q,blocked2=found[v]
                            if blocked or blocked2:continue
                            length=distance(p,q)
                            if length<=1e-5:continue
                            segments+=1
                            if segments>budget.max_segments:raise ComponentWorkLimit('segment_budget')
                            union.add(a,b,length)
                cursor.close();cursor=None
                main=union.largest(check)
                if main is None:return 'no_unique_main'
                bucket=None;bits=bytearray(BUCKET_BYTES);batch=[];members=0
                def flush_bucket():
                    if bucket is not None:batch.append((bucket,zlib.compress(bits,1)))
                    if len(batch)>=4096:
                        db.executemany('INSERT INTO component_buckets VALUES (?,?)',batch);batch.clear()
                cursor=db.execute('SELECT id,slot FROM component_slots ORDER BY id')
                while rows:=cursor.fetchmany(4096):
                    check()
                    for ident,slot in rows:
                        if union.find(slot)!=main:continue
                        key=ident>>BUCKET_BITS
                        if key!=bucket:
                            flush_bucket();bucket=key;bits=bytearray(BUCKET_BYTES)
                        offset=ident&((1<<BUCKET_BITS)-1)
                        bits[offset>>3]|=1<<(offset&7);members+=1
                cursor.close();cursor=None
                flush_bucket()
                db.executemany('INSERT INTO component_buckets VALUES (?,?)',batch)
                check()
                if not members:return 'empty'
        # Only complete data is copied into the new immutable base index.
        db.execute('INSERT INTO public_main_nodes SELECT * FROM component_buckets')
        check_cancelled(cancel)
        db.execute('INSERT INTO public_main_metadata VALUES (?,?,?)',
                   (COMPONENT_POLICY,PUBLIC_INVENTORY_POLICY,members))
        _LOGGER.info('PBF public component: members=%d slots=%d segments=%d elapsed=%.1fs',
                     members,n,segments,time.monotonic()-start)
        return 'ready'
    except ComponentWorkLimit as exc:
        return str(exc)
    except OSError:
        return 'disk_budget'
    finally:
        if cursor is not None:cursor.close()
        for table in ('component_buckets','component_excluded','component_slots'):
            db.execute('DROP TABLE IF EXISTS temp.'+table)


def query_members(db,nodes,*,max_nodes=8192,cancel=None):
    """None means unavailable; an empty set is a valid negative result."""
    unique=set()
    for i,n in enumerate(nodes):
        if i&255==0:check_cancelled(cancel)
        if type(n) is not int:return None
        unique.add(n)
        if len(unique)>max_nodes:return None
    nodes=unique
    check_cancelled(cancel)
    if not db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='public_main_metadata'").fetchone():return None
    rows=db.execute('SELECT policy,inventory_policy,members FROM public_main_metadata LIMIT 2').fetchall()
    if len(rows)!=1 or rows[0][:2]!=(COMPONENT_POLICY,PUBLIC_INVENTORY_POLICY) or type(rows[0][2]) is not int or rows[0][2]<=0:return None
    groups={}
    for n in nodes:groups.setdefault(n>>BUCKET_BITS,[]).append(n)
    out=set();keys=list(groups)
    for off in range(0,len(keys),500):
        check_cancelled(cancel);part=keys[off:off+500]
        for key,data in db.execute('SELECT id,bits FROM public_main_nodes WHERE id IN ('+','.join('?' for _ in part)+')',part):
            bits=zlib.decompress(data)
            if len(bits)!=BUCKET_BYTES:return None
            for n in groups[key]:
                i=n&((1<<BUCKET_BITS)-1)
                if bits[i>>3]&(1<<(i&7)):out.add(n)
    check_cancelled(cancel)
    return frozenset(out)
