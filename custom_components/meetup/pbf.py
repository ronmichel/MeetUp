"""Disk-backed local OSM provider. All methods run outside the HA event loop.

A PBF header bounding box is NOT a coverage polygon. A matching .geojson or .poly sidecar
is required; ambiguous coverage must fall back to Overpass, not an empty map.
"""
import json
import logging
import os
import sqlite3
import tempfile
import time
import zlib
from contextlib import closing
from datetime import datetime, timezone
from hashlib import sha256
from pathlib import Path
from math import isfinite, pi, nextafter
from .routing import R
from threading import Lock, RLock
from weakref import WeakValueDictionary

from .connector import LINE_BARRIERS
from .cancellation import SearchSuperseded, check_cancelled
from .tiles import validate_raw, stamp
from .osm_sources import NODE_TAGS as SOURCE_NODE_TAGS, EXCEPTION_TAGS, RESTRICTIONS, rounded_bbox

_LOGGER = logging.getLogger(__name__)
INDEX_SCHEMA = 3
SOURCE_IDENTITY_SCHEMA = 2
_LOCKS=WeakValueDictionary()
_LOCKS_GUARD=Lock()

def index_lock(path):
    with _LOCKS_GUARD:
        key=str(path.absolute())
        lock=_LOCKS.get(key)
        if lock is None:
            lock=Lock(); _LOCKS[key]=lock
        return lock

NODE_TAGS=frozenset(SOURCE_NODE_TAGS)


def encode(value):
    return json.dumps(value, ensure_ascii=False, separators=(',', ':'))


def compact_json(value):
    raw=encode(value)
    data=raw.encode('utf8')
    if len(data)>=128:
        packed=zlib.compress(data,3)
        if len(packed)<len(data)-4:return packed
    return raw


def decode_json(value):
    return json.loads(zlib.decompress(value) if isinstance(value,bytes) else value)


def compact_coord(value):
    """Losslessly store ordinary OSM 1e-7 degree coordinates as 32-bit ints.

    Nonstandard precision retains the original SQLite REAL (no rounding).
    """
    scaled=round(value*10_000_000)
    return scaled if scaled/10_000_000==value else value


def node_row(row):
    i,lat,lon,tags=row
    return i,lat/10_000_000 if type(lat) is int else lat,lon/10_000_000 if type(lon) is int else lon,tags


def selected_way(tags):
    return 'highway' in tags or tags.get('barrier') in LINE_BARRIERS


def standalone_node(tags):
    return 'barrier' in tags and (tags['barrier'] not in ('kerb','entrance') or bool(EXCEPTION_TAGS & tags.keys()))


def segment_hits(a,b,box):
    """Closed rectangle/segment intersection (coordinates in lat, lon)."""
    lo,hi=0.,1.
    for x,y,mn,mx in zip(a,b,box[:2],box[2:]):
        delta=y-x
        if not delta:
            if not mn<=x<=mx: return False
            continue
        u,v=sorted(((mn-x)/delta,(mx-x)/delta))
        lo,hi=max(lo,u),min(hi,v)
        if lo>hi: return False
    return True


def parse_poly(text):
    """Osmosis polygon: multiple outer rings, exclusion rings prefixed '!'."""
    lines=iter(text.splitlines())
    next(lines, None)  # title
    rings=[]
    for line in lines:
        name=line.strip()
        if not name: continue
        if name=='END':
            if not rings or not any(not hole for hole,_ in rings): break
            if any(x.strip() for x in lines): raise ValueError('Trailing polygon data')
            return rings
        points=[]
        for row in lines:
            if row.strip()=='END': break
            lon,lat=map(float,row.split())
            if not (-180<=lon<=180 and -90<=lat<=90): raise ValueError('Invalid polygon coordinate')
            points.append((lat,lon))
        if len(set(points))<3: raise ValueError('Invalid polygon ring')
        if points[-1]!=points[0]: points.append(points[0])
        if any(abs(a[1]-b[1])>180 for a,b in zip(points,points[1:])):
            raise ValueError('Antimeridian polygon unsupported')
        rings.append((name.startswith('!'),points))
    raise ValueError('Incomplete coverage polygon')


def inside(point, ring):
    lat,lon=point
    result=False
    for (a,x),(b,y) in zip(ring,ring[1:]):
        if (a>lat)!=(b>lat) and lon < x+(y-x)*(lat-a)/(b-a): result=not result
    return result


def covered(box,rings):
    """Conservative: reject tiles touching any ring, including holes wholly inside."""
    s,w,n,e=rounded_bbox(box)
    # Small boundary margin for coordinate rounding, clipping and seam effects.
    box=(s-1e-5,w-1e-5,n+1e-5,e+1e-5)
    p=(s,w)
    return (any(not hole and inside(p,r) for hole,r in rings)
            and not any(hole and inside(p,r) for hole,r in rings)
            and not any(segment_hits(a,b,box) for _,r in rings for a,b in zip(r,r[1:])))


def parse_geojson(text):
    """Accept Polygon/MultiPolygon and their Feature wrappers, fail closed."""
    def geometry(obj):
        kind=obj['type']
        if kind=='Feature':
            yield from geometry(obj['geometry'])
        elif kind=='FeatureCollection':
            for feature in obj['features']: yield from geometry(feature)
        elif kind in ('Polygon','MultiPolygon'):
            for polygon in ([obj['coordinates']] if kind=='Polygon' else obj['coordinates']):
                if not polygon: raise ValueError('Empty polygon')
                for i,ring in enumerate(polygon):
                    pts=[(float(v[1]),float(v[0])) for v in ring]
                    if len(set(pts))<3 or pts[0]!=pts[-1] or any(not (-90<=a<=90 and -180<=b<=180) for a,b in pts):
                        raise ValueError('Invalid GeoJSON ring')
                    if any(abs(a[1]-b[1])>180 for a,b in zip(pts,pts[1:])): raise ValueError('Antimeridian polygon unsupported')
                    yield bool(i),pts
        else: raise ValueError('Unsupported coverage geometry')
    try: rings=list(geometry(json.loads(text)))
    except (TypeError,KeyError,IndexError,OverflowError,RecursionError) as exc: raise ValueError('Invalid GeoJSON') from exc
    if not rings: raise ValueError('Empty coverage')
    return rings


def sidecar(path):
    # bayern-latest.osm.pbf -> bayern-latest.poly or bayern.poly
    name=path.name.removesuffix('.osm.pbf').removesuffix('.pbf')
    candidates=[path.with_name(stem+suffix) for suffix in ('.geojson','.poly') for stem in (name,name.removesuffix('-latest'))]
    return next((p for p in candidates if p.is_file()),None)


def identity(path, poly):
    st=path.stat()
    return sha256(encode([SOURCE_IDENTITY_SCHEMA,str(path.resolve()),st.st_dev,st.st_ino,st.st_size,
                          st.st_mtime_ns,st.st_ctime_ns,sha256(poly).hexdigest()]).encode()).hexdigest()


def rows_for(db,table,ids):
    ids=list(ids)
    for start in range(0,len(ids),500):
        part=ids[start:start+500]
        rows=db.execute(f'SELECT * FROM {table} WHERE id IN ({",".join("?" for _ in part)})',part)
        yield from (map(node_row,rows) if table=='nodes' else rows)


def stream_pbf(path,kinds=None,cancel=None):
    """Copy ephemeral pyosmium objects into plain Python data as they stream."""
    check_cancelled(cancel)
    try:
        import osmium
    except ImportError:
        from .pbf_binary import stream
        yield from stream(path,kinds,cancel)
        return
    if not hasattr(osmium,"FileProcessor"):
        from .pbf_binary import stream
        yield from stream(path,kinds,cancel)
        return
    processor=osmium.FileProcessor(str(path))
    header=processor.header
    if header.has_multiple_object_versions:
        raise ValueError('Historical PBF files are unsupported')
    timestamp=header.get('osmosis_replication_timestamp') or None
    yield timestamp
    types={'n':'node','w':'way','r':'relation'}
    for i,obj in enumerate(processor):
        # Also check ignored objects: pass one can skip millions of nodes
        # before the first selected way is yielded.
        if i&8191==0: check_cancelled(cancel)
        typ=types.get(obj.type_str())
        if typ is None or (kinds is not None and typ not in kinds): continue
        tags=dict(obj.tags)
        if typ=='node':
            yield {'type':typ,'id':obj.id,'lat':obj.location.lat,'lon':obj.location.lon,'tags':tags}
        elif typ=='way' and selected_way(tags):
            yield {'type':typ,'id':obj.id,'nodes':[n.ref for n in obj.nodes],'tags':tags}
        elif typ=='relation' and tags.get('type') in RESTRICTIONS:
            yield {'type':typ,'id':obj.id,'members':[{'type':types[m.type],'ref':m.ref,'role':m.role} for m in obj.members],'tags':tags}


DDL='''
CREATE TABLE metadata (version TEXT PRIMARY KEY, timestamp TEXT, schema INTEGER NOT NULL);
CREATE TABLE geometry_limits (max_segment_span_deg REAL NOT NULL);
CREATE TABLE public_network_limits (policy INTEGER NOT NULL, potential_segments INTEGER NOT NULL, length_upper_mm INTEGER NOT NULL, unparented_via INTEGER NOT NULL);
CREATE TABLE public_main_metadata (policy INTEGER NOT NULL, inventory_policy INTEGER NOT NULL, members INTEGER NOT NULL);
CREATE TABLE public_main_nodes (id INTEGER PRIMARY KEY, bits BLOB NOT NULL);
CREATE TABLE nodes (id INTEGER PRIMARY KEY, lat INTEGER NOT NULL, lon INTEGER NOT NULL, tags TEXT);
CREATE TABLE ways (id INTEGER PRIMARY KEY, refs BLOB NOT NULL, tags TEXT NOT NULL);
CREATE VIRTUAL TABLE way_space USING rtree(id,s,n,w,e);
CREATE VIRTUAL TABLE incomplete_space USING rtree(id,s,n,w,e);
CREATE VIRTUAL TABLE barrier_space USING rtree(id,s,n,w,e);
CREATE TABLE relations (id INTEGER PRIMARY KEY, raw TEXT NOT NULL);
CREATE TABLE parents (way INTEGER, relation INTEGER, PRIMARY KEY(way,relation)) WITHOUT ROWID;
'''


def pack_refs(refs):
    out=bytearray();last=0
    for ref in refs:
        delta=ref-last;last=ref
        v=2*delta if delta>=0 else -2*delta-1
        while v>=128:
            out.append((v&127)|128);v>>=7
        out.append(v)
    return bytes(out)


def unpack_refs(data):
    from .pbf_binary import varint,zigzag
    pos=last=0;refs=[]
    while pos<len(data):
        v,pos=varint(data,pos);last+=zigzag(v);refs.append(last)
    return refs


def build_index(path,target,version,cancel=None):
    """Two passes: preserve every selected way, store only referenced/safety nodes.

    Membership is disk-backed, so even regional extracts need no huge Python set.
    The temporary ID table is never part of the published database.
    """
    from .pbf_network import PUBLIC_INVENTORY_POLICY,potential_public_way,public_segment_inventory,unparented_via_relation
    check_cancelled(cancel)
    started=time.monotonic();next_progress=started+30.
    initial_stat=path.stat()
    target.parent.mkdir(parents=True,exist_ok=True)
    fd,tmp=tempfile.mkstemp(prefix='.pbf-',suffix='.sqlite',dir=target.parent)
    os.close(fd)
    try:
        with closing(sqlite3.connect(tmp)) as db:
            db.executescript('PRAGMA journal_mode=OFF; PRAGMA synchronous=OFF; PRAGMA cache_size=-32768; PRAGMA temp_store=FILE;'+DDL+'CREATE TEMP TABLE needed (id INTEGER PRIMARY KEY);')
            stream=iter(stream_pbf(path,{'way','relation'},cancel));timestamp=next(stream)
            if timestamp:
                date=datetime.fromisoformat(timestamp.replace('Z','+00:00'))
                if date.tzinfo is None: raise ValueError('PBF timestamp has no timezone')
                timestamp=date.astimezone(timezone.utc).isoformat().replace('+00:00','Z')
            ways=[];needed=[];rels=[];parents=[];way_count=0;unparented_via=0
            def flush():
                db.executemany('INSERT INTO ways VALUES (?,?,?)',ways);ways.clear()
                db.executemany('INSERT OR IGNORE INTO needed VALUES (?)',needed);needed.clear()
                db.executemany('INSERT INTO relations VALUES (?,?)',rels);rels.clear()
                db.executemany('INSERT OR IGNORE INTO parents VALUES (?,?)',parents);parents.clear()
            for i,el in enumerate(stream):
                if i&255==0:
                    check_cancelled(cancel)
                    if time.monotonic()>=next_progress:
                        _LOGGER.info('PBF progress phase=ways selected=%d elapsed=%.1fs',way_count,time.monotonic()-started)
                        next_progress=time.monotonic()+30.
                typ=el['type'];ident=el['id'];tags=el.get('tags',{})
                if typ=='way' and selected_way(tags):
                    refs=el['nodes']
                    if not refs: continue
                    ways.append((ident,pack_refs(refs),compact_json(tags)))
                    needed.extend((i,) for i in refs);way_count+=1
                elif typ=='relation' and tags.get('type') in RESTRICTIONS:
                    rels.append((ident,compact_json(el)))
                    unparented_via+=int(unparented_via_relation(el))
                    parents.extend((m['ref'],ident) for m in el['members'] if m['type']=='way')
                if len(needed)>=16384 or len(rels)>=4096: flush()
            flush()
            _LOGGER.info('PBF pass 1 complete: %d selected ways, %d referenced nodes',way_count,db.execute('SELECT count(*) FROM needed').fetchone()[0])
            stream=iter(stream_pbf(path,{'node'},cancel));next(stream)
            batch=[];count=retained=0
            def flush_nodes():
                nonlocal retained
                ids=[el['id'] for el in batch]
                required=set()
                for start in range(0,len(ids),500):
                    part=ids[start:start+500]
                    required.update(r[0] for r in db.execute(f'SELECT id FROM needed WHERE id IN ({",".join("?" for _ in part)})',part))
                nodes=[];barriers=[]
                for el in batch:
                    ident=el['id'];tags=el.get('tags',{});lat,lon=el['lat'],el['lon']
                    barrier=standalone_node(tags)
                    if ident not in required and not barrier: continue
                    nodes.append((ident,compact_coord(lat),compact_coord(lon),compact_json(tags) if NODE_TAGS & tags.keys() else None))
                    if barrier: barriers.append((ident,lat,lat,lon,lon))
                db.executemany('INSERT INTO nodes VALUES (?,?,?,?)',nodes)
                db.executemany('INSERT INTO barrier_space VALUES (?,?,?,?,?)',barriers)
                retained+=len(nodes);batch.clear()
            for el in stream:
                if el['type']!='node': continue
                batch.append(el);count+=1
                if len(batch)>=8192:
                    check_cancelled(cancel)
                    flush_nodes()
                if count%8192==0 and time.monotonic()>=next_progress:
                    _LOGGER.info('PBF progress phase=nodes read=%d retained=%d elapsed=%.1fs',count,retained,time.monotonic()-started)
                    next_progress=time.monotonic()+30.
            check_cancelled(cancel)
            flush_nodes()
            if not count and not way_count: raise ValueError('Empty PBF')
            db.execute('DROP TABLE needed')
            good=[];bad=[];incomplete=0;max_segment_span=0.
            public_count=public_mass=0
            _LOGGER.info('PBF phase=spatial_index nodes=%d retained=%d elapsed=%.1fs',count,retained,time.monotonic()-started)
            indexed=0
            cursor=db.execute('SELECT id,refs,tags FROM ways')
            while batch:=cursor.fetchmany(256):
                check_cancelled(cancel)
                indexed+=len(batch)
                if time.monotonic()>=next_progress:
                    _LOGGER.info('PBF progress phase=spatial_index ways=%d/%d elapsed=%.1fs',indexed,way_count,time.monotonic()-started)
                    next_progress=time.monotonic()+30.
                # Preserve reference order: a way may contain thousands of
                # short segments. Its whole bbox is not its longest segment.
                decoded=[(ident,unpack_refs(data),tags) for ident,data,tags in batch]
                needed={ref for _,refs,_ in decoded for ref in refs}
                found={r[0]:r[1:3] for r in rows_for(db,'nodes',needed)}
                for ident,refs,tags in decoded:
                    coords=[found[ref] for ref in refs if ref in found]
                    if not coords or len(coords)!=len(refs):
                        # A missing reference may be outside every known bound.
                        bad.append((ident,-90.,90.,-180.,180.));incomplete+=1
                    else:
                        lats,lons=zip(*coords)
                        if max(lons)-min(lons)>180:
                            bad.append((ident,-90.,90.,-180.,180.));incomplete+=1
                        else:
                            good.append((ident,min(lats),max(lats),min(lons),max(lons)))
                            # Meridional + parallel travel is an upper bound
                            # on the spherical minor arc. Store the maximum
                            # in degrees; no per-segment trig or extra index.
                            max_segment_span=max(max_segment_span,max((abs(a[0]-b[0])+abs(a[1]-b[1])
                                for a,b in zip(coords,coords[1:])),default=0.))
                            if potential_public_way(decode_json(tags)):
                                count_edges,mass=public_segment_inventory(refs,coords,cancel=cancel)
                                public_count+=count_edges;public_mass+=mass
                if len(good)+len(bad)>=4096:
                    db.executemany('INSERT INTO way_space VALUES (?,?,?,?,?)',good);good.clear()
                    db.executemany('INSERT INTO incomplete_space VALUES (?,?,?,?,?)',bad);bad.clear()
            db.executemany('INSERT INTO way_space VALUES (?,?,?,?,?)',good)
            db.executemany('INSERT INTO incomplete_space VALUES (?,?,?,?,?)',bad)
            db.execute('INSERT INTO geometry_limits VALUES (?)',(max_segment_span,))
            # No per-edge metadata and no schema migration. Incomplete
            # geometry disables the optional proof, not ordinary routing.
            if not incomplete and max(public_count,public_mass,unparented_via)<2**63:
                db.execute('INSERT INTO public_network_limits VALUES (?,?,?,?)',
                           (PUBLIC_INVENTORY_POLICY,public_count,public_mass,unparented_via))
            db.execute('INSERT INTO metadata VALUES (?,?,?)',(version,timestamp,INDEX_SCHEMA));db.commit()
            # Keep the completed ordinary index in a separate transaction.
            # Unlike the fast unpublished base construction, this optional
            # phase needs a rollback journal: SQLITE_FULL/NOMEM must not
            # leave partial membership or invalidate the core index.
            from .pbf_components import build_public_components
            check_cancelled(cancel)
            db.execute('PRAGMA journal_mode=DELETE').fetchone()
            db.execute('BEGIN')
            try:
                component_status=build_public_components(db,target.parent,cancel=cancel)
                check_cancelled(cancel)
                db.commit()
            except sqlite3.Error as exc:
                db.rollback()
                if getattr(exc,'sqlite_errorcode',0)&255 not in (sqlite3.SQLITE_FULL,sqlite3.SQLITE_NOMEM):raise
                component_status='sql_resource_budget'
            _LOGGER.info('PBF optional public component index: %s',component_status)
            _LOGGER.info('PBF index: retained %d/%d nodes, %d ways, %d incomplete; %.1f MiB elapsed=%.1fs',retained,count,way_count,incomplete,os.path.getsize(tmp)/1048576,time.monotonic()-started)
        final_stat=path.stat()
        if (initial_stat.st_dev,initial_stat.st_ino,initial_stat.st_size,initial_stat.st_mtime_ns,initial_stat.st_ctime_ns)!=(final_stat.st_dev,final_stat.st_ino,final_stat.st_size,final_stat.st_mtime_ns,final_stat.st_ctime_ns):
            raise ValueError('PBF changed during index construction')
        check_cancelled(cancel)
        os.replace(tmp,target)
    finally:
        if os.path.exists(tmp): os.unlink(tmp)

def extract_tile(db,box,version,timestamp,max_bytes,*,metrics=None):
    s,w,n,e=rounded_bbox(box)
    query='SELECT id FROM {} WHERE s<=? AND n>=? AND w<=? AND e>=?'
    args=(n,s,e,w)
    if db.execute(query.format('incomplete_space'),args).fetchone():
        raise ValueError('Tile intersects an incomplete PBF way')
    ways=[]; nodes={}; relations=set(); size=0
    def charge(el):
        nonlocal size
        encoded=encode(el)
        size+=(len(encoded) if encoded.isascii() else len(encoded.encode('utf8')))+1
        if size>max_bytes: raise ValueError('Local tile exceeds decoded response size limit')
    cursor=db.execute(query.format('way_space'),args)
    while batch:=cursor.fetchmany(128):
        ids=[wid for wid, in batch]
        rows={r[0]:r for r in rows_for(db,'ways',ids)}
        if len(rows)!=len(ids): raise ValueError('Incomplete local way index')
        decoded={wid:unpack_refs(rows[wid][1]) for wid in ids}
        needed={i for refs in decoded.values() for i in refs}
        found={r[0]:r for r in rows_for(db,'nodes',needed)}
        if len(found)!=len(needed): raise ValueError('Incomplete local way')
        accepted=[]
        for wid in ids:
            refs=decoded[wid]
            coords=[found[i][1:3] for i in refs]
            if not any(s<=a<=n and w<=b<=e for a,b in coords) and not any(segment_hits(a,b,(s,w,n,e)) for a,b in zip(coords,coords[1:])): continue
            el={'type':'way','id':wid,'nodes':refs,'tags':decode_json(rows[wid][2])}
            charge(el);ways.append(el);accepted.append(wid)
            for i in sorted(set(refs)):
                if i not in nodes:
                    el=node_element(found[i]);charge(el);nodes[i]=el
        if accepted:
            relations.update(r[0] for r in db.execute(
                f'SELECT relation FROM parents WHERE way IN ({",".join("?" for _ in accepted)})',accepted))
    cursor=db.execute(query.format('barrier_space'),args)
    while batch:=cursor.fetchmany(256):
        ids=[nid for nid, in batch if nid not in nodes]
        found={r[0]:r for r in rows_for(db,'nodes',ids)}
        if len(found)!=len(ids): raise ValueError('Incomplete local barrier index')
        for nid in ids:
            r=found[nid]
            if s<=r[1]<=n and w<=r[2]<=e:
                el=node_element(r); charge(el); nodes[nid]=el
    rels=[]
    for _,raw in rows_for(db,'relations',relations):
        el=decode_json(raw); charge(el); rels.append(el)
    raw={'osm3s':{'timestamp_osm_base':timestamp},'elements':ways+list(nodes.values())+rels}
    validate_raw(raw)
    if metrics is not None: metrics["decoded_bytes"]=size
    return {'bbox':list(box),'timestamp':time.time(),'raw':raw,'source':'pbf','pbf_version':version}


def node_element(row):
    ident,lat,lon,tags=row
    el={'type':'node','id':ident,'lat':lat,'lon':lon}
    if tags: el['tags']=decode_json(tags)
    return el


class PBFProvider:
    def __init__(self,path,index_path):
        self.path=Path(path)
        self.index=Path(index_path)
        self.lock=index_lock(self.index)
        self._state_lock=RLock()
        self._index_epoch=0
        self._failed_version=None
        self._retry_at=0.
        self.status="not_checked"
        self._version=None
        self._rings=None
        self._coverage_cache={}
        self._index_coverage_cache={}
        self._index_cache_key=None
        self._ready_cache=None
        self._geometry_limit_cache=None
        self._public_network_limit_cache=None
        self._probe_signature=None
        self._tile_failures={}
        self._warned_incomplete_version=None

    def _forget_source(self):
        with self._state_lock:
            # The coordinator separately retains already extracted old tiles.
            # A missing/invalid sidecar must not authorize new local coverage.
            self._index_epoch+=1
            self._version=None
            self._rings=None
            self._probe_signature=None
            self._coverage_cache.clear()
            self._tile_failures.clear()

    def probe(self):
        """Cheap version/coverage discovery; never creates the index."""
        with self._state_lock:
            try:
                poly=sidecar(self.path)
                if poly is None:
                    self._forget_source()
                    self.status="coverage_unknown"
                    return None
                def stat_key(path):
                    st=path.stat()
                    return (str(path.resolve()),st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns,st.st_ctime_ns)
                signature=(stat_key(self.path),stat_key(poly))
                if signature==self._probe_signature and self._version is not None:
                    return self._version
                data=poly.read_bytes()
                version=identity(self.path,data)
                if signature!=(stat_key(self.path),stat_key(poly)):
                    raise ValueError("PBF or sidecar changed during discovery")
                self._probe_signature=signature
                if version!=self._version:
                    self._rings=(parse_geojson if poly.suffix=='.geojson' else parse_poly)(data.decode('utf8'))
                    self._version=version
                    self._index_epoch+=1
                    self._coverage_cache.clear();self._tile_failures.clear()
                    self.status="available"
                return version
            except (OSError,ValueError,RuntimeError):
                self._forget_source()
                self.status="source_unavailable"
                return None

    def covers(self,box):
        with self._state_lock:
            if not self._rings or not self._version:return False
            key=tuple(box)
            if key not in self._coverage_cache:
                if len(self._coverage_cache)>=8192:self._coverage_cache.clear()
                self._coverage_cache[key]=covered(box,self._rings)
            return self._coverage_cache[key]

    def index_identity(self):
        try:
            st=self.index.stat()
            return (st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns,st.st_ctime_ns)
        except OSError: return None

    def coverage_mask(self,boxes):
        """Cache immutable index coverage by version, epoch and file identity."""
        boxes=list(map(tuple,boxes))
        if not self.ready() or self.status=='incomplete_extract':return [False]*len(boxes)
        now=time.monotonic()
        identity=self.index_identity()
        if identity is None:return [False]*len(boxes)
        with self._state_lock:
            version=self._version
            epoch=self._index_epoch
            key=(version,epoch,identity)
            if self._index_cache_key!=key:
                self._index_coverage_cache.clear();self._index_cache_key=key
            self._tile_failures={k:v for k,v in self._tile_failures.items() if v>now}
            allowed=[self.covers(b) and b not in self._tile_failures for b in boxes]
            missing=set(b for b,ok in zip(boxes,allowed) if ok and b not in self._index_coverage_cache)
            known={b:self._index_coverage_cache[b] for b,ok in zip(boxes,allowed)
                   if ok and b in self._index_coverage_cache}
        try:
            if missing:
                with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                    meta=db.execute('SELECT version,schema FROM metadata').fetchone()
                    if meta!=(version,INDEX_SCHEMA): return [False]*len(boxes)
                    for box in missing:
                        s,w,n,e=rounded_bbox(box)
                        known[box]=not db.execute('SELECT 1 FROM incomplete_space WHERE s<=? AND n>=? AND w<=? AND e>=? LIMIT 1',(n,s,e,w)).fetchone()
            with self._state_lock:
                if (version,epoch,self.index_identity())!=(self._version,self._index_epoch,identity):
                    return [False]*len(boxes)
                if self._index_cache_key==key:
                    if len(self._index_coverage_cache)+len(missing)>8192:self._index_coverage_cache.clear()
                    if len(missing)<=8192:
                        self._index_coverage_cache.update((b,known[b]) for b in missing)
                return [bool(ok and known.get(b) and self._tile_failures.get(b,0)<=time.monotonic()) for b,ok in zip(boxes,allowed)]
        except (OSError,sqlite3.Error):return [False]*len(boxes)

    def geometry_limit(self,version,*,cancel=None,legacy_seconds=.25):
        """Conservative half-length of every selected segment in one PBF.

        The index is read-only and version/epoch/file identity are checked
        before AND after reading. Old schema-3 indices need no migration:
        their outward-rounded whole-way R-tree extents supply a weaker
        bound, with a bounded SQL scan. No result is safer than an
        assumed maximum segment length. The limit covers THIS extract,
        not ways omitted by a regional extract or future OSM updates.
        """
        check_cancelled(cancel)
        if not version or self.probe()!=version or not self.ready() or self.status=='incomplete_extract':
            return None
        identity=self.index_identity()
        with self._state_lock:
            key=(version,self._index_epoch,identity)
            if self._version!=version or identity is None:return None
            if self._geometry_limit_cache is not None and self._geometry_limit_cache[0]==key:
                return self._geometry_limit_cache[1]
        result=None
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                if db.execute('SELECT version,schema FROM metadata').fetchone()!=(version,INDEX_SCHEMA):return None
                if db.execute('SELECT 1 FROM incomplete_space LIMIT 1').fetchone():return None
                if db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='geometry_limits'").fetchone():
                    rows=db.execute('SELECT max_segment_span_deg FROM geometry_limits LIMIT 2').fetchall()
                    if len(rows)!=1:return None
                    span=rows[0][0];kind='segment_span'
                else:
                    # SQLite R-tree rounds minimum coordinates down and
                    # maximum coordinates up. A segment's coordinate
                    # span cannot exceed that of its containing way.
                    deadline=time.monotonic()+max(0.,legacy_seconds)
                    db.set_progress_handler(lambda:int(time.monotonic()>=deadline or (cancel is not None and cancel())),1024)
                    span=db.execute('SELECT MAX((n-s)+(e-w)) FROM way_space').fetchone()[0]
                    span=0. if span is None else span
                    kind='legacy_way_span'
                if type(span) not in (int,float) or not isfinite(span) or not 0<=span<=541:return None
                # Outward rounding and 1 cm margin on the angular bound.
                half_m=nextafter(min(pi*R/2,span*pi*R/360)+.01,float('inf'))
                result=(half_m,kind)
        except (OSError,sqlite3.Error,TypeError,ValueError):
            # A bounded legacy scan may be interrupted. Cache unavailable
            # for this immutable index, rather than retrying every refresh.
            result=None
        check_cancelled(cancel)
        if self.probe()!=version:return None
        with self._state_lock:
            if key!=(self._version,self._index_epoch,self.index_identity()):return None
            self._geometry_limit_cache=(key,result)
        return result

    def public_network_limit(self,version,*,cancel=None,legacy_seconds=.25,
                             legacy_max_ways=4096,legacy_max_refs=50000):
        """Read a source-wide inventory without loading a regional graph.

        New indices have one optional row. Old indices remain read-only;
        only a small, strictly bounded scan can supply the same inventory.
        Cache the result (including unavailable) for this immutable index.
        """
        from .pbf_network import (PUBLIC_INVENTORY_POLICY,PublicNetworkLimit,potential_public_way,
                                  public_segment_inventory,unparented_via_relation)
        check_cancelled(cancel)
        if not version or self.probe()!=version or not self.ready() or self.status=='incomplete_extract':
            return None
        identity=self.index_identity()
        with self._state_lock:
            key=(version,self._index_epoch,identity)
            if self._version!=version or identity is None:return None
            if self._public_network_limit_cache is not None and self._public_network_limit_cache[0]==key:
                return self._public_network_limit_cache[1]
        result=None
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                if db.execute('SELECT version,schema FROM metadata').fetchone()!=(version,INDEX_SCHEMA):return None
                if db.execute('SELECT 1 FROM incomplete_space LIMIT 1').fetchone():return None
                if db.execute("SELECT 1 FROM sqlite_master WHERE type='table' AND name='public_network_limits'").fetchone():
                    rows=db.execute('SELECT policy,potential_segments,length_upper_mm,unparented_via FROM public_network_limits LIMIT 2').fetchall()
                    if (len(rows)==1 and rows[0][0]==PUBLIC_INVENTORY_POLICY
                            and all(type(v) is int and v>=0 for v in rows[0])):
                        result=PublicNetworkLimit(*rows[0][1:],'indexed_inventory')
                else:
                    # No unbounded COUNT or graph construction on a legacy
                    # regional index. Refuse before decoding a large source.
                    deadline=time.monotonic()+max(0.,legacy_seconds)
                    def expired():return time.monotonic()>=deadline or (cancel is not None and cancel())
                    db.set_progress_handler(lambda:int(expired()),1024)
                    def check_budget():
                        check_cancelled(cancel)
                        if expired():raise ValueError('Public inventory work limit')
                    if db.execute('SELECT 1 FROM ways LIMIT 1 OFFSET ?',(legacy_max_ways,)).fetchone():
                        raise ValueError('Public inventory way limit')
                    if db.execute('SELECT 1 FROM relations LIMIT 1 OFFSET ?',(legacy_max_ways,)).fetchone():
                        raise ValueError('Public inventory relation limit')
                    count=mass=orphan=refs_seen=0
                    for _,blob,tags in db.execute('SELECT id,refs,tags FROM ways'):
                        check_budget()
                        if not potential_public_way(decode_json(tags)):continue
                        refs=unpack_refs(blob);refs_seen+=len(refs)
                        if refs_seen>legacy_max_refs:raise ValueError('Public inventory reference limit')
                        found={row[0]:row[1:3] for row in rows_for(db,'nodes',set(refs))}
                        if len(found)!=len(set(refs)):raise ValueError('Incomplete public way')
                        n,m=public_segment_inventory(refs,[found[v] for v in refs],cancel=cancel)
                        count+=n;mass+=m
                    for (raw,) in db.execute('SELECT raw FROM relations'):
                        check_budget();orphan+=int(unparented_via_relation(decode_json(raw)))
                    check_budget()
                    result=PublicNetworkLimit(count,mass,orphan,'legacy_inventory')
        except (OSError,sqlite3.Error,TypeError,ValueError,KeyError,OverflowError,zlib.error):
            result=None
        check_cancelled(cancel)
        if self.probe()!=version:return None
        with self._state_lock:
            if key!=(self._version,self._index_epoch,self.index_identity()):return None
            self._public_network_limit_cache=(key,result)
        return result

    def public_main_members(self,version,nodes,*,cancel=None):
        """Exact membership of queried OSM nodes, not a loaded graph ID.

        No implicit rebuild/migration. The index is immutable and bound
        to this source version; a valid empty result is not unavailable.
        """
        from .pbf_components import query_members
        check_cancelled(cancel)
        if not version or self.probe()!=version or not self.ready() or self.status=='incomplete_extract':
            return None
        identity=self.index_identity()
        with self._state_lock:
            key=(version,self._index_epoch,identity)
            if self._version!=version or identity is None:return None
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                if db.execute('SELECT version,schema FROM metadata').fetchone()!=(version,INDEX_SCHEMA):return None
                if db.execute('SELECT 1 FROM incomplete_space LIMIT 1').fetchone():return None
                result=query_members(db,nodes,cancel=cancel)
        except SearchSuperseded:raise
        except (OSError,sqlite3.Error,TypeError,ValueError,KeyError,OverflowError,zlib.error):return None
        check_cancelled(cancel)
        if self.probe()!=version:return None
        with self._state_lock:
            if key!=(self._version,self._index_epoch,self.index_identity()):return None
        return result

    def snapshot_timestamp(self):
        """Actual OSM timestamp of the current ready index, or None."""
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                version,timestamp,schema=db.execute('SELECT version,timestamp,schema FROM metadata').fetchone()
            with self._state_lock:
                current=self._version
            if version==current and schema==INDEX_SCHEMA:
                return stamp({'osm3s':{'timestamp_osm_base':timestamp}})[0]
        except (OSError,sqlite3.Error,TypeError,ValueError): pass
        return None

    def can_prepare(self):
        with self._state_lock:
            return not (self._version==self._failed_version and time.monotonic()<self._retry_at)

    def ready(self):
        identity=self.index_identity()
        with self._state_lock:
            version=self._version;epoch=self._index_epoch
            key=(version,epoch,identity)
            if not version or identity is None:return False
            cached=self._ready_cache
            if cached is not None and cached[0]==key:
                if cached[1]:self.status='incomplete_extract'
                elif self.status=='incomplete_extract':self.status='ready'
                return True
        try:
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                meta=db.execute('SELECT version,schema FROM metadata').fetchone()
                incomplete=bool(meta==(version,INDEX_SCHEMA) and db.execute(
                    'SELECT 1 FROM incomplete_space WHERE s<=-90 AND n>=90 AND w<=-180 AND e>=180 LIMIT 1').fetchone())
            with self._state_lock:
                valid=bool(meta and (version,epoch,identity)==(self._version,self._index_epoch,self.index_identity()) and meta==(version,INDEX_SCHEMA))
                if valid:self._ready_cache=(key,incomplete)
                if valid and incomplete:
                    self.status='incomplete_extract'
                    if self._warned_incomplete_version!=version:
                        self._warned_incomplete_version=version
                        _LOGGER.warning('Local OSM PBF contains a way with unknown global extent; local coverage cannot be certified. Falling back to Overpass. Use a complete-ways extract or repair the missing references.')
                elif valid and self.status=='incomplete_extract':
                    self.status='ready'
                return valid
        except (OSError,sqlite3.Error): return False

    def prepare(self,cancel=None):
        if cancel is not None and cancel(): return False
        version=self.probe()
        if not version: return False
        if not self.can_prepare(): return False
        if self.ready():
            if self.status!='incomplete_extract': self.status='ready'
            return True
        if not self.lock.acquire(blocking=False):
            self.status='building_index';return False
        try:
            if self.ready():
                if self.status!='incomplete_extract': self.status='ready'
                return True
            self.status='building_index'
            _LOGGER.info('Building compact local OSM PBF index')
            # Keep the shared file lock until the worker actually exits.
            build_index(self.path,self.index,version,cancel)
            check_cancelled(cancel)
            if self.probe()!=version:
                self.status='source_changed';return False
            with self._state_lock:
                if self._version!=version: return False
                self._tile_failures.clear()
                self._index_epoch+=1
                self.status='ready'
            if not self.ready(): return False
            if self.status=='ready': _LOGGER.info('Local OSM PBF index ready')
            return True
        except SearchSuperseded:
            _LOGGER.info('PBF index build cancelled; previous published index retained if present')
            # Unload is not an index failure and must not impose a retry delay.
            with self._state_lock:
                if self._version==version: self.status='available'
            return False
        except (OSError,ValueError,RuntimeError,ImportError,sqlite3.Error,TypeError,IndexError,OverflowError,KeyError,zlib.error) as exc:
            with self._state_lock:
                if self._version==version:
                    self._failed_version=version;self._retry_at=time.monotonic()+300
                    self.status='index_failed'
            _LOGGER.warning('Local OSM PBF index unavailable (%s); falling back to Overpass',type(exc).__name__)
            return False
        finally: self.lock.release()

    def tile_many(self,boxes,max_bytes):
        """Extract a bounded group of XYZ13 cells from one read snapshot.

        Each cell retains its own geometry, completeness and byte limit.
        A failed cell does not create coverage. No implicit larger bbox.
        """
        version=self.probe()
        if not version or not self.ready() or self.status=='incomplete_extract': return {}
        now=time.monotonic()
        with self._state_lock:
            epoch=self._index_epoch
            if self._version!=version: return {}
            boxes=[tuple(b) for b in boxes if self.covers(b) and self._tile_failures.get(tuple(b),0)<=now]
        if not boxes: return {}
        result={}
        index_stat=None
        try:
            index_stat=self.index.stat()
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                db.execute('BEGIN')
                v,ts,schema=db.execute('SELECT version,timestamp,schema FROM metadata').fetchone()
                if v!=version or schema!=INDEX_SCHEMA: return {}
                remaining=max(max_bytes,64*1024*1024)
                for box in boxes:
                    if remaining<=0: break
                    cap=min(max_bytes,remaining);metrics={}
                    try:
                        result[box]=extract_tile(db,box,v,ts,cap,metrics=metrics)
                        remaining-=metrics['decoded_bytes']
                    except (ValueError,TypeError,IndexError,OverflowError,KeyError,zlib.error) as exc:
                        if cap<max_bytes and str(exc)=='Local tile exceeds decoded response size limit':
                            break  # defer, not a corrupt or oversized individual tile
                        self.note_tile_failure(box,version,epoch)
                        _LOGGER.warning('Local OSM PBF tile unavailable (%s); falling back to Overpass',type(exc).__name__)
            if self.probe()!=version:
                self.status='source_changed';return {}
            with self._state_lock:
                if (version,epoch)!=(self._version,self._index_epoch): return {}
                self.status='ready' if result else 'tile_failed'
            return result
        except (OSError,ValueError,RuntimeError,ImportError,sqlite3.Error,TypeError,IndexError,OverflowError,KeyError,zlib.error) as exc:
            for box in boxes: self.note_tile_failure(box,version,epoch)
            self._handle_index_failure(exc,index_stat)
            return {}

    def note_tile_failure(self,box,version,epoch,backoff=True):
        with self._state_lock:
            if (version,epoch)==(self._version,self._index_epoch):
                self.status='tile_failed'
                if backoff: self._tile_failures[tuple(box)]=time.monotonic()+300

    def _handle_index_failure(self,exc,index_stat):
        # Never remove a healthy index on BUSY/LOCKED/IOERR.
        code=(getattr(exc,'sqlite_errorcode',None) or 0) & 0xff
        if index_stat is not None and code in (sqlite3.SQLITE_CORRUPT,sqlite3.SQLITE_NOTADB) and self.lock.acquire(blocking=False):
            try:
                current=self.index.stat()
                if (current.st_dev,current.st_ino)==(index_stat.st_dev,index_stat.st_ino):
                    self.index.unlink(missing_ok=True)
                    with self._state_lock:
                        self._tile_failures.clear()
                        self._index_epoch+=1
            except OSError:pass
            finally:self.lock.release()
        _LOGGER.warning('Local OSM PBF tile unavailable (%s); falling back to Overpass',type(exc).__name__)

    def tile(self,box,max_bytes,build=True):
        version=self.probe()
        if not version: return None
        if not self.covers(box):
            # Coverage is per tile, not a failure of the entire provider.
            return None
        if not self.ready():
            if not build or not self.prepare(): return None
        if self.status=='incomplete_extract': return None
        with self._state_lock:
            epoch=self._index_epoch
            if self._version!=version or not self.covers(box): return None
            if not build and self._tile_failures.get(tuple(box),0)>time.monotonic():return None
        index_stat=None
        try:
            index_stat=self.index.stat()
            with closing(sqlite3.connect(f'{self.index.resolve().as_uri()}?mode=ro&immutable=1',uri=True)) as db:
                v,ts,schema=db.execute('SELECT version,timestamp,schema FROM metadata').fetchone()
                if v!=version or schema!=INDEX_SCHEMA: return None
                record=extract_tile(db,box,v,ts,max_bytes)
            if self.probe()!=version:
                self.status='source_changed';return None
            with self._state_lock:
                if (version,epoch)!=(self._version,self._index_epoch): return None
                self.status='ready';return record
        except (OSError,ValueError,RuntimeError,ImportError,sqlite3.Error,TypeError,IndexError,OverflowError,KeyError,zlib.error) as exc:
            self.note_tile_failure(box,version,epoch,backoff=not build)
            self._handle_index_failure(exc,index_stat)
            return None
