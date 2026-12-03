"""Disposable, versioned compiled routing snapshots.

This cache is derived from validated local tile records. It is not a source
of coverage or freshness, contains no Python pickle, and has no migration.
A checksum detects corruption; the exact raw-content key prevents a graph
from being reused with a different map. Files are private local HA storage.
"""
from hashlib import sha256
import json
import logging
from .logutil import run_debug
from math import isfinite
import os
from pathlib import Path
import shutil
import struct
import tempfile
from threading import Lock
import zlib

from .const import VERSION
from .routing import Graph, Edge
from .driving import Arc, Profile, ROAD_SPEED, CAR_CAP_KMH, walking_profile
from .connector import ConnectorGuard
from .tiles import record_fingerprint

_LOGGER=logging.getLogger(__name__)
MAGIC=b'MUPR\x05'
PREPARED_NAMESPACE='prepared-v2'
KINDS=('walking','car','mixed')
ROADS=tuple(sorted(ROAD_SPEED))
OBSTACLES=('point','barrier','motorroad')
MIB=1024*1024
MAX_FILE=32*MIB
MAX_BODY=96*MIB
MAX_ITEMS=1_200_000
U32=struct.Struct('<I')
NODE=struct.Struct('<qdd')
EDGE=struct.Struct('<qqdBB')
ARC=struct.Struct('<IBdqBd')
ID=struct.Struct('<q')
BYTE=struct.Struct('<B')


def source_key(records,kind):
    if kind not in KINDS: raise ValueError('Invalid prepared graph kind')
    h=sha256(MAGIC+VERSION.encode('ascii')+kind.encode('ascii'))
    for key,record in sorted(records.items()):
        # Tile bytes were hashed at validated ingestion. Plain caller-provided
        # mappings are hashed afresh; the key still includes the complete record.
        h.update(struct.pack('<qq',*key));h.update(record_fingerprint(record))
    return h.digest()


class Writer:
    def __init__(self): self.data=bytearray()
    def rows(self,fmt,count,rows):
        if not 0<=count<=MAX_ITEMS: raise ValueError('Prepared graph too large')
        if len(self.data)+4+count*fmt.size>MAX_BODY: raise ValueError('Prepared graph too large')
        self.data.extend(U32.pack(count))
        start=len(self.data)
        for row in rows: self.data.extend(fmt.pack(*row))
        if len(self.data)-start!=count*fmt.size: raise ValueError('Prepared graph changed')
    def blob(self,data):
        if len(self.data)+4+len(data)>MAX_BODY: raise ValueError('Prepared graph too large')
        self.data.extend(U32.pack(len(data)));self.data.extend(data)
    def json(self,obj):
        self.blob(json.dumps(obj,separators=(',',':'),allow_nan=False).encode('utf8'))
    def graph(self,g):
        self.rows(NODE,len(g.nodes),((n,*p) for n,p in g.nodes.items()))
        self.rows(EDGE,len(g.edges),((e.u,e.v,e.length,int(e.forward),int(e.backward)) for e in g.edges))
        # An already built immutable index is safe to save, but do not build
        # a new expensive tree merely to populate an optional disk cache.
        self.json(g.__dict__.get('spatial_index'))
    def guarded_graph(self,g):
        self.graph(g)
        guard=g.connector_guard
        self.graph(guard.graph)
        self.rows(BYTE,len(guard.kinds),((OBSTACLES.index(k),) for k in guard.kinds))
    def car(self,p):
        self.guarded_graph(p.graph)
        self.rows(ARC,len(p.arcs),((a.edge,int(a.forward),a.base_time_s,a.way,ROADS.index(a.road),a.traffic_cap_kmh or 0.) for a in p.arcs))
        self.rows(ID,len(p.stops),((n,) for n in sorted(p.stops)))
        self.rows(U32,len(p.target_edges),((j,) for j in sorted(p.target_edges)))
        gps=p.gps_edges if p.gps_edges is not None else range(len(p.graph.edges))
        self.rows(U32,len(gps),((j,) for j in sorted(gps)))
        self.json([p.unsupported,list(p.rules.items())])


class Reader:
    def __init__(self,data): self.data=memoryview(data);self.pos=0
    def take(self,n):
        if n<0 or self.pos+n>len(self.data): raise ValueError('Truncated prepared graph')
        start=self.pos;self.pos+=n
        return self.data[start:self.pos]
    def count(self): return U32.unpack(self.take(4))[0]
    def rows(self,fmt):
        n=self.count()
        if n>MAX_ITEMS: raise ValueError('Prepared graph too large')
        return fmt.iter_unpack(self.take(n*fmt.size))
    def json(self): return json.loads(self.take(self.count()).tobytes())
    @staticmethod
    def box(v):
        if not isinstance(v,list) or len(v)!=3 or not all(type(x) in (int,float) and isfinite(x) and abs(x)<=1.01 for x in v):
            raise ValueError('Invalid prepared index bound')
        return tuple(v)
    def index(self,root,count):
        if root is None: return None
        seen=bytearray(count)
        def visit(row,depth=0):
            if depth>64 or not isinstance(row,list) or len(row)!=5:
                raise ValueError('Invalid prepared index')
            lo,hi=self.box(row[0]),self.box(row[1])
            if any(a>b for a,b in zip(lo,hi)): raise ValueError('Invalid prepared index')
            ids,left,right=row[2:]
            if ids is not None:
                if left is not None or right is not None or not isinstance(ids,list) or not 1<=len(ids)<=16:
                    raise ValueError('Invalid prepared index leaf')
                for j in ids:
                    if type(j) is not int or not 0<=j<count or seen[j]: raise ValueError('Invalid prepared index edge')
                    seen[j]=1
                return lo,hi,tuple(ids),None,None
            left,right=visit(left,depth+1),visit(right,depth+1)
            for child in (left,right):
                if any(a>b for a,b in zip(lo,child[0])) or any(a<b for a,b in zip(hi,child[1])):
                    raise ValueError('Invalid prepared index envelope')
            return lo,hi,None,left,right
        result=visit(root)
        if not all(seen): raise ValueError('Incomplete prepared spatial index')
        return result
    def graph(self,allow_zero=False):
        nodes={}
        for n,a,b in self.rows(NODE):
            if n in nodes or not isfinite(a) or not isfinite(b) or not -90<=a<=90 or not -180<=b<=180:
                raise ValueError('Invalid prepared node')
            nodes[n]=(a,b)
        edges=[]
        for u,v,length,f,b in self.rows(EDGE):
            if u not in nodes or v not in nodes or not isfinite(length) or length<0 or (not allow_zero and (length<=0 or u==v)) or f not in (0,1) or b not in (0,1) or not (f or b):
                raise ValueError('Invalid prepared edge')
            edges.append(Edge(u,v,length,bool(f),bool(b)))
        g=Graph(nodes,edges)
        index=self.index(self.json(),len(edges))
        if index is not None: g.__dict__['spatial_index']=index
        return g
    def guarded_graph(self,mode):
        graph=self.graph()
        guard_graph=self.graph(allow_zero=True)
        kinds=tuple(OBSTACLES[k] for k, in self.rows(BYTE))
        if len(kinds)!=len(guard_graph.edges): raise ValueError('Invalid prepared obstacles')
        guard=ConnectorGuard.__new__(ConnectorGuard)
        guard.graph=guard_graph;guard.kinds=kinds;guard.mode=mode
        guard.motorroad_segments=frozenset(tuple(sorted((e.u,e.v))) for e,k in zip(guard_graph.edges,kinds) if k=='motorroad')
        graph.connector_guard=guard
        return graph
    def car(self):
        graph=self.guarded_graph('car');arcs=[];seen=set()
        for j,forward,cost,way,road,cap in self.rows(ARC):
            if j>=len(graph.edges) or forward not in (0,1) or (j,forward) in seen:
                raise ValueError('Invalid prepared arc')
            e=graph.edges[j];f=bool(forward)
            if not (e.forward if f else e.backward) or not isfinite(cost) or cost<e.length*3.6/CAR_CAP_KMH*(1-1e-12):
                raise ValueError('Invalid prepared arc cost')
            if (not isfinite(cap) or not 0.<=cap<=CAR_CAP_KMH or
                    (cap and cost<e.length*3.6/cap*(1.-1e-12))):
                raise ValueError('Invalid prepared traffic speed ceiling')
            seen.add((j,forward))
            arcs.append(Arc(j,f,e.u if f else e.v,e.v if f else e.u,e.length,cost,way,ROADS[road],cap or None))
        if len(arcs)!=sum(int(e.forward)+int(e.backward) for e in graph.edges):
            raise ValueError('Incomplete prepared arcs')
        stops=frozenset(n for n, in self.rows(ID))
        target=frozenset(j for j, in self.rows(U32))
        gps=frozenset(j for j, in self.rows(U32))
        if not stops<=graph.nodes.keys() or any(j>=len(graph.edges) for j in target|gps):
            raise ValueError('Invalid prepared target domain')
        unsupported,items=self.json()
        if type(unsupported) is not int or unsupported<0 or not isinstance(items,list): raise ValueError('Invalid prepared restrictions')
        rules={}
        for n,rows in items:
            if type(n) is not int or n in rules or not isinstance(rows,list): raise ValueError('Invalid prepared rule node')
            out=[]
            for a,b,k in rows:
                if type(a) is not int or type(b) is not int or not isinstance(k,str) or not k.startswith(('no_','only_')):
                    raise ValueError('Invalid prepared rule')
                out.append((a,b,k))
            rules[n]=out
        return Profile(graph,tuple(arcs),stops,rules,unsupported,target,gps)


def encode(kind,graph,profiles,metadata=None):
    writer=Writer()
    writer.json(metadata)
    if kind in ('walking','mixed'): writer.guarded_graph(graph)
    if kind in ('car','mixed'): writer.car(profiles['car'])
    return writer.data


def decode(kind,data,*,with_metadata=False):
    reader=Reader(data)
    metadata=reader.json()
    graph=reader.guarded_graph('walking') if kind in ('walking','mixed') else None
    profiles=None
    if kind in ('car','mixed'):
        car=reader.car();profiles={'car':car}
        if graph is None: graph=car.graph
        else: profiles['walking']=walking_profile(graph)
    if reader.pos!=len(data): raise ValueError('Trailing prepared graph data')
    return (graph,profiles,metadata) if with_metadata else (graph,profiles)


class PreparedDisk:
    """At most one disposable snapshot per kind; atomic writes, no migration."""
    def __init__(self,root):
        self.root=Path(root);self.lock=Lock();self.generation=0
        self._known={}
        self._retired_checked=False
    def _discard_retired(self):
        """Discard only the known retired derived snapshot, never import it."""
        with self.lock:
            if self._retired_checked:return
            self._retired_checked=True
            if self.root.name!=PREPARED_NAMESPACE:return
            retired=self.root.with_name('prepared-v1')
            try:
                if retired.is_symlink():retired.unlink()
                elif retired.is_dir():shutil.rmtree(retired)
            except OSError:
                run_debug(_LOGGER,'Unable to discard retired prepared cache; ignoring it',exc_info=True)
    def path(self,kind):
        if kind not in KINDS: raise ValueError('Invalid prepared graph kind')
        return self.root/(kind+'.bin')
    def invalidate(self):
        with self.lock:
            self.generation+=1;self._known.clear()
    def clear(self):
        with self.lock:
            self.generation+=1;self._known.clear()
            if self.root.exists(): shutil.rmtree(self.root)
    def load(self,records,kind,*,with_metadata=False):
        self._discard_retired()
        path=self.path(kind)
        try:
            with path.open('rb') as f:
                header=f.read(len(MAGIC)+64)
                if len(header)!=len(MAGIC)+64 or header[:len(MAGIC)]!=MAGIC: raise ValueError('Invalid prepared graph header')
                key=source_key(records,kind)
                if header[len(MAGIC):len(MAGIC)+32]!=key: return None
                compressed=f.read(MAX_FILE+1)
            if len(compressed)>MAX_FILE: raise ValueError('Prepared graph too large')
            if sha256(key+compressed).digest()!=header[-32:]: raise ValueError('Prepared graph checksum mismatch')
            dec=zlib.decompressobj()
            data=dec.decompress(compressed,MAX_BODY+1)
            if len(data)>MAX_BODY or not dec.eof or dec.unused_data or dec.unconsumed_tail:
                raise ValueError('Invalid prepared graph compression')
            result=decode(kind,data,with_metadata=True)
            with self.lock: self._known[kind]=(key,result[2] is not None)
            return result if with_metadata else result[:2]
        except FileNotFoundError: return None
        except (OSError,ValueError,KeyError,TypeError,IndexError,OverflowError,RecursionError,struct.error,zlib.error):
            with self.lock: self._known.pop(kind,None)
            run_debug(_LOGGER,'Prepared routing snapshot unavailable; rebuilding from OSM')
            return None
    def save(self,records,kind,graph,profiles,generation,metadata=None):
        self._discard_retired()
        try:
            key=source_key(records,kind);path=self.path(kind)
            with self.lock:
                if generation!=self.generation: return False
                known=self._known.get(kind)
                if known and known[0]==key and (metadata is None or known[1]) and path.is_file(): return True
            data=encode(kind,graph,profiles,metadata)
            compressed=zlib.compress(data,1)
            if len(compressed)>MAX_FILE: return False
            header=MAGIC+key+sha256(key+compressed).digest()
            with self.lock:
                if generation!=self.generation: return False
                self.root.mkdir(parents=True,exist_ok=True)
                fd,name=tempfile.mkstemp(prefix='.prepared-',dir=self.root)
                try:
                    with os.fdopen(fd,'wb') as f:
                        f.write(header);f.write(compressed)
                    # Disposable derived data: no fsync required; corruption
                    # or interrupted persistence falls back to a cold build.
                    os.replace(name,path)
                finally:
                    if os.path.exists(name): os.unlink(name)
                self._known[kind]=(key,metadata is not None)
            return True
        except (OSError,ValueError,KeyError,TypeError,IndexError,AttributeError,OverflowError,RecursionError,struct.error,zlib.error):
            run_debug(_LOGGER,'Prepared routing snapshot not saved; raw tiles remain available')
            return False
