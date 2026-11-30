"""Streaming OSM PBF reader for raw/zlib snapshot files, using only stdlib.

Implements the relevant fields of the public OSM PBF specification:
https://wiki.openstreetmap.org/wiki/PBF_Format . History and unsupported
compression/features fail closed; no partially read index is published.
"""
from datetime import datetime, timezone
from itertools import accumulate
import struct
import zlib
from .cancellation import check_cancelled

MAX_HEADER=64*1024
MAX_BLOB=32*1024*1024


def varint(data, pos):
    value=0
    for shift in range(0,70,7):
        if pos>=len(data): raise ValueError('Truncated PBF varint')
        b=data[pos]; pos+=1
        value|=(b&127)<<shift
        if b<128:
            if value>=1<<64: raise ValueError('Oversized PBF varint')
            return value,pos
    raise ValueError('Invalid PBF varint')


def fields(data):
    pos=0
    while pos<len(data):
        tag,pos=varint(data,pos)
        number,wire=tag>>3,tag&7
        if not number: raise ValueError('Invalid PBF field')
        if wire==0:
            value,pos=varint(data,pos)
        elif wire==2:
            size,pos=varint(data,pos)
            end=pos+size
            if end>len(data): raise ValueError('Truncated PBF field')
            value=data[pos:end];pos=end
        elif wire in (1,5):
            size=8 if wire==1 else 4
            if pos+size>len(data): raise ValueError('Truncated PBF fixed field')
            value=data[pos:pos+size];pos+=size
        else:
            raise ValueError('Unsupported PBF wire type')
        yield number,value


def message(data):
    out={}
    for n,value in fields(data): out.setdefault(n,[]).append(value)
    return out


def one(msg,n,default=None):
    return msg[n][-1] if n in msg else default


def zigzag(v): return (v>>1)^-(v&1)
def signed(v): return v-(1<<64) if v>=1<<63 else v


def packed(msg,n,decode=lambda x:x):
    for data in msg.get(n,()):
        if isinstance(data,int):
            yield decode(data);continue
        pos=0
        while pos<len(data):
            value,pos=varint(data,pos)
            yield decode(value)


def read_exact(f,n):
    data=f.read(n)
    if len(data)!=n: raise ValueError('Truncated PBF file')
    return data


def blocks(f):
    while True:
        size=f.read(4)
        if not size: return
        if len(size)!=4: raise ValueError('Truncated PBF block size')
        size=struct.unpack('>I',size)[0]
        if not 0<size<=MAX_HEADER: raise ValueError('Invalid PBF block header size')
        header=message(read_exact(f,size));kind=one(header,1);size=one(header,3)
        if not isinstance(size,int) or not 0<size<=MAX_BLOB: raise ValueError('Invalid PBF blob size')
        blob=message(read_exact(f,size))
        formats=[n for n in (1,3,4,5,6,7) if n in blob]
        if formats==[1]: raw=one(blob,1)
        elif formats==[3]:
            expected=one(blob,2)
            if not isinstance(expected,int) or not 0<expected<=MAX_BLOB: raise ValueError('Invalid PBF uncompressed size')
            inflater=zlib.decompressobj()
            try: raw=inflater.decompress(one(blob,3),expected+1)
            except zlib.error as exc: raise ValueError('Invalid compressed PBF blob') from exc
            if len(raw)!=expected or not inflater.eof or inflater.unused_data or inflater.unconsumed_tail:
                raise ValueError('Invalid PBF compressed data size')
        else: raise ValueError('Unsupported PBF blob compression (use raw or zlib)')
        if not isinstance(raw,bytes) or len(raw)>MAX_BLOB: raise ValueError('Invalid PBF data')
        yield kind,raw


def primitive(data,kinds=None):
    block=message(data)
    strings=[v.decode('utf8') for n,v in fields(one(block,1,b'')) if n==1]
    if not strings or strings[0]!='': raise ValueError('Invalid PBF string table')
    gran=one(block,17,100);lat_off=signed(one(block,19,0));lon_off=signed(one(block,20,0))
    if not isinstance(gran,int) or gran<=0: raise ValueError('Invalid PBF granularity')
    def tags(msg):
        return {strings[k]:strings[v] for k,v in zip(packed(msg,2),packed(msg,3),strict=True)}
    def node(i,a,b,t):
        lat=(lat_off+gran*a)/1e9;lon=(lon_off+gran*b)/1e9
        if not (-90<=lat<=90 and -180<=lon<=180): raise ValueError('Invalid PBF coordinates')
        return {'type':'node','id':i,'lat':lat,'lon':lon,'tags':t}
    for group in block.get(2,()):
        for typ,obj in fields(group):
            if typ not in (1,2,3,4) or (kinds is not None and {1:"node",2:"node",3:"way",4:"relation"}[typ] not in kinds): continue
            msg=message(obj)
            if typ==1:
                yield node(zigzag(one(msg,1)),zigzag(one(msg,8)),zigzag(one(msg,9)),tags(msg))
            elif typ==2:
                ids=accumulate(packed(msg,1,zigzag));lats=accumulate(packed(msg,8,zigzag));lons=accumulate(packed(msg,9,zigzag))
                kv=iter(packed(msg,10)); first=next(kv,None); has_tags=first is not None
                for i,a,b in zip(ids,lats,lons,strict=True):
                    t={}
                    if has_tags:
                        if first is None: raise ValueError('Truncated dense node tags')
                        while first!=0:
                            val=next(kv,None)
                            if val is None: raise ValueError('Truncated dense node tag value')
                            t[strings[first]]=strings[val]
                            first=next(kv,None)
                            if first is None: raise ValueError('Missing dense node tag delimiter')
                        first=next(kv,None)
                    yield node(i,a,b,t)
                if first is not None: raise ValueError('Extra dense node tags')
            elif typ==3:
                yield {'type':'way','id':signed(one(msg,1)),'nodes':list(accumulate(packed(msg,8,zigzag))),'tags':tags(msg)}
            else:
                types=('node','way','relation')
                members=[{'type':types[t],'ref':i,'role':strings[r]} for r,i,t in zip(packed(msg,8),accumulate(packed(msg,9,zigzag)),packed(msg,10),strict=True)]
                yield {'type':'relation','id':signed(one(msg,1)),'members':members,'tags':tags(msg)}


def stream(path,kinds=None,cancel=None):
    check_cancelled(cancel)
    with open(path,'rb') as f:
        blobs=iter(blocks(f))
        kind,raw=next(blobs,(None,None))
        if kind!=b'OSMHeader': raise ValueError('PBF missing OSMHeader')
        header=message(raw)
        features=set(header.get(4,()))
        if b'OsmSchema-V0.6' not in features or features-{b'OsmSchema-V0.6',b'DenseNodes'}:
            raise ValueError('Unsupported PBF snapshot feature')
        ts=one(header,32)
        yield datetime.fromtimestamp(signed(ts),timezone.utc).isoformat().replace('+00:00','Z') if ts is not None else None
        for kind,raw in blobs:
            # Filtered blocks may yield nothing; still honour unload.
            check_cancelled(cancel)
            if kind!=b'OSMData': raise ValueError('Unexpected PBF block type')
            yield from primitive(raw,kinds)
