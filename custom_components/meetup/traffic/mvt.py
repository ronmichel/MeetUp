"""Bounded MVT decoder for TomTom Flow lines (no compiled dependencies)."""
from dataclasses import dataclass
from math import isfinite
import struct
from ..tile_grid import pixel_to_latlon

MAX_BYTES = 8*1024*1024

@dataclass(frozen=True,slots=True)
class Feature:
    points: tuple
    category: str
    relative: float | None
    absolute: float | None
    closed: bool
    two_way: bool
    openlr: str | None = None


def varint(data, pos):
    value = 0
    for shift in range(0, 70, 7):
        if pos >= len(data): raise ValueError('truncated varint')
        b=data[pos]; pos+=1
        value |= (b&127)<<shift
        if b<128:
            if value >= 1<<64: raise ValueError('oversized varint')
            return value,pos
    raise ValueError('oversized varint')


def fields(data):
    pos=0
    while pos<len(data):
        tag,pos=varint(data,pos); number,kind=tag>>3,tag&7
        if not number: raise ValueError('invalid protobuf field')
        if kind==0: value,pos=varint(data,pos)
        elif kind in (1,2,5):
            if kind==2: size,pos=varint(data,pos)
            else: size=8 if kind==1 else 4
            if pos+size>len(data): raise ValueError('truncated protobuf field')
            value=data[pos:pos+size]; pos+=size
        else: raise ValueError('unsupported protobuf wire type')
        yield number,kind,value


def packed(data):
    pos=0; out=[]
    while pos<len(data):
        v,pos=varint(data,pos); out.append(v)
    return out


def zig(v): return (v>>1)^-(v&1)


def value(data):
    decoded=[]
    for n,k,v in fields(data):
        expected={1:2,2:5,3:1,4:0,5:0,6:0,7:0}.get(n)
        if expected is None: continue
        if k!=expected: raise ValueError('invalid MVT value wire type')
        if n==1: decoded.append(v.decode('utf-8'))
        elif n==2: decoded.append(struct.unpack('<f',v)[0])
        elif n==3: decoded.append(struct.unpack('<d',v)[0])
        elif n==7:
            if v not in (0,1): raise ValueError('invalid MVT boolean')
            decoded.append(bool(v))
        else: decoded.append(zig(v) if n==6 else v-(1<<64) if n==4 and v>=1<<63 else v)
    if len(decoded)!=1: raise ValueError('invalid MVT value')
    return decoded[0]


def lines(commands, extent=4096):
    x=y=pos=0; line=[]
    while pos<len(commands):
        cmd=commands[pos];pos+=1; kind,count=cmd&7,cmd>>3
        if kind not in (1,2) or count<=0 or pos+2*count>len(commands): raise ValueError('invalid line command')
        if kind==1 and count!=1: raise ValueError('invalid line start')
        if kind==1 and line:
            if len(line)<2: raise ValueError('short line')
            if any(p!=line[0] for p in line[1:]): yield tuple(line)
            line=[]
        if kind==2 and not line: raise ValueError('line without start')
        for _ in range(count):
            x+=zig(commands[pos]);y+=zig(commands[pos+1]);pos+=2
            if max(abs(x),abs(y))>min(1<<24,64*extent): raise ValueError('invalid geometry coordinate')
            line.append((x,y))
    if line:
        if len(line)<2: raise ValueError('short line')
        if any(p!=line[0] for p in line[1:]): yield tuple(line)


def decode(data,tile):
    if len(data)>MAX_BYTES: raise ValueError('tile too large')
    result=[]; found=False
    for n,k,raw in fields(data):
        if n!=3: continue
        if k!=2: raise ValueError('invalid MVT layer wire type')
        layer=list(fields(raw)); names=[v for n,k,v in layer if n==1 and k==2]
        if b'Traffic flow' not in names: continue
        if names!=[b'Traffic flow'] or found: raise ValueError('duplicate Traffic flow layer/name')
        expected={1:2,2:2,3:2,4:2,5:0,15:0}
        if any(n in expected and k!=expected[n] for n,k,v in layer): raise ValueError('invalid MVT layer field wire type')
        found=True
        extent=next((v for n,k,v in layer if n==5 and k==0),4096)
        if not 1<=extent<=65536: raise ValueError('invalid extent')
        # Latitude depends only on the integer tile row. Bound the scratch
        # cache to avoid retaining arbitrarily many malformed coordinates.
        z,tx,ty=tile; size=1<<z; latitudes={}
        def coordinate(x,y):
            lat=latitudes.get(y)
            if lat is None:
                lat=pixel_to_latlon(z,tx,ty,0,y,extent)[0]
                if len(latitudes)<8192:latitudes[y]=lat
            return lat,(tx+x/extent)/size*360-180
        keys=[v.decode() for n,k,v in layer if n==3 and k==2]
        vals=[value(v) for n,k,v in layer if n==4 and k==2]
        for n,k,rawfeature in layer:
            if n!=2 or k!=2: continue
            f=list(fields(rawfeature))
            types=[v for a,b,v in f if a==3 and b==0]
            if len(types)!=1 or types[0] not in (1,2,3): raise ValueError('invalid MVT feature type')
            if types[0]!=2: continue
            tags=[]; commands=[]
            for a,b,v in f:
                if (a in (2,4) and b not in (0,2)) or (a in (1,3) and b!=0): raise ValueError('invalid MVT feature wire type')
                if a==2: tags.extend(packed(v) if b==2 else [v])
                if a==4: commands.extend(packed(v) if b==2 else [v])
            if not commands: raise ValueError('MVT line geometry missing')
            if len(tags)%2 or any(i>=len(keys) or j>=len(vals) for i,j in zip(tags[::2],tags[1::2])): raise ValueError('invalid tag indices')
            props={keys[i]:vals[j] for i,j in zip(tags[::2],tags[1::2])}
            if len(props)!=len(tags)//2: raise ValueError('duplicate MVT feature property')
            if any(name in props and type(props[name]) is not bool for name in ('road_closure','part_of_two_way_road')): raise ValueError('invalid MVT traffic boolean')
            def speed(name,maximum):
                if name not in props: return None
                v=props[name]
                # Traffic cost factors are never faster than OSM free flow.
                # Accept only a small near-unity overshoot; grossly invalid
                # observations still fail closed rather than becoming OSM gaps.
                limit=1.0001 if name=='relative_speed' else maximum
                if type(v) not in (int,float) or not isfinite(v) or not 0<=v<=limit: raise ValueError('invalid MVT speed')
                return min(float(v),maximum)
            category=props.get('road_subcategory') if props.get('road_category')=='street' else props.get('road_category')
            relative,absolute=speed('relative_speed',1),speed('absolute_speed',500)
            for line in lines(commands,extent):
                try:
                    points=tuple(coordinate(x,y) for x,y in line)
                except OverflowError:
                    raise ValueError('invalid geometry coordinate') from None
                result.append(Feature(points,str(category or props.get('road_category','')),relative,absolute,props.get('road_closure') is True,props.get('part_of_two_way_road') is True,props.get('openlr') if isinstance(props.get('openlr'),str) else None))
    # An empty protobuf Tile is a legitimate empty coverage response; an
    # unrelated nonempty layer is not a valid traffic observation.
    if data and not found: raise ValueError('Traffic flow layer missing')
    return tuple(result)
