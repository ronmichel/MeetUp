"""Geometric, directed matching. Heuristic observations, never a legal proof.
Only compatible-class, nearly collinear, uniquely attributable line portions apply.
Raster is deliberately an approximate fallback, never a closure authority.
"""
from collections import defaultdict, Counter, OrderedDict
from heapq import heappush, heappop
import logging
import time
from hashlib import sha256
from struct import Struct
from sys import getsizeof
from ..logutil import DetailLogger
_LOG=DetailLogger(__name__)
from dataclasses import dataclass
from math import cos,radians, hypot,ceil,floor,inf,isfinite,asinh,tan,pi
from ..routing import distance, interpolate
from ..cancellation import check_cancelled
from ..tile_grid import xyz, xyz_bbox, segment_xyz_tiles

PALETTE={(42,229,123):(.75,1.),(255,193,5):(.35,.75),(251,45,9):(.15,.35),(173,0,0):(0.,.15)}


def decode_raster(data):
    from .png import decode
    return decode(data)


def raster_size(data):
    return {256*256*4:256,512*512*4:512}.get(len(data))


def pixel(point,tile,size=512):
    lat,lon=point;z,x,y=tile;n=1<<z
    return ((lon+180)/360*n-x)*size,((1-asinh(tan(radians(lat)))/pi)/2*n-y)*size


def raster_class(data,tile,p):
    size=raster_size(data)
    if size is None: return None
    x,y=map(floor,pixel(p,tile,size)); values=set()
    for i in range(max(0,x-1),min(size,x+2)):
        for j in range(max(0,y-1),min(size,y+2)):
            k=(j*size+i)*4; rgb=tuple(data[k:k+3]);a=data[k+3]
            if a==255:
                if rgb in PALETTE: values.add(PALETTE[rgb])
                elif rgb in ((239,244,246),(255,5,5)): return None
    return next(iter(values)) if len(values)==1 else None


GREEN_MAIN=(42,229,123)
GREEN_OUTLINE=(39,165,94)


def green_colour(r,g,b,alpha):
    """Green palette segment with bounded premultiplied RGBA rounding.

    No generic hue threshold; mixtures outside the green palette remain
    unknown. Very low alpha may lose colour identity. Return 0 transparent,
    1 green fringe, 2 visible core, -1 unknown or other colour.
    """
    if alpha<8: return 0  # no reliable colour information; never positive evidence
    if g-r<35 or g-b<20 or b-r<15: return -1
    t=max(0.,min(1.,(g-165)/64))
    tol=min(32.,2.+255./alpha)
    if abs(r-(39+3*t))>tol or abs(g-(165+64*t))>tol or abs(b-(94+29*t))>tol: return -1
    return 2 if alpha==255 and g>=180 else 1


def green_rows(data):
    """Compact masks, native pixel dimensions; never upsample evidence."""
    size=raster_size(data)
    if size is None: return None
    blocked=[];cores=[];cache={}
    for y in range(size):
        row=data[y*size*4:(y+1)*size*4]
        alpha=row[3::4]
        # bytes.count runs in C; alpha < 8 is never positive or blocking evidence.
        if alpha.count(0)==size:
            blocked.append(0);cores.append(0);continue
        bad=bytearray(size//8);good=bytearray(size//8)
        for x,a in enumerate(alpha):
            if a<8: continue
            k=4*x
            rgba=row[k:k+4];cls=cache.get(rgba)
            if cls is None: cls=cache[rgba]=green_colour(*rgba)
            mask=1<<(x%8)
            if cls<0: bad[x//8]|=mask
            elif cls==2: good[x//8]|=mask
        blocked.append(int.from_bytes(bad,'little'));cores.append(int.from_bytes(good,'little'))
    return tuple(blocked),tuple(cores),size


def raster_green_at(rasters,tile,p,rows=None,missing=None):
    """Require green core and no unsafe pixels across the full corridor.

    With a missing-set collector, absent neighbours can be tentatively
    skipped for scheduling only. Never certify an edge with missing pixels.
    Mixed-resolution seams stay unknown (no artificial lane evidence).
    """
    if rows is None: rows={t:green_rows(v.data) for t,v in rasters.items()}
    origin=rows.get(tile)
    if origin is None: return False
    size=origin[2];z,x,y=tile
    px,py=map(floor,pixel(p,tile,size))
    metres_per_pixel=40075016.686*cos(radians(p[0]))/((1<<z)*size)
    radius=max(2,ceil(25/max(.001,metres_per_pixel)))
    if radius>32: return False
    def ranges(dy,r):
        half=floor((r*r-dy*dy)**.5)
        ty,iy=divmod(py+dy,size)
        left,right=px-half,px+half
        for tx in range(left//size,right//size+1):
            lo=max(0,left-tx*size);hi=min(size-1,right-tx*size)
            yield (z,x+tx,y+ty),iy,((1<<(hi-lo+1))-1)<<lo
    main=any((r:=rows.get(t)) is not None and r[2]==size and r[1][iy]&mask
             for dy in range(-2,3) for t,iy,mask in ranges(dy,2))
    if not main: return False
    absent=set()
    for dy in range(-radius,radius+1):
        for t,iy,mask in ranges(dy,radius):
            r=rows.get(t)
            if r is None:
                if t in rows or missing is None: return False
                absent.add(t);continue
            if r[2]!=size or r[0][iy]&mask: return False
    if missing is not None: missing.update(absent)
    return True


def green_both_sides(tile,p,normal,rows,missing=None):
    """Require native green cores on both sides; not directional truth."""
    r=rows.get(tile)
    if r is None: return False
    size=r[2];z,x,y=tile;px,py=pixel(p,tile,size);ix,iy=floor(px),floor(py)
    radius=max(2,ceil(25/max(.001,40075016.686*cos(radians(p[0]))/((1<<z)*size))))
    nx,ny=normal;positive=negative=False;potential_pos=set();potential_neg=set()
    for dy in range(-3,4):
        for dx in range(-3,4):
            if dx*dx+dy*dy>radius*radius: continue
            sx=ix+dx+.5-px;sy=iy+dy+.5-py
            side=sx*nx+sy*ny
            if abs(side)<1 or abs(sx*ny-sy*nx)>1.5 or abs(side)>3: continue
            tx,xx=divmod(ix+dx,size);ty,yy=divmod(iy+dy,size);t=(z,x+tx,y+ty)
            r=rows.get(t)
            if r is None:
                if t not in rows: (potential_pos if side>0 else potential_neg).add(t)
                continue
            if r[2]!=size or not r[1][yy]&(1<<xx): continue
            if side>0: positive=True
            else: negative=True
            if positive and negative: return True
    if missing is not None and (positive or potential_pos) and (negative or potential_neg):
        if not positive: missing.update(potential_pos)
        if not negative: missing.update(potential_neg)
        return True
    return False


@dataclass(frozen=True,slots=True)
class Observation:
    lo: float
    estimate: float
    hi: float
    state: str
    covered: tuple = ()  # matched vector portions in OSM edge fractions
    relative_interval: tuple | None = None  # conditional on OSM free-flow
    fallback: tuple = ()  # explicitly modeled absent vector data, not observed traffic
    closed: tuple = ()  # canonical fractions blocked in this direction
    raster_halo: tuple = ()  # missing neighbouring raster tiles, scheduling only
    raster_fill: tuple = ()  # unmatched vector fractions bounded by green raster


def compatible_class(feature,road):
    category=feature.category
    if category==road or (category=='street' and road in ('residential','unclassified','living_street','road')):
        return True
    # Relax only adjacent plausible classes, not link/main-road boundaries.
    # Closures retain the stricter original category requirement.
    return not feature.closed and ({category,road}<={'residential','unclassified','street'}
                                   or {category,road}<={'primary','trunk'})


def vector_factor(feature,base_speed,cap_kmh=None):
    if feature.closed: return inf
    # A zero speed is represented as a finite crawling model, not a closure.
    # The floor is explicit and only applies to estimated costs.
    if feature.absolute is not None:
        # Only absolute speeds justify exceeding an assumed OSM speed.
        cap=base_speed if cap_kmh is None else cap_kmh
        return base_speed/min(cap,max(.5,feature.absolute))
    if feature.relative is not None: return max(1.,1/max(.005,feature.relative))
    return None


def xy(p,origin):
    return ((p[1]-origin[1])*111195*cos(radians(origin[0])),(p[0]-origin[0])*111195)


def segment_overlap(a,b,c,d,forward,limit=15.,*,clip=False):
    """Return aligned projected interval and cross-track score in local metres."""
    bx,by=xy(b,a); cx,cy=xy(c,a);dx,dy=xy(d,a);length=hypot(bx,by)
    if length<.01: return None
    ux,uy=bx/length,by/length;vx,vy=dx-cx,dy-cy;fl=hypot(vx,vy)
    if fl<.01 or (vx*ux+vy*uy)/fl*(1 if forward else -1)<.94: return None
    t0=(cx*ux+cy*uy)/length;t1=(dx*ux+dy*uy)/length
    low,high=sorted((t0,t1));lo=max(0.,low);hi=min(1.,high)
    if hi-lo<1e-7: return None
    def cross(t):
        f=(t-t0)/(t1-t0);return abs((cx+f*vx)*uy-(cy+f*vy)*ux)
    err=max(cross(lo),cross(hi))
    if err>limit and clip:
        # A feature may diverge after a junction. Keep only its in-corridor
        # projection, never extend it across a missing part of the OSM edge.
        def signed(t):
            f=(t-t0)/(t1-t0);return (cx+f*vx)*uy-(cy+f*vy)*ux
        l,h=signed(lo),signed(hi)
        if l==h: return None
        a0,a1=sorted((lo+(-limit-l)*(hi-lo)/(h-l),lo+(limit-l)*(hi-lo)/(h-l)))
        lo,hi=max(lo,a0),min(hi,a1)
        if hi-lo<1e-7: return None
        err=min(limit,max(cross(lo),cross(hi)))
    if err>limit: return None
    return lo,hi,err


def closure_intervals(values):
    cuts=sorted({x for lo,hi,_ in values for x in (lo,hi)})
    return [(lo,hi,inf) for lo,hi in zip(cuts,cuts[1:])
            if any(l<=lo and h>=hi and f==inf for l,h,f in values)]


_ASSIGNMENT=Struct('<I?ddd?')
_SEGMENT=Struct('!4d??')


class Matcher:
    def __init__(self,profile,zoom=13,previous=None,geometry_cache_mib=32):
        self.profile=profile;self.zoom=zoom
        self.tiles={};self.road={}
        # RAM-only geometry assignments, never speed observations or raw tiles.
        self.geometry_cache=OrderedDict()
        self.geometry_cache_bytes=0
        self.geometry_cache_limit=int(geometry_cache_mib)*1024*1024
        self.geometry_cache_entries=min(262144,max(65536,self.geometry_cache_limit//256))
        self.geometry_hits=0;self.geometry_misses=0;self.geometry_evictions=0
        self.geometry_transferred=0
        self.base_times=profile.base_times
        for a in profile.arcs: self.road[a.edge]=a.road
        # Index OSM edges once, with a small margin for ambiguous parallel ways.
        self.edge_grid=defaultdict(list)
        self.long_edges=set()
        g=profile.graph;start=0
        if previous is not None and previous.zoom==zoom:
            old=previous.profile.graph;n=len(old.edges)
            if (len(g.edges)>=n and g.edges[:n]==old.edges
                    and all(g.nodes.get(node)==point for node,point in old.nodes.items())):
                self.edge_grid.update(previous.edge_grid)
                self.tiles.update(previous.tiles)
                self.long_edges.update(previous.long_edges)
                start=n
                if len(g.edges)==n and g.nodes==old.nodes and profile.by_edge==previous.profile.by_edge:
                    # Identical reconstructed graph: immutable assignments can
                    # be copied without re-running any geometric comparisons.
                    for key,record in previous.geometry_cache.items():
                        self._cache_geometry(key,record)
                    self.geometry_transferred=len(self.geometry_cache)
        changed=set()
        for j in range(start,len(g.edges)):
            e=g.edges[j];a,b=g.nodes[e.u],g.nodes[e.v]
            cells=self.cells(a,b,margin=.0005)
            if not cells:
                self.long_edges.add(j)
                continue
            for cell in cells:
                if start and cell not in changed:
                    self.edge_grid[cell]=list(self.edge_grid.get(cell,()))
                    changed.add(cell)
                self.edge_grid[cell].append(j)
        if previous is not None and previous.zoom==zoom and not self.geometry_transferred:
            self.transfer_geometry(previous)
    @staticmethod
    def cells(a,b,margin=0.):
        # ~110m grid; long edges fall back to a bounded collection.
        s,n=sorted((a[0],b[0]));w,e=sorted((a[1],b[1]));scale=1000
        ys=range(floor((s-margin)*scale),floor((n+margin)*scale)+1)
        lon_margin=margin/max(.08,cos(radians((s+n)/2)))
        xs=range(floor((w-lon_margin)*scale),floor((e+lon_margin)*scale)+1)
        if len(ys)*len(xs)>10000: return ()
        return ((y,x) for y in ys for x in xs)
    def candidates(self,a,b,margin=0.):
        """Grid lookup with conservative fallback for oversized rectangles."""
        cells=self.cells(a,b,margin)
        if not cells:
            return set(range(len(self.profile.graph.edges)))
        return self.long_edges | {j for cell in cells for j in self.edge_grid.get(cell,())}

    def transfer_vector_cache(self,previous,snapshot):
        """Reuse only matches whose entire possible candidate domain is unchanged.

        A new parallel road can invalidate an old match even without touching
        the previously matched edges. Compare every feature search cell, and
        exact geometry and directed arc data of every candidate in those cells.
        Do not transfer raster evidence or aggregate overlays.
        """
        if previous is None or previous.zoom!=self.zoom: return 0
        # Rare oversized geometries use a wider candidate domain. Recompute
        # rather than reusing an incomplete grid-only certificate.
        if self.long_edges or previous.long_edges: return 0
        old,new=previous.profile,self.profile
        verified={}
        def unchanged(j):
            if j not in verified:
                if j>=len(old.graph.edges) or j>=len(new.graph.edges):
                    verified[j]=False
                else:
                    a,b=old.graph.edges[j],new.graph.edges[j]
                    verified[j]=(a==b and old.graph.nodes[a.u]==new.graph.nodes[b.u]
                                 and old.graph.nodes[a.v]==new.graph.nodes[b.v]
                                 and old.by_edge[j]==new.by_edge[j]
                                 and previous.road[j]==self.road[j])
            return verified[j]
        reused=0
        for (kind,tile),entry in snapshot.items():
            if kind!='vector': continue
            cached=entry.derived.get(previous,{})
            if 'vector_intervals' not in cached: continue
            cells=cached.get('vector_cells')
            if cells is None:
                gathered=set();oversized=False
                for f in entry.data:
                    for a,b in zip(f.points,f.points[1:]):
                        rows=self.cells(a,b,margin=.0005)
                        if not rows: oversized=True;break
                        gathered.update(rows)
                    if oversized: break
                cells=frozenset(gathered)
                cached['vector_cells']=cells;cached['vector_oversized']=oversized
            if cached.get('vector_oversized'): continue
            if not all(previous.edge_grid.get(cell,())==self.edge_grid.get(cell,())
                       and all(unchanged(j) for j in self.edge_grid.get(cell,())) for cell in cells):
                continue
            target=entry.derived.setdefault(self,{})
            target['vector_intervals']=cached['vector_intervals']
            target['vector_cells']=cells
            target['vector_oversized']=False
            reused+=1
        _LOG.debug('TRAFFIC graph generation reused vector matches=%d',reused)
        return reused

    def edge_tiles(self,j):
        if j not in self.tiles:
            e=self.profile.graph.edges[j];self.tiles[j]=segment_xyz_tiles(self.profile.graph.nodes[e.u],self.profile.graph.nodes[e.v],self.zoom)
        return self.tiles[j]
    def cost_overlay(self,obs,pieces):
        costs={key:o.estimate for key,o in obs.items() if o.estimate!=self.base_times[key]}
        # A fast and a slow fraction can cancel in the whole-edge total.
        for key,rows in pieces.items():
            if any(rate!=self.base_times[key] for _,_,rate in rows):costs[key]=obs[key].estimate
        return costs,{key:v for key,v in pieces.items() if key in costs}
    def _cache_geometry(self,key,record,protected=frozenset()):
        # Store immutable packed assignments and only a coarse OSM-grid
        # candidate-domain descriptor, never the provider polyline or speeds.
        payload,domain,weight=record
        if weight>self.geometry_cache_limit or self.geometry_cache_entries<=0: return
        if key in self.geometry_cache: return
        while self.geometry_cache and (self.geometry_cache_bytes+weight>self.geometry_cache_limit or len(self.geometry_cache)>=self.geometry_cache_entries):
            victim=next((k for k in self.geometry_cache if k not in protected),None)
            if victim is None: return
            self.geometry_cache_bytes-=self.geometry_cache.pop(victim)[2]
            self.geometry_evictions+=1
        self.geometry_cache[key]=record;self.geometry_cache_bytes+=weight

    def transfer_geometry(self,previous):
        """Conservatively transfer segments with an unchanged candidate domain."""
        if self.long_edges or previous.long_edges: return
        old,new=previous.profile,self.profile
        checked_edges={};checked_cells={}
        def edge_equal(j):
            if j not in checked_edges:
                checked_edges[j]=(j<len(old.graph.edges) and j<len(new.graph.edges)
                    and old.graph.edges[j]==new.graph.edges[j]
                    and all(old.graph.nodes[n]==new.graph.nodes[n] for n in (old.graph.edges[j].u,old.graph.edges[j].v))
                    and old.by_edge[j]==new.by_edge[j] and previous.road[j]==self.road[j])
            return checked_edges[j]
        def cell_equal(cell):
            if cell not in checked_cells:
                before=previous.edge_grid.get(cell,());after=self.edge_grid.get(cell,())
                checked_cells[cell]=before==after and all(edge_equal(j) for j in after)
            return checked_cells[cell]
        for key,record in previous.geometry_cache.items():
            domain=record[1]
            if domain is None: continue
            s,n,w,e=domain
            if all(cell_equal((y,x)) for y in range(s,n+1) for x in range(w,e+1)):
                self._cache_geometry(key,record)
        self.geometry_transferred=len(self.geometry_cache)
        _LOG.debug('TRAFFIC geometry graph transfer reused_segments=%d',self.geometry_transferred)

    @staticmethod
    def segment_key(f,c,d):
        return sha256(_SEGMENT.pack(*c,*d,f.two_way,f.closed)+f.category.encode()).digest()

    def feature_geometry(self,f,cancel=None,protected=frozenset()):
        """Match exact directed segments; speed and closure costs stay fresh."""
        for c,d in zip(f.points,f.points[1:]):
            check_cancelled(cancel)
            key=self.segment_key(f,c,d)
            cached=self.geometry_cache.get(key)
            if cached is not None:
                self.geometry_hits+=1
                self.geometry_cache.move_to_end(key)
                yield from _ASSIGNMENT.iter_unpack(cached[0])
                continue
            self.geometry_misses+=1
            assignments=self.match_segment(f,c,d,cancel)
            payload=b''.join(_ASSIGNMENT.pack(*a) for a in assignments)
            cells=tuple(self.cells(c,d,margin=.0005))
            domain=(cells[0][0],cells[-1][0],cells[0][1],cells[-1][1]) if cells else None
            # Include Python container and key overhead; keep a hard count cap.
            weight=256+getsizeof(payload)+(getsizeof(domain)+112 if domain else 0)
            self._cache_geometry(key,(payload,domain,weight),protected)
            yield from assignments

    def match_segment(self,f,c,d,cancel=None):
        g=self.profile.graph;assignments=[]
        hits=[]
        for i,j in enumerate(self.candidates(c,d,margin=.0005)):
            if i&255==0: check_cancelled(cancel)
            e=g.edges[j];a,b=g.nodes[e.u],g.nodes[e.v];road=self.road[j]
            if not compatible_class(f,road): continue
            for arc in self.profile.by_edge[j]:
                match=segment_overlap(a,b,c,d,arc.forward,limit=12. if road not in ('motorway','trunk') else 18.,clip=not f.closed)
                if match: hits.append((j,arc.forward,match))
        # Preserve the original complete ambiguity test, including nearby
        # parallel edges of the opposite direction and shared-node rules.
        for i,(j,forward,(lo,hi,error)) in enumerate(hits):
            if i&63==0: check_cancelled(cancel)
            edge=g.edges[j];a,b=g.nodes[edge.u],g.nodes[edge.v]
            middle=interpolate(a,b,(lo+hi)/2);competing=False
            for k,other,(l,h,err) in hits:
                if k==j: continue
                ek=g.edges[k];aa,bb=g.nodes[ek.u],g.nodes[ek.v]
                if set((ek.u,ek.v))&set((edge.u,edge.v)): continue
                xx,yy=xy(middle,aa);vx,vy=xy(bb,aa);den=vx*vx+vy*vy
                t=(xx*vx+yy*vy)/den if den else -1
                if l<=t<=h and hypot(xx-t*vx,yy-t*vy)<25 and err<=error+5:
                    competing=True;break
            assignments.append((j,forward,lo,hi,error,competing))
        return assignments

    def vector_intervals(self,tiles,cancel=None,protected=None):
        """Apply current observation values to cached geometric assignments."""
        intervals=defaultdict(list); ambiguous={}; features=0
        if protected is None:
            protected={self.segment_key(f,c,d) for entry in tiles.values() for f in entry.data for c,d in zip(f.points,f.points[1:])}&self.geometry_cache.keys()
        for tile,entry in tiles.items():
            closure_log_count=0
            for f in entry.data:
                check_cancelled(cancel)
                trace=f.closed and _LOG.isEnabledFor(logging.DEBUG) and closure_log_count<100
                accepted=set();rejected=set();max_error=0.
                closure_hits=defaultdict(list)
                features+=1
                for j,forward,lo,hi,error,competing in self.feature_geometry(f,cancel,protected):
                    key=(j,forward);arc=self.profile.arc_by_key[key]
                    fac=vector_factor(f,arc.length*3.6/arc.base_time_s,arc.traffic_cap_kmh)
                    if competing:
                        bound=fac if fac is not None and isfinite(fac) else inf
                        ambiguous[key]=max(ambiguous.get(key,1.),bound)
                        if trace: rejected.add(key)
                        continue
                    if fac is None or (not isfinite(fac) and fac!=inf):
                        ambiguous[key]=inf
                        continue
                    if f.closed and fac==inf:
                        closure_hits[key].append((lo,hi,error))
                    else:
                        intervals[key].append((lo,hi,fac))
                        if trace:
                            accepted.add(key);max_error=max(max_error,error)
                # Combine contiguous contributions from the entire feature
                # before rejecting tiny endpoint overhangs. Keep genuine
                # interior intervals and short fully covered OSM segments.
                merged_hits={}
                for key,rows in closure_hits.items():
                    merged=[]
                    for lo,hi,error in sorted(rows):
                        if merged and lo<=merged[-1][1]+1e-9:
                            a,b,err=merged[-1];merged[-1]=(a,max(b,hi),max(err,error))
                        else:merged.append((lo,hi,error))
                    merged_hits[key]=merged
                # A tiny endpoint overlap is a junction drawing artefact
                # when the same directed feature already covers a genuine
                # adjacent interval reaching that exact shared node.
                # Preserve uncertainty for unsupported isolated slivers.
                g=self.profile.graph
                regular_nodes=defaultdict(set)
                def sliver(key,lo,hi):
                    return (lo<=1e-9 or hi>=1.-1e-9) and (hi-lo)*g.edges[key[0]].length<min(3.,.5*g.edges[key[0]].length)
                for key,rows in merged_hits.items():
                    e=g.edges[key[0]]
                    for lo,hi,_ in rows:
                        if sliver(key,lo,hi):continue
                        if lo<=1e-9:regular_nodes[e.u].add(key[0])
                        if hi>=1.-1e-9:regular_nodes[e.v].add(key[0])
                for key,rows in merged_hits.items():
                    e=g.edges[key[0]]
                    for lo,hi,error in rows:
                        if sliver(key,lo,hi):
                            adjacent=bool((lo<=1e-9 and regular_nodes[e.u]-{key[0]}) or
                                          (hi>=1.-1e-9 and regular_nodes[e.v]-{key[0]}))
                            if not adjacent:
                                ambiguous[key]=inf
                                if trace:rejected.add(key)
                            continue
                        intervals[key].append((lo,hi,inf))
                        if trace:accepted.add(key);max_error=max(max_error,error)
                if trace:
                    closure_log_count+=1
                    ref=sha256(str(f.openlr).encode()).hexdigest()[:10] if f.openlr else None
                    _LOG.debug('TRAFFIC closure feature tile=%s ref_hash=%s class=%s accepted_arcs=%d ambiguous_arcs=%d max_cross_track_m=%.2f',tile,ref,f.category,len(accepted),len(rejected),max_error)
        return intervals,ambiguous,features
    def raster_clear(self,j,p,*,allow_junctions=False):
        """Nearby connected geometry is not a distinct parallel road.

        Use a bounded *along-road* distance, rather than ignoring an entire
        way ID (which would mask hairpins and other separated geometry).
        """
        g=self.profile.graph;e=g.edges[j];ways={a.way for a in self.profile.by_edge[j]}
        def projection(edge):
            a,b=g.nodes[edge.u],g.nodes[edge.v];x,y=xy(a,p);u,v=xy(b,p);dx,dy=u-x,v-y
            den=dx*dx+dy*dy;t=max(0.,min(1.,-(x*dx+y*dy)/den)) if den else 0.
            return t,hypot(x+t*dx,y+t*dy)
        candidates=self.candidates(p,p,margin=.00025)-{j}
        close=[(k,t) for k in candidates for t,d in [projection(g.edges[k])] if d<25.]
        if not close:return True
        t,_=projection(e);dist={e.u:t*e.length,e.v:(1-t)*e.length}
        queue=[(d,v) for v,d in dist.items()];queue.sort()
        while queue:
            d,v=heappop(queue)
            if d>35. or d!=dist[v]:continue
            for k in g.incidence.get(v,()):
                if not allow_junctions and not ways.intersection(a.way for a in self.profile.by_edge[k]):continue
                edge=g.edges[k];u=edge.v if v==edge.u else edge.u;cost=d+edge.length
                if cost<=35. and cost<dist.get(u,inf):
                    dist[u]=cost;heappush(queue,(cost,u))
        for k,t in close:
            if not allow_junctions and not ways.intersection(a.way for a in self.profile.by_edge[k]):return False
            other=g.edges[k]
            if min(dist.get(other.u,inf)+t*other.length,dist.get(other.v,inf)+(1-t)*other.length)>35.:return False
        return True
    def green_ranges(self,j,ranges,rasters,rows):
        """Conservative green evidence for the specified canonical fractions."""
        g=self.profile.graph;e=g.edges[j];a,b=g.nodes[e.u],g.nodes[e.v]
        resolution=40075016.686*min(cos(radians(a[0])),cos(radians(b[0])))/((1<<self.zoom)*512)
        origin=xyz(a,self.zoom);ax,ay=pixel(a,origin);bx,by=pixel(b,origin)
        length=hypot(bx-ax,by-ay);normal=(-(by-ay)/length,(bx-ax)/length) if length else (0.,0.)
        two_way=len(self.profile.by_edge[j])>1;halo=set()
        def sample_green(p):
            tile=xyz(p,self.zoom)
            return (raster_green_at(rasters,tile,p,rows,halo) and self.raster_clear(j,p,allow_junctions=True)
                    and (not two_way or green_both_sides(tile,p,normal,rows,halo)))
        for lo,hi in ranges:
            n=max(2,ceil(e.length*(hi-lo)/max(.001,resolution/2)))
            if n>2048 or not all(sample_green(interpolate(a,b,lo+(hi-lo)*i/n)) for i in range(n+1)):
                return False,()
        return not halo,tuple(sorted(halo))

    def observations(self,vectors,rasters,memo=None,*,green_only=False,cancel=None):
        check_cancelled(cancel)
        start=time.monotonic()
        entries=list(vectors.values())+list(rasters.values())
        # The combined overlay is owned by the shortest-lived tile. No raw or
        # derived traffic is kept in the graph after its tile leaves the cache.
        signature=(green_only,tuple(sorted((kind,t,e.token,e.expires) for kind,ts in
                               (('vector',vectors),('raster',rasters)) for t,e in ts.items())))
        owner=min(((e.expires,kind,t,e) for kind,ts in (('vector',vectors),('raster',rasters)) for t,e in ts.items()),default=(0,None,None,None))[3]
        shared=owner.derived.setdefault(self,{}) if owner is not None else {}
        if shared.get('overlay_signature')==signature:
            _LOG.debug('TRAFFIC matching overlay hit tiles=%d elapsed=%.3fs',len(entries),time.monotonic()-start)
            return shared['overlay']
        hits=0;misses=0;features=0
        geometry_hits,geometry_misses,evictions=self.geometry_hits,self.geometry_misses,self.geometry_evictions
        available_tiles=vectors.keys()|rasters.keys()
        tokens={t:e.token for t,e in vectors.items()}
        previous=memo.get('vectors') if memo is not None else None
        raster_tokens={t:e.token for t,e in rasters.items()}
        # A changed raster (including a newly available halo tile) may
        # change evidence beyond the edge's own tile. Rebuild in that case.
        # With identical raster data and policy, additive vector coverage
        # only affects matching edges and edges touching the new vector tiles.
        incremental=(previous is not None and memo.get('matcher') is self
                     and memo.get('green_only')==green_only
                     and raster_tokens.keys()==memo.get('rasters',{}).keys()
                     and all(memo['rasters'][t] is token for t,token in raster_tokens.items())
                     and all(tokens.get(t) is token for t,token in previous.items()))
        changed=set(tokens)-set(previous) if incremental else set(available_tiles)
        relevant=set();contributions=[]
        # Protect hits across the complete batch, not just the current tile.
        missing_entries=[e for e in vectors.values() if 'vector_intervals' not in e.derived.get(self,{})]
        protected={key for entry in missing_entries for f in entry.data for c,d in zip(f.points,f.points[1:]) if (key:=self.segment_key(f,c,d)) in self.geometry_cache}
        for tile,entry in vectors.items():
            cached=entry.derived.setdefault(self,{})
            if 'vector_intervals' not in cached:
                cached['vector_intervals']=self.vector_intervals({tile:entry},cancel,protected);misses+=1
            else: hits+=1
            found,uncertain,count=cached['vector_intervals']
            contributions.append((found,uncertain));features+=count
            if not incremental or tile in changed:
                relevant.update(j for j,_ in found);relevant.update(j for j,_ in uncertain)
        for tile in changed:
            s,w,n,e=xyz_bbox(*tile)
            relevant.update(self.candidates((s,w),(n,e)))
        if incremental:
            # Newly complete tile coverage can change previously partial or
            # unmonitored arcs even without a new matched feature.
            relevant.update(j for j in memo['relevant'] if self.edge_tiles(j)&changed)
        all_relevant=relevant|memo['relevant'] if incremental else relevant
        intervals=defaultdict(list);ambiguous={}
        affected={(a.edge,a.forward) for j in relevant for a in self.profile.by_edge[j]} if incremental else None
        for found,uncertain in contributions:
            for key in found if affected is None else affected&found.keys():
                intervals[key].extend(found[key])
            for key in uncertain if affected is None else affected&uncertain.keys():
                ambiguous[key]=max(ambiguous.get(key,1.),uncertain[key])
        matched=time.monotonic()
        obs={};pieces={};counts=Counter();g=self.profile.graph;green_edges={}
        if incremental:
            old_obs,old_pieces,old_counts,_=memo['output']
            obs={k:o for k,o in old_obs.items() if k not in affected}
            pieces={k:v for k,v in old_pieces.items() if k not in affected}
            counts.update(old_counts)
            for key in affected:
                if key in old_obs: counts[old_obs[key].state]-=1
        overlap_conflicts=0; junction_fallbacks=0; large_fallbacks=0
        raster_rows={}
        if green_only:
            for tile,entry in rasters.items():
                cache=entry.derived.setdefault(self,{})
                if 'green_rows' not in cache: cache['green_rows']=green_rows(entry.data)
                raster_rows[tile]=cache['green_rows']
        for i,arc in enumerate(a for j in sorted(relevant) for a in self.profile.by_edge[j]):
            if i&255==0: check_cancelled(cancel)
            key=(arc.edge,arc.forward);base=arc.base_time_s
            if key not in intervals and key not in ambiguous and not (vectors or rasters): continue
            edge_tiles=self.edge_tiles(arc.edge)
            available=bool(edge_tiles) and edge_tiles.issubset(available_tiles)
            ambiguity_upper=inf
            if key in ambiguous and edge_tiles and edge_tiles.issubset(vectors):
                # Fully evaluated vector domain only. Worst whole-edge rate
                # bounds every traversed fraction without assigning a match.
                factor=max(1.,ambiguous[key],max((f for _,_,f in intervals.get(key,())),default=1.))
                ambiguity_upper=base*factor
            if key in intervals:
                values=intervals[key];cuts=sorted({0.,1.,*(x for lo,hi,_ in values for x in (lo,hi))});segments=[];covered_ranges=[];gaps=[];conflict=key in ambiguous;covered=0.
                for lo,hi in zip(cuts,cuts[1:]):
                    mid=(lo+hi)/2;fs={f for l,h,f in values if l<=mid<=h}
                    if fs:
                        covered+=hi-lo;covered_ranges.append((lo,hi))
                        # Accepted directed geometry may be repeated by buffered
                        # tiles. Keep the slower observation rather than
                        # dropping congestion or a closure to free flow.
                        if len(fs)>1 and (inf in fs or max(fs)>min(fs)*1.05): overlap_conflicts+=1
                        fac=max(fs)
                    else: fac=1.;gaps.append((lo,hi))
                    segments.append((lo,hi,base*fac))
                if conflict and not any(rate==inf for _,_,rate in segments):
                    obs[key]=Observation(base,base,ambiguity_upper,'ambiguous');counts['ambiguous']+=1;continue
                total=sum((hi-lo)*rate for lo,hi,rate in segments)
                # Absent observations use defined OSM costs only once all
                # intersecting vector tiles have been evaluated without conflict.
                gaps=tuple(gaps)
                gap_m=sum(hi-lo for lo,hi in gaps)*arc.length
                vector_complete=bool(edge_tiles) and edge_tiles.issubset(vectors) and not conflict
                small_gaps=(covered>=.8 and gap_m<=5.+1e-6
                            and all((hi-lo)*arc.length<=3.+1e-6 for lo,hi in gaps))
                fallback=gaps if vector_complete else ()
                if fallback and gap_m>1e-6:
                    if small_gaps: junction_fallbacks+=1
                    else: large_fallbacks+=1
                state=('vector' if small_gaps else 'vector_fallback') if vector_complete else 'partial_vector'
                closed=tuple((lo,hi) for lo,hi,rate in segments if rate==inf)
                lower=sum((hi-lo)*(base if rate==inf else rate) for lo,hi,rate in segments)
                if conflict: lower=base
                fill=();halo=();upper=total if vector_complete else inf
                # Never replace an observed vector speed, a closure, or an
                # ambiguous match. Only the uncovered fractions gain bounds.
                if state=='partial_vector' and gaps and not conflict and not closed and green_only and rasters and available and edge_tiles.issubset(rasters):
                    cache_key=(arc.edge,gaps)
                    if cache_key not in green_edges: green_edges[cache_key]=self.green_ranges(arc.edge,gaps,rasters,raster_rows)
                    green,halo=green_edges[cache_key]
                    if green:
                        state='raster_green';fill=gaps
                        upper=total+sum(hi-lo for lo,hi in fill)*base*(1/.75-1)
                obs[key]=Observation(lower,total,upper,state,tuple(covered_ranges),fallback=fallback,closed=closed,
                                     raster_halo=halo,raster_fill=fill)
                pieces[key]=tuple(segments)
                counts[state]+=1;continue
            if key in ambiguous:
                obs[key]=Observation(base,base,ambiguity_upper,'ambiguous');counts['ambiguous']+=1;continue
            if available and edge_tiles.issubset(vectors):
                obs[key]=Observation(base,base,base,'unmonitored');counts['unmonitored']+=1;continue
            if rasters and available and edge_tiles.issubset(rasters):
                e=g.edges[arc.edge];a,b=g.nodes[e.u],g.nodes[e.v]
                if green_only:
                    # Cache whole-edge proof for both directions in this overlay.
                    cached=green_edges.get(arc.edge)
                    if cached is None:
                        cached=green_edges[arc.edge]=self.green_ranges(arc.edge,((0.,1.),),rasters,raster_rows)
                    green,halo=cached
                    state='raster_green' if green else 'raster_needs_vector'
                    obs[key]=Observation(base,base,base/.75 if green else inf,state,
                                         relative_interval=(base,base/.75) if green else None,raster_halo=halo,
                                         raster_fill=((0.,1.),) if green else ())
                    counts[state]+=1;continue
                # Legacy raster estimates must not assign one colour to both
                # travel directions when only one direction may be visible.
                if len(self.profile.by_edge[arc.edge])>1:
                    obs[key]=Observation(base,base,inf,'raster_unknown');counts['raster_unknown']+=1;continue
                n=min(128,max(3,ceil(e.length/8))); classes=[]
                for i in range(n):
                    p=interpolate(a,b,(i+.5)/n);tile=xyz(p,self.zoom);entry=rasters.get(tile)
                    cls=raster_class(entry.data,tile,p) if entry and self.raster_clear(arc.edge,p) else None
                    if cls is None: break
                    classes.append(cls)
                if len(classes)==n:
                    # Relative class cannot bound the absolute-speed-capped
                    # model without trusted free-flow data. Estimate only.
                    est=base*sum(1/max(.005,(lo+hi)/2) for lo,hi in classes)/n
                    relative_lo=base*sum(1/hi for lo,hi in classes)/n
                    relative_hi=base*sum(1/lo if lo>0 else inf for lo,hi in classes)/n
                    obs[key]=Observation(base,est,inf,'raster_estimate',relative_interval=(relative_lo,relative_hi));counts['raster_estimate']+=1
                else:
                    obs[key]=Observation(base,base,inf,'raster_unknown');counts['raster_unknown']+=1
        output=(obs,pieces,{k:v for k,v in counts.items() if v},features)
        if memo is not None:
            memo.clear()
            memo.update(matcher=self,vectors=tokens,rasters=raster_tokens,green_only=green_only,
                        relevant=all_relevant,output=output,incremental_edges=len(relevant) if incremental else None)
        if owner is not None:
            shared['overlay_signature']=signature;shared['overlay']=output
        _LOG.debug('TRAFFIC matching tiles=%d hits=%d misses=%d match_s=%.3f overlay_s=%.3f',len(entries),hits,misses,matched-start,time.monotonic()-matched)
        _LOG.debug('TRAFFIC geometry cache hits=%d misses=%d entries=%d estimated_bytes=%d evictions=%d transferred=%d',self.geometry_hits-geometry_hits,self.geometry_misses-geometry_misses,len(self.geometry_cache),self.geometry_cache_bytes,self.geometry_evictions-evictions,self.geometry_transferred)
        if _LOG.isEnabledFor(logging.DEBUG):
            _LOG.debug('TRAFFIC overlap resolution slower_wins=%d small_gap_osm_fallbacks=%d large_gap_osm_fallbacks=%d',overlap_conflicts,junction_fallbacks,large_fallbacks)
            logged=0;total_closed=sum(o.estimate==inf for o in obs.values())
            for (j,forward),o in obs.items():
                if o.estimate==inf and logged<200:
                    logged+=1
                    arc=next(a for a in self.profile.by_edge[j] if a.forward==forward)
                    _LOG.debug('TRAFFIC closure edge=%d way=%s forward=%s road=%s covered_fraction=%.4f',j,arc.way,forward,arc.road,
                               sum(hi-lo for lo,hi in o.closed))
            if total_closed>logged: _LOG.debug('TRAFFIC closure diagnostic truncated: %d of %d arcs logged',logged,total_closed)
        return output
