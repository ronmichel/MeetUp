from .cancellation import check_cancelled
"""Dependency-free pedestrian graph and continuous minimax routing."""
import logging
import time
from collections import Counter, ChainMap, defaultdict
from dataclasses import dataclass
from heapq import heappush, heappop
from functools import cached_property
from math import radians, degrees, sin, cos, asin, atan2, sqrt, inf, isfinite, pi

from .logutil import DetailLogger
from .route_geometry import route_features, trace_labels
_LOGGER = DetailLogger(__name__)

R = 6371008.8
WALK = set('footway pedestrian path steps living_street residential service unclassified tertiary tertiary_link secondary secondary_link primary primary_link trunk trunk_link track road corridor cycleway bridleway crossing'.split())
DENY = {'no','private','customers','delivery','agricultural','forestry','permit','use_sidepath'}
ALLOW = {'yes','designated','permissive','official'}

@dataclass(frozen=True,slots=True)
class Edge:
    u: int
    v: int
    length: float
    forward: bool = True
    backward: bool = True

@dataclass
class Graph:
    nodes: dict
    edges: list

    @cached_property
    def bbox(self):
        """One pass over an immutable graph generation; no per-route scan."""
        it=iter(self.nodes.values())
        first=next(it,None)
        if first is None:return None
        south= north=first[0];west=east=first[1]
        for lat,lon in it:
            if lat<south:south=lat
            if lat>north:north=lat
            if lon<west:west=lon
            if lon>east:east=lon
        return south,west,north,east

    @cached_property
    def next_virtual_id(self):
        """Allocate split nodes below all existing barrier-terminal IDs."""
        return min(0, min(self.nodes, default=0)) - 1

    @cached_property
    def vectors(self):
        return {key: unit_vector(p) for key, p in self.nodes.items()}

    @cached_property
    def arc_cache(self):
        return {}

    def arc(self, index):
        """Compute exact spherical geometry only for visited index leaves."""
        if index not in self.arc_cache:
            edge = self.edges[index]
            a, b = self.vectors[edge.u], self.vectors[edge.v]
            normal = cross(a, b)
            length = norm(normal)
            tangent = tuple(x/length for x in cross(normal, a)) if length > 1e-15 else None
            self.arc_cache[index] = (a, b, tangent, atan2(length, dot(a,b)),
                         (min(edge.u,edge.v),max(edge.u,edge.v),edge.u,edge.v))
        return self.arc_cache[index]

    @staticmethod
    def _join_index(left, right):
        if left is None: return right
        if right is None: return left
        return (tuple(map(min,zip(left[0],right[0]))),
                tuple(map(max,zip(left[1],right[1]))),None,left,right)

    def _build_index(self, start=0):
        # Sort once along a 2-D Morton curve. The sort affects only locality;
        # every subtree still encloses exact conservative spherical boxes.
        # Construct internal bounds bottom-up rather than rescanning all
        # descendants at each level of the tree.
        def spread(v):
            v=(v|(v<<16))&0x0000ffff0000ffff
            v=(v|(v<<8))&0x00ff00ff00ff00ff
            v=(v|(v<<4))&0x0f0f0f0f0f0f0f0f
            v=(v|(v<<2))&0x3333333333333333
            return (v|(v<<1))&0x5555555555555555
        rows=[]
        vectors=self.vectors
        for j in range(start,len(self.edges)):
            edge=self.edges[j]
            a,b=vectors[edge.u],vectors[edge.v]
            chord2=sum((x-y)**2 for x,y in zip(a,b))
            sag=chord2/(4*(1+sqrt(max(0.,1-chord2/4))))+1e-14
            lo=tuple(min(x,y)-sag for x,y in zip(a,b))
            hi=tuple(max(x,y)+sag for x,y in zip(a,b))
            p,q=self.nodes[edge.u],self.nodes[edge.v]
            # Global fixed quantization avoids rebuilding when a new tile
            # extends the graph. Ties are harmless: leaf boxes remain exact.
            x=max(0,min(2097151,int(((p[1]+q[1])/2+180)*2097151/360)))
            y=max(0,min(2097151,int(((p[0]+q[0])/2+90)*2097151/180)))
            rows.append((spread(x)|(spread(y)<<1),j,lo,hi))
        rows.sort(key=lambda r:r[0])
        level=[]
        for k in range(0,len(rows),16):
            chunk=rows[k:k+16]
            lo=tuple(min(r[2][i] for r in chunk) for i in range(3))
            hi=tuple(max(r[3][i] for r in chunk) for i in range(3))
            level.append((lo,hi,tuple(r[1] for r in chunk),None,None))
        while len(level)>1:
            level=[self._join_index(level[k],level[k+1]) if k+1<len(level) else level[k]
                   for k in range(0,len(level),2)]
        return level[0] if level else None

    @cached_property
    def spatial_index(self):
        started=time.monotonic()
        result=self._build_index()
        _LOGGER.debug('ROUTING INDEX spatial edges=%d elapsed=%.3fs',len(self.edges),time.monotonic()-started)
        return result

    def reuse_geometry(self, previous):
        """Reuse only identical edge-index/coordinate prefixes, never snaps.

        New roads or obstacles can change nearest-admissible snaps even if
        every old road remains. Snap and connector caches are not copied.
        """
        n=len(previous.edges)
        if len(self.edges)<n or any((e.u,e.v)!=(f.u,f.v) for e,f in zip(self.edges,previous.edges)):
            return False
        if any(self.nodes.get(k)!=v for k,v in previous.nodes.items()): return False
        if 'vectors' in previous.__dict__:
            vectors=dict(previous.vectors)
            vectors.update((k,unit_vector(p)) for k,p in self.nodes.items() if k not in vectors)
            self.__dict__['vectors']=vectors
        if 'arc_cache' in previous.__dict__:
            self.__dict__['arc_cache']=dict(previous.arc_cache)
        if self.edges[:n]==previous.edges:
            for name in ('adjacency','reverse_adjacency','incidence'):
                if name not in previous.__dict__: continue
                old=getattr(previous,name)
                index=dict(old); changed=defaultdict(list)
                for j,e in enumerate(self.edges[n:],n):
                    if name=='incidence':
                        changed[e.u].append(j); changed[e.v].append(j)
                    else:
                        u,v=(e.v,e.u) if name=='reverse_adjacency' else (e.u,e.v)
                        if e.forward: changed[u].append((v,e.length))
                        if e.backward: changed[v].append((u,e.length))
                for node,values in changed.items(): index[node]=index.get(node,[])+values
                self.__dict__[name]=index
        if 'spatial_index' in previous.__dict__:
            # Binary carry over immutable subtrees. Rebalance the small
            # forest, not the OSM geometry; old leaf boxes are unchanged.
            parts=list(getattr(previous,'_index_parts',((0,previous.spatial_index),)))
            root=self._build_index(n)
            if root is not None:
                level=0
                while parts and parts[-1][0]==level:
                    _,left=parts.pop()
                    root=self._join_index(left,root);level+=1
                parts.append((level,root))
            root=None
            for _,part in reversed(parts): root=self._join_index(part,root)
            self.__dict__['spatial_index']=root
            self._index_parts=tuple(parts)
            self._index_extensions=getattr(previous,'_index_extensions',0)+1
        return True

    @cached_property
    def incidence(self):
        started=time.monotonic()
        result=defaultdict(list)
        for i,e in enumerate(self.edges):
            result[e.u].append(i)
            result[e.v].append(i)
        result=dict(result)
        _LOGGER.debug('ROUTING INDEX incidence nodes=%d elapsed=%.3fs',len(result),time.monotonic()-started)
        return result

    @cached_property
    def adjacency(self):
        started=time.monotonic()
        result=defaultdict(list)
        for e in self.edges:
            if e.forward:
                result[e.u].append((e.v,e.length))
            if e.backward:
                result[e.v].append((e.u,e.length))
        result=dict(result)
        _LOGGER.debug('ROUTING INDEX adjacency nodes=%d elapsed=%.3fs',len(result),time.monotonic()-started)
        return result


    @cached_property
    def reverse_adjacency(self):
        """Incoming arcs, built only when a fixed-target solve needs them.

        Pedestrian graphs are often entirely bidirectional. In that case
        the existing forward adjacency is also the reverse adjacency.
        Directed graphs need a separate index; parallel arcs are retained.
        """
        started=time.monotonic()
        if all(e.forward == e.backward for e in self.edges):
            return self.adjacency
        result = defaultdict(list)
        for e in self.edges:
            if e.forward:
                result[e.v].append((e.u, e.length))
            if e.backward:
                result[e.u].append((e.v, e.length))
        result=dict(result)
        _LOGGER.debug('ROUTING INDEX reverse_adjacency nodes=%d elapsed=%.3fs',len(result),time.monotonic()-started)
        return result

    @cached_property
    def snap_cache(self):
        return {}


class GraphView:
    """Immutable base graph plus only the virtual GPS split nodes/edges.

    The base adjacency and incidence lists are shared across all solves.
    Affected nodes alone get new adjacency lists; parallel ways survive.
    """
    def __init__(self, base, nodes, splits):
        self.base=base
        self.nodes=ChainMap(nodes,base.nodes)
        self.removed=set(splits)
        self.added=[]
        affected=set(nodes)
        for j in sorted(splits):
            e=base.edges[j]
            affected.update((e.u,e.v))
            chain=[(0.,e.u),*sorted(splits[j]),(1.,e.v)]
            for (a,u),(b,v) in zip(chain,chain[1:]):
                if b>a:
                    self.added.append(Edge(u,v,(b-a)*e.length,e.forward,e.backward))
        self.extra_incidence=defaultdict(list)
        for j,e in enumerate(self.added,len(base.edges)):
            self.extra_incidence[e.u].append(j)
            self.extra_incidence[e.v].append(j)
        self.affected = affected
        self.edge_count=len(base.edges)-len(self.removed)+len(self.added)

    @cached_property
    def adjacency(self):
        # Fixed targets use incoming arcs only. Never build a second,
        # forward adjacency dictionary solely to construct a GPS view.
        overlay={}
        for u in self.affected:
            arcs=[]
            for j in self.incident(u):
                e=self.edge(j)
                if e.u==u and e.forward:
                    arcs.append((e.v,e.length))
                if e.v==u and e.backward:
                    arcs.append((e.u,e.length))
            overlay[u]=arcs
        return ChainMap(overlay,self.base.adjacency)

    @cached_property
    def reverse_adjacency(self):
        """Share unaffected incoming arcs; replace split endpoints only."""
        base = self.base.reverse_adjacency
        if base is self.base.__dict__.get('adjacency'):
            # Do not force forward adjacency construction to test identity.
            # Split edges inherit the direction of their base edge.
            return self.adjacency
        overlay = {}
        for u in self.affected:
            arcs = []
            for j in self.incident(u):
                e = self.edge(j)
                if e.v == u and e.forward:
                    arcs.append((e.u, e.length))
                if e.u == u and e.backward:
                    arcs.append((e.v, e.length))
            # Empty lists must shadow a base node whose incoming arcs vanished.
            overlay[u] = arcs
        return ChainMap(overlay, base)

    def incident(self,u):
        return [j for j in self.base.incidence.get(u,()) if j not in self.removed]+self.extra_incidence.get(u,[])

    def edge(self,j):
        return self.base.edges[j] if j<len(self.base.edges) else self.added[j-len(self.base.edges)]

    @property
    def edges(self):
        # Diagnostic view. The hot solver never materializes it.
        return [e for j,e in enumerate(self.base.edges) if j not in self.removed]+self.added

    def eligible_edges(self,settled):
        # Every feasible interior point must be reachable via an endpoint
        # settled for each source. The smallest set is sufficient to seed.
        ids={j for u in min(settled,key=len) for j in self.incident(u)}
        return (self.edge(j) for j in sorted(ids))


class SnapError(ValueError):
    """A start has no usable path within the configured snap distance."""

    def __init__(self, index, message):
        super().__init__(message)
        self.index = index


def unit_vector(point):
    lat, lon = map(radians, point)
    return cos(lat)*cos(lon), cos(lat)*sin(lon), sin(lat)


def dot(a, b):
    return sum(x*y for x, y in zip(a, b))


def cross(a, b):
    return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])


def norm(a):
    return sqrt(dot(a, a))


def distance(a,b):
    p,q=radians(a[0]),radians(b[0])
    dp=q-p
    dl=radians(b[1]-a[1])
    h=sin(dp/2)**2+cos(p)*cos(q)*sin(dl/2)**2
    return 2*R*asin(sqrt(min(1,max(0,h))))


def validate_points(points):
    """The fixed geographic tile grid deliberately excludes polar/wrap cases."""
    if (not points or any(not (-85<p[0]<85 and -180<p[1]<180) for p in points)
            or max(p[1] for p in points)-min(p[1] for p in points)>180):
        raise ValueError('Polar regions / antimeridian not supported')


def bbox_area(b):
    return R**2*radians(b[3]-b[1])*(sin(radians(b[2]))-sin(radians(b[0])))/1e6


def foot_directions(t):
    """Directional access, separate from motor-vehicle one-way rules."""
    from .connector import LINE_BARRIERS
    highway=t.get('highway')
    if (t.get('indoor')=='yes' or highway not in WALK or t.get('motorroad')=='yes'
            or t.get('barrier') in LINE_BARRIERS
            or any(k.endswith(':conditional') and (k.split(':')[0] in ('foot','access') or k.startswith('oneway:foot:')) for k in t)
            or (t.get('area')=='yes' and highway not in {'pedestrian','footway'})):
        return False,False
    direction=t.get('oneway:foot','no')
    if direction not in ('yes','1','true','no','0','false','-1'):
        return False,False
    def allowed(side):
        # Explicit mode-specific permission outranks general access, except
        # for the hard exclusions above. Unknown access is not permission.
        for key in ('foot:'+side,'foot','access:'+side,'access'):
            if key in t:
                return t[key] in ALLOW and (key.startswith('foot') or highway not in {'trunk','trunk_link','cycleway','bridleway'})
        return highway not in {'trunk','trunk_link','cycleway','bridleway'}
    return (direction!='-1' and allowed('forward'),
            direction not in {'yes','1','true'} and allowed('backward'))


def walk_allowed(t):
    return any(foot_directions(t))


def way_allowed(element):
    tags=element.get('tags',{})
    refs=element.get('nodes',[])
    return walk_allowed(tags) and (tags.get('area')!='yes' or (len(refs)>=4 and refs[0]==refs[-1]))


def blocked(t):
    # Explicit foot access cannot open a physical wall or a locked gate.
    if t.get('barrier') in {'wall','fence','hedge','retaining_wall','jersey_barrier','guard_rail','city_wall','ditch'} or (t.get('barrier') in {'gate','lift_gate','swing_gate','chain'} and t.get('locked')=='yes'):
        return True
    if any(k.endswith(':conditional') and k.split(':')[0] in ('foot','access') for k in t):
        return True
    if t.get('foot') in ALLOW:
        return False
    return t.get('foot') in DENY or t.get('access') in DENY or t.get('barrier') == 'block'


def preserve_way_prefix(raw, old_ways):
    """Keep immutable existing ways first, independently of source timestamps.

    Merge conflict resolution has already selected the winning records. This
    only changes iteration order, never which OSM objects are selected.
    A changed/removed object keeps the normal cold-build order.
    """
    if not old_ways:
        return raw
    ways={el['id']:el for el in raw['elements'] if el['type']=='way'}
    if any(ways.get(el['id'])!=el for el in old_ways):
        return raw
    old_ids={el['id'] for el in old_ways}
    return {**raw,'elements': [el for el in raw['elements'] if el['type']!='way']
            + [ways[el['id']] for el in old_ways]
            + [el for el in ways.values() if el['id'] not in old_ids]}


def from_osm(raw, previous=None, incremental=False, *, cancel=None):
    check_cancelled(cancel)
    started=time.monotonic()
    _LOGGER.debug("GRAPH begin: elements=%d", len(raw["elements"]))
    nodes={}
    barriers=set()
    ways=[]
    node_records={}
    for i,el in enumerate(raw['elements']):
        if i&255==0: check_cancelled(cancel)
        if el['type']=='node':
            nodes[el['id']]=(el['lat'],el['lon'])
            if incremental: node_records[el['id']]=el
            if blocked(el.get('tags',{})):
                barriers.add(el['id'])
        elif el['type']=='way':
            ways.append(el)
    _LOGGER.debug("GRAPH parsed: nodes=%d ways=%d blocked_nodes=%d", len(nodes),len(ways),len(barriers))
    edges=[]
    used=set()
    stats=Counter()
    rejected=Counter()
    # Preserve an approach to a closed barrier without allowing traversal.
    # Each incident physical segment gets its own terminal copy. Duplicate
    # ways on the same segment share that terminal, not different approaches.
    barrier_terminals={}
    next_virtual=min(0,min(nodes,default=0))-1
    def terminal(node,other):
        nonlocal next_virtual
        if node not in barriers:
            return node
        key=(node,other)
        if key not in barrier_terminals:
            barrier_terminals[key]=next_virtual
            nodes[next_virtual]=nodes[node]
            next_virtual-=1
        return barrier_terminals[key]
    # Exact append-only delta. The old way order must be a prefix so
    # synthetic barrier terminal IDs and tie-breaking match a cold build.
    # Changed/removed objects, incomplete old ways or reordering fail closed.
    all_ways=ways
    delta=False
    state=getattr(previous,'_osm_build_state',None) if incremental else None
    if state is not None:
        old_nodes,old_ways,old_terminals,old_next,complete=state
        if (complete and len(ways)>=len(old_ways) and ways[:len(old_ways)]==old_ways
                and all(node_records.get(k)==v for k,v in old_nodes.items())
                and min(0,min(nodes,default=0))==min(0,min(old_nodes,default=0))):
            delta=True
            edges=list(previous.edges);used=set(previous.nodes)
            barrier_terminals=dict(old_terminals);next_virtual=old_next
            for (node,_),virtual in barrier_terminals.items(): nodes[virtual]=nodes[node]
            ways=ways[len(old_ways):]
    for way in ways:
        check_cancelled(cancel)
        t=way.get('tags',{})
        if not way_allowed(way):
            stats["rejected_ways"]+=1
            rejected[t.get("highway","missing")]+=1
            continue
        stats["accepted_ways"]+=1
        fwd,back=foot_directions(t)
        if not (fwd or back):
            stats["no_direction"]+=1
            continue
        for i,(u,v) in enumerate(zip(way.get('nodes',[]),way.get('nodes',[])[1:])):
            if i&255==0: check_cancelled(cancel)
            if u==v:
                stats["duplicate_node_segments"]+=1
                continue
            if u not in nodes or v not in nodes:
                stats["missing_node_segments"]+=1
                continue
            if u in barriers or v in barriers:
                stats["barrier_segments"]+=1
                u,v=terminal(u,v),terminal(v,u)
            length=distance(nodes[u],nodes[v])
            if length>1e-5:
                edges.append(Edge(u,v,length,fwd,back))
                used.update((u,v))
    if delta:
        # Old edges are already canonical, deduplicated and immutable.
        # Locate only old keys which overlap the new segments; no large
        # second dict or reconstruction of every previous Edge is required.
        n=len(previous.edges)
        added=edges[n:]
        keys={tuple(sorted((e.u,e.v))) for e in added}
        positions={(e.u,e.v):i for i,e in enumerate(previous.edges) if (e.u,e.v) in keys}
        del edges[n:]
        for e in added:
            u,v=sorted((e.u,e.v));f,b=(e.forward,e.backward) if e.u==u else (e.backward,e.forward)
            j=positions.get((u,v))
            if j is None:
                positions[u,v]=len(edges)
                edges.append(Edge(u,v,e.length,f,b))
            else:
                old=edges[j]; f=f or old.forward;b=b or old.backward
                if f!=old.forward or b!=old.backward:
                    edges[j]=Edge(u,v,e.length,f,b)
    else:
        unique = {}
        for i,edge in enumerate(edges):
            if i&255==0: check_cancelled(cancel)
            u, v = sorted((edge.u, edge.v))
            forward, backward = (edge.forward, edge.backward) if edge.u == u else (edge.backward, edge.forward)
            old = unique.get((u, v))
            unique[u, v] = Edge(u, v, edge.length, forward or bool(old and old.forward), backward or bool(old and old.backward))
        edges = list(unique.values())
    if _LOGGER.isEnabledFor(logging.DEBUG):
        _LOGGER.debug("GRAPH complete: nodes=%d edges=%d one_direction=%d stats=%r rejected_highways=%r elapsed=%.3fs",len(used),len(edges),sum(e.forward != e.backward for e in edges),dict(stats),dict(rejected),time.monotonic()-started)
    graph=Graph({n:nodes[n] for n in used},edges)
    from .connector import ConnectorGuard
    graph.connector_guard=ConnectorGuard(raw,'walking',coords=nodes,
        previous=getattr(previous,'connector_guard',None) if delta else None,
        old_nodes=old_nodes if delta else None,new_ways=ways if delta else None,cancel=cancel)
    if incremental:
        complete=not stats['missing_node_segments']
        graph._osm_build_state=(node_records,all_ways,barrier_terminals,next_virtual,complete)
        graph._osm_token=object()
    if delta:
        if graph.reuse_geometry(previous):
            graph._osm_parent_token=getattr(previous,'_osm_token',None)
            graph._osm_append_only=(graph.edges[:len(previous.edges)]==previous.edges)
        _LOGGER.debug('GRAPH incremental: previous_edges=%d new_ways=%d',len(previous.edges),len(ways))
    check_cancelled(cancel)
    return graph


def interpolate(a,b,t):
    """Great-circle interpolation consistent with the segment's distance cost."""
    if t <= 0:
        return a
    if t >= 1:
        return b
    angle=distance(a,b)/R
    if angle < 1e-12:
        return a
    def unit(p):
        lat,lon=map(radians,p)
        return cos(lat)*cos(lon),cos(lat)*sin(lon),sin(lat)
    aa,bb=unit(a),unit(b)
    u,v=sin((1-t)*angle)/sin(angle),sin(t*angle)/sin(angle)
    x,y,z=(u*i+v*j for i,j in zip(aa,bb))
    return degrees(atan2(z,sqrt(x*x+y*y))),degrees(atan2(y,x))


def project_arc(graph, j, vector):
    """Shared exact spherical projection for nearest and radius queries."""
    vx, vy, vz = vector
    a,b,tangent,angle,tie=graph.arc(j)
    ax,ay,az = a
    bx,by,bz = b
    da = vx*ax + vy*ay + vz*az
    db = vx*bx + vy*by + vz*bz
    if tangent is not None:
        tx,ty,tz = tangent
        theta = atan2(vx*tx + vy*ty + vz*tz, da)
    else:
        theta = -1.
    if 0 < theta < angle:
        t = theta / angle
        c, sn = cos(theta), sin(theta)
        qx,qy,qz = c*ax+sn*tx, c*ay+sn*ty, c*az+sn*tz
    elif da >= db:
        t, (qx,qy,qz) = 0., a
    else:
        t, (qx,qy,qz) = 1., b
    chord = (vx-qx)**2 + (vy-qy)**2 + (vz-qz)**2
    return chord, t, tie


def connector_permitted(graph,p,j,t,offset):
    guard=getattr(graph, "connector_guard", None)
    return guard is None or guard.permits(graph,p,j,t,offset)


def radius_snaps(graph, p, radius, *, directed_endpoints=False, endpoint_edges=(), extra_fractions=None, physical_connector=True):
    """Safe per-edge projections and fallback endpoints within radius via BVH.

    endpoint_edges identifies additional directed segments in a frozen cost
    overlay (e.g. a formerly bidirectional road with a one-way closure).
    """
    vector = unit_vector(p)
    limit = (2*sin(min(radius/R, pi)/2))**2
    root = graph.spatial_index
    if root is None:
        return ()
    pending = [root]
    found = []
    while pending:
        node = pending.pop()
        lo, hi = node[:2]
        if sum(max(a-v,v-b,0.)**2 for v,a,b in zip(vector,lo,hi)) > limit+1e-20:
            continue
        if node[2] is None:
            pending.extend(node[3:])
            continue
        for j in node[2]:
            chord,t,tie = project_arc(graph,j,vector)
            offset = 2*R*asin(min(1.,sqrt(chord)/2))
            if offset <= radius:
                permitted=not physical_connector or connector_permitted(graph,p,j,t,offset)
                if permitted:
                    found.append((offset,tie,j,t))
                # On a one-way edge an upstream endpoint can reach branches
                # that its closest interior projection cannot. Include any
                # endpoints in range when testing directional feasibility.
                edge = graph.edges[j]
                fractions = set(extra_fractions(j)) if extra_fractions is not None else set()
                if not permitted or (directed_endpoints and (edge.forward != edge.backward or j in endpoint_edges)):
                    fractions.update((0., 1.))
                for fraction in fractions:
                    if t != fraction:
                        q = interpolate(graph.nodes[edge.u], graph.nodes[edge.v], fraction)
                        d = distance(p,q)
                        if d <= radius and (not physical_connector or connector_permitted(graph,p,j,fraction,d)):
                            found.append((d,tie,j,fraction))
    return tuple((j,t,offset) for offset,_,j,t in sorted(found))


def nearest(graph, p, *, indexed=True, max_distance=None):
    """Nearest admissible projection or fallback endpoint on a spherical arc.

    Use chord distance for comparisons, avoiding loss of precision in
    acos(dot) for GPS positions a few centimetres from a road. The exact
    spherical metric also makes the coverage/snap certificate meaningful.
    """
    p = tuple(p)
    cached = graph.snap_cache.get(p)
    if indexed and cached is not None and (max_distance is None or cached[2]<=max_distance):
        # Touch the key: frequently used stationary locations survive churn.
        graph.snap_cache.pop(p)
        graph.snap_cache[p] = cached
        return cached
    vx, vy, vz = unit_vector(p)
    best = None
    best_chord = inf if max_distance is None else (2*sin(min(max_distance/R,pi)/2))**2
    best_tie = None
    rejected_connector=False
    def lower(node):
        lo,hi=node[:2]
        return sum(max(a-v,v-b,0.)**2 for v,a,b in zip((vx,vy,vz),lo,hi))

    def indices():
        if not indexed:
            yield from range(len(graph.edges))
            return
        root=graph.spatial_index
        if root is None:
            return
        queue=[(lower(root),0,root)]
        serial=0
        while queue:
            bound,_,node=heappop(queue)
            # Keep equality for deterministic tie-breaking; a tiny margin
            # protects against rounding in the bounding-box arithmetic.
            if bound>best_chord+1e-20:
                break
            if node[2] is not None:
                yield from node[2]
            else:
                for child in node[3:]:
                    serial+=1
                    heappush(queue,(lower(child),serial,child))
    for j in indices():
        chord,t,tie=project_arc(graph,j,(vx,vy,vz))
        # Equal geometry can occur in parallel profile edges. Resolve the
        # final tie independently of spatial-index traversal order.
        tie=(*tie,j)
        if chord < best_chord or (chord == best_chord and (best_tie is None or tie < best_tie)):
            offset=2*R*asin(min(1.,sqrt(chord)/2))
            if connector_permitted(graph,p,j,t,offset):
                best_chord, best_tie, best = chord, tie, (j,t)
            else:
                rejected_connector=True
                # The perpendicular projection may cross an obstacle while
                # an endpoint of the same road can be reached without it.
                edge=graph.edges[j]
                for f,u in ((0.,edge.u),(1.,edge.v)):
                    if f==t: continue
                    q=graph.vectors[u]
                    endpoint_chord=sum((v-x)**2 for v,x in zip((vx,vy,vz),q))
                    if endpoint_chord<best_chord or (endpoint_chord==best_chord and (best_tie is None or tie<best_tie)):
                        d=2*R*asin(min(1.,sqrt(endpoint_chord)/2))
                        if connector_permitted(graph,p,j,f,d):
                            best_chord,best_tie,best=endpoint_chord,tie,(j,f)
    if best is None:
        if rejected_connector:
            raise ValueError('No accessible snap: candidate connectors cross mapped obstacles')
        raise ValueError('No accessible road within configured snap radius' if max_distance is not None else 'No accessible road in downloaded graph')
    answer = (*best, 2*R*asin(min(1.,sqrt(best_chord)/2)))
    # The graph is immutable in use; bound memo size to avoid tracking
    # unlimited GPS history. Repeated scenarios hit these same entries.
    if not indexed:
        return answer
    if len(graph.snap_cache) >= 256:
        graph.snap_cache.pop(next(iter(graph.snap_cache)))
    graph.snap_cache[p] = answer
    return answer


def snap(graph,points,max_snap,trace=True,*,choices=None):
    debug=trace and _LOGGER.isEnabledFor(logging.DEBUG)
    log=_LOGGER.debug if debug else lambda *args: None
    virtual={}
    nodes=ChainMap(virtual,graph.nodes)
    splits={}
    starts=[]
    offsets=[]
    next_id=graph.next_virtual_id
    log("SNAP begin: points=%r nodes=%d edges=%d limit=%s",points,len(graph.nodes),len(graph.edges),max_snap)
    if choices is not None and len(choices) != len(points):
        raise ValueError("Snap choice count mismatch")
    for i,p in enumerate(points,1):
        started=time.monotonic()
        try:
            j,t,offset=nearest(graph,p,max_distance=max_snap) if choices is None else choices[i-1]
        except ValueError as exc:
            raise SnapError(i-1, str(exc)) from exc
        if type(j) is not int or not 0 <= j < len(graph.edges) or not isfinite(t) or not 0 <= t <= 1 or not isfinite(offset) or offset < 0:
            raise SnapError(i-1, 'Invalid snap candidate')
        e=graph.edges[j]
        if choices is not None:
            actual=distance(p,interpolate(graph.nodes[e.u],graph.nodes[e.v],t))
            if abs(offset-actual)>.05:
                raise SnapError(i-1, 'Snap candidate connector distance mismatch')
            offset=actual
        if debug:
            log("SNAP source=%d point=%r edge=%d (%s -> %s) fraction=%.8f snapped=%r offset_m=%.3f directions=%s/%s elapsed=%.3fs",i,p,j,e.u,e.v,t,interpolate(nodes[e.u],nodes[e.v],t),offset,e.forward,e.backward,time.monotonic()-started)
        if not connector_permitted(graph,p,j,t,offset):
            raise SnapError(i-1, 'GPS connector crosses a mapped obstacle')
        if offset>max_snap:
            raise SnapError(i-1, f'GPS position is {offset:.0f} m from a walkable path (limit {max_snap:.0f} m)')
        e=graph.edges[j]
        if t<=1e-9:
            n=e.u
        elif t>=1-1e-9:
            n=e.v
        else:
            arr=splits.setdefault(j,[])
            existing=next((node for at,node in arr if abs(at-t)<1e-9),None)
            if existing is not None:
                n=existing
            else:
                n=next_id
                next_id-=1
                nodes[n]=interpolate(nodes[e.u],nodes[e.v],t)
                arr.append((t,n))
        starts.append(n)
        offsets.append(offset)
        log("SNAP source=%d assigned_node=%s",i,n)
    view=GraphView(graph,virtual,splits)
    log("SNAP complete: split_edges=%d edges=%d starts=%r offsets_m=%r",len(splits),view.edge_count,starts,offsets)
    return view, starts, offsets


def source_speeds(points, speeds):
    """Validate positive constant source speeds in m/s."""
    try:
        values = tuple(speeds)
    except TypeError as exc:
        raise ValueError('Expected explicit source speeds in m/s') from exc
    if len(values) != len(points) or any(type(v) not in (int, float) or not isfinite(v) or v <= 0 for v in values):
        raise ValueError('Expected one finite positive speed per source')
    return values



def travel_speeds(points, speeds):
    """Validate travel speeds; at most one effective stationary anchor."""
    try:
        values = tuple(speeds)
    except TypeError as exc:
        raise ValueError('Expected explicit source speeds in m/s') from exc
    if (len(values) != len(points) or any(type(v) not in (int, float)
            or not isfinite(v) or v < 0 for v in values) or values.count(0) > 1
            or not any(values)):
        raise ValueError('Expected nonnegative speeds and at most one stationary source')
    return values


def reverse_distances(g, target, wanted, cancel=None):
    """Settle requested sources by traversing incoming directed arcs.

    Mutates the caller-owned set of outstanding vertices. Distances are
    physical metres; each mobile source applies its own speed afterwards.
    """
    pending = {target: 0.}
    settled = {}
    heap = [(0., target)]
    incoming = g.reverse_adjacency
    # Use the shared incoming-arc index and only the small split overlay.
    iterations=0
    while heap and wanted:
        iterations+=1
        if iterations&255==0: check_cancelled(cancel)
        d, u = heappop(heap)
        if u in settled or d != pending.get(u):
            continue
        settled[u] = d
        wanted.discard(u)
        for v, length in incoming.get(u, ()):
            nd = d + length
            if v not in settled and nd < pending.get(v, inf):
                pending[v] = nd
                heappush(heap, (nd, v))
    return settled


def solve_zone(graph, points, speeds, max_snap, target_radius, *, alternative=False, start_choices=None, progress=None, boundary_probe=None, cancel=None, capture_route=False, prefer_nearest_target=False, allow_target_recovery=True):
    """Exact finite-domain pedestrian routes to one fixed zone.

    Seed the reversed graph with every admissible destination attachment
    and its final walking distance. Split the graph only once. A nearest
    mobile attachment is sufficient for the ordinary model; the recovery
    pass may admit every local walking attachment, with its actual cost.
    """
    check_cancelled(cancel)
    speeds=travel_speeds(points,speeds)
    anchor=speeds.index(0)
    target=points[anchor]
    mobile=[i for i in range(len(points)) if i!=anchor and tuple(points[i])!=tuple(target)]
    radii=tuple(target_radius if i==anchor else max_snap for i in range(len(points)))
    if progress is not None:
        progress.update(snap_m=radii,anchor=anchor,unreachable=tuple(mobile))
    if not mobile:
        return {'latitude':target[0],'longitude':target[1],'travel_seconds':0.,
                'individual_seconds':[0.]*len(points),'distance_m':0.,'individual_m':[0.]*len(points),
                'snap_m':[0.]*len(points),'settled':0,'snap_domain_m':list(radii),
                'snap_strategy':'zone_target_optimized','zone_target_mixed':True,
                **({'route_geometry':[[] for _ in points]} if capture_route else {})}
    targets=radius_snaps(graph,target,target_radius,directed_endpoints=True,endpoint_edges=range(len(graph.edges)))
    if not targets: raise SnapError(anchor,'No accessible zone target attachment within configured radius')
    all_targets=targets
    if prefer_nearest_target:
        targets=tuple(c for c in targets if c[2]<=targets[0][2]+.01)
    locations=[target]*len(targets)
    options=list(targets)
    start_slots={}
    for i in mobile:
        check_cancelled(cancel)
        try:
            if start_choices and i in start_choices:
                choices=(start_choices[i],)
            else:
                choices=radius_snaps(graph,points[i],max_snap,directed_endpoints=True,endpoint_edges=range(len(graph.edges))) if alternative else (nearest(graph,points[i],max_distance=max_snap),)
        except ValueError as exc:
            raise SnapError(i,str(exc)) from exc
        if not choices: raise SnapError(i,'No accessible walking attachment within configured radius')
        start_slots[i]=range(len(options),len(options)+len(choices))
        locations.extend([points[i]]*len(choices));options.extend(choices)
    view,starts,offsets=snap(graph,locations,max(max_snap,target_radius),trace=False,choices=options)
    seeds={}
    for slot in range(len(targets)):
        node=starts[slot]
        if node not in seeds or offsets[slot]<seeds[node][0]:
            seeds[node]=(offsets[slot],offsets[slot])
    pending={node:v[0] for node,v in seeds.items()}
    end_offsets={node:v[1] for node,v in seeds.items()}
    settled={}
    heap=[]
    for node,d in pending.items(): heappush(heap,(d,node))
    remaining={node:[] for i in mobile for node in (starts[j] for j in start_slots[i])}
    for i,slots in start_slots.items():
        for j in slots: remaining[starts[j]].append((i,offsets[j]))
    minimum_start={i:min(offsets[j] for j in slots) for i,slots in start_slots.items()}
    chosen={}
    incoming=view.reverse_adjacency
    cutoff=inf
    iterations=0
    while heap:
        iterations+=1
        if iterations&255==0: check_cancelled(cancel)
        d,u=heappop(heap)
        if u in settled or d!=pending.get(u): continue
        # The next settled reverse distance is a lower bound for every
        # unvisited start. Stop when no candidate can improve any route.
        if all(i in chosen and d+minimum_start[i]>=chosen[i][0] for i in mobile):
            cutoff=d;break
        settled[u]=d
        for i,offset in remaining.get(u,()):
            cost=d+offset
            if i not in chosen or cost<chosen[i][0]:
                chosen[i]=(cost,offset,end_offsets[u],u)
        for v,length in incoming.get(u,()):
            nd=d+length
            if v not in settled and nd<pending.get(v,inf):
                pending[v]=nd;end_offsets[v]=end_offsets[u]
                heappush(heap,(nd,v))
    missing=tuple(i for i in mobile if i not in chosen)
    if missing and prefer_nearest_target and allow_target_recovery and len(targets)<len(all_targets):
        recovered=solve_zone(graph,points,speeds,max_snap,target_radius,alternative=alternative,
            start_choices=start_choices,progress=progress,boundary_probe=boundary_probe,cancel=cancel,capture_route=capture_route)
        if recovered is not None:
            recovered.update(zone_prefer_nearest_target=True,zone_target_snap_recovered=True)
        return recovered
    if progress is not None:
        progress.update(unreachable=missing,zone_target_candidates=len(targets))
    if boundary_probe is not None:
        # Distances already include the destination connector. Do not add
        # it again when deriving a lower bound at an open map boundary.
        boundary_probe(radii,settled,cutoff,missing)
    if missing: return None
    lengths=[0.]*len(points);actual=[0.]*len(points);final_walk=[0.]*len(points)
    for i,(length,start,end,node) in chosen.items():
        lengths[i]=length;actual[i]=start;actual[anchor]=max(actual[anchor],end);final_walk[i]=end/speeds[i]
    times=[d/v if v else 0. for d,v in zip(lengths,speeds)]
    geometry={}
    if capture_route:
        routes=[[] for _ in points]
        roots={node:cost for node,(cost,_) in seeds.items()}
        for i,(_,_,_,node) in chosen.items():
            network=trace_labels(view,settled,node,roots,reverse=True,cancel=cancel,seed_offsets=end_offsets)
            routes[i]=route_features(points[i],target,network,'foot',fixed=True)
        geometry['route_geometry']=routes
    return {'latitude':target[0],'longitude':target[1],'travel_seconds':max(times),
            **geometry,'individual_seconds':times,'distance_m':max(lengths),'individual_m':lengths,
            'snap_m':actual,'settled':len(settled),'snap_domain_m':list(radii),
            'snap_strategy':'zone_target_optimized','zone_target_mixed':True,
            'zone_target_candidates':len(targets),'zone_target_walk_seconds':final_walk,
            'zone_prefer_nearest_target':prefer_nearest_target,
            'zone_start_alternative':bool(alternative or start_choices),
            'walking_snap_recovered':bool(start_choices)}


def solve_fixed(graph, points, speeds, max_snap=100, trace=True, *, progress=None, snap_choices=None, boundary_probe=None, cancel=None, capture_route=False):
    """Shortest routes to a stationary GPS target using one reverse Dijkstra.

    The target itself never moves to the snapped road. Mobile routes pay
    both off-network connector lengths. The stationary source pays neither.
    Directed arcs are reversed only for the search, not for the actual trip.
    Optional progress receives unreachable effective-source indices and
    snap offsets even if the complete result is infeasible.
    """
    speeds = travel_speeds(points, speeds)
    anchor = speeds.index(0)
    g, starts, offsets = snap(graph, points, max_snap, trace, choices=snap_choices)
    target = starts[anchor]
    # Equal reported locations need no trip, even if both are off the road.
    already_there = {i for i,p in enumerate(points) if tuple(p) == tuple(points[anchor])}
    wanted = {node for i, node in enumerate(starts) if i not in already_there}
    settled = reverse_distances(g, target, wanted, cancel) if cancel is not None else reverse_distances(g, target, wanted)
    if progress is not None:
        progress.update(unreachable=tuple(i for i, node in enumerate(starts)
                                          if i not in already_there and node not in settled),
                        snap_m=tuple(offsets), anchor=anchor)
    if boundary_probe is not None:
        # If outstanding sources remain, reverse search exhausted its heap.
        # Otherwise the last settled distance is a lower bound on every
        # unvisited node (including the empty-wanted case, where it is zero).
        cutoff = inf if wanted else max(settled.values(), default=0.)
        boundary_probe(offsets, settled, cutoff)
    if wanted:
        return None
    lengths = [0. if i in already_there else settled[node] + offsets[i] + offsets[anchor]
               for i, node in enumerate(starts)]
    # All sources share this fixed endpoint, so minimizing each shortest
    # route separately also minimizes their maximum arrival time.
    times = [d / v if v else 0. for d, v in zip(lengths, speeds)]
    lat, lon = points[anchor]
    geometry={}
    if capture_route:
        geometry['route_geometry']=[[] if i in already_there else route_features(points[i],points[anchor],
            trace_labels(g,settled,node,{target:0.},reverse=True,cancel=cancel),'foot',fixed=True)
            for i,node in enumerate(starts)]
    return {'latitude': lat, 'longitude': lon, 'travel_seconds': max(times),**geometry,
            'individual_seconds': times, 'distance_m': max(lengths),
            'individual_m': lengths, 'snap_m': offsets, 'settled': len(settled)}

def fixed_scenario_costs(graph, cases, speeds, max_snap=100, *, cancel=None):
    """Yield fixed-target scenario results in original order.

    For each distinct anchor, split the graph at all queried mobile points
    once. Adding a virtual split cannot change directed reachability or
    shortest-path length (within the existing floating-point snap tolerance).
    A single reverse Dijkstra then answers every scenario for that anchor.
    Build each batch lazily so an unreachable scenario still stops evaluation.
    """
    cases = tuple(cases)
    if not cases:
        return
    speeds = travel_speeds(cases[0], speeds)
    if 0 not in speeds:
        raise ValueError('Fixed scenarios require a stationary source')
    if any(len(q) != len(speeds) for q in cases):
        raise ValueError('Inconsistent fixed scenario source count')
    anchor = speeds.index(0)
    batches = {}
    for q in cases:
        target = tuple(q[anchor])
        batches.setdefault(target, {target: None}).update(
            (tuple(p), None) for i, p in enumerate(q) if i != anchor)
    answers = {}
    for q in cases:
        check_cancelled(cancel)
        target = tuple(q[anchor])
        if target not in answers:
            points = list(batches[target])
            view, starts, offsets = snap(graph, points, max_snap, trace=False)
            wanted = set(starts[1:])
            settled = reverse_distances(view, starts[0], wanted, cancel) if cancel is not None else reverse_distances(view, starts[0], wanted)
            answers[target] = {p: (0. if i == 0 else settled.get(node, inf)
                                   + offsets[i] + offsets[0], offsets[i])
                               for i, (p, node) in enumerate(zip(points, starts))}
        lengths_offsets = [answers[target][tuple(p)] for p in q]
        times = [length/v if v else 0. for (length, _), v in zip(lengths_offsets, speeds)]
        if not all(isfinite(t) for t in times):
            yield None
        else:
            yield {'latitude': target[0], 'longitude': target[1],
                   'travel_seconds': max(times), 'individual_seconds': times,
                   'snap_m': [offset for _, offset in lengths_offsets]}


def edge_times(e, ds, x, speeds):
    """Shortest arrival time at distance x along the directed edge."""
    return [min(d.get(e.u, inf) + x / v if e.forward else inf,
                d.get(e.v, inf) + (e.length - x) / v if e.backward else inf)
            for d, v in zip(ds, speeds)]


def edge_best(e, ds, speeds):
    """Exact continuous minimax in seconds.

    For each assignment of approach directions the objective is the maximum
    of affine arrival-time functions. Its minimum is at an endpoint or an
    intersection of opposite slopes; same-sign intersections cannot be a
    minimum. Min and max commute with the independent finite direction
    assignments in this formulation. Evaluate actual shortest approaches at
    all candidates, including ties; no spatial sampling is used.
    """
    if e.length <= 0:
        return inf, 0.
    speeds = source_speeds(ds, speeds)
    candidates = {0., e.length}
    # Every possible opposing pair is sufficient; no 2**N enumeration.
    if e.forward and e.backward:
        for i, (di, vi) in enumerate(zip(ds, speeds)):
            a = di.get(e.u, inf)
            if not isfinite(a):
                continue
            for j, (dj, vj) in enumerate(zip(ds, speeds)):
                if i == j:
                    continue
                b = dj.get(e.v, inf)
                if isfinite(b):
                    x = (b - a + e.length / vj) / (1 / vi + 1 / vj)
                    if 0 < x < e.length:
                        candidates.add(x)
    best = (inf, 0.)
    best_sum = inf
    for x in sorted(candidates):
        times = edge_times(e, ds, x, speeds)
        cost, total = max(times), sum(times)
        if cost < best[0]-1e-8 or (abs(cost-best[0]) <= 1e-8 and
                (total < best_sum-1e-8 or (abs(total-best_sum) <= 1e-8 and x/e.length < best[1]))):
            best, best_sum = (cost, x/e.length), total
    return best


def resume_walk(graph,view,starts,offsets,speeds,memo,cancel=None):
    """Exact decrease propagation on a proven append-only graph.

    Old labels are exact through a finite common-vertex cutoff. Any newly
    improving path first crosses an added directed edge; seed just those
    relaxations, then propagate decreases through old and new edges. Paths
    outside the old cutoff cannot improve the old feasible vertex witness.
    No reuse if snap splits, speed, directions or geometry changed.
    """
    token=getattr(graph,'_osm_token',None)
    if not memo or token is None: return None
    if not (memo['token'] is token or (getattr(graph,'_osm_append_only',False)
            and getattr(graph,'_osm_parent_token',None) is memo['token'])): return None
    if memo['signature']!=(tuple(starts),tuple(offsets),tuple(speeds),frozenset(view.removed),tuple(view.added)):
        return None
    cutoff=memo['cutoff']
    if not isfinite(cutoff): return None
    ds=[dict(d) for d in memo['distances']]
    heap=[];limit=cutoff+1e-8
    def offer(i,u,d):
        if d<=limit and d<ds[i].get(u,inf):
            ds[i][u]=d;heappush(heap,(d,i,u))
    for j in range(memo['edges'],len(graph.edges)):
        e=graph.edges[j]
        # Signature guarantees no added edge is a new snap split.
        for i,labels in enumerate(ds):
            if e.forward and e.u in labels: offer(i,e.v,labels[e.u]+e.length/speeds[i])
            if e.backward and e.v in labels: offer(i,e.u,labels[e.v]+e.length/speeds[i])
    iterations=0
    while heap:
        iterations+=1
        if iterations&255==0: check_cancelled(cancel)
        d,i,u=heappop(heap)
        if d!=ds[i].get(u): continue
        for v,w in view.adjacency.get(u,()): offer(i,v,d+w/speeds[i])
    return ds,cutoff


def solve(graph, points, max_snap=100, preferred=None, preference_extra_seconds=0., evaluate_preferred=False, trace=True, *, speeds, fixed_progress=None, snap_choices=None, boundary_probe=None, search_memo=None, cancel=None, capture_route=False):
    """Exact minimum of the maximum source arrival time, in seconds.

    Each source has a constant speed in m/s across the shared graph,
    including the initial connector. Lengths stay in metres for geometry.
    All effective starts participate in minimax routing.
    The previous point is an optional extra split, not another source.
    """
    check_cancelled(cancel)
    if len(points) < 2:
        raise ValueError("Expected at least two effective starts")
    speeds = travel_speeds(points, speeds)
    if 0 in speeds:
        return solve_fixed(graph, points, speeds, max_snap, trace, progress=fixed_progress, snap_choices=snap_choices, boundary_probe=boundary_probe,cancel=cancel,capture_route=capture_route)
    debug=trace and _LOGGER.isEnabledFor(logging.DEBUG)
    log=_LOGGER.debug if debug else lambda *args: None
    started=time.monotonic()
    log("SOLVE begin speeds_mps=%r", speeds)
    preferred_node=None
    preferred_choice=None
    if preferred is not None and graph.edges:
        try:
            preferred_choice=nearest(graph,preferred,max_distance=min(.05,max_snap))
        except ValueError:
            log('PREFERENCE old point no longer on accessible network')
    if preferred_choice is not None:
        try:
            g,starts,offsets=snap(graph,[*points,preferred],max_snap,trace,
                                  choices=(*snap_choices,preferred_choice) if snap_choices is not None else None)
            preferred_node=starts.pop()
            offsets.pop()
            log('PREFERENCE candidate on network: node=%s offset_m=%.6f',preferred_node,preferred_choice[2])
        except SnapError as exc:
            # A preference is optional and may never invalidate real starts.
            if exc.index!=len(points): raise
            g,starts,offsets=snap(graph,points,max_snap,trace,choices=snap_choices)
    else:
        g,starts,offsets=snap(graph,points,max_snap,trace,choices=snap_choices)
    adj=g.adjacency
    if debug:
        log("SOLVE adjacency ready: nodes=%d directed_arcs=%d",len(g.nodes),sum(map(len,adj.values())))
    initial_times = [o / v for o, v in zip(offsets, speeds)]
    pending=[{s:o} for s,o in zip(starts,initial_times)]
    ds=[{} for _ in starts]
    counts={}
    heap=[]
    for i,(s,o) in enumerate(zip(starts,initial_times)):
        heappush(heap,(o,i,s))
    best=inf
    point=None
    meeting_node=None
    meeting_edge=None
    times=None
    best_sum=inf
    popped=0
    settled=0
    improvements=0
    stop="heap exhausted"
    log("DIJKSTRA begin: starts=%r offsets_m=%r",starts,offsets)
    preferred_possible=preferred_node is not None
    preferred_remaining=len(starts) if preferred_possible else 0
    preference_extra=max(0.,preference_extra_seconds)
    def search_limit():
        needs_preferred=preferred_possible and preferred_remaining>0
        if needs_preferred and evaluate_preferred:
            return inf
        return best+(preference_extra if needs_preferred else 0.)+1e-8
    limit=search_limit()
    reusable=search_memo is not None and preferred is None and snap_choices is None and not evaluate_preferred
    resumed=resume_walk(graph,g,starts,offsets,speeds,search_memo,cancel) if reusable else None
    proof_cutoff=None
    if resumed is not None:
        ds,proof_cutoff=resumed
        # Re-evaluate the vertex objective using exact labels. The old
        # witness remains feasible, but new edges can improve any source.
        common=[(max(di[u] for di in ds),u) for u in min(ds,key=len)
                if all(u in di for di in ds)]
        for d,u in sorted(common):
            if d>best+1e-8: break
            t=[di[u] for di in ds];total=sum(t)
            if d<best-1e-8 or (abs(d-best)<=1e-8 and (total<best_sum-1e-8 or (abs(total-best_sum)<=1e-8 and (point is None or g.nodes[u]<point)))):
                best=d;point=g.nodes[u];times=t;best_sum=total;meeting_node=u
        stop='incremental exact labels'
    else:
        while heap:
            if popped&255==0: check_cancelled(cancel)
            d,i,u=heappop(heap)
            popped+=1
            if d>limit:
                stop="upper bound reached"
                break
            if u in ds[i] or d!=pending[i].get(u):
                continue
            ds[i][u]=d
            if preferred_possible and u==preferred_node:
                preferred_remaining-=1
                limit=search_limit()
            counts[u]=counts.get(u,0)+1
            settled+=1
            if debug and settled%10000==0:
                log("DIJKSTRA progress: settled=%d by_person=%r heap=%d time_s=%.2f upper_bound_s=%s elapsed=%.3fs",settled,list(map(len,ds)),len(heap),d,best,time.monotonic()-started)
            if counts[u]==len(starts):
                t=[di[u] for di in ds]
                total=sum(t)
                if d<best-1e-8 or (abs(d-best)<=1e-8 and (total<best_sum-1e-8 or (abs(total-best_sum)<=1e-8 and (point is None or g.nodes[u]<point)))):
                    best=d
                    point=g.nodes[u]
                    meeting_node=u
                    times=t
                    best_sum=total
                    limit=search_limit()
                    improvements+=1
                    if improvements<=10 or improvements%1000==0:
                        log("DIJKSTRA common vertex: node=%s point=%r cost_s=%.3f times=%r improvements=%d",u,point,best,t,improvements)
            for v,w in adj.get(u,()):
                nd=d+w/speeds[i]
                if v not in ds[i] and nd<=limit and nd<pending[i].get(v,inf):
                    pending[i][v]=nd
                    heappush(heap,(nd,i,v))
            # With full preferred evaluation enabled the exhausted source has
            # no remaining reachable vertices; continuing to infinity is futile.
            if evaluate_preferred and preferred_possible and preferred_node not in ds[i] and len(pending[i])==len(ds[i]):
                preferred_possible=False
                limit=search_limit()
    if reusable:
        search_memo.clear()
        if getattr(graph,'_osm_token',None) is not None and isfinite(best) and sum(map(len,ds))<=250_000:
            search_memo.update(token=graph._osm_token,edges=len(graph.edges),
                               signature=(tuple(starts),tuple(offsets),tuple(speeds),frozenset(g.removed),tuple(g.added)),
                               cutoff=best if proof_cutoff is None else proof_cutoff,distances=ds,
                               reused=resumed is not None)
    # A feasible interior point requires an already settled endpoint for every
    # source if its cost is <= the first common vertex's upper bound.
    if debug:
        log("DIJKSTRA complete: stop=%s popped=%d settled=%r remaining_heap=%d best_vertex_s=%s elapsed=%.3fs",stop,popped,list(map(len,ds)),len(heap),best,time.monotonic()-started)
    # A finite common-vertex upper bound may have pruned insertions even
    # if the heap is empty. Every unvisited distance is at least that bound.
    # Without a common vertex no pruning occurred, even if an interior-edge
    # optimum will subsequently be found. Keep this cutoff before edge opt.
    if boundary_probe is not None:
        boundary_probe(offsets, ds, best if proof_cutoff is None else proof_cutoff)
    eligible=0
    feasible=0
    edge_updates=0
    log("EDGE optimization begin: edges=%d",g.edge_count)
    for iteration,e in enumerate(g.eligible_edges(ds)):
        if iteration&255==0: check_cancelled(cancel)
        if not all((e.forward and e.u in d) or (e.backward and e.v in d) for d in ds):
            continue
        eligible+=1
        if eligible%10000==0:
            log("EDGE progress: eligible=%d feasible=%d best_s=%s",eligible,feasible,best)
        cost,t=edge_best(e,ds,speeds)
        if not isfinite(cost) or cost>best+1e-8:
            continue
        feasible+=1
        x=t*e.length
        ts=edge_times(e,ds,x,speeds)
        total=sum(ts)
        candidate_point=interpolate(g.nodes[e.u],g.nodes[e.v],t)
        if cost<best-1e-8 or (abs(cost-best)<=1e-8 and (total<best_sum-1e-8 or (abs(total-best_sum)<=1e-8 and (point is None or candidate_point<point)))):
            best=cost
            best_sum=total
            point=candidate_point
            meeting_edge=(e,x)
            meeting_node=None
            times=ts
            edge_updates+=1
            if edge_updates<=10 or edge_updates%1000==0:
                log("EDGE improvement: %s -> %s fraction=%.8f point=%r cost_s=%.3f times=%r",e.u,e.v,t,point,best,ts)
    log("EDGE complete: eligible=%d feasible=%d improvements=%d",eligible,feasible,edge_updates)
    log("SOLVE complete: point=%r best_s=%s times=%r elapsed=%.3fs",point,best,times,time.monotonic()-started)
    if point is None:
        return None
    distances = [t * v for t, v in zip(times, speeds)]
    result={'latitude':point[0],'longitude':point[1], 'travel_seconds':best,
            'individual_seconds':times, 'distance_m':max(distances),
            'individual_m':distances,'snap_m':offsets,'settled':sum(map(len,ds))}
    def routes_to(node, edge, destination):
        routes=[]
        for i,(start,v,labels) in enumerate(zip(starts,speeds,ds)):
            end=node
            if edge is not None:
                e,x=edge
                left=labels.get(e.u,inf)+x/v if e.forward else inf
                right=labels.get(e.v,inf)+(e.length-x)/v if e.backward else inf
                end=e.u if left<=right else e.v
            network=trace_labels(g,labels,end,{start:initial_times[i]},speed=v,cancel=cancel)
            if network is not None and edge is not None:
                network.append(destination)
            routes.append(route_features(points[i],destination,network,'foot'))
        return routes
    if capture_route:
        result['route_geometry']=routes_to(meeting_node,meeting_edge,point)
    if preferred_node is not None and all(preferred_node in di for di in ds):
        pt=g.nodes[preferred_node]
        ts=[di[preferred_node] for di in ds]
        distances = [t * v for t, v in zip(ts, speeds)]
        result['preferred']={'latitude':pt[0],'longitude':pt[1], 'travel_seconds':max(ts),
                             'individual_seconds':ts, 'distance_m':max(distances),'individual_m':distances}
        if capture_route:
            result['preferred']['route_geometry']=routes_to(preferred_node,None,pt)
        log('PREFERENCE evaluated: %r',{k:v for k,v in result['preferred'].items() if k!='route_geometry'})
    return result
