"""Static, directed car profile and mixed-mode time routing.

The car-enabled meeting domain is existing shared OSM vertices and
continuous segments on local streets eligible for stopping, not arbitrary
points on motorway carriageways.
This is a static model, not a parking/traffic/legal navigation guarantee.
Paths carry base edge indices, directions and fractions for future traffic.
"""
from dataclasses import dataclass
from collections import defaultdict
from functools import cached_property
from heapq import heappush, heappop
from math import inf, isfinite
from types import MappingProxyType
import re

from .routing import Graph, Edge, ALLOW, distance, nearest, radius_snaps, SnapError, interpolate, connector_permitted
from .search import SAFETY_M
from .cancellation import check_cancelled
from .route_geometry import route_features

CAR_CAP_KMH = 160.
CONNECTOR_KMH = 5.
ROAD_SPEED = {'motorway':120, 'motorway_link':60, 'trunk':100, 'trunk_link':60,
              'primary':80,'primary_link':50,'secondary':70,'secondary_link':45,
              'tertiary':60,'tertiary_link':40,'unclassified':50,'residential':30,
              'living_street':10,'service':15,'road':30,'track':15}
STOP_ROADS = {'residential','living_street','service','unclassified','tertiary','road'}


def access(tags, direction=None):
    for k in ('motorcar','motor_vehicle','vehicle','access'):
        if direction and f'{k}:{direction}' in tags:
            return tags[f'{k}:{direction}'] in ALLOW
        if k in tags:
            return tags[k] in ALLOW
    return True


def car_allowed(tags):
    from .connector import LINE_BARRIERS
    kind=tags.get('highway')
    if tags.get('barrier') in LINE_BARRIERS: return False
    return (kind in ROAD_SPEED and tags.get('area') != 'yes' and tags.get('indoor') != 'yes'
            and (kind!='track' or any(tags.get(k) in ALLOW for k in ('motorcar','motor_vehicle','vehicle')))
            and (tags.get('service') not in ('driveway','emergency_access') or any(tags.get(k) in ALLOW for k in ('motorcar','motor_vehicle','vehicle','access')))
            and not any(k.endswith(':conditional') and k.split(':')[0] in ('access','vehicle','motor_vehicle','motorcar','oneway') for k in tags)
            and (access(tags,'forward') or access(tags,'backward')))


def car_blocked(tags):
    if not access(tags) or any(k.endswith(':conditional') and k.split(':')[0] in ('access','vehicle','motor_vehicle','motorcar') for k in tags): return True
    barrier=tags.get('barrier')
    if barrier in {'wall','fence','hedge','retaining_wall','jersey_barrier','guard_rail','city_wall','ditch'}: return True
    if barrier in {'block','bollard','cycle_barrier','bus_trap','stile','turnstile','height_restrictor'}:
        return not any(tags.get(k) in ALLOW for k in ('motorcar','motor_vehicle','vehicle'))
    if barrier in {'gate','lift_gate','swing_gate','chain'}:
        return tags.get('locked')=='yes' or not any(tags.get(k) in ALLOW for k in ('motorcar','motor_vehicle','vehicle','access'))
    return bool(barrier and barrier not in {'cattle_grid','toll_booth','border_control','entrance','kerb'})


def speed_kmh(tags, direction):
    default=ROAD_SPEED[tags['highway']]
    value=tags.get('maxspeed:'+direction, tags.get('maxspeed','')).strip().lower()
    match=re.fullmatch(r'(\d+(?:\.\d+)?)\s*(km/h|kph|mph)?',value)
    if match:
        speed=float(match[1])*(1.609344 if match[2]=='mph' else 1.)
        if speed>0: return min(CAR_CAP_KMH,speed)
    if value in ('walk','walking_pace'): return 5.
    if value=='de:urban': return 50.
    if value=='de:rural': return 100.
    if value=='none' and tags['highway']=='motorway': return default
    return default


def traffic_speed_cap_kmh(tags,direction):
    """Bound traffic speeds by the OSM reference model.

    Missing maxspeed does not license a 160 km/h optimistic shortcut.
    The reference is a modeled ceiling, not a claim about traffic law.
    Preserve the explicit unrestricted-motorway exception only.
    """
    base=speed_kmh(tags,direction)
    value=tags.get('maxspeed:'+direction,tags.get('maxspeed','')).strip().lower()
    if any(k.startswith('maxspeed') and k.endswith(':conditional') for k in tags):
        return base
    if value=='none' and tags['highway']=='motorway':return CAR_CAP_KMH
    return base


def directions(tags):
    direction=tags.get('oneway:motorcar',tags.get('oneway:motor_vehicle',tags.get('oneway:vehicle',tags.get('oneway',
                  'yes' if tags.get('junction')=='roundabout' or tags.get('highway') in ('motorway','motorway_link') else 'no'))))
    if direction not in ('yes','1','true','no','0','false','-1'): return False,False
    return direction!='-1' and access(tags,'forward'), direction not in ('yes','1','true') and access(tags,'backward')


def gps_road_allowed(tags):
    """Public driving position, not a private driveway or parking aisle."""
    return (tags.get('service') not in ('driveway','parking_aisle','emergency_access','drive-through')
            and not any(tags.get(k)=='private' for key in ('motorcar','motor_vehicle','vehicle','access')
                        for k in (key,key+':forward',key+':backward')))


def stop_allowed(tags):
    return (tags.get('highway') in STOP_ROADS and tags.get('motorroad')!='yes'
            and not any(('parking' in k or 'stopping' in k) and v in ('no_stopping','no','none') for k,v in tags.items())
            and tags.get('service') not in ('driveway','emergency_access') and tags.get('junction') not in ('roundabout','circular'))


@dataclass(frozen=True,slots=True)
class Arc:
    edge: int
    forward: bool
    u: int
    v: int
    length: float
    base_time_s: float  # seconds at the profile reference speed
    way: int = 0
    road: str = ""
    # None preserves the supplied static ceiling for abstract/synthetic
    # profiles. OSM driving arcs always carry an explicit modeled cap.
    traffic_cap_kmh: float | None = None

    @property
    def traffic_floor_s(self):
        if self.traffic_cap_kmh is None:return self.base_time_s
        return min(self.base_time_s,self.length*3.6/self.traffic_cap_kmh)


@dataclass
class Profile:
    graph: Graph
    arcs: tuple
    stops: frozenset
    rules: dict
    unsupported: int = 0
    target_edges: frozenset | None = None
    gps_edges: frozenset | None = None

    @cached_property
    def speedup_floor_times(self):
        # Only arcs on which actual absolute observations could improve
        # the reference speed. Immutable for this profile generation.
        return MappingProxyType({(a.edge,a.forward):a.traffic_floor_s for a in self.arcs
                                 if a.traffic_floor_s<a.base_time_s*(1.-1e-12)})

    @cached_property
    def gps_component_state(self):
        return build_gps_components(self)

    @cached_property
    def gps_components(self):
        """Weak public-road components ranked by exact total road length."""
        components,_,lengths=self.gps_component_state
        return components,max(lengths,key=lambda k:(lengths[k],-k),default=None)

    @cached_property
    def adjacency(self):
        out=defaultdict(list)
        for a in self.arcs: out[a.u].append(a)
        return out

    @cached_property
    def incoming(self):
        out=defaultdict(list)
        for a in self.arcs: out[a.v].append(a)
        return out

    @cached_property
    def by_edge(self):
        out=defaultdict(list)
        for a in self.arcs: out[a.edge].append(a)
        return out

    @cached_property
    def arc_by_key(self):
        return MappingProxyType({(a.edge,a.forward):a for a in self.arcs})

    @cached_property
    def base_times(self):
        return MappingProxyType({key:a.base_time_s for key,a in self.arc_by_key.items()})

    @cached_property
    def meeting_segments(self):
        out=defaultdict(list)
        for j,e in enumerate(self.graph.edges):
            if e.u in self.stops and e.v in self.stops and (self.target_edges is None or j in self.target_edges):
                out[tuple(sorted((e.u,e.v)))].append(j)
        return out

    def path_tiles(self, path, zoom):
        """XYZ tiles intersecting the actual road portions of a path."""
        from .tile_grid import segment_xyz_tiles
        out=set()
        for j,forward,start,end in path:
            e=self.graph.edges[j]
            if start==end: continue
            a,b=self.graph.nodes[e.u],self.graph.nodes[e.v]
            out.update(segment_xyz_tiles(interpolate(a,b,start),interpolate(a,b,end),zoom))
        return frozenset(out)

    def state(self,node,way=0,prior=0):
        return (node,way,prior) if node in self.rules else (node,0,0)

    def allowed(self,state,arc):
        node,way,prior=state
        if not way: return True
        for from_way,to_way,kind in self.rules.get(node,()):
            if way!=from_way: continue
            matches=arc.way==to_way
            if kind in ('no_u_turn','only_u_turn') and from_way==to_way:
                matches=matches and arc.v==prior
            if kind in ('no_straight_on','only_straight_on') and from_way==to_way:
                matches=matches and arc.v!=prior
            if kind.startswith('only_') and not matches: return False
            if kind.startswith('no_') and matches: return False
        return True


def build_gps_components(profile, previous=None, start=0, cancel=None):
    """Append-only union-find; old generations are never mutated.

    Store lengths as exact binary integers so merging components in a new
    generation produces the same ranking as a cold build, independent of
    floating-point addition order. Root ties use the deterministic edge order.
    """
    if previous is None:
        parent={};size={};lengths={}
    else:
        components,old_size,old_lengths=previous
        parent=dict(components);size=dict(old_size);lengths=dict(old_lengths)
    def find(n):
        while parent[n]!=n:
            parent[n]=parent[parent[n]]
            n=parent[n]
        return n
    eligible=profile.gps_edges
    for j in range(start,len(profile.graph.edges)):
        if j&255==0: check_cancelled(cancel)
        if eligible is not None and j not in eligible: continue
        e=profile.graph.edges[j]
        for n in (e.u,e.v):
            if n not in parent: parent[n]=n;size[n]=1;lengths[n]=0
        a,b=find(e.u),find(e.v)
        if a!=b:
            if (size[a],-a)<(size[b],-b): a,b=b,a
            parent[b]=a;size[a]+=size.pop(b);lengths[a]+=lengths.pop(b)
        numerator,denominator=e.length.as_integer_ratio()
        lengths[a]+=numerator<<(1074-(denominator.bit_length()-1))
    for i,n in enumerate(parent):
        if i&8191==0: check_cancelled(cancel)
        parent[n]=find(n)
    check_cancelled(cancel)
    return parent,size,lengths


def reuse_profile_indexes(profile, previous, edge_count, arc_count):
    """Share immutable arc lists for unchanged keys; copy changed lists."""
    for name, key in (('adjacency',lambda a:a.u),('incoming',lambda a:a.v),('by_edge',lambda a:a.edge)):
        if name not in previous.__dict__: continue
        index=defaultdict(list,getattr(previous,name))
        changed=defaultdict(list)
        for arc in profile.arcs[arc_count:]: changed[key(arc)].append(arc)
        for k,values in changed.items(): index[k]=index.get(k,[])+values
        profile.__dict__[name]=index
    if 'meeting_segments' in previous.__dict__:
        index=defaultdict(list,previous.meeting_segments)
        changed=defaultdict(list)
        for j in range(edge_count,len(profile.graph.edges)):
            e=profile.graph.edges[j]
            if e.u in profile.stops and e.v in profile.stops and (profile.target_edges is None or j in profile.target_edges):
                changed[tuple(sorted((e.u,e.v)))].append(j)
        for k,values in changed.items(): index[k]=index.get(k,[])+values
        profile.__dict__['meeting_segments']=index


def walking_profile(graph, previous=None):
    delta=previous is not None and len(graph.edges)>=len(previous.graph.edges) and graph.edges[:len(previous.graph.edges)]==previous.graph.edges
    start=len(previous.graph.edges) if delta else 0
    arcs=list(previous.arcs) if delta else []
    for j in range(start,len(graph.edges)):
        e=graph.edges[j]
        if e.forward: arcs.append(Arc(j,True,e.u,e.v,e.length,e.length/(CONNECTOR_KMH/3.6)))
        if e.backward: arcs.append(Arc(j,False,e.v,e.u,e.length,e.length/(CONNECTOR_KMH/3.6)))
    profile=Profile(graph,tuple(arcs),frozenset(n for n in graph.nodes if n>=0),{})
    if delta: reuse_profile_indexes(profile,previous,start,len(previous.arcs))
    return profile


def driving_profile(raw, previous=None, incremental=False, *, shared_state=None, cancel=None):
    check_cancelled(cancel)
    nodes={e['id']:(e['lat'],e['lon']) for e in raw['elements'] if e['type']=='node'}
    blocked={e['id'] for e in raw['elements'] if e['type']=='node' and car_blocked(e.get('tags',{}))}
    rules=defaultdict(list); excluded=set(); unsupported=0
    for i,el in enumerate(raw['elements']):
        if i&255==0: check_cancelled(cancel)
        if el['type']!='relation': continue
        t=el.get('tags',{}); members=el.get('members',[])
        if t.get('type') not in ('restriction','restriction:motorcar','restriction:motor_vehicle','restriction:vehicle') or any(x.strip() in ('motorcar','motor_vehicle','vehicle') for x in t.get('except','').split(';')): continue
        kind=t.get('restriction:motorcar',t.get('restriction:motor_vehicle',t.get('restriction:vehicle',t.get('restriction',''))))
        if not kind and not any(k in t for k in ('restriction:conditional','restriction:motorcar:conditional','restriction:motor_vehicle:conditional','restriction:vehicle:conditional')):
            continue  # e.g. bicycle-only restrictions are irrelevant to cars
        fr=[m['ref'] for m in members if m['role']=='from' and m['type']=='way']
        to=[m['ref'] for m in members if m['role']=='to' and m['type']=='way']
        via=[m['ref'] for m in members if m['role']=='via' and m['type']=='node']
        via_ways=[m['ref'] for m in members if m['role']=='via' and m['type']=='way']
        if len(via)==1 and not via_ways and fr and to and (len(to)==1 or kind.startswith('no_')) and kind.startswith(('no_','only_')) and not any('conditional' in k for k in t):
            for f in fr:
                for a in to: rules[via[0]].append((f,a,kind))
        else:
            # Unsupported via-way/conditional restrictions: conservative
            # exclusion, rather than allowing a potentially prohibited turn.
            excluded.update(via_ways or fr or to)
            if not (via_ways or fr or to) and via:
                excluded.update(w['id'] for w in raw['elements'] if w['type']=='way' and any(v in w['nodes'] for v in via))
            unsupported+=1
    # The coordinator supplies the walking graph's exact raw indexes built
    # from this same immutable raw snapshot; standalone callers build their own.
    all_ways=shared_state[1] if shared_state is not None else [el for el in raw['elements'] if el['type']=='way']
    node_records=shared_state[0] if shared_state is not None else ({el['id']:el for el in raw['elements'] if el['type']=='node'} if incremental else {})
    state=getattr(previous,'_osm_build_state',None) if incremental else None
    edges=[]; arcs=[]; stops=set(); used=set(); eligible=set(); gps_eligible=set()
    delta=False; start=0; arc_start=0
    if state is not None:
        old_nodes,old_ways,old_excluded,complete=state
        # New restrictions may change turn state and are always rebuilt.
        # If they change which old ways are excluded, old arcs are invalid.
        if (complete and len(all_ways)>=len(old_ways) and all_ways[:len(old_ways)]==old_ways
                and all(node_records.get(k)==v for k,v in old_nodes.items())
                and all((w['id'] in excluded)==(w['id'] in old_excluded) for w in old_ways)):
            delta=True; start=len(previous.graph.edges); arc_start=len(previous.arcs)
            edges=list(previous.graph.edges); arcs=list(previous.arcs)
            stops=set(previous.stops); used=set(previous.graph.nodes); eligible=set(previous.target_edges)
            gps_eligible=set(previous.gps_edges)
    complete=True
    for el in all_ways[len(state[1]) if delta else 0:]:
        check_cancelled(cancel)
        if el['id'] in excluded: continue
        t=el.get('tags',{})
        if not car_allowed(t): continue
        f,b=directions(t)
        if not (f or b): continue
        forward_cost=3.6/speed_kmh(t,'forward') if f else 0.
        backward_cost=3.6/speed_kmh(t,'backward') if b else 0.
        forward_cap=traffic_speed_cap_kmh(t,'forward') if f else None
        backward_cap=traffic_speed_cap_kmh(t,'backward') if b else None
        can_stop=stop_allowed(t)
        can_gps=gps_road_allowed(t)
        for i,(u,v) in enumerate(zip(el['nodes'],el['nodes'][1:])):
            if i&255==0: check_cancelled(cancel)
            if u not in nodes or v not in nodes:
                complete=False; continue
            if u==v or u in blocked or v in blocked: continue
            length=distance(nodes[u],nodes[v])
            if length<=1e-5: continue
            j=len(edges); edges.append(Edge(u,v,length,f,b)); used.update((u,v))
            if f: arcs.append(Arc(j,True,u,v,length,length*forward_cost,el['id'],t['highway'],forward_cap))
            if b: arcs.append(Arc(j,False,v,u,length,length*backward_cost,el['id'],t['highway'],backward_cap))
            if can_stop: stops.update((u,v)); eligible.add(j)
            if can_gps: gps_eligible.add(j)
    profile=Profile(Graph({n:nodes[n] for n in used},edges),tuple(arcs),frozenset(stops),dict(rules),unsupported)
    # Only eligible local segments may be used for stationary target access.
    from .connector import ConnectorGuard
    profile.graph.connector_guard=ConnectorGuard(raw,'car',coords=nodes,
        previous=getattr(previous.graph,'connector_guard',None) if delta else None,
        old_nodes=old_nodes if delta else None,new_ways=all_ways[len(old_ways):] if delta else None,cancel=cancel)
    profile.target_edges=frozenset(eligible)
    profile.gps_edges=frozenset(gps_eligible)
    if incremental:
        profile._osm_build_state=(node_records,all_ways,frozenset(excluded),complete)
    if delta:
        profile.graph.reuse_geometry(previous.graph)
        reuse_profile_indexes(profile,previous,start,arc_start)
        profile._incremental=True
        if 'gps_component_state' in previous.__dict__:
            profile.gps_component_state=build_gps_components(profile,previous.gps_component_state,start,cancel)
    check_cancelled(cancel)
    return profile


def open_at(segments, fraction):
    """A point is accessible on a finite adjacent piece, including its end.

    A closure boundary can be reached from the open side but not crossed.
    """
    return any(isfinite(rate) and lo-1e-9<=fraction<=hi+1e-9 for lo,hi,rate in segments)


def position_allowed(profile,times,piece_map):
    def permitted(j,f):
        return any(open_at(piece_map.get((a.edge,a.forward),((0.,1.,times.get((a.edge,a.forward),a.base_time_s)),)),f)
                   for a in profile.by_edge[j])
    # A closure may place the closest admissible snap inside an OSM edge,
    # not at either OSM node. Retain open interval boundaries for radius queries.
    def boundaries(j):
        return {f for a in profile.by_edge[j]
                for lo,hi,rate in piece_map.get((j,a.forward), ())
                if isfinite(rate) for f in (lo,hi) if 0.<f<1.}
    permitted.boundaries=boundaries
    return permitted


def choices(profile,p,radius,all_snaps=False,target=False,edge_allowed=None,endpoint_edges=(),position_filter=None,extra_fractions=None):
    if not all_snaps and not target and edge_allowed is None and position_filter is None:
        j,t,d=nearest(profile.graph,p,max_distance=radius)
        return [(j,t,d)] if d<=radius else []
    found=radius_snaps(profile.graph,p,radius,directed_endpoints=all_snaps or bool(endpoint_edges),endpoint_edges=endpoint_edges,
                       extra_fractions=extra_fractions or getattr(position_filter,"boundaries",None))
    if target and getattr(profile,'target_edges',None) is not None:
        found=[c for c in found if c[0] in profile.target_edges]
    if edge_allowed is not None:
        found=[c for c in found if edge_allowed(c[0])]
    if position_filter is not None:
        found=[c for c in found if position_filter(c[0],c[1])]
    return found if all_snaps else found[:1]


def strict_gps_choices(profile,p,radius,diagnostics=None,*,comparison_radius=None):
    """Choose the nearest projection of the longest discovered local network.

    Examine eligible public projections in increasing distance order.
    A farther component replaces the current one only if its exact
    connected road length is greater. Unrelated remote components with
    no projection inside the bounded comparison radius cannot win.
    No route time, target, traffic or provider participates in this choice.

    A normal-radius attempt may return no root when the winning public
    network has its nearest projection in the configured wider radius.
    The existing staged recovery then admits that actual wider GPS root.
    A new loaded graph generation repeats the comparison.
    """
    search_radius=radius if comparison_radius is None else max(radius,comparison_radius)
    components,_,lengths=profile.gps_component_state
    eligible=profile.gps_edges
    found=radius_snaps(profile.graph,p,search_radius,physical_connector=False)
    public=[c for c in found if eligible is None or c[0] in eligible]
    selected=None;winner=None;seen=set()
    for c in public:
        comp=components[profile.graph.edges[c[0]].u]
        if comp in seen:continue
        seen.add(comp)
        if winner is None or lengths[comp]>lengths[winner]:
            selected=c;winner=comp
    competing=seen-{winner}
    active=selected if selected is not None and selected[2]<=radius else None
    if diagnostics is not None:
        diagnostics.update(projected=len(found),public=len(public),excluded=len(found)-len(public),
            outside_main=sum(components[profile.graph.edges[c[0]].u]!=winner for c in public),
            nearest_public_m=public[0][2] if public else None,
            selected_m=active[2] if active else None,competing_components=len(competing),
            open_components=0,frontier_cells=0)
    return ([active] if active is not None else []),competing


def gps_component_frontier(profile,competing,open_nodes,candidates,*,cancel=None):
    """Prioritize open competing networks, without treating rank as proof."""
    if not competing:return False,(),0
    from .graph_bounds import OpenNodeIndex
    components,_,_=profile.gps_component_state
    targets={c.key:c.key for c in candidates if c.key is not None}
    frontier=set();opened=set()
    for i,(node,p) in enumerate(open_nodes):
        if i&255==0:check_cancelled(cancel)
        comp=components.get(node)
        if comp in competing and profile.graph.nodes.get(node)==p:
            opened.add(comp)
            frontier.update(OpenNodeIndex.rank_targets(p,targets))
    return bool(opened),tuple(sorted(frontier)),len(opened)


def departure_positions(profile,j,f):
    """Directed positive-length departure possibilities at an exact snap."""
    e=profile.graph.edges[j]
    if f<=1e-9 or f>=1.-1e-9:
        node=e.u if f<=1e-9 else e.v
        return tuple((a,0. if a.forward else 1.) for a in profile.adjacency.get(node,()))
    return tuple((a,f) for a in profile.by_edge[j])


def touches_departure(lo,hi,f,forward):
    return lo<=f<hi if forward else lo<f<=hi


def blocks_departure_to_endpoint(lo,hi,f,forward):
    """Positive overlap with the entire directed departure, not just its root."""
    return max(lo,f if forward else 0.)<min(hi,1. if forward else f)


def open_gps_recovery_choice(profile,p,radius,position_filter,verified,verified_departure):
    """Nearest confirmed-open public main-network projection, only as a
    caller-authorized uncertainty hypothesis. Never used by normal snapping."""
    roots,_=strict_gps_choices(profile,p,radius)
    if not roots:return None
    components,_,_=profile.gps_component_state
    main=components[profile.graph.edges[roots[0][0]].u]
    for j,f,d in radius_snaps(profile.graph,p,radius,physical_connector=False,
                             extra_fractions=getattr(position_filter,'boundaries',None)):
        if (profile.gps_edges is None or j in profile.gps_edges) and components.get(profile.graph.edges[j].u)==main and position_filter(j,f) and verified(j,f):
            if any(verified_departure(a,t) for a,t in departure_positions(profile,j,f)):
                return j,f,d
    return None


def car_attachment_choices(profile,p,radius,*,target=False,position_filter=None,extra_fractions=None,hint=None):
    """Finite model: safe projections, all endpoints, closure boundaries and
    an optional previously used attachment that is still accessible today."""
    # Cache only the geometry/obstacle domain, never live eligibility.
    # A new Profile owns a new cache. Bound the total candidate footprint.
    memo=profile.__dict__.setdefault('_attachment_geometry',{})
    key=(tuple(p),radius,target)
    cached=memo.pop(key,None)
    if cached is None:
        raw=radius_snaps(profile.graph,p,radius,physical_connector=False)
        base=choices(profile,p,radius,True,target=target,endpoint_edges=profile.by_edge)
        edges=tuple(sorted({j for j,_,_ in raw if not target or profile.target_edges is None or j in profile.target_edges}))
        cached=(tuple(base),edges)
    if len(cached[0])+len(cached[1])<=16384:
        memo[key]=cached
        while len(memo)>32 or sum(len(a)+len(b) for a,b in memo.values())>32768:
            memo.pop(next(iter(memo)))
    base,edges=cached
    prior=defaultdict(set)
    if hint is not None and distance(p,hint)<=radius+.05:
        for j,f,_ in radius_snaps(profile.graph,hint,.05):
            prior[j].add(f)
    def fractions(j):
        return prior[j]|set(extra_fractions(j) if extra_fractions is not None else
                            position_filter.boundaries(j) if hasattr(position_filter,'boundaries') else ())
    found={(j,f):d for j,f,d in base}
    if prior or extra_fractions is not None or hasattr(position_filter,'boundaries'):
        for j in edges:
            e=profile.graph.edges[j]
            for f in fractions(j):
                if (j,f) in found:continue
                q=interpolate(profile.graph.nodes[e.u],profile.graph.nodes[e.v],f)
                d=distance(p,q)
                if d<=radius and connector_permitted(profile.graph,p,j,f,d):found[j,f]=d
    return sorted(((j,f,d) for (j,f),d in found.items() if position_filter is None or position_filter(j,f)),
                  key=lambda v:(v[2],profile.graph.arc(v[0])[4],v[0],v[1]))


def target_attachment_choices(profile,p,radius,*,position_filter=None,extra_fractions=None,hint=None,zone_walking_graph=None,zone_approach_cache=None,cancel=None):
    if zone_walking_graph is None:
        return car_attachment_choices(profile,p,radius,target=True,position_filter=position_filter,extra_fractions=extra_fractions,hint=hint)
    from .zone_approach import get_approach
    approach=get_approach(profile,zone_walking_graph,p,radius,zone_approach_cache,cancel=cancel)
    return approach.choices(position_filter,extra_fractions or getattr(position_filter,'boundaries',None),cancel=cancel)


class CostOverlay:
    """Validated, immutable costs scoped to exactly one car profile.

    External callers can still pass raw mappings; those are validated once
    per call. Internal retries can share this read-only object safely.
    """
    __slots__ = ('profile','times','pieces')

    def __init__(self,profile,car_times=None,car_pieces=None):
        car_times=dict(car_times or {})
        car_pieces={k:tuple(tuple(row) for row in v) for k,v in (car_pieces or {}).items()}
        if car_times:
            known=profile.arc_by_key
            for key,t in car_times.items():
                if key not in known or type(t) not in (int,float) or t<known[key].length*3.6/CAR_CAP_KMH*(1-1e-12) or not (isfinite(t) or t==inf):
                    raise ValueError('Invalid car time overlay')
        for key,segments in car_pieces.items():
            if key not in car_times or not segments or segments[0][0]!=0 or segments[-1][1]!=1:
                raise ValueError('Invalid traffic pieces')
            last=0.; total=0.; arc=known[key]
            for lo,hi,rate in segments:
                if lo!=last or not lo<hi<=1 or not (isfinite(rate) or rate==inf) or rate<arc.length*3.6/CAR_CAP_KMH*(1-1e-12):
                    raise ValueError('Invalid traffic pieces')
                total+=(hi-lo)*rate;last=hi
            if (total==inf)!=(car_times[key]==inf) or (isfinite(total) and abs(total-car_times[key])>1e-7*max(1,total)): raise ValueError('Traffic piece total mismatch')
        object.__setattr__(self,'profile',profile)
        object.__setattr__(self,'times',MappingProxyType(car_times))
        object.__setattr__(self,'pieces',MappingProxyType(car_pieces))

    def __setattr__(self,name,value):
        raise AttributeError('CostOverlay is immutable')


def minimax_fractions(lines):
    """Exact candidate fractions of the maximum of lower arrival envelopes.

    On an elementary domain interval, all active lines have the same
    domain. Their lower hull is computed in descending slope order. Only
    crossings of the resulting per-source hulls can improve the maximum.
    Isolated endpoints remain candidates; the caller evaluates original
    lines there to preserve feasible route witnesses and tie handling.
    """
    all_lines=[line for group in lines for line in group]
    fractions={0.,1.,*(x for line in all_lines for x in line[2:4])}
    if len(all_lines)<16:
        for i,a in enumerate(all_lines):
            for b in all_lines[i+1:]:
                if abs(a[1]-b[1])<1e-12: continue
                x=(b[0]-a[0])/(a[1]-b[1])
                if max(a[2],b[2])<=x<=min(a[3],b[3]): fractions.add(x)
        return fractions
    endpoints=sorted(fractions)
    for left,right in zip(endpoints,endpoints[1:]):
        if left==right: continue
        hulls=[];cuts={left,right}
        for group in lines:
            active={}
            for b,m,lo,hi,*_ in group:
                if lo<=left and hi>=right:
                    active[m]=min(b,active.get(m,inf))
            if not active: break
            hull=[]
            for m,b in sorted(active.items(),reverse=True):
                x=-inf
                while hull:
                    prev_m,prev_b,start=hull[-1]
                    x=(b-prev_b)/(prev_m-m)
                    if x>start: break
                    hull.pop()
                if not hull:x=-inf
                hull.append((m,b,x))
            pieces=[]
            for j,(m,b,lo) in enumerate(hull):
                hi=hull[j+1][2] if j+1<len(hull) else inf
                l,r=max(left,lo),min(right,hi)
                if l<r:
                    pieces.append((l,r,m,b));cuts.update((l,r))
            hulls.append(pieces)
        if len(hulls)!=len(lines): continue
        fractions.update(cuts)
        # Each hull is sorted and covers this open interval. Walk pointers
        # over its breakpoints instead of comparing dominated original lines.
        positions=[0]*len(hulls)
        cuts=sorted(cuts)
        for l,r in zip(cuts,cuts[1:]):
            mid=(l+r)/2;active=[]
            for i,pieces in enumerate(hulls):
                while positions[i]+1<len(pieces) and pieces[positions[i]][1]<=mid:
                    positions[i]+=1
                _,_,m,b=pieces[positions[i]];active.append((m,b))
            for i,(m,b) in enumerate(active):
                for n,c in active[i+1:]:
                    if abs(m-n)<1e-12: continue
                    x=(c-b)/(m-n)
                    if l<=x<=r: fractions.add(x)
    return fractions


def static_target_potential(profile, target, radius, speed, index=None, *, cancel=None, max_nodes=100_000):
    """Truncated static reverse distances, relaxed over turn restrictions.

    Every possible finite-domain target edge contributes BOTH endpoints with
    a conservative air-distance terminal cost. With an open-node index,
    exits to unseen map cells are additional terminal seeds. This makes the
    potential admissible even for the first-attachment geographic proof.
    A truncated Dijkstra gives a common lower bound for all unsettled nodes.
    """
    memo=profile.__dict__.setdefault('_fixed_potential_memo',{})
    key=(tuple(target),radius,speed,id(index),max_nodes)
    cached=memo.get(key)
    if cached is not None and cached[0] is index:return cached[1]
    seeds=set()
    for j,_,_ in radius_snaps(profile.graph,target,radius,physical_connector=False):
        if profile.target_edges is not None and j not in profile.target_edges:continue
        e=profile.graph.edges[j];seeds.update((e.u,e.v))
    nodes=set(seeds)
    if index is not None:nodes.update(u for u,_ in index.nodes if u in profile.graph.nodes)
    pending={u:distance(profile.graph.nodes[u],target)/speed*(1.-1e-10) for u in nodes}
    from heapq import heapify
    queue=[(d,u) for u,d in pending.items()];heapify(queue)
    settled={};floor=0.
    while queue:
        if len(settled)&255==0:check_cancelled(cancel)
        d,u=heappop(queue)
        if u in settled or d!=pending[u]:continue
        if len(settled)>=max_nodes:
            floor=d;break
        settled[u]=d;floor=d
        for a in profile.incoming.get(u,()):
            v=a.u;nd=d+a.base_time_s*(1.-1e-10)
            if v not in settled and nd<pending.get(v,inf):
                pending[v]=nd;heappush(queue,(nd,v))
    value=(settled,floor,frozenset(seeds))
    memo[key]=(index,value)
    while len(memo)>3:memo.pop(next(iter(memo)))
    return value


def solve_profiles(profiles, points, modes, speeds, max_snap, *, index=None, coverage=None, candidates=None, alternative=False, car_times=None, traffic_sources=None, car_pieces=None, fixed_progress=None, preferred=None, preference_extra_seconds=0., snap_options=None, allowed_arcs=None, verified_stop_edges=None, verified_stop_filter=None, optimistic_boundary=False, fixed_astar=True, fixed_two_sided=True, fixed_proof_horizon=0., overlay=None, cancel=None, optimize_car_snaps=False, connector_speeds=None, snap_radii=None, snap_hints=None, car_start_walk=None, recover_car_start=False, optimize_zone_target=False, walking_start_choices=None, capture_route=False, zone_walking_graph=None, zone_approach_cache=None, reverse_potential=True, reverse_potential_index=None, reverse_disconnect_check=True, strict_start_overrides=None, strict_comparison_radii=None):
    """Exact shared local-road minimax on frozen directed profile costs.

    Turn-restricted state is distinct from physical arrival at a candidate.
    Stationary targets remain exact GPS locations via a final snap connector.
    Return (result, small open-node bound metadata). No extra Dijkstra.
    """
    check_cancelled(cancel)
    n=len(points)
    if n<2 or len(modes)!=n or len(speeds)!=n or any(m not in ('car','walking','stationary') for m in modes) or any(type(v) not in (int,float) or not isfinite(v) or v<0 or ((m=='stationary')!=(v==0)) for m,v in zip(modes,speeds)) or speeds.count(0)>1:
        raise ValueError('Invalid mixed routing inputs')
    # Optional immutable cost snapshot for later Traffic provider work.
    # No provider/HTTP calls are made here. Enforce the global speed cap
    # so even supplied costs cannot invalidate geographic lower bounds.
    snap_options=snap_options or {}
    strict_start_overrides=strict_start_overrides or {}
    snap_hints=snap_hints or {}
    radii=tuple(snap_radii) if snap_radii is not None else (max_snap,)*n
    comparison=tuple(strict_comparison_radii) if strict_comparison_radii is not None else radii
    if len(comparison)!=n or any(not isfinite(v) or v<0 for v in comparison):
        raise ValueError('Invalid GPS component comparison radii')
    comparison=tuple(max(a,b) for a,b in zip(radii,comparison))
    foot=tuple(connector_speeds) if connector_speeds is not None else tuple(CONNECTOR_KMH/3.6 if m=='car' else v for m,v in zip(modes,speeds))
    if len(radii)!=n or len(foot)!=n or any(not isfinite(r) or r<0 for r in radii) or any(m=='car' and (not isfinite(v) or not 0<v<=speeds[i]) for i,(m,v) in enumerate(zip(modes,foot))):
        raise ValueError('Invalid snap radius or walking connector speed')
    def optimized(i): return optimize_car_snaps and modes[i]=='car'
    start_walk=tuple(car_start_walk) if car_start_walk is not None else (True,)*n
    if len(start_walk)!=n: raise ValueError('Invalid mixed routing preferences')
    def strict_gps(i): return optimized(i) and not start_walk[i]
    free_radii=tuple(comparison[i] if strict_gps(i) else 0. for i in range(n))
    free_seconds=tuple(r/speeds[i] if r else 0. for i,r in enumerate(free_radii))
    max_free_seconds=max(free_seconds,default=0.)
    def start_connector(i,d):
        return 0. if strict_gps(i) else connector(i,d)
    def start_metres(i,d):
        return 0. if strict_gps(i) else d
    allowed_arcs=None if allowed_arcs is None else frozenset(allowed_arcs)
    # Capture the caller's static model BEFORE normalizing the default
    # traffic source set and constructing the always-present CostOverlay.
    collect_static_recovery=(traffic_sources is None and overlay is None and car_times is None and car_pieces is None)
    traffic_sources=frozenset(range(n) if traffic_sources is None else traffic_sources)
    if overlay is None:
        overlay=CostOverlay(profiles.get('car'),car_times,car_pieces)
    elif (not isinstance(overlay,CostOverlay) or overlay.profile is not profiles.get('car')
          or car_times is not None or car_pieces is not None):
        raise ValueError('Cost overlay belongs to a different profile or conflicts with raw costs')
    car_times,car_pieces=overlay.times,overlay.pieces
    closed_edges=frozenset(j for (j,_),t in car_times.items() if t==inf)
    if any(m=='car' and v<CAR_CAP_KMH/3.6 for m,v in zip(modes,speeds)):
        raise ValueError('Car lower-bound speed must cover the global model cap')
    anchor=speeds.index(0) if 0 in speeds else None
    mobile=[i for i in range(n) if i!=anchor]
    # All full and partial overlay costs were checked against the speed cap.
    # Restrictions and closures only remove paths; the target coordinate
    # remains fixed even if all candidate snaps are allowed.
    astar=bool(fixed_astar and anchor is not None)
    if not isfinite(fixed_proof_horizon) or fixed_proof_horizon<0: raise ValueError('Invalid proof horizon')
    # Consistent geodesic lower bound on remaining time, including the final connector.
    heuristics=[{} for _ in points]
    potentials={}
    car=profiles.get('car')
    monotone=bool(car is not None and all(t>=car.base_times[k]*(1.-1e-12) for k,t in car_times.items())
                  and all(rate>=car.base_times[k]*(1.-1e-12) for k,rows in car_pieces.items() for _,_,rate in rows))
    potential_index=index if reverse_potential_index is None else reverse_potential_index
    def remaining(i,node):
        if not astar: return 0.
        h=heuristics[i].get(node)
        if h is None:
            h=distance(profiles[modes[i]].graph.nodes[node],points[anchor])/speeds[i]*(1.-1e-10)
            if (reverse_potential and monotone and modes[i]=='car' and len(car.graph.edges)>=1000
                    and (car_times or fixed_proof_horizon>0. or car.__dict__.get('_fixed_potential_memo'))):
                if i not in potentials:
                    labels,floor,seeds=static_target_potential(car,points[anchor],radii[anchor],speeds[i],potential_index,cancel=cancel)
                    # Explicit caller-supplied attachments must also lie in
                    # the relaxed target domain. Otherwise use the air bound.
                    potentials[i]=(labels,floor) if set(target_choices.get(i,()))<=seeds else None
                if potentials[i] is not None:
                    labels,floor=potentials[i]
                    h=max(h,labels.get(node,floor))
            heuristics[i][node]=h
        return h
    # Only finish() can tighten a fixed-target horizon. Cache it per source
    # rather than looking up finals and dividing for every popped state.
    horizons=[inf]*n
    def horizon(i): return horizons[i]
    common=set.intersection(*(set(profiles[modes[i]].stops) for i in mobile)) if anchor is None else set()
    shared = (set.intersection(*(set(profiles[modes[i]].meeting_segments) for i in mobile))
              if anchor is None else set())
    # Closed local streets must not create a stopping candidate accessible
    # only from an adjoining motorway. A direction still open suffices.
    stop_filter=None
    if anchor is None and closed_edges and any(m=='car' and i in traffic_sources for i,m in enumerate(modes)):
        car=profiles['car']
        pos_ok=position_allowed(car,car_times,car_pieces)
        open_stop_edges={j for j in (car.target_edges if car.target_edges is not None else car.by_edge)
                         if any(isfinite(rate) for a in car.by_edge[j] for _,_,rate in car_pieces.get((j,a.forward),((0.,1.,car_times.get((j,a.forward),a.base_time_s)),)))}
        common &= {node for j in open_stop_edges for node,f in ((car.graph.edges[j].u,0.),(car.graph.edges[j].v,1.)) if pos_ok(j,f)}
        shared = {key for key in shared if any(j in open_stop_edges for j in car.meeting_segments[key])}
        def stop_filter(u,v,x):
            return any(j in open_stop_edges and pos_ok(j,x if car.graph.edges[j].u==u else 1-x)
                       for j in car.meeting_segments[u,v])
    if anchor is None and verified_stop_edges is not None:
        car=profiles['car']
        common &= {node for j in verified_stop_edges for node,f in ((car.graph.edges[j].u,0.),(car.graph.edges[j].v,1.))
                   if verified_stop_filter is None or verified_stop_filter(j,f)}
        shared = {key for key in shared if any(j in verified_stop_edges for j in car.meeting_segments.get(key,()))}
        if verified_stop_filter is not None:
            prior_stop_filter=stop_filter
            def stop_filter(u,v,x):
                return (prior_stop_filter is None or prior_stop_filter(u,v,x)) and any(
                    j in verified_stop_edges and verified_stop_filter(j,x if car.graph.edges[j].u==u else 1-x)
                    for j in car.meeting_segments[u,v])
    preference_node=None; preference_segment=None; preference_fraction=None
    if anchor is None and preferred is not None and preference_extra_seconds>0:
        # Verify the former point against today's shared stopping domain.
        # No connector from the preferred point is included in travel costs.
        # A tolerance of 5 cm is solely for numerical/geometric roundoff.
        profile=profiles[modes[mobile[0]]]
        options=[]
        for j,f,d in radius_snaps(profile.graph,preferred,.05):
            e=profile.graph.edges[j]; key=tuple(sorted((e.u,e.v)))
            for node in (e.u,e.v):
                if node in common:
                    offset=distance(preferred,profile.graph.nodes[node])
                    if offset<=.05: options.append((offset,0,node,0.))
            if key in shared and 1e-9<f<1-1e-9:
                options.append((d,1,key,f if e.u==key[0] else 1-f))
        if options:
            _,kind,key,f=min(options)
            if kind==0: preference_node=key
            else: preference_segment,preference_fraction=key,f
    extra = max(0.,preference_extra_seconds) if preference_node is not None or preference_segment is not None else 0.
    pending=[{} for _ in points]; settled=[{} for _ in points]; arrivals=[{} for _ in points]
    prev=[{} for _ in points]; lengths=[{} for _ in points]; start_offset=[{} for _ in points]
    heap=[]; target_choices={}; offsets=[0.]*n; best=inf; best_node=None; counts=defaultdict(int)
    finals={}; start_choices={}; snap_edges=[set() for _ in points]; snap_positions=[[] for _ in points]; at_node=[defaultdict(list) for _ in points] if anchor is None else None
    def model_weight(i,a): return (car_times.get((a.edge,a.forward),a.base_time_s) if i in traffic_sources else a.base_time_s) if modes[i]=='car' else a.length/speeds[i]
    def weight(i,a):
        if allowed_arcs is not None and modes[i]=='car' and i in traffic_sources and (a.edge,a.forward) not in allowed_arcs:
            return inf
        return model_weight(i,a)
    def pieces(i,a):
        if allowed_arcs is not None and modes[i]=='car' and i in traffic_sources and (a.edge,a.forward) not in allowed_arcs: return ((0.,1.,inf),)
        return car_pieces.get((a.edge,a.forward),((0.,1.,weight(i,a)),)) if modes[i]=='car' and i in traffic_sources else ((0.,1.,weight(i,a)),)
    def partial_cost(i,a,start,end):
        if start==end: return 0.
        lo,hi=sorted((start,end))
        return sum((min(hi,r)-max(lo,l))*rate for l,r,rate in pieces(i,a) if min(hi,r)>max(lo,l))
    def add_lines(li,i,a,canonical,start,t,state,metres,offset):
        # Each piece yields one affine arrival expression in canonical fraction.
        for lo,hi,rate in pieces(i,a):
            if a.forward: lo=max(lo,start)
            else: hi=min(hi,start)
            if hi<lo or not isfinite(rate): continue
            origin=lo if a.forward else hi
            x=origin if canonical else 1-origin
            slope=rate if a.forward==canonical else -rate
            cost=t+partial_cost(i,a,start,origin)
            if not isfinite(cost): continue
            l,r=(lo,hi) if canonical else (1-hi,1-lo)
            li.append((cost-slope*x,slope,l,r,state,a.edge,a.forward,start,metres,offset,canonical,a.length))
    def connector(i,d): return d/(foot[i] if modes[i]=='car' else speeds[i])
    roots=[{} for _ in points]; final_snaps={}; candidate_counts=[0]*n; target_counts=[0]*n
    if optimize_car_snaps and fixed_progress is not None:
        fixed_progress.update(snap_candidate_counts=candidate_counts,snap_target_candidate_counts=target_counts)
    gps_network_pending=False
    gps_frontier=set()
    gps_diagnostics={}
    gps_source_frontiers=defaultdict(set)
    if zone_approach_cache is None: zone_approach_cache={}
    zone_approaches={}
    def publish_gps_progress():
        if fixed_progress is not None:
            fixed_progress.update(gps_snap_network_pending=gps_network_pending,
                                  gps_snap_frontier_keys=tuple(sorted(gps_frontier)),
                                  gps_snap_diagnostics=gps_diagnostics)
    def mark_open_gps_components(i,wanted):
        # The selected component also matters after a failed route.
        # It may be the ONLY local public network; a missing connection
        # can be outside the GPS radius, at one of its open ends.
        nonlocal gps_network_pending
        if coverage is None or not wanted:return
        profile=profiles['car']
        if index is not None:
            open_nodes=index.nodes
        else:
            from .search import strictly_covered
            components,_,_=profile.gps_component_state
            boxes={}
            open_nodes=((node,profile.graph.nodes[node]) for node,c in components.items()
                        if c in wanted and not strictly_covered(profile.graph.nodes[node],coverage.keys,boxes))
        pending,frontier,count=gps_component_frontier(profile,wanted,open_nodes,candidates or (),cancel=cancel)
        gps_network_pending|=pending
        gps_frontier.update(frontier)
        gps_source_frontiers[i].update(frontier)
        diagnostic=gps_diagnostics[i+1]
        diagnostic['open_components']+=count
        diagnostic['frontier_cells']=len(gps_source_frontiers[i])
    def attachment_options(i,target,position_filter,endpoint_edges):
        nonlocal gps_network_pending
        slot=anchor if target else i
        key=(i,target)
        profile=profiles[modes[i]]
        if not target and strict_gps(i):
            diagnostic={}
            found,competing=strict_gps_choices(profile,points[i],radii[i],diagnostic,
                                                comparison_radius=comparison[i])
            if i in strict_start_overrides:
                found=[strict_start_overrides[i]]
                diagnostic['traffic_gps_recovery']=True
                diagnostic['selected_m']=found[0][2]
            gps_diagnostics[i+1]=diagnostic
            # An open competing component can still join the public network
            # when the OSM coverage grows. Never certify the snap meanwhile.
            if coverage is not None:
                if not found and comparison[i]>radii[i]:
                    from .search import SAFETY_M
                    if not coverage.contains(points[i]) or coverage.clearance(points[i])<=comparison[i]+SAFETY_M:
                        gps_network_pending=True
                        gps_frontier.update(c.key for c in (candidates or ()) if c.key is not None
                                            and c.clearance_m[i]<=comparison[i]+SAFETY_M)
                mark_open_gps_components(i,competing)
            publish_gps_progress()
            if key in snap_options:
                # Upper proof may reject the strict snap, never substitute
                # another. The optimistic lower solve uses the same snap.
                found=[c for c in found if c in snap_options[key]]
            return found
        if target and optimized(i) and optimize_zone_target and zone_walking_graph is not None:
            from .zone_approach import get_approach
            approach=get_approach(profile,zone_walking_graph,points[slot],radii[slot],zone_approach_cache,cancel=cancel)
            zone_approaches[i]=approach
            if key in snap_options:return snap_options[key]
            return approach.choices(position_filter,getattr(position_filter,'boundaries',None),cancel=cancel)
        if key in snap_options: return snap_options[key]
        if not target and modes[i]=='walking' and walking_start_choices and i in walking_start_choices:
            return [walking_start_choices[i]]
        hint=snap_hints.get((i,target))
        if optimized(i) and (target or start_walk[i]):
            found=car_attachment_choices(profile,points[slot],radii[slot],target=target,position_filter=position_filter,hint=hint)
        elif target and optimize_zone_target:
            found=choices(profile,points[slot],radii[slot],True,target=True,position_filter=position_filter,endpoint_edges=range(len(profile.graph.edges)))
        else:
            found=choices(profile,points[slot],radii[slot],alternative if not optimized(i) else False,target=target,position_filter=position_filter,endpoint_edges=endpoint_edges)
        if hint is not None and optimized(i):
            # History is only a deterministic tie-order hint. Every current
            # candidate is still independently checked and evaluated.
            found=sorted(found,key=lambda c:(c[2],distance(hint,interpolate(profile.graph.nodes[profile.graph.edges[c[0]].u],profile.graph.nodes[profile.graph.edges[c[0]].v],c[1])),c[0],c[1]))
        return found
    def offer(i,state,t,metres,offset,link,root=None,*,priority=None):
        if t < pending[i].get(state,inf):
            pending[i][state]=t; lengths[i][state]=metres; start_offset[i][state]=offset; prev[i][state]=link
            if optimized(i): roots[i][state]=root if root is not None else roots[i].get(link[0]) if link is not None else None
            heappush(heap,(t+remaining(i,state[0]) if priority is None else priority,i,state,t))
    blocked_mobile={}
    blocked_fixed={}
    def blocked_meta(i,start,departures):
        j,s,d=start
        e=profiles[modes[i]].graph.edges[j]
        q=interpolate(profiles[modes[i]].graph.nodes[e.u],profiles[modes[i]].graph.nodes[e.v],s)
        target_m=distance(q,points[anchor]) if anchor is not None else None
        # A partial departure can still reach a legal stopping point before
        # a closure. The entire incident segment length is a conservative
        # bound on how much nearer it can bring the car to the zone.
        reach=max((abs((1. if a.forward else 0.)-f)*a.length for a,f in departures),default=0.)
        return {'skip_reason':'traffic_strict_start_blocked','traffic_blocked_start':(i,j,s,d),
                'traffic_blocked_start_departures':tuple((a.edge,a.forward,f) for a,f in departures),
                'traffic_blocked_start_target_m':target_m,
                'traffic_blocked_start_egress_lower_m':max(0.,target_m-reach) if target_m is not None else None,
                'snap_domain_m':radii}
    def report_block(i,meta):
        if fixed_progress is not None:
            fixed_progress.update(unreachable=(i,),snap_m=radii,anchor=anchor,
                snap_candidate_counts=candidate_counts,snap_target_candidate_counts=target_counts,
                reachable_states=[0]*n)
        return None,meta
    def finish(i,t,metres,offset,state,tail,target_offset,root=None,target=None):
        if t < finals.get(i,(inf,))[0]:
            finals[i]=(t,metres,offset,state,tail,target_offset)
            horizons[i]=max(t,fixed_proof_horizon)+(3./speeds[i] if astar else 0.)
            final_snaps[i]=(root if root is not None else roots[i].get(state),target)
    for i in mobile:
        profile=profiles[modes[i]]
        if anchor is not None and tuple(points[i])==tuple(points[anchor]):
            finish(i,0.,0.,0.,None,None,0.)
            continue
        endpoint_edges=closed_edges if modes[i]=='car' and i in traffic_sources else ()
        position_filter=position_allowed(profile,car_times,car_pieces) if endpoint_edges else None
        try: start=attachment_options(i,False,position_filter,endpoint_edges)
        except ValueError as exc: raise SnapError(i,f'{modes[i]}: {exc}') from exc
        if not start:
            if strict_gps(i):
                diagnostic=gps_diagnostics.get(i+1,{})
                if diagnostic.get('open_components'):
                    reason='Public road found; connection to main network unresolved at open map boundary'
                elif diagnostic.get('public'):
                    reason='Larger public road network requires the wider configured snap radius'
                else:
                    reason='No public road projection within configured GPS snap radius'
                raise SnapError(i,reason)
            raise SnapError(i,'No accessible road with unobstructed mapped connector within configured snap radius for '+modes[i])
        candidate_counts[i]=len(start)
        offsets[i]=start[0][2]; start_choices[i]=start; snap_edges[i].update(j for j,_,_ in start); snap_positions[i].extend((j,f) for j,f,_ in start)
        departures=departure_positions(profile,start[0][0],start[0][1]) if strict_gps(i) and position_filter is not None and len(start)==1 else ()
        no_endpoint=bool(departures and all(not isfinite(partial_cost(i,a,f,1. if a.forward else 0.)) for a,f in departures))
        if anchor is None and no_endpoint:
            # No complete car departure is possible, but another participant
            # may still meet this car on a legal open prefix or its root node.
            # Restrict the meeting domain before exploring the other sources.
            j,f,_=start[0];e=profile.graph.edges[j]
            nodes={e.u} if f<=1e-9 else {e.v} if f>=1.-1e-9 else set()
            common.intersection_update(nodes)
            segments={tuple(sorted((e.u,e.v)))}
            segments.update(tuple(sorted((a.u,a.v))) for a,_ in departures)
            shared.intersection_update(segments)
            # Fully closed segments cannot be used as stopping positions.
            if not common and not shared:return report_block(i,blocked_meta(i,start[0],departures))
            blocked_mobile[i]=blocked_meta(i,start[0],departures)
        if anchor is not None:
            # A strict projection with no open departing car piece
            # cannot move even to another point on the same road. Check the
            # actual walking egress first, without enumerating target snaps.
            trapped=bool(departures and all(not any(isfinite(rate) and touches_departure(lo,hi,f,a.forward)
                for lo,hi,rate in pieces(i,a)) for a,f in departures))
            if trapped:
                j,s,d=start[0]
                walk=inf
                if optimize_zone_target and zone_walking_graph is not None:
                    from .zone_approach import get_approach
                    approach=get_approach(profile,zone_walking_graph,points[anchor],radii[anchor],zone_approach_cache,cancel=cancel)
                    zone_approaches[i]=approach
                    walk=approach.immediate_cost(j,s)
                if isfinite(walk):
                    finish(i,connector(i,walk),walk,d,None,(j,profile.by_edge[j][0].forward,s,s),walk,
                           root=(j,s),target=(j,s))
                    target_choices[i]=defaultdict(list)
                    continue
                return report_block(i,blocked_meta(i,start[0],departures))
            try: target=attachment_options(i,True,position_filter,endpoint_edges)
            except ValueError: target=[]
            # Strict Car may already be stopped at the exact GPS projection,
            # including inside a car-only closure. Walking from there is a
            # terminal egress, not an alternative GPS snap or a car traversal.
            # Admit this same candidate in static, lower and upper models.
            if strict_gps(i) and i in zone_approaches:
                approach=zone_approaches[i]
                for j,s,d in start:
                    walk=approach.immediate_cost(j,s)
                    if isfinite(walk):
                        arc=profile.by_edge[j][0]
                        finish(i,connector(i,walk),walk,d,None,(j,arc.forward,s,s),walk,
                               root=(j,s),target=(j,s))
            if not target and i not in finals:
                if no_endpoint:return report_block(i,blocked_meta(i,start[0],departures))
                raise SnapError(anchor,'No accessible target road with unobstructed mapped connector within configured snap radius for '+modes[i])
            target_counts[i]=len(target)
            if target: offsets[anchor]=max(offsets[anchor],target[0][2])
            target_choices[i]=defaultdict(list); snap_edges[i].update(j for j,_,_ in target); snap_positions[i].extend((j,f) for j,f,_ in target)
            for j,t,d in target:
                e=profile.graph.edges[j]
                if t<=1e-9: target_choices[i][e.u].append((None,0.,d,j,t))
                elif t>=1-1e-9: target_choices[i][e.v].append((None,0.,d,j,t))
                else:
                    for a in profile.by_edge[j]:
                        if isfinite(partial_cost(i,a,0. if a.forward else 1.,t)): target_choices[i][a.u].append((a,t if a.forward else 1-t,d,j,t))
            # Direct same-segment start-to-target path, including one-way.
            by_target=defaultdict(list)
            for j,t,d in target: by_target[j].append((t,d))
            for j,s,d in start:
                for t,td in by_target[j]:
                    for a in profile.by_edge[j]:
                        f=(t-s) if a.forward else (s-t)
                        cost=partial_cost(i,a,s,t) if f>=0 else inf
                        if isfinite(cost):
                            finish(i,start_connector(i,d)+connector(i,td)+cost,start_metres(i,d)+td+f*a.length,d,None,(j,a.forward,s,t),td,root=(j,s),target=(j,t))
        for j,s,d in start:
            e=profile.graph.edges[j]
            if s<=1e-9 or s>=1-1e-9:
                node=e.u if s<=1e-9 else e.v
                offer(i,profile.state(node),start_connector(i,d),start_metres(i,d),d,None,root=(j,s))
            else:
                for a in profile.by_edge[j]:
                    cost=partial_cost(i,a,s,1. if a.forward else 0.)
                    if not isfinite(cost): continue
                    f=1-s if a.forward else s
                    offer(i,profile.state(a.v,a.way,a.u),start_connector(i,d)+cost,start_metres(i,d)+f*a.length,d,
                          (None,(j,a.forward,s,1. if a.forward else 0.)),root=(j,s))
        if anchor is not None and no_endpoint and i not in finals:
            meta=blocked_meta(i,start[0],departures)
            if not pending[i]:return report_block(i,meta)
            # At a junction the start node itself can reach a legal partial
            # target on a different incident edge. Let the root settle.
            blocked_fixed[i]=meta
    # A tiny relaxed reverse reachability check cheaply rejects a target
    # isolated by confirmed/nominal closures. A cap is inconclusive, never
    # a no-route proof. Direct same-segment arrivals have already been tried.
    if reverse_disconnect_check and anchor is not None and (closed_edges or allowed_arcs is not None):
        for i in mobile:
            if modes[i]!='car' or i not in traffic_sources or i in finals or i in blocked_fixed:continue
            roots_here={state[0] for state in pending[i]}
            seen=set(target_choices.get(i,()))
            queue=list(seen);pos_check=0
            connected=bool(seen&roots_here)
            while roots_here and not connected and pos_check<len(queue) and len(seen)<=500:
                if pos_check&63==0:check_cancelled(cancel)
                node=queue[pos_check];pos_check+=1
                for a in profiles['car'].incoming.get(node,()):
                    if a.u not in seen and isfinite(weight(i,a)):
                        if a.u in roots_here:connected=True;break
                        seen.add(a.u);queue.append(a.u)
            if not roots_here or (not connected and pos_check==len(queue) and len(seen)<=500):
                if fixed_progress is not None:
                    fixed_progress.update(unreachable=(i,),snap_m=radii,anchor=anchor,
                        snap_candidate_counts=candidate_counts,snap_target_candidate_counts=target_counts,
                        reachable_states=[0]*n)
                return None,{'skip_reason':'traffic_local_component_disconnected',
                    'traffic_reverse_checked_nodes':len(seen),'traffic_reverse_disconnected':True,
                    'snap_domain_m':radii}
    iterations=0
    while heap:
        iterations+=1
        if iterations&255==0: check_cancelled(cancel)
        priority,i,state,t=heappop(heap)
        if state in settled[i] or t!=pending[i].get(state): continue
        if anchor is None and t>best+extra: break
        if anchor is not None and priority>horizon(i):
            continue
        settled[i][state]=t; node=state[0]; profile=profiles[modes[i]]
        if at_node is not None: at_node[i][node].append(state)
        if node not in arrivals[i]:
            arrivals[i][node]=(t,state)
            if anchor is None and node in common:
                counts[node]+=1
                if counts[node]==len(mobile):
                    score=(t,sum(arrivals[k][node][0] for k in mobile),profile.graph.nodes[node],node)
                    if best_node is None or score<best_score: best_score=score; best=t; best_node=node
        if anchor is not None:
            for a,f,d,j,fraction in target_choices[i].get(node,()):
                if a is None or profile.allowed(state,a):
                    finish(i,t+(partial_cost(i,a,0. if a.forward else 1.,f if a.forward else 1-f) if a else 0)+connector(i,d),lengths[i][state]+(f*a.length if a else 0)+d,
                           start_offset[i][state],state,(a.edge,a.forward,0. if a.forward else 1.,f if a.forward else 1-f) if a else None,d,target=(j,fraction))
        # finish() above is the only operation changing this source's horizon.
        h_limit=horizon(i)
        allowed=profile.allowed; make_state=profile.state
        for a in profile.adjacency.get(node,()):
            if not allowed(state,a): continue
            w=weight(i,a)
            if not isfinite(w): continue
            nd=t+w
            if nd<=best+extra:
                next_priority=nd+remaining(i,a.v)
                if next_priority<=h_limit:
                    offer(i,make_state(a.v,a.way,a.u),nd,lengths[i][state]+a.length,start_offset[i][state],(state,(a.edge,a.forward,0. if a.forward else 1.,1. if a.forward else 0.)),priority=next_priority)
    def path(i,state,tail=None):
        out=[] if tail is None else [tail]
        while state is not None:
            link=prev[i][state]
            if link is None: break
            state,segment=link; out.append(segment)
        return list(reversed(out))
    # The heap cutoff is the best *vertex* cost. A cheaper edge-interior
    # optimum discovered below cannot change the cutoff used for open nodes.
    cutoff=best
    result=None
    best_arrivals=None
    pos=None
    preferred_arrivals=None; preferred_pos=None
    def node_arrivals(node):
        return [(arrivals[i][node][0],lengths[i][arrivals[i][node][1]],
                 start_offset[i][arrivals[i][node][1]],arrivals[i][node][1],None) for i in mobile]
    def line_arrivals(picked,x):
        out=[]
        for t,l in picked:
            _,_,_,_,state,j,forward,f,metres,offset,canonical,length=l
            end=x if canonical else 1-x
            out.append((t,metres+abs(end-f)*length,offset,state,(j,forward,f,end)))
        return out
    if anchor is None:
        if best_node is not None:
            pos=profiles[modes[mobile[0]]].graph.nodes[best_node]
            best_arrivals=node_arrivals(best_node)
        if preference_node is not None and all(preference_node in arrivals[i] for i in mobile):
            preferred_pos=profiles[modes[mobile[0]]].graph.nodes[preference_node]
            preferred_arrivals=node_arrivals(preference_node)
        # Same OSM segment across profiles (unordered positive node IDs).
        # Do not invent transfers between geometrically nearby parallel ways.
        # For each start snap, direct partial paths may reach the meeting
        # before either endpoint; include those independently of settled states.
        source_snaps=[defaultdict(list) for _ in points]
        for i in mobile:
            for j,f,d in start_choices[i]: source_snaps[i][j].append((f,d))
        # Any feasible interior meeting must lie on an outgoing segment
        # from a reached node of EVERY source, or on that source's direct
        # start segment. Seed from the smallest reached domain instead of
        # scanning all common road segments in a large active map.
        seed=min(mobile,key=lambda i:len(arrivals[i]))
        profile=profiles[modes[seed]]
        possible={tuple(sorted((a.u,a.v))) for node in arrivals[seed]
                  for a in profile.adjacency.get(node,())}
        possible.update(tuple(sorted((profile.graph.edges[j].u,profile.graph.edges[j].v)))
                        for j in source_snaps[seed])
        for iteration,(u,v) in enumerate(sorted(shared & possible)):
            if iteration&255==0: check_cancelled(cancel)
            # Cheap rejection: every source must have reached an endpoint or
            # have its own start on this segment, possibly without reaching an end.
            if not all(u in arrivals[i] or v in arrivals[i] or any(j in source_snaps[i] for j in profiles[modes[i]].meeting_segments[u,v]) for i in mobile):
                continue
            lines=[]
            for i in mobile:
                profile=profiles[modes[i]]; li=[]
                for j in profile.meeting_segments[u,v]:
                    e=profile.graph.edges[j]; canonical=e.u==u
                    for a in profile.by_edge[j]:
                        if not isfinite(weight(i,a)) and not any(isfinite(rate) for _,_,rate in pieces(i,a)): continue
                        for state in at_node[i].get(a.u,()):
                            if not profile.allowed(state,a): continue
                            t=settled[i][state]
                            if t>best+(extra if (u,v)==preference_segment else 0.): continue
                            add_lines(li,i,a,canonical,0. if a.forward else 1.,t,state,lengths[i][state],start_offset[i][state])
                        # Starts on this exact edge can use its partial arc
                        # without first going to an endpoint or changing direction.
                        for f,d in source_snaps[i].get(j,()):
                            at=f if canonical else 1-f
                            t=start_connector(i,d)
                            add_lines(li,i,a,canonical,f,t,None,start_metres(i,d),d)
                if not li: break
                lines.append(li)
            if len(lines)!=len(mobile): continue
            # The lower envelope per source and the maximum of these
            # envelopes are piecewise affine. All domain endpoints and
            # intersections of distinct slopes suffice for an exact minimum.
            fractions=minimax_fractions(lines)
            if stop_filter is not None:
                car=profiles['car']
                for j in car.meeting_segments[u,v]:
                    for a in car.by_edge[j]:
                        for lo,hi,_ in car_pieces.get((j,a.forward),()):
                            fractions.update((lo,hi) if car.graph.edges[j].u==u else (1-hi,1-lo))
            if (u,v)==preference_segment: fractions.add(preference_fraction)
            for x in sorted(fractions):
                # Physical endpoint arrivals were handled separately; allow
                # direct snapped positions in the interior, including ties.
                if not 0.<x<1. or (stop_filter is not None and not stop_filter(u,v,x)): continue
                picked=[]
                for li in lines:
                    possible=[(max(0.,l[0]+l[1]*x),k,l) for k,l in enumerate(li) if l[2]<=x<=l[3]]
                    if not possible: break
                    t,_,l=min(possible,key=lambda a:(a[0],a[1])); picked.append((t,l))
                if len(picked)!=len(mobile): continue
                cost=max(t for t,_ in picked)
                is_preferred=(u,v)==preference_segment and x==preference_fraction
                if cost>best+1e-8 and not is_preferred: continue
                profile=profiles[modes[mobile[0]]]
                candidate_pos=interpolate(profile.graph.nodes[u],profile.graph.nodes[v],x)
                if is_preferred:
                    preferred_pos=candidate_pos
                    preferred_arrivals=line_arrivals(picked,x)
                if cost>best+1e-8: continue
                total=sum(t for t,_ in picked)
                if best_arrivals is not None and (cost>best+1e-8 or (abs(cost-best)<=1e-8 and (total,candidate_pos)>=(sum(a[0] for a in best_arrivals),pos))): continue
                best=cost; pos=candidate_pos; best_arrivals=line_arrivals(picked,x)
        if best_arrivals is not None:
            times=[0.]*n; ds=[0.]*n; paths=[[] for _ in points]
            for i,(t,metres,offset,state,tail) in zip(mobile,best_arrivals):
                times[i]=t; ds[i]=metres; offsets[i]=offset; paths[i]=path(i,state,tail)
    elif len(finals)==len(mobile):
        times=[0.]*n; ds=[0.]*n; paths=[[] for _ in points]
        for i in mobile:
            t,metres,offset,state,tail,td=finals[i]
            times[i]=t; ds[i]=metres; offsets[i]=offset; paths[i]=path(i,state,tail)
            offsets[anchor]=max(offsets[anchor],td)
        pos=points[anchor]
    def geometry_for(i,segments,state,destination):
        graph=profiles[modes[i]].graph
        network=[]
        for iteration,(j,_,a,b) in enumerate(segments):
            if iteration&255==0: check_cancelled(cancel)
            e=graph.edges[j];u,v=graph.nodes[e.u],graph.nodes[e.v]
            for fraction in (a,b):
                point=interpolate(u,v,fraction)
                if not network or point!=network[-1]: network.append(point)
        if not network and state is not None:
            network=[graph.nodes[state[0]]]
        if not network and tuple(points[i])!=tuple(destination):
            return None  # do not invent a route without a witness
        if i in zone_approaches and anchor is not None:
            target=final_snaps.get(i,(None,None))[1]
            if target is None:return [] if tuple(points[i])==tuple(destination) else None
            foot_path=zone_approaches[i].geometry(*target)
            if foot_path is None:return None
            return route_features(points[i],destination,network,'car',strict=strict_gps(i),fixed=False)+foot_path
        return route_features(points[i],destination,network,'car' if modes[i]=='car' else 'foot',
                              strict=strict_gps(i),fixed=anchor is not None)
    if pos is not None:
        result={'latitude':pos[0],'longitude':pos[1],'travel_seconds':max(times),'individual_seconds':times,
                'distance_m':max(ds),'individual_m':ds,'snap_m':offsets,'settled':sum(map(len,settled)),
                'meeting_candidate_model':'shared_local_road_segments' if anchor is None else 'fixed_gps_target',
                'route_paths':paths,'traffic_snap_edges':[sorted(e) for e in snap_edges],'traffic_snap_positions':snap_positions,'snap_strategy':'alternative_local' if alternative else 'nearest'}
        if capture_route:
            routes=[[] for _ in points]
            for k,i in enumerate(mobile):
                state=finals[i][3] if anchor is not None else best_arrivals[k][3]
                routes[i]=geometry_for(i,paths[i],state,pos)
            result['route_geometry']=routes
    if result is not None and optimize_car_snaps:
        result['zone_target_mixed']=bool(optimize_zone_target and anchor is not None)
        if strict_start_overrides:
            result['traffic_gps_recovery_sources']=[i+1 for i in sorted(strict_start_overrides)]
            result['traffic_gps_recovery_assumed']=True
        result['snap_strategy']='time_optimized'
        result['snap_domain_m']=list(radii)
        result['gps_search_snap_domain_m']=[comparison[i] if strict_gps(i) else radii[i] for i in range(n)]
        result['gps_free_snap_m']=list(free_radii)
        result['gps_snap_network_pending']=gps_network_pending
        result['walking_snap_recovered']=bool(walking_start_choices)
        result['gps_snap_frontier_keys']=tuple(sorted(gps_frontier))
        result['car_connector_speed_kmh']=[v*3.6 if m=='car' else None for m,v in zip(modes,foot)]
        result['snap_candidate_counts']=candidate_counts
        result['snap_target_candidate_counts']=target_counts
        result['snap_connector_model']='mapped_walking_zone_egress' if zone_approaches else 'mapped_obstacle_filtered_straight_walk'
        if zone_approaches:
            result['zone_walking_recovered']=any(a.recovered for a in zone_approaches.values())
        if anchor is not None or best_arrivals is not None:
            starts=[None]*n;targets=[None]*n;walk_start=[0.]*n;walk_end=[0.]*n;correction=[0.]*n;zero_egress=[False]*n
            for k,i in enumerate(mobile):
                if anchor is not None:
                    root,target=final_snaps.get(i,(None,None))
                    start_m,end_m=finals[i][2],finals[i][5]
                else:
                    _,_,start_m,state,tail=best_arrivals[k]
                    root=roots[i].get(state) if state is not None else (tail[0],tail[2]) if tail is not None else None
                    target=None;end_m=0.
                if not optimized(i): continue
                def coordinate(snap):
                    if snap is None: return None
                    j,f=snap;e=profiles[modes[i]].graph.edges[j]
                    return interpolate(profiles[modes[i]].graph.nodes[e.u],profiles[modes[i]].graph.nodes[e.v],f)
                starts[i]=coordinate(root);targets[i]=coordinate(target)
                zero_egress[i]=bool(i in zone_approaches and strict_gps(i) and root is not None and root==target
                                    and not any(a!=b for _,_,a,b in paths[i]))
                walk_start[i]=start_connector(i,start_m) if start_walk[i] else 0.
                correction[i]=start_connector(i,start_m) if not start_walk[i] else 0.
                walk_end[i]=connector(i,end_m)
                # Only the chosen attachments are part of the upper witness.
                selected=[v for v in (root,target) if v is not None]
                result['traffic_snap_positions'][i]=selected
                result['traffic_snap_edges'][i]=sorted({j for j,f in selected})
            result.update(car_start_snap=starts,car_target_snap=targets,car_start_walk_seconds=walk_start,car_target_walk_seconds=walk_end,
                          car_zero_drive_zone_egress=zero_egress,
                          car_start_snap_correction_seconds=correction,car_start_walk_enabled=[bool(start_walk[i] and modes[i]=='car') for i in range(n)],
                          car_start_recovery=bool(recover_car_start),
                          car_drive_seconds=[max(0.,t-a-b-c) if modes[i]=='car' else 0. for i,(t,a,b,c) in enumerate(zip(times,walk_start,walk_end,correction))])
    if result is not None and preferred_arrivals is not None:
        ptimes,pdist,poffsets,ppaths=[],[],[],[]
        for i,(t,metres,offset,state,tail) in zip(mobile,preferred_arrivals):
            ptimes.append(t); pdist.append(metres); poffsets.append(offset); ppaths.append(path(i,state,tail))
        result['preferred']={'latitude':preferred_pos[0],'longitude':preferred_pos[1],
                             'travel_seconds':max(ptimes),'individual_seconds':ptimes,
                             'distance_m':max(pdist),'individual_m':pdist,'snap_m':poffsets,'route_paths':ppaths}
        if capture_route:
            result['preferred']['route_geometry']=[geometry_for(i,segments,arrival[3],preferred_pos)
                for i,segments,arrival in zip(mobile,ppaths,preferred_arrivals)]
        if optimize_car_snaps:
            metadata=result['preferred']
            starts=[None]*n;walk=[0.]*n;correction=[0.]*n
            positions=[list(row) for row in result['traffic_snap_positions']]
            edges=[list(row) for row in result['traffic_snap_edges']]
            for i,(_,_,offset,state,tail) in zip(mobile,preferred_arrivals):
                if not optimized(i):continue
                root=roots[i].get(state) if state is not None else (tail[0],tail[2]) if tail is not None else None
                if root is not None:
                    j,f=root;e=profiles['car'].graph.edges[j]
                    starts[i]=interpolate(profiles['car'].graph.nodes[e.u],profiles['car'].graph.nodes[e.v],f)
                positions[i]=[root] if root is not None else []
                edges[i]=[root[0]] if root is not None else []
                walk[i]=start_connector(i,offset) if start_walk[i] else 0.
                correction[i]=start_connector(i,offset) if not start_walk[i] else 0.
            metadata.update(car_start_snap=starts,car_start_walk_seconds=walk,
                            car_start_snap_correction_seconds=correction,
                            car_target_snap=[None]*n,car_target_walk_seconds=[0.]*n,
                            car_drive_seconds=[max(0.,t-a-b) if modes[i]=='car' else 0. for i,(t,a,b) in enumerate(zip(ptimes,walk,correction))],
                            traffic_snap_edges=edges,traffic_snap_positions=positions)
    if result is None and collect_static_recovery and coverage is not None:
        # A failed static route is not a failed GPS projection. Expand
        # the selected public network towards possible missing links.
        # Successful fixed-target sources need not trigger this search.
        car=profiles.get('car')
        if car is not None:
            components,_,_=car.gps_component_state
            for i,starts in start_choices.items():
                if not strict_gps(i) or (anchor is not None and i in finals):continue
                wanted={components.get(car.graph.edges[j].u) for j,_,_ in starts}
                wanted.discard(None)
                mark_open_gps_components(i,wanted)
            publish_gps_progress()
    if result is None and blocked_fixed:
        i=next((k for k in blocked_fixed if k not in finals),None)
        if i is not None:return report_block(i,blocked_fixed[i])
    if result is None and blocked_mobile:
        i=next(iter(blocked_mobile))
        return report_block(i,blocked_mobile[i])
    if (result is None and anchor is None and fixed_progress is not None
            and collect_static_recovery and 'walking' in modes and 'car' in modes and coverage is not None and index is not None):
        # Transfer ownership of the already settled maps only on a failed
        # solve. Compute component recovery once, after any wider attempt.
        fixed_progress['walking_car_reachability']=(common,[arrivals[i] for i in mobile if modes[i]=='car'])
    if anchor is not None and fixed_progress is not None:
        fixed_progress.update(unreachable=tuple(i for i in mobile if i not in finals),
                              snap_m=tuple(radii if optimize_car_snaps else offsets), anchor=anchor)
        if optimize_car_snaps: fixed_progress.update(snap_candidate_counts=candidate_counts,snap_target_candidate_counts=target_counts,reachable_states=[len(v) for v in settled])
    bounds={'skip_reason':'not_evaluated'}
    if gps_network_pending:
        bounds={'skip_reason':'gps_public_network_incomplete'}
    def zone_walk_horizon(i):
        # Even with free strict GPS correction and the fastest possible
        # car travel, reaching any attachment inside the target radius
        # consumes this much time. Only the remainder can be walking.
        total=max(fixed_proof_horizon,result['individual_seconds'][i] if result is not None else inf)
        drive_min=max(0.,distance(points[i],points[anchor])-radii[anchor]-radii[i]-2.)/speeds[i]
        return max(0.,total-drive_min)*foot[i]
    zone_complete=not zone_approaches or all(a.complete(coverage,zone_walk_horizon(i),cancel=cancel) for i,a in zone_approaches.items())
    if not zone_complete and not gps_network_pending:
        bounds={'skip_reason':'zone_walking_domain_incomplete'}
    if strict_start_overrides:
        bounds={'skip_reason':'traffic_gps_recovery_hypothesis'}
    if not strict_start_overrides and zone_complete and not gps_network_pending and index is not None and allowed_arcs is None and (optimistic_boundary or (not snap_options and (optimize_car_snaps or not alternative or result is None))):
        clearance=tuple(min((c.clearance_m[i] for c in candidates),default=inf) if coverage.contains(p) else 0. for i,p in enumerate(points))
        if all(d>o+SAFETY_M for d,o in zip(clearance,(radii if optimize_car_snaps or alternative or snap_options or optimistic_boundary else offsets))):
            scores={c.key:[inf]*n for c in candidates if c.key is not None}
            if anchor is None:
                vals=index.mobile(points,speeds,[{k:v[0] for k,v in ar.items()} for ar in arrivals],cutoff,scores=scores)
                if max_free_seconds:
                    vals=tuple(max(0.,v-max_free_seconds) for v in vals)
                    for row in scores.values():
                        row[:]=[max(0.,v-max_free_seconds) for v in row]
            else:
                vals=[]
                for i in range(n):
                    if i==anchor: vals.append(inf); continue
                    # A finite completed target route may have pruned pushes.
                    source_cutoff=max(finals.get(i,(inf,))[0],fixed_proof_horizon)
                    best_attachment=inf
                    for k,p in index.nodes:
                        air=distance(p,points[anchor])/speeds[i]
                        if k in arrivals[i]: t=arrivals[i][k][0]+air
                        elif astar: t=max(horizon(i),air)
                        else: t=source_cutoff+air
                        best_attachment=min(best_attachment,t)
                        for local in index.rank_targets(p,scores): local[i]=min(local[i],t)
                    vals.append(best_attachment)
                pair_checks=0
                if astar and fixed_two_sided and result is not None and all(x>r+SAFETY_M for x,r in zip(clearance,radii)):
                    from .graph_bounds import fixed_attachment_pair_bound
                    for i in mobile:
                        H=horizon(i)
                        if not isfinite(H) or vals[i]>=H or i not in target_choices: continue
                        profile=profiles[modes[i]]
                        # Forward A* settles every potentially improving first
                        # attachment. Relax turn restrictions for the suffix:
                        # this can only decrease the remaining cost.
                        opens={k:p for k,p in index.nodes if k in profile.graph.nodes}
                        first=[(p,arrivals[i][k][0]) for k,p in opens.items()
                               if k in arrivals[i] and arrivals[i][k][0]+remaining(i,k)<H]
                        if not first:
                            vals[i]=max(vals[i],H)
                            continue
                        reverse={}; done=set(); queue=[]; rev_heuristics={}
                        def backward_offer(node,cost):
                            if node in done or cost>=reverse.get(node,inf): return
                            h=rev_heuristics.get(node)
                            if h is None:
                                h=max(0.,distance(points[i],profile.graph.nodes[node])/speeds[i]*(1.-1e-10)-free_seconds[i])
                                rev_heuristics[node]=h
                            f=cost+h
                            if f<H:
                                reverse[node]=cost
                                heappush(queue,(f,cost,node))
                        for node,choices_at_node in target_choices[i].items():
                            for a,f,d,j,fraction in choices_at_node:
                                cost=partial_cost(i,a,0. if a.forward else 1.,f if a.forward else 1-f) if a else 0.
                                backward_offer(node,cost+connector(i,d))
                        last=[]
                        iterations=0
                        while queue:
                            iterations+=1
                            if iterations&255==0: check_cancelled(cancel)
                            _,cost,node=heappop(queue)
                            if node in done or cost!=reverse[node]: continue
                            done.add(node)
                            if node in opens: last.append((opens[node],cost))
                            for a in profile.incoming.get(node,()):
                                backward_offer(a.u,cost+weight(i,a))
                        vals[i]=max(vals[i],fixed_attachment_pair_bound(first,last,speeds[i],H))
                        pair_checks+=1
                vals=tuple(vals)
            domains=0
            # Static nearest-snap mixed proof only; no traffic rematching,
            # alternative snap assumptions or incomplete snap-radius domain.
            if (anchor is None and result is not None and not car_times and not alternative
                    and not snap_options and not optimistic_boundary and not optimize_car_snaps
                    and all(x>max_snap+SAFETY_M for x in clearance)):
                from .graph_bounds import strengthen_mixed_mobile
                vals,domains=strengthen_mixed_mobile(index,profiles,modes,speeds,arrivals,start_choices,cutoff,vals,result['travel_seconds'])
            bounds={'nodes':len(index.nodes),'source_bounds':vals,'lower_seconds':min(vals),'snap_clearance_m':clearance,'frontier_scores':scores,
                    'sealed_walking_domains':domains,'fixed_astar':astar,'fixed_pair_checks':pair_checks if anchor is not None else 0}
            if optimistic_boundary:
                bounds.update(optimistic_boundary=True, snap_domain='full_radius', cost_scope='frozen_matched_costs')
            if anchor is not None and result is None and (alternative or optimize_car_snaps):
                bounds['fixed_unreachable_sealed']=any(i not in finals and vals[i]==inf for i in mobile)
        else: bounds={'skip_reason':'snap_not_covered','nodes':len(index.nodes)}
    if optimize_car_snaps: bounds['snap_domain_m']=radii
    return result,bounds
