"""Conservative rejection of GPS connectors crossing mapped linear obstacles.

A local gnomonic projection maps great-circle segments to straight lines.
No inference about unmapped fences, legal access or GPS elevation is made.
The obstacle index is independent of the routable graph, so excluded roads
and non-highway barrier ways cannot disappear from the connector test.
"""

LINE_BARRIERS = frozenset({'wall','fence','hedge','retaining_wall','jersey_barrier','guard_rail','ditch','city_wall','chain','block'})
FAST_ROADS = frozenset({'motorway','motorway_link'})


def hard_motorroad(tags):
    return tags.get('highway') in FAST_ROADS or tags.get('motorroad') == 'yes'


def obstacle_way(tags):
    return hard_motorroad(tags) or tags.get('barrier') in LINE_BARRIERS


def obstacle_signature(el):
    tags=el.get('tags',{})
    if el['type']=='way' and obstacle_way(tags):
        return (tuple(el['nodes']), hard_motorroad(tags), tags.get('barrier') in LINE_BARRIERS)
    return None


class ConnectorGuard:
    def __init__(self, raw, mode, *, coords=None, previous=None, old_nodes=None, new_ways=None, cancel=None):
        from .cancellation import check_cancelled
        check_cancelled(cancel)
        from .routing import Graph, Edge, distance, blocked
        if mode == 'car':
            from .driving import car_blocked
            node_blocked=car_blocked
        else:
            node_blocked=blocked
        if coords is None:
            coords={el['id']:(el['lat'],el['lon']) for el in raw['elements'] if el['type']=='node'}
        # The callers already verified exact old node/way records and their
        # order. Missing old obstacle references invalidate the append path.
        append=previous is not None and previous.mode==mode and getattr(previous,'complete',False) and old_nodes is not None and new_ways is not None
        if append:
            from itertools import chain
            edges=list(previous.graph.edges); kinds=list(previous.kinds); used=set(previous.graph.nodes)
            elements=chain((el for el in raw['elements'] if el['type']=='node' and el['id'] not in old_nodes),new_ways)
        else:
            edges=[]; kinds=[]; used=set(); elements=raw['elements']
        self.complete=True
        for i,el in enumerate(elements):
            if i&255==0: check_cancelled(cancel)
            tags=el.get('tags',{})
            if el['type']=='node' and node_blocked(tags):
                u=el['id']; edges.append(Edge(u,u,0.)); kinds.append('point'); used.add(u)
            elif el['type']=='way' and obstacle_way(tags):
                kind='barrier' if tags.get('barrier') in LINE_BARRIERS else 'motorroad'
                for u,v in zip(el['nodes'],el['nodes'][1:]):
                    if u not in coords or v not in coords:
                        self.complete=False; continue
                    if u!=v:
                        edges.append(Edge(u,v,distance(coords[u],coords[v]))); kinds.append(kind); used.update((u,v))
        check_cancelled(cancel)
        self.graph=Graph({u:coords[u] for u in used},edges)
        if append: self.graph.reuse_geometry(previous.graph)
        self.kinds=tuple(kinds); self.mode=mode
        self.motorroad_segments=frozenset(tuple(sorted((e.u,e.v))) for e,k in zip(edges,kinds) if k=='motorroad')

    def permits(self, road_graph, p, j, fraction, offset):
        from .routing import (R, unit_vector, cross, dot, norm, interpolate,
                              radius_snaps)
        if not self.graph.edges:
            return True
        if offset <= .001:
            # A point precisely on a split closed barrier has no known side.
            # Do not choose one of the two virtual approaches arbitrarily.
            edge=road_graph.edges[j]
            if edge.u<0 or edge.v<0:
                if any(self.kinds[k]=='point' for k,_,_ in radius_snaps(self.graph,p,.15)):
                    return False
            return True
        edge=road_graph.edges[j]
        target=interpolate(road_graph.nodes[edge.u],road_graph.nodes[edge.v],fraction)
        # Radius query is exact for minor arcs; any intersecting obstacle is
        # at most the connector length away from its origin.
        near=radius_snaps(self.graph,p,offset+.25)
        if not near: return True
        origin=unit_vector(p); endpoint=unit_vector(target)
        lateral=cross(origin,endpoint); size=norm(lateral)
        if size<=1e-15: return True
        lateral=tuple(x/size for x in lateral)
        forward=cross(lateral,origin)
        def xy(q):
            v=unit_vector(q); scale=dot(origin,v)
            if scale<=0: return None
            return R*dot(forward,v)/scale,R*dot(lateral,v)/scale
        target_xy=xy(target)
        if target_xy is None: return False
        length=target_xy[0]
        tol=.001
        # A known shared OSM junction may be approached, not crossed.
        target_node=edge.u if fraction<=1e-9 else edge.v if fraction>=1-1e-9 else None
        for k,_,_ in near:
            obstacle=self.graph.edges[k]; kind=self.kinds[k]
            if kind=='motorroad' and self.mode=='car' and {edge.u,edge.v}=={obstacle.u,obstacle.v}:
                continue  # the driver's actual candidate road
            a,b=xy(self.graph.nodes[obstacle.u]),xy(self.graph.nodes[obstacle.v])
            if a is None or b is None: return False
            if kind=='point':
                # Barrier terminals on the walking graph have synthetic IDs.
                # Reaching the barrier itself is not passing it.
                if abs(a[1])<=.15:
                    if tol<a[0]<length-tol: return False
                    if abs(a[0]-length)<=.15 and target_node is not None:
                        other=edge.v if target_node==edge.u else edge.u
                        q=xy(road_graph.nodes[other])
                        # Do not snap to the opposite approach of a split barrier.
                        if q is None or q[0]>length+tol: return False
                continue
            if min(a[1],b[1])>tol or max(a[1],b[1])<-tol: continue
            if abs(a[1])<=tol and abs(b[1])<=tol:
                lo=max(0.,min(a[0],b[0])); hi=min(length,max(a[0],b[0]))
                if hi-lo>tol: return False
                x=lo if lo<=hi+tol else -1.
            else:
                if a[1]*b[1]>0: continue
                f=-a[1]/(b[1]-a[1]); x=a[0]+f*(b[0]-a[0])
            if -tol<=x<=length+tol:
                if kind=='motorroad' and abs(x-length)<=tol and target_node in (obstacle.u,obstacle.v):
                    # Touching a shared motorway support node is not crossing.
                    if self.mode=='car' and tuple(sorted((edge.u,edge.v))) in self.motorroad_segments:
                        continue
                    other=edge.v if target_node==edge.u else edge.u
                    q=xy(road_graph.nodes[other])
                    # Both the GPS and the candidate road's approach must
                    # lie on the same side of the motorroad.
                    if q is not None:
                        side=lambda p: (b[0]-a[0])*(p[1]-a[1])-(b[1]-a[1])*(p[0]-a[0])
                        if side((0.,0.))*side(q)>0: continue
                return False
        return True
