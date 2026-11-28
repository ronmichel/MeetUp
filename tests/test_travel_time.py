"""Independent weighted minimax reference and HA integration regressions."""
from osm_fixtures import coverage_for_bbox
import itertools
import math
import random
import tempfile
import unittest
from heapq import heappop, heappush

import test_tiles as fixtures
from test_proximity import BASE, east
import test_proximity as proximity_fixtures
from test_second_audit import load_ui
from tile_test.routing import Graph, Edge, distance, solve, snap, interpolate
from tile_test.bounds import (geometric_lower_seconds, select_time_result,
                              weighted_side_bounds)
from tile_test.search import TileCoverage, point_tile, Side, side_bounds
from tile_test.proximity import group_positions, local_result
from tile_test.uncertainty import estimate, offset_point, scenarios
from tile_test.const import configured_speeds


def graph(nodes, links):
    return Graph(nodes, [Edge(a,b,distance(nodes[a],nodes[b]),*flags) for a,b,*flags in links])


def reference(g, points, speeds):
    """Independent complete shortest paths + interval feasibility bisection.

    No early stop, edge_best or solver candidate intersections. Feasible sets
    on each edge are the intersections of unions of reachable prefixes and
    suffixes at a given time threshold. Vertices are considered separately.
    """
    g, starts, offsets = snap(g, points, 100)
    adj = {u:[] for u in g.nodes}
    for e in g.edges:
        if e.forward:
            adj[e.u].append((e.v,e.length))
        if e.backward:
            adj[e.v].append((e.u,e.length))
    all_times = []
    for start, offset, v in zip(starts, offsets, speeds):
        ds = {start:offset/v}
        heap = [(offset/v,start)]
        while heap:
            t,u = heappop(heap)
            if t != ds[u]:
                continue
            for dest,w in adj[u]:
                nt = t+w/v
                if nt < ds.get(dest,math.inf):
                    ds[dest] = nt
                    heappush(heap,(nt,dest))
        all_times.append(ds)
    upper = min(max(ds.get(u,math.inf) for ds in all_times) for u in g.nodes)
    if not math.isfinite(upper):
        return upper

    def feasible(t):
        if any(all(ds.get(u,math.inf)<=t for ds in all_times) for u in g.nodes):
            return True
        for e in g.edges:
            common = [(0.,e.length)]
            for ds,v in zip(all_times,speeds):
                intervals = []
                if e.forward and ds.get(e.u,math.inf)<=t:
                    intervals.append((0.,min(e.length,(t-ds[e.u])*v)))
                if e.backward and ds.get(e.v,math.inf)<=t:
                    intervals.append((max(0.,e.length-(t-ds[e.v])*v),e.length))
                common = [(max(a,c),min(b,d)) for a,b in common for c,d in intervals
                          if max(a,c)<=min(b,d)]
                if not common:
                    break
            if common:
                return True
        return False

    lower = 0.
    for _ in range(55):
        mid = (upper+lower)/2
        if feasible(mid):
            upper=mid
        else:
            lower=mid
    return upper


class WeightedRoutingTests(unittest.TestCase):
    def test_analytic_two_source_straight_line(self):
        pts=[BASE,east(1000)]
        g=graph(dict(enumerate(pts)),[(0,1)])
        r=solve(g,pts,speeds=(1.,2.))
        self.assertAlmostEqual(r['travel_seconds'],1000/3,places=5)
        self.assertAlmostEqual(distance(pts[0],(r['latitude'],r['longitude'])),1000/3,places=5)
        self.assertAlmostEqual(r['individual_m'][1],2000/3,places=5)
        self.assertAlmostEqual(r['distance_m'],2000/3,places=5)
        self.assertAlmostEqual(r['individual_seconds'][0],r['individual_seconds'][1],places=6)

    def test_three_sources_slowest_not_nearest_geometric_center(self):
        pts=[BASE,east(1000),east(100)]
        g=graph({0:pts[0],1:pts[1]},[(0,1)])
        r=solve(g,pts,speeds=(1.,2.,1.))
        self.assertAlmostEqual(r['travel_seconds'],1000/3,places=5)
        self.assertAlmostEqual(r['individual_seconds'][2],1000/3-100,places=5)
        self.assertAlmostEqual(r['travel_seconds'],geometric_lower_seconds(pts,(1.,2.,1.)),places=5)

    def test_equal_speeds_and_permutations(self):
        pts=[BASE,east(1000),east(150)]
        g=graph({0:pts[0],1:pts[1]},[(0,1)])
        old=solve(g,pts, speeds=(1.,)*len(pts))
        new=solve(g,pts,speeds=(1.7,)*3)
        self.assertAlmostEqual(old['distance_m']/1.7,new['travel_seconds'],places=6)
        self.assertAlmostEqual(distance((old['latitude'],old['longitude']),(new['latitude'],new['longitude'])),0,places=5)
        speeds=(.8,2.4,1.1)
        expected=solve(g,pts,speeds=speeds)
        for order in itertools.permutations(range(3)):
            got=solve(g,[pts[i] for i in order],speeds=[speeds[i] for i in order])
            self.assertAlmostEqual(expected['travel_seconds'],got['travel_seconds'],places=6)
            for k,i in enumerate(order):
                self.assertAlmostEqual(got['individual_seconds'][k],expected['individual_seconds'][i],places=6)

    def test_connector_time_scaled_per_person(self):
        a,b=BASE,east(1000)
        p=offset_point(a,40,0)
        g=graph({0:a,1:b},[(0,1)])
        r=solve(g,[p,b],speeds=(1.,2.))
        self.assertAlmostEqual(r['snap_m'][0],40,places=5)
        self.assertAlmostEqual(r['travel_seconds'],1040/3,places=5)

    def test_one_way_and_disconnected(self):
        a,b=BASE,east(1000)
        g=graph({0:a,1:b},[(0,1,True,False)])
        r=solve(g,[a,b],speeds=(1.,3.))
        self.assertAlmostEqual(r['travel_seconds'],1000,places=5)
        self.assertAlmostEqual(distance(b,(r['latitude'],r['longitude'])),0,places=5)
        c,d=offset_point(a,1000,0),offset_point(b,1000,0)
        g=graph({0:a,1:b,2:c,3:d},[(0,1),(2,3)])
        self.assertIsNone(solve(g,[a,b,c],speeds=(1.,2.,3.)))

    def test_random_directed_graphs_against_independent_interval_reference(self):
        rng=random.Random(1771)
        for count in (2,3):
            for _ in range(80):
                nodes={i:(.001*(i//4),.001*(i%4)) for i in range(16)}
                links=[]
                for i,j in itertools.combinations(nodes,2):
                    if (j-i==4 or (j-i==1 and i//4==j//4)) and rng.random()<.78:
                        links.append((i,j,*rng.choice([(True,True),(True,False),(False,True)])))
                g=graph(nodes,links)
                points=[nodes[i] for i in rng.sample(sorted({i for pair in links for i in pair[:2]}),count)]
                # Also test edge-interior sources and non-zero snap connectors.
                if rng.random()<.5:
                    a,b,*_=rng.choice(links)
                    points[0]=offset_point(interpolate(nodes[a],nodes[b],.37),8,25)
                speeds=[rng.uniform(.28,3.33) for _ in points]
                expected=reference(g,points,speeds)
                got=solve(g,points,speeds=speeds,trace=False)
                if math.isinf(expected):
                    self.assertIsNone(got)
                else:
                    self.assertIsNotNone(got)
                    self.assertAlmostEqual(got['travel_seconds'],expected,places=6)
                    self.assertAlmostEqual(max(got['individual_seconds']),expected,places=6)
                    self.assertLessEqual(geometric_lower_seconds(points,speeds),expected+1e-6)

    def test_invalid_speed_values(self):
        pts=[BASE,east(100)]
        g=graph(dict(enumerate(pts)),[(0,1)])
        for speeds in ((0,0),(-1,1),(float('nan'),1),(float('inf'),1),(True,1),(1,)):
            with self.subTest(speeds=speeds),self.assertRaises(ValueError):
                solve(g,pts,speeds=speeds)

    def test_time_hysteresis_uses_one_total_budget(self):
        pts=[BASE,east(1000)]
        g=graph(dict(enumerate(pts)),[(0,1)])
        speeds=(1.,2.)
        exact=solve(g,pts,speeds=speeds,preferred=east(342),evaluate_preferred=True)
        # 8.67 s worse at the old point. A 10 s total budget retains it;
        # 5 s does not, regardless of the maximum distance in metres.
        a=select_time_result(exact,pts,{'checked':True},10,speeds)
        b=select_time_result(exact,pts,{'checked':True},5,speeds)
        self.assertTrue(a['held_previous_point'])
        self.assertFalse(b['held_previous_point'])
        self.assertAlmostEqual(a['optimality_gap_seconds'],342-1000/3,places=5)
        self.assertAlmostEqual(b['optimality_gap_seconds'],0,places=6)
        c=select_time_result(exact,pts,{'checked':False,'snap_covered':True,
                'escape_lower_seconds':300.,'safety_seconds':2.},10,speeds)
        self.assertTrue(c['held_previous_point']) # geometric bound itself is exact here


class WeightedBoundTests(unittest.TestCase):
    def test_frontier_bound_against_dense_independent_samples(self):
        rng=random.Random(553)
        side=Side(None,(48.,11.),(48.035,11.))
        for n in (2,3):
            for _ in range(25):
                pts=[(47.98+rng.random()*.075,10.98+rng.random()*.04) for _ in range(n)]
                speeds=[rng.uniform(.28,3.33) for _ in pts]
                bound,clearance=side_bounds(side,pts,speeds)
                for k in range(501):
                    x=(48.+.035*k/500,11.)
                    ds=[distance(p,x) for p in pts]
                    real=min(max([ds[i]/speeds[i],*((ds[i]+ds[j])/(speeds[i]+speeds[j]) for j in range(n) if j!=i)]) for i in range(n))
                    self.assertLessEqual(bound,real+1e-6)
                    self.assertTrue(all(c<=d+1e-6 for c,d in zip(clearance,ds)))

    def test_slow_crossing_source_and_fast_other_source(self):
        pts=[BASE,east(1000)]
        x=east(200)
        # Crossing by the slow source requires 200 s, but the fast source
        # could cross at the global pair bound of 100 s.
        lower,_=weighted_side_bounds([x],0.,pts,(1.,9.))
        self.assertAlmostEqual(lower,100,places=5)
        self.assertAlmostEqual(geometric_lower_seconds(pts,(1.,9.)),100,places=5)

    def test_tile_union_time_certificate_and_snap_clearance(self):
        pts=[BASE,east(1000)]
        speeds=(1.,2.)
        b=(47.95,10.95,48.05,11.05)
        coverage=coverage_for_bbox(b)
        good=coverage.certificate(pts,{'travel_seconds':1000/3,'snap_m':[0,0]},speeds=speeds)
        bad=coverage.certificate(pts,{'travel_seconds':1000/3,'snap_m':[100000,0]},speeds=speeds)
        self.assertTrue(good['checked'])
        self.assertFalse(bad['snap_covered'])
        self.assertGreater(good['escape_lower_seconds'],1000/3)

    def test_weighted_sparse_frontier_and_global_bound(self):
        pts=[BASE,east(500)]
        speeds=(1.,3.)
        g=graph(dict(enumerate(pts)),[(0,1)])
        r=solve(g,pts,speeds=speeds)
        c=TileCoverage(frozenset(point_tile(p) for p in pts))
        candidates=c.candidates(pts,speeds)
        cert=c.certificate(pts,r,candidates,speeds=speeds)
        selected=select_time_result(r,pts,cert,0,speeds)
        self.assertLessEqual(selected['lower_bound_seconds'],125+1e-6)
        self.assertAlmostEqual(r['travel_seconds'],125,places=5)
        self.assertEqual(cert['snap_covered'],all(c.clearance(p)>2 for p in pts))


class WeightedUncertaintyTests(unittest.TestCase):
    def test_uncertainty_uses_individual_times(self):
        a,b=offset_point(BASE,300,270),east(1300)
        g=graph({0:a,1:b},[(0,1)])
        pts=[BASE,east(1000)]
        speeds=(1.,2.)
        accuracy=[10.,20.]
        nominal=select_time_result(solve(g,pts,speeds=speeds),pts,{'checked':True},0,speeds)
        r=estimate(g,coverage_for_bbox((47.95,10.95,48.05,11.05)),pts,accuracy,nominal,speeds,100)
        self.assertEqual(r['uncertainty_status'],'estimated')
        self.assertEqual(r['uncertainty_scenarios'],32)
        point=(nominal['latitude'],nominal['longitude'])
        costs=[]
        for q in scenarios(pts,accuracy):
            # Straight network: independent shortest route = snap offset +
            # distance along the edge to the fixed nominal meeting point.
            from tile_test.routing import nearest
            ts=[]
            for p,v in zip(q,speeds):
                _,f,offset=nearest(g,p)
                ts.append((offset+distance(interpolate(a,b,f),point))/v)
            costs.append(max(ts))
        self.assertAlmostEqual(r['sampled_latest_seconds'],round(max([nominal['travel_seconds'],*costs]),2),places=2)
        self.assertAlmostEqual(r['sampled_earliest_seconds'],round(min([nominal['travel_seconds'],*costs]),2),places=2)
        self.assertEqual(r['time_uncertainty_seconds'],math.ceil(max(abs(t-nominal['travel_seconds']) for t in costs)))

    def test_map_free_local_times_and_uncertainty(self):
        pts=[BASE,east(4),east(9)]
        acc=[10.,20.,30.]
        speeds=[3.6,7.2,10.8]
        groups=group_positions(pts,acc)
        r=local_result(pts,acc,groups,speeds)
        expected=[d/(v/3.6) for d,v in zip(r['individual_m'],speeds)]
        self.assertEqual(r['individual_seconds'],expected)
        self.assertEqual(r['travel_seconds'],max(expected))
        self.assertEqual(r['status'],'co_located')
        self.assertIsNone(r['lower_bound_seconds'])


class ConfigTests(unittest.TestCase):
    def test_new_settings_validation(self):
        flow,_,_=load_ui()
        base={'person_count':3,'tracker_1':'person.a','tracker_2':'person.b','tracker_3':'person.c',
              'endpoint':'https://example.org/api','speed_1':4.5,'speed_2':7.,'speed_3':4.5,'max_area':1000}
        self.assertEqual(flow.validate(base),{})
        self.assertEqual(configured_speeds(base),(4.5,7.,4.5))
        for values in ({'max_area':1001},{'speed_1':-1},{'speed_2':True},{'speed_3':float('nan')}):
            key=next(iter(values))
            self.assertEqual(flow.validate({**base,**values}),{key:'invalid_speed'} if key.startswith('speed_') else {'base':'invalid_number'})


class CoordinatorTimeTests(unittest.IsolatedAsyncioTestCase):
    async def test_mixed_speed_group_and_three_published_times(self):
        pts=[BASE,east(8),east(1000)]
        road=[offset_point(BASE,150,270),east(1150)]
        raw=fixtures.CoordinatorTests.road(road,[(1,2)])
        with tempfile.TemporaryDirectory() as td:
            c=proximity_fixtures.CoordinatorProximityTests().coordinator(td,pts,[10,20,10],raw)
            c.settings.update(speed_1=3.6,speed_2=10.8,speed_3=7.2,optimization_tolerance=0,max_area=1000)
            r=await c._calculate()
            self.assertEqual(r['calculation_mode'],'grouped_network')
            self.assertEqual(r['effective_speeds_kmh'],[3.6,7.2])
            self.assertEqual(r['speeds_kmh'],[3.6,10.8,7.2])
            self.assertNotIn('speed_kmh',r)
            self.assertAlmostEqual(r['travel_seconds'],996/3,places=5)
            self.assertAlmostEqual(r['individual_seconds'][0],r['individual_seconds'][2],places=5)
            self.assertAlmostEqual(r['individual_seconds'][1],r['individual_seconds'][0]/3,places=5)
            self.assertEqual(r['individual_m'][0],r['individual_m'][1])
            self.assertTrue(r['within_tolerance'])
            self.assertEqual(r['uncertainty_scenarios_planned'],32)
            self.assertEqual(r['bound_scope'],'osm_snapshot_model_grouped')
            self.assertNotIn('lower_bound_m',r)

    async def test_full_network_time_and_sensor_attributes(self):
        pts=[BASE,east(100),east(1000)]
        raw=fixtures.CoordinatorTests.road([offset_point(BASE,150,270),east(1150)],[(1,2)])
        with tempfile.TemporaryDirectory() as td:
            c=proximity_fixtures.CoordinatorProximityTests().coordinator(td,pts,[5,5,5],raw)
            c.settings.update(speed_1=3.6,speed_2=3.6,speed_3=7.2,optimization_tolerance=0,max_area=1000)
            r=await c._calculate()
            self.assertEqual(r['status'],'optimal_model')
            self.assertAlmostEqual(r['travel_seconds'],1000/3,places=5)
            self.assertAlmostEqual(r['lower_bound_seconds'],r['upper_bound_seconds'],places=6)
            self.assertEqual(r['minutes'],round(1000/3/60,2))
            self.assertEqual(r['optimality_gap_seconds'],0)
            self.assertEqual(len(r['individual_seconds']),3)
            self.assertEqual(r['uncertainty_scenarios_planned'],56)
            self.assertLessEqual(len(c.calls),1)
            self.assertEqual(r['search_area_limit_km2'],1000)

    async def test_unequal_speed_detour_expands_and_matches_full_graph(self):
        from tile_test.tiles import tile_bbox
        from tile_test.routing import from_osm
        k=point_tile((47.95,56.36))
        s,w,n,e=tile_bbox(k)
        mid=(s+n)/2
        width,height=e-w,n-s
        pts=[(mid,w+.2*width),(mid,w+1.8*width),(mid+.002,w+.2*width)]
        roadpts=pts+[(n+.2*height,w+.2*width),(n+.2*height,w+1.8*width)]
        raw=fixtures.CoordinatorTests.road(roadpts,[(1,3),(3,4),(4,5),(5,2)])
        speeds=(1.,2.,.7)
        expected=reference(from_osm(raw),pts,speeds)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.settings.update(speed_1=3.6,speed_2=7.2,speed_3=2.52,optimization_tolerance=0)
            for _ in range(45):
                before=len(c.calls)
                r,checked,reason=await c.search_tiles(pts)
                self.assertLessEqual(len(c.calls)-before,1)
                if r and r['within_tolerance']:
                    break
            self.assertIsNotNone(r)
            self.assertTrue(r['within_tolerance'],reason)
            self.assertAlmostEqual(r['travel_seconds'],expected,places=6)
            self.assertEqual(len(c.calls),len(set(c.calls)))

    async def test_speed_change_invalidates_previous_result_even_at_rest(self):
        pts=[BASE,east(4),east(9)]
        with tempfile.TemporaryDirectory() as td:
            c=proximity_fixtures.CoordinatorProximityTests().coordinator(td,pts,[10,10,10])
            c.settings.update(speed_1=3.6,speed_2=3.6,speed_3=3.6)
            old=await c._calculate()
            c.settings['speed_3']=1.8
            new=await c._calculate()
            self.assertNotEqual(old['travel_seconds'],new['travel_seconds'])
            self.assertEqual(new['individual_seconds'][2],old['individual_seconds'][2]*2)

if __name__=='__main__':
    unittest.main()
