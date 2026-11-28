"""v0.3.6: relaxed attachment bounds and directional partial closures."""
import math
import time
import unittest
from dataclasses import replace
from test_traffic import BASE, CAP, Feature, Matcher, Tile, east, profiles, raw, solve_profiles, xyz, FakeClient, Run, route
from test_graph_bounds import pos, KEY
from tile_test.routing import interpolate, distance, SnapError
from tile_test.graph_bounds import OpenNodeIndex
from tile_test.search import TileCoverage
from tile_test.bounds import select_time_result
from tile_test.traffic.optimization import bounds_and_incumbent, witness
from tile_test.traffic.matching import Observation


def graph_case(modes):
    # Open attachments are beyond opposite edges of the loaded tile. All
    # candidate snaps lie strictly within the downloaded area.
    a,b,c,d,e,f=[pos(x,.5) for x in (.2,.35,.5,.7,-.1,1.1)]
    ways=[((5,1,2,3,4,6),{'maxspeed':'18'})]
    pp=profiles(raw([a,b,c,d,e,f],ways));g=pp['car'].graph
    coverage=TileCoverage(frozenset({KEY}));points=[a,d] if len(modes)==2 else [a,b,c,d][:len(modes)]
    speeds=[0 if m=='stationary' else CAP if m=='car' else 5/3.6 for m in modes]
    args=dict(profiles=pp,points=points,modes=modes,speeds=speeds,max_snap=10,
              index=OpenNodeIndex.build(g,coverage),coverage=coverage,candidates=coverage.candidates(points,speeds))
    # One known congested middle arc; no fully verified nearest-snap witness.
    arc=pp['car'].by_edge[2][0];k=(arc.edge,arc.forward);t=arc.base_time_s*2
    return args,{k:Observation(t,t,t,'vector')},{k:t},[a,b,c,d,e,f],ways


class OptimisticBounds(unittest.TestCase):
    def test_relaxed_bound_stronger_and_safe_against_extended_graph(self):
        for modes in (['car','stationary'],['car','walking'],['car','walking','car'],['car','walking','car','walking']):
            with self.subTest(modes=modes):
                args,obs,costs,points,ways=graph_case(modes);pp=args['profiles'];sources={i for i,m in enumerate(modes) if m=='car'}
                nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources=sources)
                upper,low,bb,relaxed=bounds_and_incumbent(args,pp['car'],obs,costs,{},sources,nominal,nb)
                self.assertIsNone(upper);self.assertTrue(relaxed);self.assertIsNotNone(low)
                self.assertTrue(bb['optimistic_boundary']);self.assertEqual(bb['snap_domain'],'full_radius')
                self.assertEqual(bb['nodes'],2)
                cov=args['coverage'];cand=args['candidates'];p=args['points'];s=args['speeds']
                geom=select_time_result(low,p,cov.certificate(p,low,cand,speeds=s),0,s)['lower_bound_seconds']
                joint=select_time_result(low,p,cov.certificate(p,low,cand,speeds=s,graph_bounds=bb),0,s)['lower_bound_seconds']
                self.assertGreaterEqual(joint,geom)
                if len(modes)<4: self.assertGreater(joint,geom)
                self.assertLessEqual(joint,low['travel_seconds']+1e-7)
                # A genuinely new way connects only the two open attachments.
                # No existing arc costs or snap domain are changed.
                full=profiles(raw(points+[pos(-.1,1.1),pos(1.1,1.1)],ways+[((5,7,8,6),{'maxspeed':'160'})]))
                ref,_=solve_profiles(full,p,modes,s,10,car_times=costs,traffic_sources=sources)
                self.assertIsNotNone(ref);self.assertLessEqual(joint,ref['travel_seconds']+1e-6)

    def test_full_snap_radius_required_even_when_chosen_snap_is_covered(self):
        args,obs,costs,_,_=graph_case(['car','stationary']);pp=args['profiles']
        args['candidates']=[replace(c,clearance_m=(5.,5.)) for c in args['candidates']]
        nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources={0})
        _,low,bb,relaxed=bounds_and_incumbent(args,pp['car'],obs,costs,{}, {0},nominal,nb)
        self.assertTrue(relaxed);self.assertIsNotNone(low)
        self.assertEqual(bb['skip_reason'],'snap_not_covered');self.assertNotIn('source_bounds',bb)

    def test_no_index_no_graph_certificate(self):
        args,obs,costs,_,_=graph_case(['car','walking']);args['index']=None;pp=args['profiles']
        nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources={0})
        _,_,bb,relaxed=bounds_and_incumbent(args,pp['car'],obs,costs,{}, {0},nominal,nb)
        self.assertTrue(relaxed);self.assertNotIn('source_bounds',bb)


class PartialClosures(unittest.TestCase):
    def setUp(self):
        self.a,self.b=BASE,east(BASE,1000)
        self.pp=profiles(raw([self.a,self.b],[((1,2),{'maxspeed':'36'})]))
        self.base=self.pp['car'].arcs[0].base_time_s
        self.piece=((0.,.4,self.base),(.4,.6,math.inf),(.6,1.,self.base))
        self.costs={(0,f):math.inf for f in (True,False)}
        self.pieces={(0,f):self.piece for f in (True,False)}
    def p(self,f): return interpolate(self.a,self.b,f)
    def fixed(self,a,b,**kw):
        return solve_profiles(self.pp,[self.p(a),self.p(b)],['car','stationary'],[CAP,0],5,**kw)[0]
    def test_open_parts_can_be_start_and_target_but_never_cross_closed_middle(self):
        for a,b in ((.1,.3),(.3,.1),(.7,.9),(.9,.7)):
            r=self.fixed(a,b,car_times=self.costs,car_pieces=self.pieces)
            self.assertIsNotNone(r);self.assertAlmostEqual(r['travel_seconds'],.2*self.base,places=5)
        self.assertIsNone(self.fixed(.1,.9,car_times=self.costs,car_pieces=self.pieces))
        with self.assertRaises(SnapError): self.fixed(.1,.5,car_times=self.costs,car_pieces=self.pieces)
        with self.assertRaises(SnapError): self.fixed(.5,.9,car_times=self.costs,car_pieces=self.pieces)
    def test_direction_isolated_and_tiny_end_closure(self):
        r=self.fixed(.9,.1,car_times={(0,True):math.inf},car_pieces={(0,True):self.piece})
        self.assertAlmostEqual(r['travel_seconds'],.8*self.base,places=5)
        self.assertIsNone(self.fixed(.1,.9,car_times={(0,True):math.inf},car_pieces={(0,True):self.piece}))
        end=((0.,.995,self.base),(.995,1.,math.inf))
        r=self.fixed(.1,.9,car_times={(0,True):math.inf},car_pieces={(0,True):end})
        self.assertAlmostEqual(r['travel_seconds'],.8*self.base,places=5)
    def test_continuous_meeting_on_open_subsegment(self):
        for a,b,meet in ((.1,.3,.2),(.7,.9,.8)):
            r,_=solve_profiles(self.pp,[self.p(a),self.p(b)],['car','car'],[CAP,CAP],5,car_times=self.costs,car_pieces=self.pieces)
            self.assertIsNotNone(r);self.assertAlmostEqual(r['travel_seconds'],.1*self.base,places=5)
            self.assertLess(distance(self.p(meet),(r['latitude'],r['longitude'])),.001)
        r,_=solve_profiles(self.pp,[self.p(.1),self.p(.9)],['car','car'],[CAP,CAP],5,car_times=self.costs,car_pieces=self.pieces)
        self.assertIsNone(r)
    def test_walker_can_meet_car_on_open_side_not_cross_closure(self):
        r,_=solve_profiles(self.pp,[self.p(.1),self.p(.9)],['car','walking'],[CAP,5/3.6],5,car_times=self.costs,car_pieces=self.pieces,traffic_sources={0})
        self.assertIsNotNone(r)
        self.assertLessEqual(distance(self.a,(r['latitude'],r['longitude'])),.4*1000+1e-3)
        self.assertAlmostEqual(r['travel_seconds'],.5*1000/(5/3.6),places=3)
    def test_vector_match_and_incumbent_on_open_part(self):
        fs=tuple(Feature((self.p(a),self.p(b)),'residential',0. if closed else 1.,0. if closed else 36.,closed,True)
                 for a,b,closed in ((0,.4,False),(.4,.6,True),(.6,1,False)))
        matcher=Matcher(self.pp['car']);tiles={t:Tile(fs,time.monotonic()+120) for t in matcher.edge_tiles(0)}
        obs,pieces,_,_=matcher.observations(tiles,{})
        self.assertEqual(obs[0,True].estimate,math.inf);self.assertEqual(obs[0,True].state,'vector')
        self.assertAlmostEqual(sum(b-a for a,b in obs[0,True].closed),.2,places=4)
        costs,pieces=matcher.cost_overlay(obs,pieces)
        args=dict(profiles=self.pp,points=[self.p(.1),self.p(.3)],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        nominal,nb=solve_profiles(**args,car_times=costs,car_pieces=pieces,traffic_sources={0})
        self.assertTrue(witness(nominal,args,self.pp['car'],obs,{0}))
        upper,low,_,relaxed=bounds_and_incumbent(args,self.pp['car'],obs,costs,pieces,{0},nominal,nb)
        self.assertIsNotNone(upper);self.assertFalse(relaxed);self.assertAlmostEqual(upper['travel_seconds'],low['travel_seconds'])
    def test_infinite_piece_total_validation(self):
        for costs,pieces in (({(0,True):self.base},{(0,True):self.piece}),({(0,True):math.inf},{(0,True):((0.,1.,self.base),)})):
            with self.assertRaises(ValueError): self.fixed(.1,.3,car_times=costs,car_pieces=pieces)


class GapFallback(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args): return fn(*args)
    async def test_small_gaps_have_incumbent_and_are_reported_separately(self):
        a,b=BASE,east(BASE,100);pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));m=Matcher(pp['car'])
        f=tuple(Feature((interpolate(a,b,l),interpolate(a,b,r)),'residential',.5,18.,False,True) for l,r in ((.01,.49),(.51,.99)))
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0],max_snap=5)
        initial,bb=solve_profiles(**args);tile=xyz(a);client=FakeClient({('vector',tile):f})
        result,_,meta,_=await route(client,{},Run.start(),m,self.execute,args,initial,bb,{0})
        self.assertEqual(client.calls,[('vector',tile)]);self.assertIsNotNone(meta['traffic_incumbent_seconds'])
        self.assertAlmostEqual(meta['traffic_path_osm_gap_fallback_m'],4.,places=1)
        self.assertAlmostEqual(meta['traffic_path_vector_observed_m'],96.,places=1)
        self.assertAlmostEqual(result['travel_seconds'],19.6,places=3)
    async def test_cumulative_and_single_gaps_have_no_length_limit(self):
        a,b=BASE,east(BASE,100);pp=profiles(raw([a,b],[((1,2),{})]));m=Matcher(pp['car'])
        for parts in (((.025,.49),(.51,.975)),((0.,.48),(.52,1.))):
            fs=tuple(Feature((interpolate(a,b,l),interpolate(a,b,r)),'residential',.5,15.,False,True) for l,r in parts)
            obs,_,_,_=m.observations({xyz(a):Tile(fs,100.)},{})
            self.assertEqual(obs[0,True].state,'vector_fallback');self.assertTrue(obs[0,True].fallback)
            self.assertEqual(obs[0,True].hi,obs[0,True].estimate)


class ExtensionReference(unittest.TestCase):
    def test_actual_shortcut_and_rematch_fallback(self):
        # A long, slow U-shaped road has two open attachments; a new fast
        # road outside the coverage connects them. It really improves ETA.
        p=[pos(.9,.2),pos(.3,.5),pos(.9,.8),pos(1.05,.2),pos(1.05,.8)]
        ways=[((4,1,2,3,5),{'maxspeed':'18'})]
        pp=profiles(raw(p,ways));cov=TileCoverage(frozenset({KEY}));points=[p[0],p[2]];speeds=[CAP,0]
        args=dict(profiles=pp,points=points,modes=['car','stationary'],speeds=speeds,max_snap=10,
                  index=OpenNodeIndex.build(pp['car'].graph,cov),coverage=cov,candidates=cov.candidates(points,speeds))
        full=profiles(raw(p,ways+[((4,5),{'maxspeed':'160'})]))
        for edge,forward,factor in ((1,True,2.),(0,False,10.)):
            arc=next(a for a in pp['car'].by_edge[edge] if a.forward==forward);k=(edge,forward);t=factor*arc.base_time_s
            obs={k:Observation(t,t,t,'vector')};costs={k:t}
            nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources={0})
            upper,low,bb,relaxed=bounds_and_incumbent(args,pp['car'],obs,costs,{}, {0},nominal,nb)
            joint=select_time_result(low,points,cov.certificate(points,low,args['candidates'],speeds=speeds,graph_bounds=bb),0,speeds)['lower_bound_seconds']
            ref,_=solve_profiles(full,points,args['modes'],speeds,10,car_times=costs,traffic_sources={0})
            rematch,_=solve_profiles(full,points,args['modes'],speeds,10)
            self.assertIsNone(upper);self.assertTrue(relaxed);self.assertLessEqual(joint,ref['travel_seconds']+1e-6)
            self.assertEqual(bb['rematch_static_scale'],factor)
            self.assertLessEqual(joint/factor,rematch['travel_seconds']+1e-6)
            if edge==1: self.assertLess(ref['travel_seconds'],nominal['travel_seconds'])
            else: self.assertGreater(joint,rematch['travel_seconds'])  # demonstrates the frozen-cost scope

    def test_no_cost_penalties_has_unit_rematch_scale(self):
        args,_,_,_,_=graph_case(['car','stationary']);pp=args['profiles'];arc=pp['car'].arcs[0];k=(arc.edge,arc.forward)
        obs={k:Observation(arc.base_time_s,arc.base_time_s,arc.base_time_s,'partial_vector')}
        nominal,nb=solve_profiles(**args)
        _,_,bb,relaxed=bounds_and_incumbent(args,pp['car'],obs,{}, {},{0},nominal,nb)
        self.assertTrue(relaxed);self.assertEqual(bb['rematch_static_scale'],1.)

    def test_same_edge_snap_change_not_confused_with_original_projection(self):
        # Both directions closed at the start projection. The nearest
        # admissible original OSM endpoint is still within max_snap.
        a,b=BASE,east(BASE,100);pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]));base=pp['car'].arcs[0].base_time_s
        start=interpolate(a,b,.95);target=interpolate(a,b,.97)
        args=dict(profiles=pp,points=[start,target],modes=['car','stationary'],speeds=[CAP,0],max_snap=15)
        static,_=solve_profiles(**args)
        cost={(0,True):math.inf,(0,False):math.inf};piece=((0.,.9,base),(.9,.96,math.inf),(.96,1.,base))
        r,_=solve_profiles(**args,car_times=cost,car_pieces={k:piece for k in cost})
        self.assertIsNotNone(r);self.assertEqual(r['traffic_snap_edges'],static['traffic_snap_edges'])
        self.assertNotEqual(r['traffic_snap_positions'],static['traffic_snap_positions'])
        self.assertAlmostEqual(r['traffic_snap_positions'][0][0][1],1.)


class CoordinatorPublication(unittest.IsolatedAsyncioTestCase):
    async def test_relaxed_optimistic_boundary_reaches_published_diagnostics(self):
        import tempfile
        import test_tiles as fixtures
        from test_mode_switches import init_modes
        from osm_fixtures import subset_raw
        from tile_test.tiles import tile_bbox
        # A matched feature with no usable speed leaves a genuinely
        # unresolved path section: no incumbent, but the optimistic boundary
        # should still be computed and published while Overpass is blocked.
        args,_,_,pts,ways=graph_case(['car','stationary']);data=raw(pts,ways)
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,data,limit=100)
            init_modes(c,2);c.set_mode(0,'car',True);c.set_mode(1,'stationary',True);c.set_traffic(0,True)
            c.settings['max_snap']=10;c.settings['optimization_tolerance']=10
            c.tile_disk.write(KEY,fixtures.record(KEY,subset_raw(data,tile_bbox(KEY))['elements'],when=time.time()))
            a,b=pts[1],pts[2]
            feature=Feature((interpolate(a,b,.25),interpolate(a,b,.75)),'residential',None,None,False,True)
            tile=xyz(a);c.traffic_client=FakeClient({('vector',tile):(feature,)})
            c.next_fetch=time.time()+600
            async def blocked(bbox): raise mod.FetchDeferred('Overpass cooldown active')
            c.download_tile=blocked
            result,_,_=await c.search_tiles(args['points'])
            self.assertIsNotNone(result);self.assertIsNone(result['traffic_incumbent_seconds'])
            self.assertTrue(result['traffic_optimistic_boundary_relaxed'])
            self.assertEqual(result['traffic_optimistic_boundary_scope'],'frozen_matched_costs')
            self.assertGreater(result['traffic_optimistic_boundary_seconds'],0.)
            self.assertLessEqual(result['traffic_rematch_lower_seconds'],result['traffic_joint_lower_seconds']+1e-8)
            self.assertFalse(result['traffic_joint_model_within_tolerance'])
            self.assertFalse(result['traffic_verified'])
            out=mod.publication_data({**result,'status':'provisional'})
            self.assertNotIn('traffic_snap_positions',out);self.assertNotIn('route_paths',out)
            self.assertEqual(out['traffic_optimistic_boundary_scope'],'frozen_matched_costs')
            self.assertLessEqual(out['traffic_optimistic_boundary_seconds'],result['traffic_optimistic_boundary_seconds']+1e-8)
