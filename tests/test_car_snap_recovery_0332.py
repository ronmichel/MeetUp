"""Directed time-optimal finite snap-domain regressions."""
import math
import unittest
from types import SimpleNamespace
from test_car_profile import BASE,east,raw,profiles,CAR_CAP_KMH
from tile_test.driving import solve_profiles,car_attachment_choices
from tile_test.routing import distance, SnapError
from tile_test.graph_bounds import OpenNodeIndex
from tile_test.search import TileCoverage, point_tile
from tile_test.traffic.optimization import bounds_and_incumbent
from tile_test.traffic.matching import Observation

CAP=CAR_CAP_KMH/3.6
def north(p,m): return (p[0]+math.degrees(m/6371008.8),p[1])

def solve(pp,start,target,radius=100,walk=5.,**kw):
    return solve_profiles(pp,[start,target],['car','stationary'],[CAP,0.],radius,
                          optimize_car_snaps=True,connector_speeds=(walk/3.6,0.),**kw)

class CarSnapRecoveryTests(unittest.TestCase):
    def test_disconnected_nearest_start_recovers_and_pays_walk(self):
        # Nearest road is an isolated cul-de-sac. A farther parallel road
        # actually reaches the target.
        a=BASE;b=east(a,400);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,east(a,25),c,d],[((1,2),{}),((3,4),{'maxspeed':'36'})]))
        nearest,_=solve_profiles(pp,[a,d],['car','stationary'],[CAP,0.],100)
        self.assertIsNone(nearest)
        result,_=solve(pp,a,d,walk=6.)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['car_start_walk_seconds'][0],distance(a,c)/(6/3.6),places=4)
        self.assertAlmostEqual(result['car_drive_seconds'][0],distance(c,d)/10.,places=4)
        self.assertAlmostEqual(result['travel_seconds'],sum(result[k][0] for k in ('car_start_walk_seconds','car_drive_seconds','car_target_walk_seconds')))
        self.assertGreater(result['snap_candidate_counts'][0],1)

    def test_faster_farther_start_even_when_nearest_is_connected(self):
        a=BASE;b=east(a,1000);c=north(a,30);d=north(b,30)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'10'}),((3,4),{'maxspeed':'100'}),((2,4),{'maxspeed':'10'})]))
        nearest,_=solve_profiles(pp,[a,d],['car','stationary'],[CAP,0.],100)
        r,_=solve(pp,a,d)
        self.assertLess(r['travel_seconds'],nearest['travel_seconds']/2)
        self.assertGreater(r['car_start_walk_seconds'][0],0)
        self.assertGreater(r['car_drive_seconds'][0],0)

    def test_target_zone_expanded_radius_walk_at_drivers_speed(self):
        a=BASE;b=east(a,1000);target=north(b,220)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        with self.assertRaises(SnapError):
            solve(pp,a,target)
        r,_=solve(pp,a,target,walk=6.,snap_radii=(100.,500.))
        self.assertEqual((r['latitude'],r['longitude']),target)
        self.assertAlmostEqual(r['car_target_walk_seconds'][0],distance(b,target)/(6/3.6),places=3)
        self.assertAlmostEqual(r['car_drive_seconds'][0],distance(a,b)/10.,delta=.01)
        self.assertEqual(r['individual_seconds'][1],0)
        self.assertEqual(r['snap_domain_m'],[100.,500.])

    def test_closure_and_directed_attachment(self):
        a=BASE;b=east(a,1000);c=north(a,60);d=north(b,60)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36','oneway':'yes'}),((4,3),{'maxspeed':'36','oneway':'yes'})]))
        r,_=solve(pp,b,a)
        self.assertIsNotNone(r)
        self.assertGreater(r['car_start_walk_seconds'][0],0)
        self.assertGreater(r['car_target_walk_seconds'][0],0)
        self.assertTrue(all(f for _,f,_,_ in r['route_paths'][0]))
        # Blocking both ways cannot be bypassed by a stale snap hint.
        costs={(arc.edge,arc.forward):math.inf for arc in pp['car'].arcs}
        with self.assertRaises(SnapError):
            solve(pp,b,a,car_times=costs,snap_hints={(0,False):d})

    def test_traffic_bounds_use_selected_attachments_and_same_walk_cost(self):
        a=BASE;b=east(a,1000);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((3,4),{'maxspeed':'36'})]))
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0.],max_snap=100,
                  optimize_car_snaps=True,connector_speeds=(5./3.6,0.))
        prof=pp['car']
        costs={k:v for k,v in prof.base_times.items()}
        # All costs known except on the unused parallel street.
        obs={k:Observation(v,v,v,'vector') for k,v in costs.items() if k[0]==0}
        nominal,nb=solve_profiles(**args,car_times=costs,traffic_sources={0})
        upper,lower,_,relaxed=bounds_and_incumbent(args,prof,obs,costs,{}, {0},nominal,nb)
        self.assertIsNotNone(upper);self.assertIsNotNone(lower)
        self.assertFalse(relaxed)
        self.assertAlmostEqual(upper['travel_seconds'],lower['travel_seconds'])
        self.assertEqual(upper['traffic_snap_edges'][0],[0])

    def test_history_is_revalidated_and_cannot_cross_barrier(self):
        a=BASE;b=east(a,1000);c=north(a,50);d=north(b,50)
        w=north(east(a,-100),25);e=north(east(b,100),25)
        pp=profiles(raw([a,b,c,d,w,e],[((1,2),{}),((3,4),{}),((5,6),{'highway':'path','barrier':'fence'})]))
        choices=car_attachment_choices(pp['car'],a,100,hint=c)
        self.assertTrue(choices)
        self.assertTrue(all(j==0 for j,f,off in choices))

    def test_a_star_agrees_with_unpruned_multi_source_reference(self):
        import random
        rng=random.Random(332)
        pts=[north(east(BASE,65*(i%5)),65*(i//5)) for i in range(25)]
        for trial in range(80):
            ways=[((i+1,j+1),{'oneway':rng.choice(['yes','no','-1']),'maxspeed':str(rng.choice([15,30,60,100]))})
                  for i in range(25) for j in range(i+1,25) if j-i==5 or (j-i==1 and i//5==j//5)]
            pp=profiles(raw(pts,ways))
            a,b=rng.sample(pts,2);walk=rng.choice([1.,5.,12.])
            r,_=solve(pp,a,b,walk=walk)
            reference,_=solve(pp,a,b,walk=walk,fixed_astar=False)
            self.assertEqual(r is None,reference is None)
            if r:
                self.assertAlmostEqual(r['travel_seconds'],reference['travel_seconds'],places=7)
                self.assertAlmostEqual(r['travel_seconds'],sum(r[k][0] for k in ('car_start_walk_seconds','car_drive_seconds','car_target_walk_seconds')),places=7)


class RecoveryCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    async def test_expanded_gps_and_target_domain_and_budget(self):
        import tempfile
        from test_mode_switches import init_modes
        import test_tiles as fixtures
        from tile_test.tiles import tile_bbox
        key=point_tile(BASE);south,west,n,e=tile_bbox(key)
        a=((south+n)/2,(west+e)/2);b=east(a,600)
        start=north(a,155);target=north(b,210)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw([a,b],[((1,2),{'maxspeed':'36'})]),limit=100)
            init_modes(c,2);c.set_mode(0,'car',True);c.set_mode(1,'stationary',True)
            c.settings['speed_1']=6.;c.gps_accuracy=[100.,0.]
            c.set_mixed_routing(0,True)
            r,checked,reason=await c.search_tiles([start,target])
            self.assertIsNotNone(r,reason)
            self.assertTrue(r['snap_recovery_expanded'])
            # Preserve the original native Taxi regression: the physical
            # access walk is charged, and its own GPS domain is not widened.
            from tile_test.multimodal_runtime import inputs,pack
            pp,_,plan=c._layered_static_memo
            native=plan.native
            self.assertTrue(native.feasible)
            native_data=pack(pp,inputs(c,[start,target]),native,native.result)
            self.assertEqual(native_data['snap_domain_m'],[200.,500.])
            self.assertAlmostEqual(native_data['car_start_walk_seconds'][0],155/(6./3.6),delta=.1)
            self.assertAlmostEqual(native_data['car_target_walk_seconds'][0],210/(6./3.6),delta=.1)
            self.assertEqual((native_data['latitude'],native_data['longitude']),target)
            # The production result must also compare the independently
            # recovered strict Car reference. Its free correction is not
            # an uncharged walk within the native Taxi hypothesis.
            self.assertEqual(r['multimodal_reference_modes'],['car','stationary'])
            self.assertEqual(r['snap_domain_m'],[600.,500.])
            self.assertEqual(r['multimodal_selected_snap_domain_m'],[600.,500.])
            self.assertEqual(r['multimodal_search_snap_domain_m'],[600.,500.])
            self.assertAlmostEqual(r['snap_m'][0],155.,delta=.1)
            self.assertEqual(r['car_start_walk_seconds'][0],0.)
            self.assertAlmostEqual(r['car_target_walk_seconds'][0],210/(6./3.6),delta=.1)
            self.assertAlmostEqual(r['travel_seconds'],60.+210/(6./3.6),delta=.1)
            self.assertAlmostEqual(native_data['travel_seconds']-r['travel_seconds'],155/(6./3.6),delta=.1)
            self.assertEqual(r['multimodal_eta_scope'],'conditional_vehicle_gps_hypothesis')
            self.assertTrue(r['multimodal_position_assumption_uncertain'])
            self.assertAlmostEqual(r['multimodal_assumed_gps_correction_m'][0],155.,delta=.1)
            self.assertEqual(r['multimodal_position_hypothesis'][0],'strict_vehicle_position')
            self.assertIsNotNone(r['multimodal_physical_access_upper_seconds'])
            self.assertGreaterEqual(r['multimodal_physical_access_upper_seconds'],r['travel_seconds'])
            self.assertTrue(r['snap_recovery_uncertain'])
            self.assertFalse(checked)
            self.assertEqual((r['latitude'],r['longitude']),target)
            self.assertEqual(len(c.calls),1)

    async def test_pending_walking_recovery_does_not_block_expanded_zone(self):
        import tempfile,time
        from unittest.mock import patch
        from test_mode_switches import init_modes
        import test_tiles as fixtures
        from test_local_snap_recovery import KEY,xy
        a,b,walker,target=xy(-300),xy(300),xy(-100),xy(300,210)
        data=raw([a,b],[((1,2),{'maxspeed':'36'})])
        for success in (True,False):
            with self.subTest(success=success), tempfile.TemporaryDirectory() as td:
                c,mod=fixtures.CoordinatorTests().make(td,limit=1000)
                init_modes(c,3)
                c.trackers=['person.driver','person.walker','zone.target']
                c.settings.update(tracker_1=c.trackers[0],tracker_2=c.trackers[1],tracker_3=c.trackers[2])
                c.gps_accuracy=[5.,5.,0.]
                c.set_travel_mode(0,'taxi')
                c.set_mode(2,'stationary',True)
                await c.activate({KEY:fixtures.record(KEY,data['elements'],when=time.time())})
                actual=mod.solve_profiles
                domains=[]
                frontier=(KEY[0],KEY[1]+1)
                def staged(**kwargs):
                    domain=kwargs['snap_radii'];domains.append(domain)
                    # Stage 2 has failed but an open walking component can
                    # still become usable with an expanded zone attachment.
                    if domain[2]==100. or not success:
                        return None,{'skip_reason':'no_route'}
                    return actual(**kwargs)
                with patch.object(c,'layered_taxi',return_value=False), \
                     patch.object(mod,'solve_profiles',side_effect=staged), \
                     patch.object(mod,'walking_start_recovery',return_value=({},True,(frontier,))):
                    result,_=await c.run_mixed_solver([a,walker,target])
                self.assertEqual([d[2] for d in domains],[100.,500.])
                if success:
                    self.assertIsNotNone(result)
                    self.assertTrue(result['snap_recovery_expanded'])
                    self.assertFalse(c._fixed_progress.get('walking_snap_network_pending',False))
                    self.assertEqual(result['snap_domain_m'][2],500.)
                else:
                    self.assertIsNone(result)
                    self.assertTrue(c._fixed_progress['walking_snap_network_pending'])
                    self.assertIn(frontier,c._fixed_progress['gps_snap_frontier_keys'])

    async def test_zone_only_expansion_does_not_imply_gps_uncertainty(self):
        import tempfile
        from test_mode_switches import init_modes
        import test_tiles as fixtures
        from tile_test.tiles import tile_bbox
        key=point_tile(BASE);south,west,n,e=tile_bbox(key)
        a=((south+n)/2,(west+e)/2);b=east(a,600);target=north(b,210)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw([a,b],[((1,2),{'maxspeed':'36'})]),limit=100)
            init_modes(c,2);c.trackers=['person.driver','zone.target']
            c.settings.update(tracker_1='person.driver',tracker_2='zone.target',car_target_recovery_m=250)
            c.set_mode(0,'car',True)
            c.gps_accuracy=[0.,0.]
            r,_,reason=await c.search_tiles([a,target])
            self.assertIsNotNone(r,reason)
            self.assertTrue(r['snap_recovery_expanded'])
            self.assertFalse(r['snap_recovery_uncertain'])
            self.assertEqual(r['snap_domain_m'],[100.,250.])
            self.assertEqual(r['car_connector_speed_kmh'],[5.,None])


class OptionalMixedStartTests(unittest.TestCase):
    def test_switch_off_does_not_walk_to_faster_parallel_start(self):
        a=BASE;b=east(a,1000);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'10'}),((3,4),{'maxspeed':'100'}),((2,4),{'maxspeed':'10'})]))
        off,_=solve(pp,a,d,car_start_walk=(False,False))
        on,_=solve(pp,a,d,car_start_walk=(True,False))
        self.assertIsNotNone(off);self.assertIsNotNone(on)
        self.assertEqual(off['car_start_walk_seconds'][0],0.)
        self.assertAlmostEqual(off['car_start_snap'][0][0],a[0])
        self.assertGreater(on['car_start_walk_seconds'][0],0.)
        self.assertLess(on['travel_seconds'],off['travel_seconds'])
        self.assertGreaterEqual(off['car_target_walk_seconds'][0],0.)

    def test_target_walk_is_mandatory_even_with_mixed_start_disabled(self):
        a=BASE;b=east(a,1000);target=north(b,210)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        for enabled in (False,True):
            r,_=solve(pp,a,target,walk=6.,snap_radii=(100.,500.),car_start_walk=(enabled,False))
            self.assertIsNotNone(r)
            self.assertEqual((r['latitude'],r['longitude']),target)
            self.assertAlmostEqual(r['car_target_walk_seconds'][0],distance(b,target)/(6/3.6),places=3)
            self.assertEqual(r['individual_seconds'][1],0.)
            self.assertAlmostEqual(r['travel_seconds'],sum(r[k][0] for k in ('car_start_walk_seconds','car_target_walk_seconds','car_start_snap_correction_seconds','car_drive_seconds')))

    def test_no_physical_walk_in_gps_recovery_when_off(self):
        a=BASE;b=east(a,1000);c=north(a,155);d=north(b,155)
        pp=profiles(raw([c,d],[((1,2),{'maxspeed':'36'})]))
        r,_=solve(pp,a,d,car_start_walk=(False,False),recover_car_start=True,snap_radii=(200.,100.))
        self.assertIsNotNone(r)
        self.assertEqual(r['car_start_walk_seconds'][0],0.)
        self.assertEqual(r['car_start_snap_correction_seconds'][0],0.)
        self.assertAlmostEqual(r['travel_seconds'],distance(c,d)/10.,places=4)
        self.assertAlmostEqual(r['individual_m'][0],distance(c,d),places=4)
        self.assertAlmostEqual(r['snap_m'][0],distance(a,c),places=4)
        self.assertGreater(r['car_drive_seconds'][0],0.)

    def test_strict_gps_selects_longer_local_network_without_physical_walk(self):
        from tile_test.driving import strict_gps_choices
        a=BASE;b=east(a,30);c=north(a,70);d=east(c,1000)
        e=north(a,10);f=north(c,10)
        pp=profiles(raw([a,b,c,d,e,f],[((1,2),{}),((3,4),{'maxspeed':'36'}),
                       ((5,6,3),{'highway':'service','service':'driveway','motorcar':'yes'})]))
        roots,_=strict_gps_choices(pp['car'],a,100.)
        self.assertNotEqual(roots[0][0],0)
        self.assertAlmostEqual(roots[0][2],70.,places=3)
        normal,competing=strict_gps_choices(pp['car'],a,20.,comparison_radius=100.)
        self.assertFalse(normal)
        self.assertTrue(competing)
        # The larger component must have a projection inside the bounded
        # comparison domain; a remote globally larger component cannot win.
        nearest,_=strict_gps_choices(pp['car'],a,20.)
        self.assertEqual(nearest[0][0],0)
        result,_=solve(pp,a,d,car_start_walk=(False,False))
        self.assertIsNotNone(result)
        self.assertEqual(result['car_start_walk_seconds'][0],0.)
        self.assertEqual(result['car_start_snap_correction_seconds'][0],0.)
        # The physical access model may instead walk to that road.
        result,_=solve(pp,a,d,car_start_walk=(True,False),walk=6.)
        self.assertIsNotNone(result)
        self.assertGreater(result['car_start_walk_seconds'][0],0.)

    def test_strict_gps_not_moved_by_route_time_or_recovery(self):
        a=BASE;b=east(a,1000);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'10'}),((3,4),{'maxspeed':'100'}),((2,4),{})]))
        r,_=solve(pp,north(a,10),d,car_start_walk=(False,False),
                  recover_car_start=True,snap_radii=(200.,100.))
        self.assertIsNotNone(r)
        self.assertLess(distance(r['car_start_snap'][0],a),.01)
        self.assertEqual(r['snap_candidate_counts'][0],1)
        self.assertEqual(r['car_start_snap_correction_seconds'][0],0.)

    def test_strict_gps_does_not_jump_to_parallel_road_when_closed(self):
        a=BASE;b=east(a,1000);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{}),((2,4),{}),((1,3),{})]))
        p=east(a,500)
        normal,_=solve(pp,p,d,car_start_walk=(False,False))
        self.assertIsNotNone(normal)
        closed={(0,True):math.inf,(0,False):math.inf}
        r,_=solve(pp,p,d,car_start_walk=(False,False),car_times=closed,
                  recover_car_start=True,snap_radii=(200.,100.))
        self.assertIsNone(r)

    def test_gps_uncertainty_is_separate_from_eta_and_uses_pinned_cost(self):
        from tile_test.uncertainty import estimate_mixed
        from tile_test.driving import CostOverlay
        a=BASE;b=east(a,1000);p=east(a,200)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        modes=['car','stationary'];speeds=[CAP,0.]
        cfg=dict(optimize_car_snaps=True,connector_speeds=(5/3.6,0.),
                 snap_radii=(100.,100.),car_start_walk=(False,False))
        overlay=CostOverlay(pp['car'],{(0,True):200.,(0,False):200.})
        r,_=solve_profiles(pp,[p,b],modes,speeds,100.,overlay=overlay,traffic_sources=(0,),**cfg)
        self.assertIsNotNone(r)
        r.update(optimal_travel_seconds=r['travel_seconds'],optimal_latitude=r['latitude'],optimal_longitude=r['longitude'])
        # Pretend the published ETA includes a pessimistic traffic increment.
        # It must not inflate the GPS-only sensitivity.
        r['travel_seconds']+=100.
        coverage=SimpleNamespace(contains=lambda p:True,clearance=lambda p:10000.)
        s=estimate_mixed(pp,coverage,[p,b],[20.,0.],r,modes,speeds,100.,
                         traffic_reference=True,traffic_overlay=overlay,traffic_sources=(0,),**cfg)
        self.assertEqual(s['uncertainty_status'],'estimated')
        self.assertEqual(s['uncertainty_method'],'gps_pinned_traffic_scenarios')
        self.assertGreaterEqual(s['time_uncertainty_seconds'],4)
        self.assertLessEqual(s['time_uncertainty_seconds'],5)
        self.assertAlmostEqual(s['sampled_latest_seconds']-r['travel_seconds'],4.,delta=.02)
        self.assertAlmostEqual(r['travel_seconds']-s['sampled_earliest_seconds'],4.,delta=.02)

    def test_mobile_car_and_walker_have_independent_modes(self):
        a=BASE;b=east(a,1000);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'10'}),((3,4),{'maxspeed':'100'}),((2,4),{'maxspeed':'10'})]))
        for enabled in (False,True):
            r,_=solve_profiles(pp,[a,d],['car','walking'],[CAP,5/3.6],100,
                               optimize_car_snaps=True,connector_speeds=(5/3.6,5/3.6),
                               car_start_walk=(enabled,False))
            self.assertIsNotNone(r)
            self.assertEqual(r['car_start_walk_enabled'],[enabled,False])
            if not enabled: self.assertEqual(r['car_start_walk_seconds'][0],0.)
            self.assertEqual(r['car_target_walk_seconds'][0],0.)


    def test_zone_attachment_is_independent_for_car_and_walker(self):
        a=BASE;b=east(a,1000);target=north(b,50)
        # Both profiles reach b, but the closest walking segment to the
        # target is a disconnected footpath, not the connected local road.
        c=north(b,45);d=east(c,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((3,4),{'highway':'footway'})]))
        for enabled in (False,True):
            r,_=solve_profiles(pp,[a,east(a,100),target],['car','walking','stationary'],[CAP,5/3.6,0.],100,
                               optimize_car_snaps=True,connector_speeds=(5/3.6,5/3.6,0.),
                               car_start_walk=(enabled,False,False),optimize_zone_target=True)
            self.assertIsNotNone(r)
            self.assertTrue(r['zone_target_mixed'])
            self.assertEqual((r['latitude'],r['longitude']),target)
            self.assertEqual(r['individual_seconds'][2],0.)
            self.assertGreater(r['car_target_walk_seconds'][0],0.)
            self.assertGreater(r['individual_seconds'][1],0.)


class WalkingZoneAttachmentTests(unittest.TestCase):
    def test_disconnected_nearest_target_uses_connected_path(self):
        from tile_test.routing import solve_zone
        a=BASE;b=east(a,1000);target=north(b,50)
        c=north(b,45);d=east(c,40)
        pp=profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{'highway':'footway'})]))
        r=solve_zone(pp['walking'].graph,[a,target],[5/3.6,0.],100.,100.)
        self.assertIsNotNone(r)
        self.assertTrue(r['zone_target_mixed'])
        self.assertEqual((r['latitude'],r['longitude']),target)
        self.assertEqual(r['individual_seconds'][1],0.)
        self.assertAlmostEqual(r['zone_target_walk_seconds'][0],distance(b,target)/(5/3.6),places=3)
        self.assertAlmostEqual(r['travel_seconds'],(distance(a,b)+distance(b,target))/(5/3.6),delta=.01)

    def test_reverse_target_search_agrees_with_directed_solver(self):
        from tile_test.routing import solve_zone
        import random
        rng=random.Random(121)
        pts=[north(east(BASE,50*(i%4)),50*(i//4)) for i in range(16)]
        for _ in range(30):
            ways=[((i+1,j+1),{'highway':'footway','oneway:foot':rng.choice(['yes','no','-1'])})
                  for i in range(16) for j in range(i+1,16) if j-i==4 or (j-i==1 and i//4==j//4)]
            pp=profiles(raw(pts,ways));a,b,c=rng.sample(pts,3)
            speeds=[5/3.6,4/3.6,0.]
            result=solve_zone(pp['walking'].graph,[a,b,c],speeds,100.,100.)
            ref,_=solve_profiles(pp,[a,b,c],['walking','walking','stationary'],speeds,100.,optimize_zone_target=True)
            self.assertEqual(result is None,ref is None)
            if result: self.assertAlmostEqual(result['travel_seconds'],ref['travel_seconds'],places=6)


    def test_expanded_zone_sensitivity_uses_one_batch(self):
        from tile_test.routing import solve_zone
        from tile_test.uncertainty import estimate
        from tile_test import uncertainty
        from unittest.mock import patch
        from types import SimpleNamespace
        a=BASE;b=east(a,1000);target=north(b,210)
        graph=profiles(raw([a,b],[((1,2),{})]))['walking'].graph
        speeds=(1.,0.)
        selected=solve_zone(graph,[a,target],speeds,100.,500.)
        selected.update(optimal_latitude=target[0],optimal_longitude=target[1],optimal_travel_seconds=selected['travel_seconds'])
        coverage=SimpleNamespace(contains=lambda p:True,clearance=lambda p:math.inf)
        with patch.object(uncertainty,'solve_zone',wraps=solve_zone) as solves:
            result=estimate(graph,coverage,[a,target],[5.,0.],selected,speeds,100.,zone_recovery_radius=500.)
            self.assertEqual(solves.call_count,1)
        self.assertEqual(result['uncertainty_status'],'estimated')
        self.assertEqual(result['uncertainty_scenarios'],32)
        self.assertEqual(result['uncertainty_recovered_scenarios'],0)
        with patch.object(uncertainty,'solve_zone',side_effect=AssertionError('invalid mobile preflight')):
            bad=estimate(graph,coverage,[a,target],[200.,0.],selected,speeds,100.)
        self.assertEqual(bad['uncertainty_status'],'incomplete_scenarios')

    def test_zone_sensitivity_matches_independent_route_solves(self):
        from tile_test.routing import solve_zone
        from tile_test.uncertainty import estimate,zone_scenario_costs
        from types import SimpleNamespace
        a=BASE;b=east(a,1000);target=north(b,50)
        pp=profiles(raw([a,b],[((1,2),{})]))
        graph=pp['walking'].graph;speed=[5/3.6,0.]
        selected=solve_zone(graph,[a,target],speed,100.,100.)
        selected.update(optimal_latitude=target[0],optimal_longitude=target[1],optimal_travel_seconds=selected['travel_seconds'])
        cases=[[a,target],[east(a,10),target],[target,target]]
        for q,r in zip(cases,zone_scenario_costs(graph,cases,speed,100.,100.)):
            ref=solve_zone(graph,q,speed,100.,100.)
            self.assertAlmostEqual(r['travel_seconds'],ref['travel_seconds'],places=6)
        coverage=SimpleNamespace(contains=lambda p:True,clearance=lambda p:math.inf)
        result=estimate(graph,coverage,[a,target],[5.,0.],selected,speed,100.)
        self.assertEqual(result['uncertainty_status'],'estimated')
        self.assertEqual(result['uncertainty_method'],'gps_zone_attachment_scenarios')
        self.assertGreater(result['uncertainty_scenarios'],0)
