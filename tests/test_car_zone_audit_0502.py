"""Regression tests for fixed-zone car egress and reverse traffic routing."""
import math
import unittest
from test_car_profile import BASE,east,raw,profiles,restriction,CAR_CAP_KMH
from test_car_snap_recovery_0332 import north
from tile_test.driving import solve_profiles,strict_gps_choices,target_attachment_choices,CostOverlay
from tile_test.fixed_car_sensitivity import reverse_costs
from tile_test.routing import distance,interpolate

CAP=CAR_CAP_KMH/3.6
FOOT=5/3.6

def solve(pp,start,target,radius=100,**kwargs):
    return solve_profiles(pp,[start,target],['car','stationary'],[CAP,0.],radius,
        optimize_car_snaps=True,connector_speeds=(FOOT,0.),car_start_walk=(False,False),
        optimize_zone_target=True,zone_walking_graph=pp['walking'].graph,**kwargs)

class FixedZoneAudit(unittest.TestCase):
    def test_follow_real_footpath_then_snap_to_exact_center(self):
        a=BASE;b=east(a,600);c=north(b,30);d=east(c,50);e=north(d,30);zone=north(e,5)
        pp=profiles(raw([a,b,c,d,e],[((1,2),{'maxspeed':'36'}),((2,3,4,5),{'highway':'footway'})]))
        r,_=solve(pp,a,zone,capture_route=True)
        self.assertIsNotNone(r)
        self.assertEqual((r['latitude'],r['longitude']),zone)
        self.assertEqual(r['car_start_walk_seconds'][0],0.)
        self.assertAlmostEqual(r['car_drive_seconds'][0],distance(a,b)/10.,places=4)
        walking=sum(distance(x,y) for x,y in zip((b,c,d,e),(c,d,e,zone)))
        self.assertAlmostEqual(r['car_target_walk_seconds'][0],walking/FOOT,places=4)
        self.assertAlmostEqual(r['travel_seconds'],distance(a,b)/10.+walking/FOOT,places=4)
        self.assertEqual(r['snap_connector_model'],'mapped_walking_zone_egress')
        self.assertTrue(any(f['properties'].get('purpose')=='walking_egress' for f in r['route_geometry'][0]))
        self.assertTrue(any(f['properties'].get('purpose')=='zone_walking_snap' for f in r['route_geometry'][0]))

    def test_reverse_batch_matches_forward_with_turn_restriction_and_partial_closure(self):
        a=BASE;b=east(a,300);c=east(b,300);d=north(b,250);e=north(c,250);zone=north(c,15)
        pp=profiles(raw([a,b,c,d,e],[
            ((1,2),{'maxspeed':'36','oneway':'yes'}),
            ((2,3),{'maxspeed':'36','oneway':'yes'}),
            ((2,4,5,3),{'maxspeed':'36','oneway':'yes'})],
            [restriction(100,101,2)]))
        car=pp['car']
        starts=[interpolate(a,b,f) for f in (.1,.25,.5,.75,.9)]
        snaps=[strict_gps_choices(car,p,5)[0][0] for p in starts]
        k=(1,True);base=car.arc_by_key[k].base_time_s
        overlay=CostOverlay(car,{k:math.inf},{k:((0.,.3,base),(.3,.7,math.inf),(.7,1.,base))})
        from tile_test.driving import position_allowed
        targets=target_attachment_choices(car,zone,100,zone_walking_graph=pp['walking'].graph,
                                         position_filter=position_allowed(car,overlay.times,overlay.pieces))
        costs,work,status=reverse_costs(car,snaps,targets,FOOT,CAP,overlay=overlay)
        self.assertEqual(status,'estimated');self.assertGreater(work,0)
        for p,snap in zip(starts,snaps):
            r,_=solve(pp,p,zone,overlay=overlay,snap_radii=(5.,100.))
            self.assertIsNotNone(r)
            self.assertAlmostEqual(costs[snap],r['travel_seconds'],places=6)

    def test_reverse_closure_check_is_not_global_proof(self):
        pts=[east(BASE,30*i) for i in range(30)]
        pp=profiles(raw(pts,[((i,i+1),{'maxspeed':'36'}) for i in range(1,len(pts))]))
        r,b=solve(pp,pts[0],pts[-1],radius=5,car_times={(26,True):math.inf})
        self.assertIsNone(r)
        self.assertTrue(b.get('traffic_reverse_disconnected'))
        self.assertIsNone(solve(pp,pts[0],pts[-1],radius=5,car_times={(26,True):math.inf},reverse_disconnect_check=False)[0])

    def test_static_potential_preserves_forward_result(self):
        pts=[east(BASE,8*i) for i in range(1100)]
        pp=profiles(raw(pts,[((i,i+1),{'maxspeed':'36'}) for i in range(1,len(pts))]))
        k=(500,True);base=pp['car'].arc_by_key[k].base_time_s
        kw=dict(radius=5,car_times={k:base*3})
        a,_=solve(pp,pts[0],pts[-1],**kw)
        b,_=solve(pp,pts[0],pts[-1],reverse_potential=False,**kw)
        self.assertIsNotNone(a)
        self.assertAlmostEqual(a['travel_seconds'],b['travel_seconds'],places=6)

    def test_pedestrian_zone_uses_nearest_snap_not_shortcut(self):
        from tile_test.routing import solve_zone
        a=BASE;b=east(a,50);c=north(a,40);d=north(b,40)
        pp=profiles(raw([a,b,c,d],[((1,3,4,2),{'highway':'footway'})]))
        r=solve_zone(pp['walking'].graph,[a,b],[FOOT,0.],100,100,prefer_nearest_target=True)
        self.assertAlmostEqual(r['travel_seconds'],(distance(a,c)+distance(c,d)+distance(d,b))/FOOT,places=5)
        self.assertEqual(r['zone_target_walk_seconds'][0],0.)
        self.assertEqual((r['latitude'],r['longitude']),b)

    def test_partial_closure_drive_to_open_boundary_then_walk(self):
        a=BASE;b=east(a,400);zone=b
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        car=pp['car'];base=car.arc_by_key[0,True].base_time_s
        pieces={(0,True):((0.,.75,base),(.75,1.,math.inf)),
                (0,False):((0.,.75,base),(.75,1.,math.inf))}
        r,_=solve(pp,a,zone,radius=150,car_times={k:math.inf for k in pieces},car_pieces=pieces,capture_route=True)
        self.assertIsNotNone(r)
        self.assertAlmostEqual(r['car_drive_seconds'][0],distance(a,b)*.75/10.,places=5)
        self.assertAlmostEqual(r['car_target_walk_seconds'][0],distance(a,b)*.25/FOOT,places=5)
        self.assertFalse(r['car_zero_drive_zone_egress'][0])
        self.assertTrue(all(max(x,y)<=.75+1e-9 for _,_,x,y in r['route_paths'][0]))
        self.assertEqual((r['latitude'],r['longitude']),zone)

    def test_already_on_closed_road_can_walk_without_driving_or_resnapping(self):
        from tile_test.traffic.optimization import bounds_and_incumbent,witness
        from tile_test.traffic.matching import Observation
        a=BASE;b=east(a,100);start=interpolate(a,b,.5);zone=b
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36'})]))
        car=pp['car'];times={k:math.inf for k in car.arc_by_key}
        pieces={k:((0.,1.,math.inf),) for k in times}
        args=dict(profiles=pp,points=[start,zone],modes=['car','stationary'],speeds=[CAP,0.],max_snap=100,
                  optimize_car_snaps=True,connector_speeds=(FOOT,0.),car_start_walk=(False,False),
                  optimize_zone_target=True,zone_walking_graph=pp['walking'].graph,capture_route=True)
        r,bounds=solve_profiles(**args,car_times=times,car_pieces=pieces,traffic_sources={0})
        self.assertIsNotNone(r)
        self.assertTrue(r['car_zero_drive_zone_egress'][0])
        self.assertAlmostEqual(r['car_target_walk_seconds'][0],distance(start,zone)/FOOT,places=5)
        self.assertEqual(r['car_drive_seconds'][0],0.)
        self.assertEqual(r['car_start_snap'][0],r['car_target_snap'][0])
        self.assertFalse(any(x!=y for _,_,x,y in r['route_paths'][0]))
        self.assertTrue(any(f['properties']['mode']=='foot' for f in r['route_geometry'][0]))
        obs={k:Observation(a.base_time_s,math.inf,math.inf,'vector',closed=((0.,1.),)) for k,a in car.arc_by_key.items()}
        self.assertTrue(witness(r,args,car,obs,{0},require_nearest=False))
        hi,lo,_,relaxed=bounds_and_incumbent(args,car,obs,times,pieces,{0},r,bounds)
        self.assertIsNotNone(hi);self.assertIsNotNone(lo)
        self.assertAlmostEqual(hi['travel_seconds'],lo['travel_seconds'],places=6)
        self.assertFalse(relaxed)
        # GPS sensitivity must permit the same zero-drive candidate.
        from tile_test.fixed_car_sensitivity import fixed_car_batch
        from types import SimpleNamespace
        snap=interpolate(a,b,.6)
        batch,_,status=fixed_car_batch(pp,SimpleNamespace(),[start,zone],[5.,0.],r,['car','stationary'],
                 [CAP,0.],(100.,100.),(FOOT,0.),[[snap,zone]],
                 traffic_overlay=CostOverlay(car,times,pieces),traffic_sources={0},zone_walking_graph=pp['walking'].graph)
        self.assertEqual(status,'estimated')
        self.assertAlmostEqual(batch[0],r['travel_seconds'],places=6)
        self.assertAlmostEqual(batch[1][0],distance(snap,zone)/FOOT,places=5)

    def test_closed_car_road_not_walkable_does_not_invent_egress(self):
        from tile_test.routing import SnapError
        a=BASE;b=east(a,100);start=interpolate(a,b,.5)
        pp=profiles(raw([a,b],[((1,2),{'maxspeed':'36','foot':'no'})]))
        car=pp['car'];times={k:math.inf for k in car.arc_by_key}
        result,bounds=solve(pp,start,b,car_times=times)
        self.assertIsNone(result)
        self.assertEqual(bounds['skip_reason'],'traffic_strict_start_blocked')
        self.assertEqual(bounds['traffic_blocked_start'][0],0)

    def test_attachment_geometry_cache_reapplies_overlay_filters(self):
        from tile_test.driving import car_attachment_choices,position_allowed,choices
        a=BASE;b=east(a,100);point=north(interpolate(a,b,.5),10)
        car=profiles(raw([a,b],[((1,2),{})]))['car']
        plain=car_attachment_choices(car,point,100,target=True)
        self.assertEqual(plain,choices(car,point,100,True,target=True,endpoint_edges=car.by_edge))
        times={k:math.inf for k in car.arc_by_key};pieces={k:((0.,.3,car.base_times[k]),(.3,1.,math.inf)) for k in times}
        allowed=position_allowed(car,times,pieces)
        actual=car_attachment_choices(car,point,100,target=True,position_filter=allowed)
        expected=choices(car,point,100,True,target=True,endpoint_edges=car.by_edge,position_filter=allowed)
        self.assertEqual(actual,expected)
        self.assertTrue(any(abs(f-.3)<1e-9 for _,f,_ in actual))
        self.assertEqual(car_attachment_choices(car,point,100,target=True),plain)
        self.assertEqual(len(car._attachment_geometry),1)
        self.assertEqual(car.graph.bbox,(a[0],a[1],b[0],b[1]))

    def test_closed_incident_edge_does_not_block_open_departure_at_node(self):
        a=BASE;b=east(a,100);c=north(b,100)
        pp=profiles(raw([a,b,c],[((1,2),{'foot':'no'}),((2,3),{'maxspeed':'36'})]))
        car=pp['car'];times={k:math.inf for k in car.arc_by_key if k[0]==0}
        r,_=solve(pp,b,c,radius=10,car_times=times)
        self.assertIsNotNone(r)
        self.assertAlmostEqual(r['travel_seconds'],distance(b,c)/10.,places=5)
        self.assertTrue(all(j!=0 or x==y for j,_,x,y in r['route_paths'][0]))

    def test_all_departures_from_node_closed_reports_exact_block(self):
        a=BASE;b=east(a,100);c=north(a,100)
        pp=profiles(raw([a,b,c],[((1,2),{'foot':'no'}),((1,3),{'foot':'no'})]))
        times={k:math.inf for k in pp['car'].arc_by_key}
        result,bounds=solve(pp,a,b,radius=10,car_times=times)
        self.assertIsNone(result)
        self.assertEqual(bounds['skip_reason'],'traffic_strict_start_blocked')
        self.assertEqual(len(bounds['traffic_blocked_start_departures']),2)

    def test_recovery_rejects_open_incoming_only_position_at_closed_junction(self):
        from tile_test.driving import open_gps_recovery_choice,position_allowed
        from tile_test.traffic.optimization import known_open,known_departure_open
        from tile_test.traffic.matching import Observation
        a=BASE;b=east(a,100);c=north(b,100);d=north(a,100)
        pp=profiles(raw([a,b,c,d],[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((3,4),{}),((4,1),{})]))
        car=pp['car']
        times={(1,True):math.inf};pieces={(1,True):((0.,1.,math.inf),)}
        obs={k:Observation(a.base_time_s,math.inf if k in times else a.base_time_s,math.inf if k in times else a.base_time_s,
                'vector',closed=((0.,1.),) if k in times else ()) for k,a in car.arc_by_key.items()}
        candidate=open_gps_recovery_choice(car,b,150.,position_allowed(car,times,pieces),
            lambda j,f:known_open(obs,car,j,f),lambda a,f:known_departure_open(obs,a,f))
        self.assertIsNotNone(candidate)
        self.assertGreater(candidate[2],.01)

    def test_zone_approach_closed_local_island_does_not_invalidate_proof(self):
        from tile_test.zone_approach import ZoneApproach
        from tile_test.search import TileCoverage,point_tile
        from tile_test.tile_grid import pixel_to_latlon,xyz
        tile=xyz(BASE);a=pixel_to_latlon(*tile,2048,2048)
        b=east(a,60);c=north(a,40);d=east(c,20)
        # Separate local road/foot island, no directed route to the zone.
        pp=profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{})]))
        approach=ZoneApproach(pp['car'],pp['walking'].graph,b,150)
        coverage=TileCoverage(frozenset({point_tile(a)}))
        self.assertTrue(any(u not in approach.labels for u in approach.nodes))
        self.assertTrue(approach.complete(coverage))

    def test_recovered_nearest_foot_island_can_be_sealed(self):
        from tile_test.zone_approach import ZoneApproach
        from tile_test.search import TileCoverage,point_tile
        from tile_test.tile_grid import pixel_to_latlon,xyz
        tile=xyz(BASE);a=pixel_to_latlon(*tile,2048,2048)
        b=east(a,50);c=north(b,20);d=east(c,10)
        pp=profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{'highway':'footway'})]))
        approach=ZoneApproach(pp['car'],pp['walking'].graph,c,100)
        self.assertTrue(approach.recovered)
        self.assertTrue(approach.complete(TileCoverage(frozenset({point_tile(a)}))))

    def test_downstream_closure_reports_block_after_direct_egress_attempt(self):
        a=BASE;b=east(a,400);start=interpolate(a,b,.3)
        pp=profiles(raw([a,b],[((1,2),{'oneway':'yes','maxspeed':'36'})]))
        car=pp['car'];base=car.base_times[0,True]
        kw=dict(car_times={(0,True):math.inf},car_pieces={(0,True):((0.,.6,base),(.6,1.,math.inf))})
        result,bounds=solve(pp,start,b,radius=30,**kw)
        self.assertIsNone(result)
        self.assertEqual(bounds['skip_reason'],'traffic_strict_start_blocked')
        self.assertAlmostEqual(bounds['traffic_blocked_start'][2],.3,places=5)
        # Wider zone attachment domain admits the same drive-to-boundary
        # route, rather than forcing an unnecessary alternative GPS snap.
        result,_=solve(pp,start,b,radius=200,**kw)
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['car_drive_seconds'][0],distance(a,b)*.3/10.,places=5)
        self.assertAlmostEqual(result['car_target_walk_seconds'][0],distance(a,b)*.4/FOOT,places=5)

    def test_fully_closed_mobile_start_reports_block_without_other_graph_search(self):
        a=BASE;b=east(a,100);c=north(b,100);d=east(c,100)
        pp=profiles(raw([a,b,c,d],[((1,2),{}),((2,3,4),{})]))
        car=pp['car'];times={k:math.inf for k in car.arc_by_key if k[0]==0}
        start=interpolate(a,b,.5)
        r,bb=solve_profiles(pp,[start,d],['car','walking'],[CAP,FOOT],100,
            optimize_car_snaps=True,car_start_walk=(False,False),car_times=times,traffic_sources={0})
        self.assertIsNone(r)
        self.assertEqual(bb['skip_reason'],'traffic_strict_start_blocked')
        self.assertIsNone(bb['traffic_blocked_start_target_m'])

    def test_downstream_closure_at_junction_keeps_partial_target_on_other_edge(self):
        a=BASE;b=east(a,100);c=north(b,200)
        pp=profiles(raw([a,b,c],[((1,2),{'oneway':'yes','maxspeed':'36'}),((2,3),{'oneway':'yes','maxspeed':'36'})]))
        car=pp['car'];base=car.base_times[1,True]
        result,_=solve(pp,b,c,radius=100,car_times={(1,True):math.inf},
                       car_pieces={(1,True):((0.,.75,base),(.75,1.,math.inf))})
        self.assertIsNotNone(result)
        self.assertAlmostEqual(result['car_drive_seconds'][0],distance(b,c)*.75/10.,places=5)
        self.assertAlmostEqual(result['car_target_walk_seconds'][0],distance(b,c)*.25/FOOT,places=5)

    def test_reverse_sensitivity_deadline_returns_no_partial_estimate(self):
        a=BASE;b=east(a,100)
        pp=profiles(raw([a,b],[((1,2),{})]))
        car=pp['car']
        costs,work,status=reverse_costs(car,[(0,.2,0.)],[(0,.8,0.)],FOOT,CAP,
                                         deadline=1.,clock=lambda:2.)
        self.assertEqual(status,'time_limit')
        self.assertEqual(costs,{})
        self.assertEqual(work,0)

    def test_fixed_batch_budget_expiry_keeps_nominal_route(self):
        from tile_test.fixed_car_sensitivity import fixed_car_batch
        a=BASE;b=east(a,100)
        pp=profiles(raw([a,b],[((1,2),{})]))
        result,_=solve(pp,a,b)
        batch,work,status=fixed_car_batch(pp,None,[a,b],[5.,0.],result,['car','stationary'],
                  [CAP,0.],(100.,100.),(FOOT,0.),[[east(a,5),b]],time_budget=0.)
        self.assertIsNone(batch)
        self.assertEqual(status,'time_limit')
        self.assertGreater(result['travel_seconds'],0.)

    def test_normal_zone_graph_does_not_eagerly_build_wider_graph(self):
        from tile_test.zone_approach import ZoneWalkingGraphs,get_approach
        a=BASE;b=east(a,100)
        pp=profiles(raw([a,b],[((1,2),{})]))
        local=pp['walking'].graph
        full=profiles(raw([a,b,north(b,50)],[((1,2,3),{})]))['walking'].graph
        calls=[]
        def build(cancel):
            calls.append(cancel)
            return full
        graphs=ZoneWalkingGraphs(local,{100.},build)
        cache={}
        normal=get_approach(pp['car'],graphs,b,100.,cache)
        self.assertIs(normal.walk,local)
        self.assertEqual(calls,[])
        current_cancel=lambda:False
        wider=get_approach(pp['car'],graphs,b,500.,cache,cancel=current_cancel)
        self.assertIs(wider.walk,full)
        self.assertIs(get_approach(pp['car'],graphs,b,500.,cache),wider)
        self.assertEqual(calls,[current_cancel])
