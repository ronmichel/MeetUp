"""Traffic model ceilings must not invent high-speed residential shortcuts."""
import unittest
from test_car_profile import raw,profiles
from test_local_snap_recovery import xy
from tile_test.driving import CAR_CAP_KMH,traffic_speed_cap_kmh,speed_kmh
from tile_test.multimodal_split import SplitTopology


class TrafficSpeedCeilingTests(unittest.TestCase):
    def test_explicit_and_unresolved_limits(self):
        for tags,direction,base,cap in (
            ({'highway':'residential'},'forward',30.,30.),
            ({'highway':'service'},'forward',speed_kmh({'highway':'service'},'forward'),speed_kmh({'highway':'service'},'forward')),
            ({'highway':'motorway'},'forward',120.,120.),
            ({'highway':'residential','maxspeed':'50'},'forward',50.,50.),
            ({'highway':'residential','maxspeed':'50','maxspeed:backward':'20'},'backward',20.,20.),
            ({'highway':'primary','maxspeed':'30 mph'},'forward',48.28032,48.28032),
            ({'highway':'motorway','maxspeed':'none'},'forward',120.,CAR_CAP_KMH),
            ({'highway':'primary','maxspeed':'unknown'},'forward',80.,80.),
            ({'highway':'residential','maxspeed:conditional':'20 @ (wet)'},'forward',30.,30.),
            ({'highway':'living_street'},'forward',10.,10.)):
            with self.subTest(tags=tags,direction=direction):
                self.assertAlmostEqual(speed_kmh(tags,direction),base)
                self.assertAlmostEqual(traffic_speed_cap_kmh(tags,direction),cap)

    def test_ceiling_survives_splitting_and_profile_generation(self):
        pp=profiles(raw([xy(0),xy(100),xy(200)],[((1,2),{}),
                    ((2,3),{'maxspeed:forward':'40','maxspeed:backward':'20'})]))
        car=pp['car']
        self.assertFalse(car.speedup_floor_times)
        self.assertEqual(car.arc_by_key[1,True].traffic_cap_kmh,40.)
        self.assertEqual(car.arc_by_key[1,False].traffic_cap_kmh,20.)
        view=SplitTopology(pp,{(1,2):(.25,.75)}).profiles['car']
        children=[a for a in view.arcs if a.way==car.arc_by_key[0,True].way]
        self.assertTrue(children)
        self.assertTrue(all(a.traffic_cap_kmh==30. for a in children))
        self.assertAlmostEqual(sum(a.traffic_floor_s for a in children if a.forward),
                               car.arc_by_key[0,True].traffic_floor_s)


class FasterTrafficTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args):return fn(*args)

    def test_matched_absolute_speeds_and_partial_rate_cancellation(self):
        from test_traffic import Matcher,Feature,Tile
        from tile_test.routing import interpolate
        a,b,c=xy(0),xy(120),xy(240)
        pp=profiles(raw([a,b,c],[((1,2),{}),((2,3),{'maxspeed:forward':'40','maxspeed:backward':'20'})]))
        car=pp['car'];m=Matcher(car)
        # 60 km/h observations on residential roads are capped by the
        # modeled 30 km/h reference; the slower half remains measured.
        h=interpolate(a,b,.5)
        features=(Feature((a,h),'residential',1.,60.,False,True),
                  Feature((h,b),'residential',1.,20.,False,True),
                  Feature((b,c),'residential',1.,90.,False,True),
                  Feature((c,b),'residential',1.,90.,False,True))
        tiles={t:Tile(features,100.) for j in range(len(car.graph.edges)) for t in m.edge_tiles(j)}
        obs,pieces,_,_=m.observations(tiles,{})
        costs,rates=m.cost_overlay(obs,pieces)
        base=car.base_times
        self.assertAlmostEqual(costs[0,True],base[0,True]*1.25,places=5)
        self.assertAlmostEqual(rates[0,True][0][2],base[0,True],places=5)
        self.assertAlmostEqual(rates[0,True][-1][2],base[0,True]*1.5,places=5)
        self.assertAlmostEqual(obs[1,True].estimate,base[1,True],places=5)
        self.assertAlmostEqual(obs[1,False].estimate,base[1,False],places=5)
        from tile_test.traffic.multimodal import lower_model,upper_model
        lo=lower_model(car,obs,pieces)
        hi,allowed,_=upper_model(car,obs,pieces)
        self.assertIn((0,True),allowed)
        self.assertEqual(lo.pieces[0,True],hi.pieces[0,True])

    async def test_real_car_and_taxi_do_not_speed_up_untagged_residential(self):
        import time
        from test_traffic import Matcher,Feature,Tile,FakeClient,Run,route,CAP,solve_profiles
        from tile_test.multimodal_adapters import prepare_local_problem
        from tile_test.traffic.multimodal import refine
        a,b=xy(0),xy(300)
        pp=profiles(raw([a,b],[((1,2),{})]))
        car=pp['car'];m=Matcher(car);base=car.base_times[0,True]
        args=dict(profiles=pp,points=[a,b],modes=['car','stationary'],speeds=[CAP,0.],
                  max_snap=5.,optimize_car_snaps=True,car_start_walk=(False,False),
                  connector_speeds=(1.4,0.))
        initial,bb=solve_profiles(**args)
        p=prepare_local_problem(pp,(a,),('taxi',),(1.4,),(5.,),
                                traffic_sources=(0,),target_point=b,target_radius=5.)
        settings={'traffic_strategy':'vector','optimization_tolerance':0.}
        # Cold missing evidence: both nominal and optimistic models
        # use the same static reference, without spurious fast roads.
        client=FakeClient({})
        missing=await refine(client,settings,Run.start(),m,self.execute,p,pp,cache_only=True)
        self.assertAlmostEqual(missing.nominal.travel_seconds,base,places=5)
        self.assertAlmostEqual(missing.optimistic.travel_seconds,base,places=5)
        # Missing driving observations are not a verified fast upper.
        self.assertFalse(missing.upper.routes)
        features=(Feature((a,b),'residential',1.,60.,False,True),
                  Feature((b,a),'residential',1.,60.,False,True))
        client.cache={('vector',t):Tile(features,time.monotonic()+120.) for t in m.edge_tiles(0)}
        r,_,meta,_=await route(client,settings,Run.start(),m,self.execute,args,initial,bb,{0},cache_only=True)
        tr=await refine(client,settings,Run.start(),m,self.execute,p,pp,cache_only=True)
        self.assertTrue(tr.upper.routes)
        self.assertAlmostEqual(r['travel_seconds'],base,places=5)
        self.assertAlmostEqual(meta['traffic_incumbent_seconds'],base,places=5)
        self.assertAlmostEqual(meta['traffic_local_lower_seconds'],base,places=5)
        self.assertAlmostEqual(tr.upper.travel_seconds,r['travel_seconds'],places=5)
        self.assertAlmostEqual(tr.optimistic.travel_seconds,tr.upper.travel_seconds,places=5)
        self.assertLessEqual(tr.upper.travel_seconds,initial['travel_seconds']+1e-8)
        self.assertEqual(client.calls,[])

    def test_only_explicit_unrestricted_motorway_has_speedup_floor(self):
        a,b,c=xy(0),xy(120),xy(240)
        pp=profiles(raw([a,b,c],[((1,2),{'highway':'motorway','maxspeed':'none'}),((2,3),{})]))
        car=pp['car']
        self.assertEqual(set(car.speedup_floor_times),{(0,True)})
        self.assertAlmostEqual(car.speedup_floor_times[0,True],car.graph.edges[0].length*3.6/CAR_CAP_KMH)
