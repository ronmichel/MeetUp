"""Mixed interval and absent traffic costs must use one feasible model."""
import math
import time
import unittest
from unittest.mock import patch
from test_traffic import FakeClient,Matcher,Run,Tile,BASE,CAP,raw,profiles,solve_profiles,route,xyz,east
from test_car_snap_recovery_0332 import north
from tile_test.traffic.matching import Observation
from tile_test.traffic.optimization import interval_estimate_costs
from tile_test.traffic.multimodal import evaluate
from tile_test.multimodal_adapters import prepare_local_problem
from tile_test.driving import CostOverlay


class CombinedTrafficEstimateTests(unittest.IsolatedAsyncioTestCase):
    async def execute(self,fn,*args):return fn(*args)

    def fixture(self):
        a=BASE;b=east(a,100);c=east(a,200);d=north(b,200)
        pp=profiles(raw([a,b,c,d],[((1,2,3),{'maxspeed':'36'}),((1,4,3),{'maxspeed':'36'})]))
        car=pp['car'];obs={}
        for key,base in car.base_times.items():
            if key[0]==0:obs[key]=Observation(base,base,base/.75,'raster_green')
            elif key[0]>=2:obs[key]=Observation(base,base,base,'vector',covered=((0.,1.),))
        return pp,a,c,obs

    def test_costs_preserve_measured_fraction_and_closure(self):
        pp,_,_,_=self.fixture();car=pp['car'];k=(0,True);base=car.base_times[k]
        other=(1,True)
        rows=((0.,.5,base*2),(.5,1.,base))
        o=Observation(base*1.5,base*1.5,base*(1+.5/.75),'raster_green',
                      covered=((0.,.5),),raster_fill=((.5,1.),))
        closed=Observation(base,math.inf,math.inf,'vector',closed=((0.,1.),))
        costs,pieces=interval_estimate_costs(car,{k:o,other:closed},
            {k:base*1.5,other:math.inf},{k:rows,other:((0.,1.,math.inf),)})
        self.assertEqual(pieces[k],((0.,.5,base*2),(.5,1.,base/.75)))
        self.assertEqual(costs[other],math.inf)
        self.assertEqual(pieces[other],((0.,1.,math.inf),))
        CostOverlay(car,costs,pieces)

    def test_layered_estimate_keeps_unknown_open_and_green_bounded(self):
        pp,a,c,obs=self.fixture();matcher=Matcher(pp['car'])
        p=prepare_local_problem(pp,(a,),('taxi',),(1.4,),(5.,),
                                traffic_sources=(0,),target_point=c,target_radius=5.)
        with patch.object(matcher,'observations',return_value=(obs,{}, {},0)):
            static,lower,nominal,upper,overlay,_,_,_=evaluate(p,pp,matcher,{}, {},green=True)
        base=pp['car'].base_times
        expected=base[0,True]/.75+base[1,True]
        self.assertTrue(nominal.routes and upper.routes)
        self.assertAlmostEqual(nominal.travel_seconds,expected,places=5)
        self.assertLess(nominal.travel_seconds,upper.travel_seconds)
        self.assertAlmostEqual(overlay.times[0,True],base[0,True]/.75,places=6)
        self.assertNotIn((1,True),overlay.times)

    async def test_car_selects_mixed_estimate_not_slower_verified_detour(self):
        pp,a,c,obs=self.fixture();matcher=Matcher(pp['car'])
        args=dict(profiles=pp,points=[a,c],modes=['car','stationary'],speeds=[CAP,0.],
                  max_snap=5.,optimize_car_snaps=True,car_start_walk=(False,False),
                  connector_speeds=(1.4,0.))
        initial,bb=solve_profiles(**args)
        client=FakeClient({})
        client.cache['raster',xyz(a)]=Tile(b'',time.monotonic()+120.)
        with patch.object(matcher,'observations',return_value=(obs,{}, {},0)):
            r,_,meta,_=await route(client,{'traffic_strategy':'raster_first','optimization_tolerance':0.},
                Run.start(),matcher,self.execute,args,initial,bb,{0},cache_only=True)
        base=pp['car'].base_times
        self.assertTrue(meta['traffic_estimate_selected'])
        self.assertTrue(meta['traffic_data_incomplete'])
        self.assertFalse(meta['traffic_model_complete'])
        self.assertAlmostEqual(r['travel_seconds'],base[0,True]/.75+base[1,True],places=5)
        self.assertLess(r['travel_seconds'],meta['traffic_incumbent_seconds'])
        self.assertEqual(client.calls,[])
