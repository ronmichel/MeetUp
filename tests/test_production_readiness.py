"""Cross-mode production gates using real coordinator and independent dispatch.

No network, no user coordinates, no patched route solver. An identical
synthetic active OSM graph is supplied to fresh coordinator instances.
The provider-origin comparison tests identical tile payloads, not actual
PBF file extraction (covered by separate provider regressions).
"""
import tempfile
import time
import unittest

import test_runtime_continuation as fixtures
from test_local_snap_recovery import KEY,xy
from test_traffic import FakeClient,Run,Feature,Tile,Matcher
from tile_test.presentation import publication_data


class ProductionReadinessTests(unittest.IsolatedAsyncioTestCase):
    async def static(self,td,mode,fixed,source=None):
        c,points=fixtures.CoordinatorContinuationTests().make(td,0)
        if source is not None:
            record=c.tile_disk.read(KEY)
            record.update(source=source)
            if source=='pbf':record['pbf_version']='synthetic-immutable-fixture'
            c.tile_disk.write(KEY,record)
        for i in range(3):c.set_travel_mode(i,'stationary' if fixed and i==2 else mode)
        result=await c._calculate()
        self.assertIsNotNone(result.get('individual_seconds'),(mode,fixed,result))
        self.assertEqual(len(result['individual_seconds']),3)
        self.assertEqual(c.calls,[])
        if fixed:
            self.assertEqual((result['latitude'],result['longitude']),points[-1])
            self.assertEqual(result['individual_seconds'][-1],0.)
        published=publication_data(result)
        self.assertTrue(published['route_available'])
        if mode!='taxi':self.assertFalse(published.get('multimodal_joint_domain'))
        else:
            self.assertTrue(published['multimodal_joint_domain'])
            self.assertFalse(published['multimodal_global_within_tolerance'])
        return c,points,result

    async def test_real_coordinator_static_dominance_and_identical_tile_origins(self):
        for fixed in (False,True):
            rows={}
            for mode in ('walking','car','taxi'):
                for source in ('overpass','pbf'):
                    with self.subTest(fixed=fixed,mode=mode,source=source),tempfile.TemporaryDirectory() as td:
                        _,_,result=await self.static(td,mode,fixed,source)
                        rows[mode,source]=result
                a,b=(rows[mode,k] for k in ('overpass','pbf'))
                self.assertAlmostEqual(a['travel_seconds'],b['travel_seconds'],places=6)
                self.assertEqual(a['individual_seconds'],b['individual_seconds'])
            for source in ('overpass','pbf'):
                taxi,car,walk=(rows[m,source] for m in ('taxi','car','walking'))
                self.assertLessEqual(taxi['travel_seconds'],
                    min(car['travel_seconds'],walk['travel_seconds'])+1e-6)

    async def test_real_traffic_open_closed_and_reopened_cross_mode(self):
        with tempfile.TemporaryDirectory() as walk_td,tempfile.TemporaryDirectory() as car_td,tempfile.TemporaryDirectory() as taxi_td:
            _,_,walking=await self.static(walk_td,'walking',False)
            car,_,_=await self.static(car_td,'car',False)
            taxi,_,_=await self.static(taxi_td,'taxi',False)
            coordinators=(car,taxi)
            clients=[]
            for c in coordinators:
                c.settings.update(traffic_strategy='vector',traffic_refresh_stationary=True)
                for i in range(3):c.set_traffic(i,True)
                client=FakeClient({})
                c.traffic_client=client;clients.append(client)
            async def refresh(c,client,epoch):
                road=c._profiles_cache[1]['car'];matcher=Matcher(road)
                entries={}
                for j,e in enumerate(road.graph.edges):
                    a,b=road.graph.nodes[e.u],road.graph.nodes[e.v]
                    closed=epoch=='closed'
                    speed=0. if closed else 12. if epoch=='open' else 16.
                    relative=0. if closed else speed/20.
                    rows=(Feature((a,b),'residential',relative,speed,closed,True),
                          Feature((b,a),'residential',relative,speed,closed,True))
                    for tile in matcher.edge_tiles(j):entries.setdefault(tile,[]).extend(rows)
                client.tiles={('vector',k):tuple(v) for k,v in entries.items()}
                client.cache={k:Tile(v,time.monotonic()+120.) for k,v in client.tiles.items()}
                c._traffic_expiry=time.monotonic()-1.
                c._traffic_run=Run.for_refresh(client,c.settings)
                r=await c._calculate()
                self.assertEqual(c.calls,[])
                return r
            results={}
            for epoch in ('open','closed','reopened'):
                c,t=[await refresh(c,client,epoch) for c,client in zip(coordinators,clients)]
                results[epoch]=t
                self.assertTrue(t.get('traffic_verified'),(epoch,t))
                self.assertIsNotNone(t.get('individual_seconds'))
                self.assertLessEqual(t['travel_seconds'],walking['travel_seconds']+1e-6)
                # Legacy Car deliberately does not set traffic_verified:
                # it reserves that flag and exposes the frozen-model proof
                # via path completeness, joint tolerance and incumbent.
                # Require a full finite upper witness equal to its ETA,
                # not an unverified nominal route or stale number.
                car_upper=c.get('traffic_incumbent_seconds')
                car_valid=bool(c.get('traffic_path_model_complete')
                    and c.get('traffic_joint_model_within_tolerance')
                    and not c.get('traffic_snapshot_expired')
                    and not c.get('traffic_snap_relaxed')
                    and car_upper is not None and c.get('individual_seconds') is not None)
                if car_valid:
                    self.assertAlmostEqual(car_upper,c['travel_seconds'],places=6)
                    self.assertLessEqual(t['travel_seconds'],car_upper+1e-6)
                elif epoch!='closed':
                    self.fail(f'Connected Car reference has no complete frozen upper: {epoch}: {c}')
            self.assertGreaterEqual(results['closed']['travel_seconds'],results['open']['travel_seconds']-1e-6)
            self.assertAlmostEqual(results['closed']['travel_seconds'],walking['travel_seconds'],places=5)
            self.assertLess(results['reopened']['travel_seconds'],results['closed']['travel_seconds'])

    async def test_movement_and_mode_transition_do_not_publish_old_joint_result(self):
        with tempfile.TemporaryDirectory() as td:
            c,points,first=await self.static(td,'taxi',False)
            old=c._layered_static_memo[2].resume_token
            points[0]=xy(-90,-10)
            changed=await c._calculate()
            self.assertIsNot(c._layered_static_memo[2].resume_token,old)
            self.assertTrue(changed['multimodal_joint_domain'])
            for i in range(3):c.set_travel_mode(i,'walking')
            walk=await c._calculate()
            self.assertIsNotNone(walk.get('individual_seconds'))
            self.assertFalse(walk.get('multimodal_joint_domain'))
            self.assertFalse(publication_data(walk).get('multimodal_search_satisfied'))
