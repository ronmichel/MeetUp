"""Proof-gated factoring: exact local comparison against the full ledger."""
import unittest
from dataclasses import replace
from unittest.mock import patch
from test_car_profile import raw,profiles
from test_local_snap_recovery import KEY,xy
from tile_test.search import TileCoverage
from tile_test.multimodal_global import plan_joint_domains
from tile_test.multimodal_joint_recovery import normal_domain_dominance


class NormalFactoringTests(unittest.TestCase):
    def fixture(self,n=4,fixed=False):
        points=[xy(50*x,50*y) for y in range(3) for x in range(3)]
        ways=[((3*y+x+1,3*y+x+2),{'maxspeed':'30'})
              for y in range(3) for x in range(2)]
        ways += [((3*y+x+1,3*y+x+4),{'maxspeed':'30'})
                 for y in range(2) for x in range(3)]
        pp=profiles(raw(points,ways))
        starts=tuple(points[i] for i in (0,2,6,8)[:n])
        r=(5.,)*(n+int(fixed))
        return (pp,TileCoverage(frozenset({KEY})),starts,('taxi',)*n,(1.4,)*n,r,r),dict(
            car_expanded_radii=(505.,)*n,target_point=points[4] if fixed else None,
            traffic_sources=tuple(range(n)),physical_geometry=True,tolerance=0.)

    def test_free_and_fixed_normal_match_exhaustive(self):
        for n,fixed in ((2,False),(3,False),(4,False),(2,True),(3,True)):
            with self.subTest(n=n,fixed=fixed):
                args,kw=self.fixture(n,fixed)
                reference=plan_joint_domains(*args,**kw,max_branches=3**n)
                fast=plan_joint_domains(*args,**kw,max_branches=5,factor_normal=True)
                self.assertEqual(len(fast.branches),3)
                self.assertEqual(len(fast.normal_subsumed),3**n-3)
                self.assertEqual(set(fast.pruned),set(fast.normal_subsumed))
                self.assertFalse(fast.deferred)
                self.assertEqual(fast.floors,reference.floors)
                self.assertAlmostEqual(fast.best.lifted.result.travel_seconds,
                                       reference.best.lifted.result.travel_seconds,places=6)
                self.assertLess(fast.solves,reference.solves)
                self.assertTrue(all(b.reference.stage==1 for b in reference.branches))

    def test_recovery_or_timeout_does_not_authorize_omission(self):
        args,kw=self.fixture(3)
        p=plan_joint_domains(*args,**kw,max_branches=3)
        bad=replace(p.branches[1],reference=replace(p.branches[1].reference,stage=5))
        self.assertFalse(normal_domain_dominance(args[0],(p.branches[0],bad,p.branches[2]),args[3],args[5]))
        self.assertFalse(normal_domain_dominance(args[0],p.branches,args[3],args[5],time_budget=0.))
        with patch('tile_test.multimodal_global.normal_domain_dominance',return_value=False), \
             patch('tile_test.multimodal_global.partial_normal_subsumed',return_value=()):
            fallback=plan_joint_domains(*args,**kw,max_branches=5,factor_normal=True)
        self.assertFalse(fallback.normal_subsumed)
        self.assertEqual(len(fallback.branches),5)
        self.assertEqual(len(fallback.deferred),22)

    def test_partial_subcube_when_car_requires_wider_gps_root(self):
        points=[xy(0),xy(100),xy(200),xy(100,50),xy(100,100)]
        pp=profiles(raw(points,[((1,2,3),{'maxspeed':'30'}),((2,4,5),{'highway':'footway'})]))
        args=(pp,TileCoverage(frozenset({KEY})),(points[0],points[2],points[4]),
              ('taxi',)*3,(1.4,)*3,(5.,)*4,(5.,)*4)
        kw=dict(car_expanded_radii=(150.,)*3,target_point=points[1],
                traffic_sources=(0,1,2),physical_geometry=True,tolerance=0.)
        full=plan_joint_domains(*args,**kw,max_branches=27)
        fast=plan_joint_domains(*args,**kw,max_branches=27,factor_normal=True)
        self.assertFalse(full.deferred or fast.deferred)
        rows={b.reference_modes:b for b in full.branches}
        self.assertEqual(rows[('car',)*3].reference.stage,5)
        self.assertEqual(rows[('walking',)*3].reference.stage,1)
        self.assertEqual(rows[('taxi',)*3].reference.stage,1)
        self.assertEqual(len(fast.normal_subsumed),6)
        self.assertTrue(all('car' not in row for row in fast.normal_subsumed))
        self.assertEqual(len(fast.branches),21)
        self.assertEqual(fast.floors,full.floors)
        self.assertAlmostEqual(fast.best.lifted.result.travel_seconds,
                               full.best.lifted.result.travel_seconds,places=6)
        self.assertLess(fast.solves,full.solves)

    def test_partial_free_meeting_interior_normal_reference(self):
        from tile_test.multimodal_joint_recovery import partial_normal_subsumed
        # The existing proof is exercised independently on a connected
        # normal fixture; force the all-Car row to require recovery.
        args,kw=self.fixture(3)
        p=plan_joint_domains(*args,**kw,max_branches=3)
        native,car,walk=p.branches
        car=replace(car,reference=replace(car.reference,stage=5))
        with patch('tile_test.multimodal_joint_recovery._original_meeting_node',return_value=None):
            stats={'solves':0}
            rows=partial_normal_subsumed(args[0],(native,car,walk),args[3],args[5],
                                         clock=lambda:0.,stats=stats)
            self.assertEqual(len(rows),6)
            self.assertTrue(all('car' not in row for row in rows))
            self.assertGreater(stats['solves'],0)
            self.assertEqual(partial_normal_subsumed(args[0],(native,car,walk),args[3],args[5],
                                                     clock=lambda:0.,time_budget=0.),())

    def test_generation_and_unsealed_map_keep_fallback(self):
        args,kw=self.fixture(3)
        p=plan_joint_domains(*args,**kw,max_branches=5,factor_normal=True,clean=False)
        self.assertFalse(p.normal_subsumed)
        self.assertTrue(p.deferred)
        token=object()
        p=plan_joint_domains(*args,**kw,max_branches=5,resume_token=token)
        with self.assertRaises(ValueError):
            plan_joint_domains(*args,**kw,max_branches=5,resume_token=token,
                               previous=p,factor_normal=True)


class NormalFactoringCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    async def test_real_refresh_reduces_normal_domains_without_false_certificate(self):
        import tempfile
        from test_runtime_continuation import CoordinatorContinuationTests
        from test_traffic import FakeClient,Run
        for traffic in (False,True):
            with self.subTest(traffic=traffic),tempfile.TemporaryDirectory() as td:
                c,_=CoordinatorContinuationTests().make(td,0)
                if traffic:
                    c.settings.update(traffic_strategy='vector',traffic_refresh_stationary=True)
                    for i in range(3):c.set_traffic(i,True)
                    c.traffic_client=FakeClient({})
                    c._traffic_run=Run.for_refresh(c.traffic_client,c.settings)
                r=await c._calculate()
                p=c._layered_static_memo[2]
                self.assertEqual(len(p.normal_subsumed),24)
                self.assertEqual(len(p.branches),3)
                self.assertFalse(p.deferred)
                self.assertEqual(r['multimodal_recovery_normal_subsumed'],24)
                self.assertFalse(r['within_tolerance'])
                self.assertGreaterEqual(r['travel_seconds'],r['lower_bound_seconds']-1e-7)
                self.assertEqual(c.calls,[])

    async def test_factored_traffic_matches_exhaustive_on_common_snapshot(self):
        import time
        from test_traffic import FakeClient,Run,Feature,Tile,Matcher
        from tile_test.multimodal_global import refine_joint_domains
        fixture=NormalFactoringTests()
        args,kw=fixture.fixture(3)
        pp=args[0];matcher=Matcher(pp['car'])
        features={}
        for j,e in enumerate(pp['car'].graph.edges):
            a,b=pp['car'].graph.nodes[e.u],pp['car'].graph.nodes[e.v]
            # One closed road plus directed congestion, with the other
            # routes available. The static recovery domain stays fixed.
            speed=0. if j==0 else 12. if j%2 else 20.
            rows=(Feature((a,b),'residential',speed/30.,speed,j==0,True),
                  Feature((b,a),'residential',speed/30.,speed,j==0,True))
            for t in matcher.edge_tiles(j):features.setdefault(t,[]).extend(rows)
        client=FakeClient({})
        client.cache={('vector',t):Tile(tuple(v),time.monotonic()+120.) for t,v in features.items()}
        settings={'traffic_strategy':'vector','optimization_tolerance':0.}
        async def execute(fn,*args):return fn(*args)
        values=[]
        for factor in (False,True):
            p=plan_joint_domains(*args,**kw,max_branches=27,factor_normal=factor)
            run=Run.for_refresh(client,settings)
            result=await refine_joint_domains(client,settings,run,matcher,execute,p,pp,cache_only=True)
            self.assertIsNotNone(result.chosen)
            self.assertTrue(result.chosen.verified)
            self.assertEqual(len(result.evaluated),3 if factor else 27)
            values.append(result.chosen.result.travel_seconds)
        self.assertAlmostEqual(*values,places=6)
        self.assertEqual(client.calls,[])
