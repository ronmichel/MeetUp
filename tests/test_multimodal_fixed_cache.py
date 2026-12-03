import unittest
from dataclasses import replace
from unittest.mock import patch

import test_tiles
from test_car_profile import raw,profiles
from test_local_snap_recovery import xy
from tile_test.multimodal_adapters import prepare_local_problem
from tile_test.multimodal_fixed_cache import FixedSourceCache
from tile_test.multimodal import Attachment
from tile_test.cancellation import SearchSuperseded


class FixedSourceCacheTests(unittest.TestCase):
    def setUp(self):
        self.a,self.b,self.goal=xy(-200),xy(200),xy(0)
        self.pp=profiles(raw((self.a,self.goal,self.b),[((1,2,3),{'maxspeed':'36'})]))
        self.charges=[]
        self.results=[]
        self.cache=FixedSourceCache(self.pp)

    def problem(self,modes=('car','car'),first=None):
        return prepare_local_problem(self.pp,(self.a if first is None else first,self.b),
                      modes,(1.,1.),(5.,5.),target_point=self.goal,target_radius=5.)

    def solve(self,p,cache=None,**kwargs):
        return (self.cache if cache is None else cache).solve(self.pp,p,
                        charge=lambda **kw:self.charges.append(kw),
                        charge_result=self.results.append,**kwargs)

    def assert_same(self,p,r):
        expected=p.solve(self.pp)
        self.assertEqual(bool(r.routes),bool(expected.routes))
        self.assertEqual(r.point,expected.point)
        for a,b in zip(r.individual_seconds,expected.individual_seconds):
            self.assertAlmostEqual(a,b,places=7)

    def test_pure_reference_reuses_unchanged_source_across_checkpoint(self):
        p=self.problem()
        self.assert_same(p,self.solve(p))
        self.assertEqual(len(self.charges),2)
        cache=FixedSourceCache(self.pp,self.cache.snapshot())
        q=self.problem(first=xy(-190))
        self.assert_same(q,self.solve(q,cache))
        self.assertEqual(cache.hits,1)
        self.assertEqual(len(self.charges),3)
        self.assertEqual(len(self.results),3)
        self.assertTrue(all(c=={'source_count':1} for c in self.charges))

    def test_taxi_requires_identical_shared_transfer_cuts(self):
        p=self.problem(('taxi','taxi'))
        self.assert_same(p,self.solve(p))
        self.assert_same(p,self.solve(p))
        self.assertEqual(self.cache.hits,2)
        # New interior start creates a different shared split domain;
        # even the unchanged source must not reuse a stale optimum.
        q=self.problem(('taxi','taxi'),first=xy(-190))
        self.assert_same(q,self.solve(q))
        self.assertEqual(self.cache.hits,2)
        self.assertEqual(len(self.charges),4)

    def test_cancelled_source_is_not_retained(self):
        p=self.problem()
        from tile_test.multimodal import solve_local
        def fail(*args,**kwargs):raise SearchSuperseded()
        with patch('tile_test.multimodal_fixed_cache.solve_local',side_effect=fail):
            with self.assertRaises(SearchSuperseded):self.solve(p)
        self.assertFalse(self.cache.snapshot())
        self.assert_same(p,self.solve(p))
        self.assertEqual(self.cache.hits,0)

    def test_target_and_source_cost_change_invalidate_reuse(self):
        p=self.problem()
        self.solve(p)
        q=replace(p,sources=(replace(p.sources[0],walking_mps=2.),p.sources[1]))
        self.assert_same(q,self.solve(q))
        self.assertEqual(self.cache.hits,1)
        q=replace(q,target_attachments=(q.target_attachments[0],tuple(replace(a,seconds=a.seconds+1.) for a in q.target_attachments[1])))
        self.assert_same(q,self.solve(q))
        self.assertEqual(self.cache.hits,2)

    def test_cache_size_is_bounded(self):
        p=self.problem()
        with patch('tile_test.multimodal_fixed_cache.MAX_ROWS',1):
            self.assert_same(p,self.solve(p))
        self.assertEqual(len(self.cache.snapshot()),1)
        self.assertGreater(self.cache.items,0)
