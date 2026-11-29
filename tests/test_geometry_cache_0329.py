"""Geometry survives refreshed Tile objects; traffic observations do not."""
from dataclasses import replace
import unittest
from unittest.mock import patch
from test_traffic import Feature, Tile, Matcher, profiles, raw, east, BASE, xyz
from tile_test.traffic import matching


class GeometryCacheTests(unittest.TestCase):
    def setUp(self):
        self.a,self.b=BASE,east(BASE,300)
        self.profile=profiles(raw([self.a,self.b],[((1,2),{'maxspeed':'36'})]))['car']
        self.feature=Feature((self.a,self.b),'residential',.5,18.,False,True)
        self.tile=xyz(self.a)
        self.matcher=Matcher(self.profile)

    def output(self,feature,matcher=None,expiry=100.):
        return (matcher or self.matcher).observations({self.tile:Tile((feature,),expiry)}, {})

    def test_new_speed_reuses_geometry_and_matches_cold_reference(self):
        first=self.output(self.feature)
        changed=replace(self.feature,absolute=9.,relative=.25,openlr='different')
        expected=self.output(changed,Matcher(self.profile),200.)
        with patch.object(matching,'segment_overlap',side_effect=AssertionError('unexpected geometric rematch')):
            actual=self.output(changed,expiry=200.)
        self.assertEqual(actual,expected)
        self.assertNotEqual(actual,first)
        self.assertEqual((self.matcher.geometry_hits,self.matcher.geometry_misses),(1,1))
        self.assertEqual(self.matcher.observations({}, {})[0],{})

    def test_closure_class_direction_geometry_and_graph_invalidate(self):
        self.output(self.feature)
        for feature in (replace(self.feature,closed=True),replace(self.feature,two_way=False),replace(self.feature,category='primary'),replace(self.feature,points=(self.b,self.a)),replace(self.feature,points=(self.a,east(self.a,200)))):
            with self.subTest(feature=feature):
                misses=self.matcher.geometry_misses
                actual=self.output(feature)
                self.assertEqual(self.matcher.geometry_misses,misses+1)
                self.assertEqual(actual,self.output(feature,Matcher(self.profile)))
        # An added parallel road may invalidate an assignment.
        a,b=self.a,self.b;c,d=(a[0]+.00006,a[1]),(b[0]+.00006,b[1])
        expanded=Matcher(profiles(raw([a,b,c,d],[((1,2),{}),((3,4),{})]))['car'],previous=self.matcher)
        actual=self.output(self.feature,expanded)
        self.assertEqual(expanded.geometry_hits,0)
        self.assertEqual(actual,self.output(self.feature,Matcher(expanded.profile)))
        self.assertTrue(any(o.state=='ambiguous' for o in actual[0].values()))

    def test_exact_graph_rebuild_reuses_assignments_not_speeds(self):
        self.output(self.feature)
        rebuilt=Matcher(profiles(raw([self.a,self.b],[((1,2),{'maxspeed':'36'})]))['car'],previous=self.matcher)
        changed=replace(self.feature,absolute=12.)
        expected=self.output(changed,Matcher(rebuilt.profile))
        with patch.object(matching,'segment_overlap',side_effect=AssertionError('identical graph rematched')):
            actual=self.output(changed,rebuilt)
        self.assertEqual(actual,expected)
        self.assertEqual(rebuilt.geometry_hits,1)
        self.assertEqual(rebuilt.geometry_misses,0)
        self.assertIsNot(rebuilt.geometry_cache,self.matcher.geometry_cache)

    def test_bounded_cache_and_empty_matches(self):
        self.matcher.geometry_cache_entries=1
        missing=replace(self.feature,category='motorway')
        self.output(missing);self.output(missing,expiry=200.)
        self.assertEqual(self.matcher.geometry_hits,1)
        self.output(self.feature)
        self.assertEqual(len(self.matcher.geometry_cache),1)
        self.output(missing,expiry=300.)
        self.assertEqual(self.matcher.geometry_misses,3)
        self.assertLessEqual(self.matcher.geometry_cache_bytes,self.matcher.geometry_cache_limit)
        disabled=Matcher(self.profile);disabled.geometry_cache_limit=1
        self.assertEqual(self.output(self.feature,disabled),self.output(self.feature,Matcher(self.profile)))
        self.assertFalse(disabled.geometry_cache)

    def test_segment_reuse_after_polyline_extension(self):
        a,b=self.a,self.b
        c=east(a,600)
        feature=replace(self.feature,points=(a,b,c))
        self.output(self.feature)
        hits,misses=self.matcher.geometry_hits,self.matcher.geometry_misses
        got=self.output(feature)
        self.assertEqual(got,self.output(feature,Matcher(self.profile)))
        self.assertEqual(self.matcher.geometry_hits-hits,1)
        self.assertEqual(self.matcher.geometry_misses-misses,1)

    def test_disjoint_graph_expansion_preserves_geometry(self):
        a,b=self.a,self.b
        self.output(self.feature)
        c,d=(a[0]+.1,a[1]),(b[0]+.1,b[1])
        expanded=Matcher(profiles(raw([a,b,c,d],[((1,2),{'maxspeed':'36'}),((3,4),{})]))['car'],previous=self.matcher)
        self.assertGreater(expanded.geometry_transferred,0)
        with patch.object(matching,'segment_overlap',side_effect=AssertionError('unchanged domain rematched')):
            result=self.output(self.feature,expanded)
        self.assertEqual(result,self.output(self.feature,Matcher(expanded.profile)))

    def test_protected_hits_survive_misses_in_same_batch(self):
        self.matcher.geometry_cache_entries=1
        self.output(self.feature)
        missing=replace(self.feature,category='motorway')
        hits=self.matcher.geometry_hits
        got=self.matcher.observations({self.tile:Tile((missing,self.feature),200.)},{})
        cold=Matcher(self.profile)
        self.assertEqual(got,cold.observations({self.tile:Tile((missing,self.feature),200.)},{}))
        self.assertEqual(self.matcher.geometry_hits,hits+1)
        self.assertEqual(len(self.matcher.geometry_cache),1)

    def test_cancel_does_not_publish_partial_intervals(self):
        from tile_test.cancellation import SearchSuperseded
        from threading import Event
        event=Event();entry=Tile((self.feature,),200.)
        event.set()
        with self.assertRaises(SearchSuperseded):
            self.matcher.observations({self.tile:entry},{},cancel=event.is_set)
        self.assertFalse(entry.derived)
        event.clear()
        self.assertEqual(self.matcher.observations({self.tile:entry},{}),self.output(self.feature,Matcher(self.profile)))
