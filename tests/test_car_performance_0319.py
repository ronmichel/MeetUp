"""Static car-mode performance paths must preserve route costs."""
import unittest
from test_car_profile import raw, east, BASE, restriction, CAR_CAP_KMH
from tile_test.routing import from_osm, preserve_way_prefix
from tile_test.driving import driving_profile, walking_profile, solve_profiles

class IncrementalMixed(unittest.TestCase):
    def test_mixed_profiles_reuse_and_match_cold(self):
        points=[east(BASE,i*100) for i in range(5)]
        first=raw(points[:3],[((1,2),{}),((2,3),{})])
        full=raw(points,[((1,2),{}),((2,3),{}),((3,4),{}),((4,5),{})])
        wg=from_osm(first,incremental=True); cp=driving_profile(first,incremental=True)
        wp=walking_profile(wg)
        _=cp.adjacency,cp.by_edge,cp.meeting_segments,cp.graph.spatial_index
        _=wp.adjacency,wp.by_edge,wp.meeting_segments
        ways=[e for e in full['elements'] if e['type']=='way']
        reordered={**full,'elements':[e for e in full['elements'] if e['type']!='way']+ways[::-1]}
        ordered=preserve_way_prefix(reordered,wg._osm_build_state[1])
        new_w=from_osm(ordered,wg,True); new_c=driving_profile(ordered,cp,True)
        new_wp=walking_profile(new_w,wp)
        self.assertTrue(hasattr(new_w,'_osm_parent_token'))
        self.assertTrue(new_c._incremental)
        cold={'car':driving_profile(ordered),'walking':walking_profile(from_osm(ordered))}
        for a,b in [(new_c,cold['car']),(new_wp,cold['walking'])]:
            self.assertEqual(a.graph.edges,b.graph.edges)
            self.assertEqual(a.arcs,b.arcs)
            self.assertEqual(a.adjacency,b.adjacency)
            self.assertEqual(a.by_edge,b.by_edge)
            self.assertEqual(a.meeting_segments,b.meeting_segments)
        args=([points[0],points[-1]],['car','walking'],[CAR_CAP_KMH/3.6,1.4],100)
        actual,_=solve_profiles({'car':new_c,'walking':new_wp},*args)
        expected,_=solve_profiles(cold,*args)
        self.assertAlmostEqual(actual['travel_seconds'],expected['travel_seconds'],places=8)

    def test_restriction_and_changed_node_invalidate_unsafe_delta(self):
        pts=[east(BASE,i*100) for i in range(4)]
        first=raw(pts[:3],[((1,2),{}),((2,3),{})])
        prior=driving_profile(first,incremental=True)
        # A newly discovered conditional restriction excludes an old way.
        rel=restriction(100,101,2)
        rel['tags']['restriction:conditional']='no_left_turn @ (Mo-Fr)'
        full=raw(pts,[((1,2),{}),((2,3),{}),((3,4),{})],[rel])
        new=driving_profile(full,prior,True)
        self.assertFalse(getattr(new,'_incremental',False))
        self.assertEqual(new.arcs,driving_profile(full).arcs)
        full=raw(pts,[((1,2),{}),((2,3),{}),((3,4),{})])
        full['elements'][0]['lat']+=.00001
        new=driving_profile(full,prior,True)
        self.assertFalse(getattr(new,'_incremental',False))
        self.assertEqual(new.arcs,driving_profile(full).arcs)

    def test_new_turn_rule_is_rebuilt_even_when_arcs_reused(self):
        pts=[east(BASE,i*100) for i in range(4)]
        ways=[((1,2),{}),((2,3),{})]
        first=raw(pts[:3],ways)
        prior=driving_profile(first,incremental=True)
        full=raw(pts,ways+[((3,4),{})],[restriction(100,101,2)])
        new=driving_profile(full,prior,True)
        self.assertTrue(new._incremental)
        self.assertEqual(new.rules,driving_profile(full).rules)
        self.assertFalse(new.allowed(new.state(2,100,1),new.adjacency[2][-1]))
