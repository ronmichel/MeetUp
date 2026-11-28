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


class ReachableDomain(unittest.TestCase):
    def test_partial_directed_walk_domain_improves_first_attachment_bound(self):
        from tile_test.graph_bounds import OpenNodeIndex, strengthen_mixed_mobile, walking_domain, _box_distance
        from tile_test.routing import unit_vector, interpolate, distance
        p=BASE; q=east(p,300)
        data=raw([p,q],[((1,2),{'oneway:foot':'yes'})])
        wp=walking_profile(from_osm(data))
        horizon=100.; speed=1.
        arrivals=[{}, {1:(0.,(1,0,0))}]
        starts={0:[],1:[(0,0.,0.)]}
        outer,boxes=walking_domain(wp,arrivals[1],starts[1],speed,horizon,speed)
        for f in (0.,.1,.2,100./distance(p,q)):
            v=unit_vector(interpolate(p,q,f))
            self.assertAlmostEqual(min(_box_distance(v,b) for b in boxes),0.,places=4)
        a=east(p,-300.)
        index=OpenNodeIndex(((1000,a),))
        # The walker's sealed eastbound domain has no points west of p.
        vals,count=strengthen_mixed_mobile(index,{'walking':wp},['car','walking'],[10.,1.],
            [{1000:(75.,(1000,0,0))},arrivals[1]],starts,100.,(80.,110.),100.)
        self.assertEqual(count,1)
        self.assertGreaterEqual(vals[0],99.99)
        self.assertEqual(vals[1],110.)

    def test_random_continuous_arc_domains_cover_all_reachable_samples(self):
        import random
        from tile_test.graph_bounds import walking_domain, _box_distance
        from tile_test.routing import interpolate,unit_vector,distance
        rng=random.Random(319020)
        for trial in range(200):
            p=BASE;q=(p[0]+rng.uniform(-.002,.002),p[1]+rng.uniform(-.002,.002))
            wp=walking_profile(from_osm(raw([p,q],[((1,2),{})])))
            e=wp.graph.edges[0]
            f=rng.random();budget=rng.uniform(0.,e.length)
            outer,boxes=walking_domain(wp,{},[(0,f,0.)],1.,budget,1.)
            for j in range(11):
                x=max(0.,f-budget/e.length)+(min(1.,f+budget/e.length)-max(0.,f-budget/e.length))*j/10
                v=unit_vector(interpolate(wp.graph.nodes[e.u],wp.graph.nodes[e.v],x))
                self.assertLessEqual(min(_box_distance(v,b) for b in boxes),1e-5,trial)
