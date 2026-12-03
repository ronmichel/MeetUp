"""Provider-independent nearest public vehicle hypothesis and recovery."""
import unittest
from types import SimpleNamespace as NS
from test_car_profile import raw,profiles,CAR_CAP_KMH
from tile_test.driving import strict_gps_choices,solve_profiles,gps_component_frontier
from tile_test.multimodal_global import plan_joint_domains
from tile_test.multimodal_recovery import joint_gps_frontier
from tile_test.search import TileCoverage,point_tile
from test_local_snap_recovery import KEY,xy


class IterativeGPSTests(unittest.TestCase):
    def fixture(self):
        a=xy(0);b=xy(40);c=xy(0,80);d=xy(300,80)
        e=xy(0,160);f=xy(600,160);g=xy(0,800);h=xy(1500,800)
        return a,(a,b,c,d,e,f,g,h),[((1,2),{}),((3,4),{}),((5,6),{}),((7,8),{})]

    def test_longer_remote_network_cannot_displace_nearest_public_root(self):
        a,points,ways=self.fixture()
        car=profiles(raw(points,ways))['car']
        for radius,competitors in ((5.,0),(100.,1),(200.,2),(900.,3)):
            choices,others=strict_gps_choices(car,a,radius)
            self.assertEqual(len(choices),1)
            self.assertEqual(choices[0][0],0)
            self.assertEqual(len(others),competitors)
        normal,_=strict_gps_choices(car,a,5.,comparison_radius=200.)
        wide,_=strict_gps_choices(car,a,200.,comparison_radius=200.)
        self.assertEqual(normal,wide)
        # A missing nearby root, unlike a valid normal root, may require
        # a wider positional hypothesis.
        p=xy(0,120)
        self.assertFalse(strict_gps_choices(car,p,5.)[0])
        self.assertTrue(strict_gps_choices(car,p,200.)[0])

    def test_public_filter_and_ties(self):
        a=xy(0);points=(a,xy(40),xy(0,50),xy(40,50),xy(0,70),xy(500,70))
        pp=profiles(raw(points,[((1,2),{}),((3,4),{'access':'private'}),((5,6),{'service':'driveway','highway':'service'})]))
        self.assertEqual(strict_gps_choices(pp['car'],a,200.)[0][0][0],0)
        # Exact identical geometry on separate OSM IDs: ties are resolved
        # by the deterministic nearest-projection order.
        car=profiles(raw((a,xy(40),a,xy(40)),[((1,2),{}),((3,4),{})]))['car']
        self.assertEqual(strict_gps_choices(car,a,5.)[0][0][0],0)

    def test_growth_reconsiders_the_incumbent_without_source_index(self):
        a,points,ways=self.fixture()
        before=profiles(raw(points,ways[:2]))['car']
        old,competing=strict_gps_choices(before,a,100.)
        self.assertEqual(old[0][0],0)
        # Loading additional connections changes component sizes but
        # must not move a valid nearest vehicle projection.
        after=profiles(raw(points,ways[:2]+[((2,8),{})]))['car']
        new,_=strict_gps_choices(after,a,100.)
        self.assertEqual(new[0][0],0)
        open_node=before.graph.nodes[3]
        key=point_tile(open_node)
        pending,keys,count=gps_component_frontier(before,competing,((3,open_node),),(NS(key=key),))
        self.assertTrue(pending);self.assertEqual(count,1)
        self.assertIn(key,keys)

    def test_joint_frontier_includes_only_competitors_and_unsuccessful_selected_roots(self):
        a,points,ways=self.fixture()
        car=profiles(raw(points,ways[:2]))['car']
        roots,competing=strict_gps_choices(car,a,5.)
        self.assertEqual(len(roots),1)
        self.assertFalse(competing)
        p=car.graph.nodes[2];key=point_tile(p)
        open_nodes=((2,p),)
        candidates=(NS(key=key),)
        h=NS(projections=tuple(roots),competing_components=frozenset())
        ref=NS(domain=NS(strict_hypotheses=(h,)))
        good=NS(reference=ref,feasible=True)
        failed=NS(reference=ref,feasible=False)
        self.assertEqual(joint_gps_frontier(car,(good,),open_nodes,candidates),(False,(),0))
        self.assertEqual(joint_gps_frontier(car,(good,failed),open_nodes,candidates),(True,(key,),1))
        self.assertEqual(joint_gps_frontier(car,(failed,),(),candidates),(False,(),0))
        # A feasible branch with a competing open component also keeps
        # that alternative's frontier, even though its selected root works.
        roots,competing=strict_gps_choices(car,a,100.)
        self.assertTrue(competing)
        h.projections=tuple(roots);h.competing_components=frozenset(competing)
        self.assertEqual(joint_gps_frontier(car,(good,),open_nodes,candidates),(False,(),0))
        p=car.graph.nodes[3];key=point_tile(p)
        self.assertEqual(joint_gps_frontier(car,(good,),((3,p),),(NS(key=key),)),(True,(key,),1))

    def test_pure_car_reference_recovers_missing_root_in_wider_domain(self):
        a,points,ways=self.fixture()
        pp=profiles(raw(points,ways[2:3]))
        target=points[5]
        cov=TileCoverage(frozenset({KEY}))
        plan=plan_joint_domains(pp,cov,(a,),('taxi',),(1.,),(5.,5.),(5.,5.),
                    car_expanded_radii=(200.,),target_point=target,physical_geometry=True)
        car=next(b for b in plan.branches if b.reference_modes==('car',))
        self.assertTrue(car.feasible)
        self.assertEqual(car.reference.stage,5)
        self.assertEqual(car.reference.domain.strict_hypotheses[0].projections[0][0],0)
        direct=solve_profiles(pp,[a,target],['car','stationary'],[CAR_CAP_KMH/3.6,0.],5.,
                    optimize_car_snaps=True,connector_speeds=(1.,0.),
                    car_start_walk=(False,False),snap_radii=(200.,5.),strict_comparison_radii=(200.,5.),
                    optimize_zone_target=True,zone_walking_graph=pp['walking'].graph)[0]
        self.assertIsNotNone(direct)
        self.assertAlmostEqual(car.reference.result.travel_seconds,direct['travel_seconds'],places=4)
        self.assertLessEqual(plan.best.lifted.result.travel_seconds,direct['travel_seconds']+1e-6)
