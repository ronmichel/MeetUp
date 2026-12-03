"""AP14a: compare independent legacy solvers and the joint Taxi ledger.

Use physical OSM geometries and real access/speed parsing. This is a
finite loaded-graph regression, not a certificate about unobserved roads.
"""
import random
import unittest

from test_car_profile import raw,profiles,CAR_CAP_KMH
from test_local_snap_recovery import KEY,xy
from tile_test.driving import solve_profiles
from tile_test.routing import solve
from tile_test.search import TileCoverage
from tile_test.multimodal_global import plan_joint_domains
from tile_test.multimodal_joint_recovery import reference_configurations
from tile_test.multimodal_domain_bounds import continuous_domain_bounds


class JointLegacyDominanceTests(unittest.TestCase):
    def test_seeded_physical_grids_against_legacy_and_full_ledger(self):
        rng=random.Random(14053)
        coverage=TileCoverage(frozenset({KEY}))
        for trial in range(12):
            # All participants start on a connected public road grid.
            # Vary lengths, walking speeds, speed limits and additional
            # pedestrian-only shortcuts independently. No arbitrary
            # synthetic edge costs enter a physical lower-bound test.
            step=rng.randrange(45,101)
            points=[xy((x-1)*step,(y-1)*step) for y in range(3) for x in range(3)]
            ways=[]
            for y in range(3):
                for x in range(3):
                    n=3*y+x+1
                    for other in ([n+1] if x<2 else [])+([n+3] if y<2 else []):
                        ways.append(((n,other),{'maxspeed':str(rng.choice((20,30,50,70)))}))
            if trial%2:ways.append(((1,5,9),{'highway':'footway'}))
            pp=profiles(raw(points,ways))
            count=2+trial%3
            order=rng.sample(range(9),count+1)
            for fixed in (False,True):
                n=count-1 if fixed else count
                starts=tuple(points[i] for i in order[:n])
                target=points[order[n]] if fixed else None
                coords=starts+((target,) if fixed else ())
                modes=('taxi',)*n
                foot=tuple(rng.uniform(.9,2.) for _ in starts)
                walking_speeds=foot+((0.,) if fixed else ())
                car_speeds=(CAR_CAP_KMH/3.6,)*n+((0.,) if fixed else ())
                car_modes=('car',)*n+(('stationary',) if fixed else ())
                radii=(.1,)*len(coords)
                wide=(.1,)*n
                with self.subTest(trial=trial,fixed=fixed,participants=len(coords)):
                    # These calls do not use LocalProblem or the layered
                    # recovery/transfer solver under test.
                    walk=solve(pp['walking'].graph,coords,max_snap=.1,speeds=walking_speeds,trace=False)
                    car,_=solve_profiles(pp,coords,car_modes,car_speeds,.1,
                        optimize_car_snaps=True,connector_speeds=walking_speeds,
                        snap_radii=radii,strict_comparison_radii=radii,
                        car_start_walk=(False,)*len(coords),optimize_zone_target=fixed,
                        zone_walking_graph=pp['walking'].graph)
                    self.assertIsNotNone(walk)
                    self.assertIsNotNone(car)
                    args=(pp,coverage,starts,modes,foot,radii,radii)
                    kw=dict(car_expanded_radii=wide,target_point=target,physical_geometry=True)
                    bounded=plan_joint_domains(*args,**kw,tolerance=10.,max_branches=5)
                    exhaustive=plan_joint_domains(*args,**kw,tolerance=0.,max_branches=len(reference_configurations(modes)))
                    self.assertIsNotNone(bounded.best)
                    self.assertIsNotNone(exhaustive.best)
                    ub=bounded.best.lifted.result.travel_seconds
                    exact_finite=exhaustive.best.lifted.result.travel_seconds
                    self.assertLessEqual(ub,min(walk['travel_seconds'],car['travel_seconds'])+1e-5)
                    self.assertLessEqual(exact_finite,ub+1e-6)
                    self.assertLessEqual(len(bounded.branches),5)
                    self.assertEqual(len(bounded.branches)+len(bounded.pruned)+len(bounded.deferred),
                                     len(reference_configurations(modes)))
                    self.assertFalse(exhaustive.deferred)
                    # Compare the independent loaded relaxation against
                    # the stronger exhaustive finite witness too.
                    bounds=continuous_domain_bounds(pp,bounded,starts,modes,foot,radii,radii,wide,
                        target_point=target,physical_geometry=True,clean=True,open_nodes=())
                    self.assertLessEqual(bounds.global_seconds,bounds.loaded_seconds+1e-7)
                    self.assertLessEqual(bounds.loaded_seconds,exact_finite+1e-6)
