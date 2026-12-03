"""Prove the reusable relaxed potential remains consistent on new cuts."""
import unittest
from dataclasses import replace
from unittest.mock import patch

import test_tiles
from test_car_profile import raw,profiles
from test_local_snap_recovery import xy
from tile_test.multimodal import Source,Attachment,Layer
from tile_test.multimodal_split import SplitTopology,candidate_transfers
from tile_test.multimodal_gps_potential import gps_fixed_potential
from tile_test.multimodal_adapters import prepare_local_problem


class GPSFixedPotentialTests(unittest.TestCase):
    def fixture(self):
        points=(xy(-200),xy(-100),xy(0),xy(100),xy(200),xy(0,100))
        pp=profiles(raw(points,[((1,2),{'maxspeed':'36','oneway':'yes'}),
                                ((2,3,4),{'maxspeed':'72'}),
                                ((4,5),{'maxspeed':'30','oneway':'-1'}),
                                ((3,6,5),{'maxspeed':'36'}),
                                ((2,6),{'highway':'footway'})]))
        return pp,points

    def test_exact_costs_and_consistency_across_new_cuts_and_truncation(self):
        pp,points=self.fixture()
        for limit in (2,20000):
            for start in (xy(-170),xy(-150),xy(-130)):
                p=prepare_local_problem(pp,(start,),('taxi',),(1.2,),(5.,),
                                        target_point=xy(140),target_radius=5.)
                s=p.sources[0];targets=p.target_attachments[0]
                cuts=candidate_transfers(pp,p.sources,target_attachments=p.target_attachments)
                topo=SplitTopology(pp,cuts)
                potential,hit=gps_fixed_potential(pp,topo,s,targets,max_nodes=limit)
                # The actual finite transfer model includes directed arcs,
                # unlike the relaxed undirected potential.
                for name,profile in topo.profiles.items():
                    for arc in profile.arcs:
                        u=potential(arc.u,profile.graph.nodes[arc.u])
                        v=potential(arc.v,profile.graph.nodes[arc.v])
                        cost=arc.length/s.walking_mps if name=='walking' else arc.base_time_s
                        self.assertLessEqual(u,v+cost+1e-7)
                for name,aa in (('walking',targets),('car',s.car_targets)):
                    for a in aa:
                        edge=topo.profiles[name].graph.edges[topo.attachment(name,a).edge]
                        for node in (edge.u,edge.v):
                            self.assertAlmostEqual(potential(node,topo.profiles[name].graph.nodes[node]),0.)
                expected=topo.solve(p.sources,target_point=p.target_point,target_attachments=p.target_attachments,
                                    geometric=True,reverse_potential=False)
                actual=topo.solve(p.sources,target_point=p.target_point,target_attachments=p.target_attachments,
                                  geometric=True,fixed_potentials=(potential,))
                self.assertTrue(expected.routes)
                self.assertAlmostEqual(actual.travel_seconds,expected.travel_seconds,places=7)

    def test_fields_reused_when_start_cuts_change_but_not_speed_or_goal_edges(self):
        pp,points=self.fixture()
        def get(start,goal,speed=1.):
            p=prepare_local_problem(pp,(start,),('taxi',),(speed,),(5.,),
                                    target_point=goal,target_radius=5.)
            topo=SplitTopology(pp,candidate_transfers(pp,p.sources,target_attachments=p.target_attachments))
            return gps_fixed_potential(pp,topo,p.sources[0],p.target_attachments[0])
        self.assertFalse(get(xy(-170),xy(140))[1])
        self.assertTrue(get(xy(-150),xy(140))[1])
        self.assertFalse(get(xy(-150),xy(140),2.)[1])
        self.assertFalse(get(xy(-150),xy(40))[1])
        self.assertLessEqual(len(pp['walking']._gps_fixed_fields),2)
