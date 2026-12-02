"""AP13.4b1: global component dominance and projection invariance."""
import unittest
from dataclasses import replace
from math import ceil
from types import SimpleNamespace as NS
from unittest.mock import patch

import test_tiles
from test_car_profile import raw,profiles,east
from tile_test.driving import strict_gps_choices
from tile_test.multimodal import Attachment,Layer,Source,Route,LocalResult
from tile_test.multimodal_vehicle_proof import (certify_main,strict_root_reason,
    stable_vehicle_reference,prove_vehicle_witness,MainCertificate)
from tile_test.pbf_network import (PublicNetworkLimit,potential_public_way,
    public_segment_inventory,unparented_via_relation)


class VehicleMainTests(unittest.TestCase):
    def test_full_network_and_majority_with_closer_other_component(self):
        p=(48.,11.);q=east(p,1000.);near=(48.00001,11.00001)
        pp=profiles(raw([p,q,near,east(near,10.)],[((1,2),{}),((3,4),{})]))
        car=pp['car'];origin=(48.000012,11.000015)
        (j,f,d),=strict_gps_choices(car,origin,30.)[0]
        self.assertEqual(j,0)
        root=Attachment(j,f)
        mass=ceil(sum(e.length for e in car.graph.edges)*1000+10.)
        full=certify_main(car,PublicNetworkLimit(2,mass,0,'test'))
        self.assertEqual(full.reason,'full_public_network')
        self.assertIsNone(strict_root_reason(car,full,origin,30.,root))
        majority=certify_main(car,PublicNetworkLimit(3,1500000,0,'test'))
        self.assertEqual(majority.reason,'public_main_strict_majority')
        self.assertEqual(strict_root_reason(car,majority,origin,30.,root),
                         'closer_public_projection_may_join_main')
        far=(48.,11.005)
        (j,f,d),=strict_gps_choices(car,far,30.)[0]
        self.assertIsNone(strict_root_reason(car,majority,far,30.,Attachment(j,f)))

    def test_exact_source_main_can_disagree_with_loaded_component(self):
        p=(48.,11.);q=east(p,1000.);near=(48.00001,11.00001)
        car=profiles(raw([p,q,near,east(near,10.)],[((1,2),{}),((3,4),{})]))['car']
        origin=(48.000012,11.000015)
        (j,f,d),=strict_gps_choices(car,origin,30.)[0]
        self.assertEqual(j,0)
        root=Attachment(j,f)
        # A long remote extension of component B may make it the source
        # main; local component A then cannot certify its old root.
        cert=MainCertificate('source_component_index',source_members=frozenset({3,4}))
        self.assertEqual(strict_root_reason(car,cert,origin,30.,root),'strict_root_not_in_certified_main')
        # A remote connection may instead join A and B. B's closer
        # projection then wins under the unchanged strict GPS policy.
        joined=MainCertificate('source_component_index',source_members=frozenset({1,2,3,4}))
        self.assertEqual(strict_root_reason(car,joined,origin,30.,root),'closer_source_main_projection')
        local=MainCertificate('source_component_index',source_members=frozenset({1,2}))
        self.assertIsNone(strict_root_reason(car,local,origin,30.,root))

    def test_component_ties_and_inventory_inconsistency_fail_closed(self):
        a,b=1<<1074,1<<1074
        profile=NS(gps_edges={0,1},gps_components=({},1),gps_component_state=({}, {}, {1:a,2:b}))
        for limit,reason in (
            (PublicNetworkLimit(2,2002,0,'test'),'public_main_length_tie'),
            (PublicNetworkLimit(3,2000,0,'test'),'public_main_not_proved'),
            (PublicNetworkLimit(3,1999,0,'test'),'source_public_inventory_inconsistent'),
            (PublicNetworkLimit(1,3000,0,'test'),'source_public_inventory_inconsistent'),
            (PublicNetworkLimit(2,3000,1,'test'),'unparented_via_restriction'),
            (None,'source_public_inventory_unavailable')):
            with self.subTest(reason=reason):
                c=certify_main(profile,limit)
                self.assertFalse(c.stable)
                self.assertEqual(c.reason,reason)

    def test_inventory_preserves_repeated_occurrences_and_eligibility(self):
        a=(48.,11.);b=east(a,100.)
        n,m=public_segment_inventory((1,2,2,1),(a,b,b,a))
        self.assertEqual(n,2)
        self.assertGreaterEqual(m,199999)
        self.assertTrue(potential_public_way({'highway':'residential'}))
        for tags in ({'highway':'service','service':'driveway'},
                     {'highway':'residential','access':'private'},
                     {'highway':'footway'},{'highway':'residential','oneway':'reversible'}):
            self.assertFalse(potential_public_way(tags))
        via={'type':'node','role':'via','ref':1}
        other={'type':'way','role':'other','ref':2}
        self.assertTrue(unparented_via_relation({'members':[via,other]}))
        self.assertFalse(unparented_via_relation({'members':[via,dict(other,role='from')]}))

    def test_ambiguous_distinct_projections_are_not_certified(self):
        p=(48.,11.);q=east(p,100.)
        car=profiles(raw([p,q],[((1,2),{}),((1,2),{})]))['car']
        cert=certify_main(car,PublicNetworkLimit(2,201000,0,'test'))
        self.assertTrue(cert.stable)
        (j,f,d),=strict_gps_choices(car,p,5.)[0]
        self.assertEqual(strict_root_reason(car,cert,p,5.,Attachment(j,f)),
                         'ambiguous_vehicle_projection')


class ReferenceWitnessTests(unittest.TestCase):
    def fixture(self):
        a=(48.,11.);b=east(a,600.)
        pp=profiles(raw([a,b],[((1,2),{})]))
        root=Attachment(0,0.)
        car=Source('car',1.,(root,))
        taxi=Source('taxi',1.,(),car_starts=(replace(root,layer=Layer.DRIVE),))
        old=NS(sources=(car,),origins=(a,),target_point=None)
        lifted=NS(sources=(taxi,),origins=(a,),target_point=None)
        ref_result=LocalResult(b,(Route(60.,root,()),),1,())
        selected=LocalResult(b,(Route(60.,taxi.car_starts[0],()),),1,())
        branch=NS(feasible=True,reference_modes=('car',),
                  reference=NS(stage=1,pending=False,recovered=(),feasible=True,problem=old,result=ref_result,radii=(5.,)),
                  lifted=NS(problem=lifted))
        cert=certify_main(pp['car'],PublicNetworkLimit(1,601000,0,'test'))
        return pp,branch,lifted,selected,cert

    def test_reference_model_and_root_identity(self):
        pp,branch,p,r,cert=self.fixture()
        self.assertTrue(stable_vehicle_reference(pp,branch,p,r,cert)[0])
        wrong=replace(r,routes=(replace(r.routes[0],start=Attachment(0,.1,0.,Layer.DRIVE)),))
        self.assertFalse(stable_vehicle_reference(pp,branch,p,wrong,cert)[0])
        branch.reference.stage=5
        self.assertEqual(stable_vehicle_reference(pp,branch,p,r,cert),(False,'conditional_recovery_unproved'))
        branch.reference.stage=1
        self.assertFalse(stable_vehicle_reference(pp,branch,NS(**{**vars(p),'target_point':(48.,11.)}),r,cert)[0])
        traffic=NS(**{**vars(p),'sources':(replace(p.sources[0],traffic=True),)})
        self.assertEqual(stable_vehicle_reference(pp,branch,traffic,r,cert),(False,'vehicle_traffic_rematch_unproved'))

    def test_exact_source_membership_distinguishes_negative_from_unavailable(self):
        pp,branch,p,r,cert=self.fixture()
        calls=[]
        def members(version,nodes,**kw):
            calls.append(frozenset(nodes))
            return frozenset({1,2})
        provider=NS(public_main_members=members,
                    public_network_limit=lambda *a,**kw:self.fail('exact membership must not fall back'))
        snap=NS(root_edges_covered=True)
        self.assertEqual(prove_vehicle_witness(pp,(branch,),p,r,provider,'v',snap,verified=True),
                         (True,'normal_vehicle_reference_source_component_index'))
        self.assertEqual(calls,[frozenset({1,2})])
        provider.public_main_members=lambda *a,**kw:frozenset()
        self.assertEqual(prove_vehicle_witness(pp,(branch,),p,r,provider,'v',snap,verified=True),
                         (False,'strict_root_not_in_certified_main'))
        provider.public_main_members=lambda *a,**kw:None
        provider.public_network_limit=lambda *a,**kw:PublicNetworkLimit(1,601000,0,'test')
        self.assertEqual(prove_vehicle_witness(pp,(branch,),p,r,provider,'v',snap,verified=True),
                         (True,'normal_vehicle_reference_full_public_network'))

    def test_no_inventory_access_without_root_coverage(self):
        pp,branch,p,r,cert=self.fixture()
        provider=NS(public_network_limit=lambda *a,**kw: self.fail('must skip'))
        self.assertEqual(prove_vehicle_witness(pp,(branch,),p,r,provider,'v',
            NS(root_edges_covered=False),verified=True),(False,'source_root_coverage_unproved'))
