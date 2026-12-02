"""Sufficient static vehicle-recovery stability over one immutable PBF.

Neither the mass certificate nor a fully known local root ball proves
that the largest public component remains the largest by itself. Use
an exact strict majority of all possible source mass, or full coverage
of the public-edge superset with a unique largest component. Then
exclude closer projections that might enter the main component later.
"""
from dataclasses import dataclass
from .cancellation import check_cancelled
from .multimodal import Layer
from .multimodal_proof import walking_root_reason
from .routing import radius_snaps


@dataclass(frozen=True,slots=True)
class MainCertificate:
    reason: str
    main: int | None = None
    source_members: frozenset | None = None

    @property
    def stable(self):
        return self.main is not None or self.source_members is not None


def certify_main(profile,limit):
    if limit is None:return MainCertificate('source_public_inventory_unavailable')
    if any(type(v) is not int or v<0 for v in (limit.potential_segments,limit.length_upper_mm,limit.unparented_via)):
        return MainCertificate('source_public_inventory_inconsistent')
    if limit.unparented_via:return MainCertificate('unparented_via_restriction')
    if profile.gps_edges is None:return MainCertificate('public_edges_unproved')
    _,_,lengths=profile.gps_component_state
    _,main=profile.gps_components
    if main is None:return MainCertificate('no_public_main_component')
    # build_gps_components stores exact binary float sums at scale 2^-1074.
    # Convert the outward-rounded integer millimetre bound to the same
    # scale without a floating-point summation or equality tolerance.
    upper=limit.length_upper_mm<<1074
    known_count=len(profile.gps_edges)
    known_mass=sum(lengths.values())
    if known_count>limit.potential_segments or known_mass*1000>upper:
        return MainCertificate('source_public_inventory_inconsistent')
    length=lengths[main]
    if known_count==limit.potential_segments:
        # Even with identical edges, equal-length components can change
        # root tie order on a cold build. Require a unique largest one.
        if all(length>v for k,v in lengths.items() if k!=main):
            return MainCertificate('full_public_network',main)
        return MainCertificate('public_main_length_tie')
    if 2*length*1000>upper:
        return MainCertificate('public_main_strict_majority',main)
    return MainCertificate('public_main_not_proved')


def strict_root_reason(profile,certificate,origin,radius,root):
    if not certificate.stable:return certificate.reason
    if root.seconds!=0. or root.edge not in profile.gps_edges:
        return 'invalid_strict_vehicle_root'
    components,_=profile.gps_components
    def in_main(j):
        e=profile.graph.edges[j]
        if certificate.source_members is not None:
            return e.u in certificate.source_members and e.v in certificate.source_members
        return components.get(e.u)==certificate.main
    if not in_main(root.edge):
        return 'strict_root_not_in_certified_main'
    public=tuple((j,f,d) for j,f,d in radius_snaps(profile.graph,origin,radius,physical_connector=False)
                 if j in profile.gps_edges and (certificate.reason=='public_main_strict_majority' or in_main(j)))
    if not public:return 'strict_root_not_found'
    j,f,d=public[0]
    if j!=root.edge or abs(f-root.fraction)>1e-12:
        return ('closer_source_main_projection' if certificate.source_members is not None
                else 'closer_public_projection_may_join_main')
    if any((j!=root.edge or abs(f-root.fraction)>1e-12) and v<=d+.01 for j,f,v in public[1:]):
        return 'ambiguous_vehicle_projection'
    return None


def _roots(source):
    return source.starts+source.car_starts if source.mode=='taxi' else source.starts


def _same_model(a,b):
    return (a.mode,a.walking_mps,a.traffic,a.boarding_seconds)==(b.mode,b.walking_mps,b.traffic,b.boarding_seconds)


def stable_vehicle_reference(profiles,branch,problem,result,certificate,*,cancel=None):
    """A normal pure-mode reference and the selected lifted route persist.

    Only moving, static cases here. All original way-linked restrictions
    are present in each full-way PBF tile. No unparented-via exclusion is
    allowed by certify_main. Immutable tags and nodes preserve the known
    directed road/foot edges, costs and stop support; new ways can add
    options but not remove these witnesses. Check BOTH the original
    reference (stage one must remain feasible) and the actual lifted root.
    Mapped zone recovery and traffic rematching require separate proofs.
    """
    if not certificate.stable:return False,certificate.reason
    if problem.target_point is not None:return False,'fixed_vehicle_egress_unproved'
    if any(s.traffic for s in problem.sources):return False,'vehicle_traffic_rematch_unproved'
    if not branch.feasible or 'car' not in branch.reference_modes or 'taxi' in branch.reference_modes:
        return False,'normal_vehicle_reference_unavailable'
    ref=branch.reference;lifted=branch.lifted.problem
    if ref.stage!=1 or ref.pending or ref.recovered or not ref.feasible:
        return False,'conditional_recovery_unproved'
    original=ref.problem
    if (original.target_point is not None or lifted.target_point is not None
            or original.origins!=problem.origins or lifted.origins!=problem.origins
            or not result.routes
            or not len(result.routes)==len(ref.result.routes)==len(original.sources)==len(lifted.sources)==len(problem.sources)==len(branch.reference_modes)==len(ref.radii)):
        return False,'witness_dimension_mismatch'
    for i,(old,ls,actual,ref_route,route) in enumerate(zip(original.sources,lifted.sources,
                    problem.sources,ref.result.routes,result.routes)):
        check_cancelled(cancel)
        if (not _same_model(ls,actual) or old.mode!=branch.reference_modes[i]
                or len(old.starts)!=1 or ref_route.start not in old.starts
                or route.start not in _roots(ls) or route.start not in _roots(actual)):
            return False,'changed_reference_attachment'
        root=old.starts[0];origin=original.origins[i];radius=ref.radii[i]
        if old.mode=='car':
            if (route.start.edge,route.start.fraction,route.start.seconds)!=(root.edge,root.fraction,root.seconds):
                return False,'changed_strict_vehicle_root'
            if actual.mode=='taxi' and route.start.layer!=Layer.DRIVE:
                return False,'changed_strict_vehicle_layer'
            reason=strict_root_reason(profiles['car'],certificate,origin,radius,root)
        else:
            if route.start!=root:return False,'changed_walking_attachment'
            reason=walking_root_reason(profiles['walking'].graph,origin,radius,old,root)
        if reason is not None:return False,reason
    return True,'normal_vehicle_reference_'+certificate.reason


def prove_vehicle_witness(profiles,branches,problem,result,provider,version,snapshot,*,verified,cancel=None):
    """At most one inventory read and one exact component mass comparison.

    The caller owns immutable-source provenance and a verified local
    witness; this never performs additional routing or changes GPS policy.
    """
    if not verified:return False,'unverified_route'
    if snapshot is None or not snapshot.root_edges_covered:return False,'source_root_coverage_unproved'
    if problem.target_point is not None:return False,'fixed_vehicle_egress_unproved'
    if any(s.traffic for s in problem.sources):return False,'vehicle_traffic_rematch_unproved'
    if not version or provider is None:
        return False,'source_public_inventory_unavailable'
    refs=tuple(b for b in branches if b.feasible and 'car' in b.reference_modes and 'taxi' not in b.reference_modes)
    if not refs:return False,'normal_vehicle_reference_unavailable'
    refs=tuple(b for b in refs if b.reference.stage==1 and not b.reference.pending and not b.reference.recovered)
    if not refs:return False,'conditional_recovery_unproved'
    car=profiles['car']
    if car.gps_edges is None:return False,'public_edges_unproved'
    cert=None
    if hasattr(provider,'public_main_members'):
        # The source main may differ from every local component. Query
        # all public candidate endpoints for every eligible reference
        # radius, not just the selected root.
        nodes=set();seen=set();complete=True
        for b in refs:
            for i,(m,origin,radius) in enumerate(zip(b.reference_modes,b.reference.problem.origins,b.reference.radii)):
                if m!='car' or (origin,radius) in seen:continue
                seen.add((origin,radius));check_cancelled(cancel)
                for j,_,_ in radius_snaps(car.graph,origin,radius,physical_connector=False):
                    if j not in car.gps_edges:continue
                    e=car.graph.edges[j];nodes.update((e.u,e.v))
                    if len(nodes)>8192:complete=False;break
                if not complete:break
            if not complete:break
        members=provider.public_main_members(version,nodes,cancel=cancel) if complete else None
        if members is not None:
            cert=MainCertificate('source_component_index',source_members=members)
    if cert is None:
        limit=provider.public_network_limit(version,cancel=cancel) if hasattr(provider,'public_network_limit') else None
        cert=certify_main(car,limit)
    if not cert.stable:return False,cert.reason
    reason='normal_vehicle_reference_unavailable'
    for b in refs:
        stable,reason=stable_vehicle_reference(profiles,b,problem,result,cert,cancel=cancel)
        if stable:return True,reason
    return False,reason
