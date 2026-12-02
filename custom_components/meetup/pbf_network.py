"""Conservative source-wide public-road inventory (not a graph index).

The count and mass upper bound intentionally ignore node barriers and
unsupported restrictions. Every actual public GPS edge in driving_profile
is a member of this superset. Count consecutive occurrences, not distinct
endpoint pairs: parallel roads and repeated references count separately.
"""
from dataclasses import dataclass
from math import ceil
from .cancellation import check_cancelled
from .driving import car_allowed,directions,gps_road_allowed
from .routing import distance

# Bump if the potential public-edge filter or distance metric changes.
PUBLIC_INVENTORY_POLICY=1


@dataclass(frozen=True,slots=True)
class PublicNetworkLimit:
    potential_segments: int
    length_upper_mm: int
    unparented_via: int
    kind: str


def potential_public_way(tags):
    return car_allowed(tags) and gps_road_allowed(tags) and any(directions(tags))


def unparented_via_relation(el):
    """The driving fallback can exclude roads by via node alone.

    PBF tiles include every parent of a loaded way, but a malformed
    restriction with no recognised way roles may affect loaded roads
    without being such a parent. Do not assume monotone expansion then.
    """
    members=el.get('members',())
    return (any(m['type']=='node' and m['role']=='via' for m in members)
            and not any(m['type']=='way' and m['role'] in ('from','to','via') for m in members))


def public_segment_inventory(refs,coords,*,cancel=None):
    if len(refs)!=len(coords):raise ValueError('Incomplete public way')
    count=mass=0
    for i,(u,v,a,b) in enumerate(zip(refs,refs[1:],coords,coords[1:])):
        if i&255==0:check_cancelled(cancel)
        if u==v:continue
        length=distance(a,b)
        if length<=1e-5:continue
        count+=1
        # Same immutable coordinates and same distance function as the
        # profile. Round each segment up independently, with 1 mm slack.
        mass+=ceil(length*1000+1.)
    return count,mass
