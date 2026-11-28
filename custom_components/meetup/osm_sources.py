"""Provider configuration, independent of Home Assistant."""
import re
from math import floor, ceil
from .connector import LINE_BARRIERS
from urllib.parse import urlsplit

PUBLIC_ENDPOINTS=('https://overpass-api.de/api/interpreter','https://overpass.private.coffee/api/interpreter')


def valid_endpoint(endpoint):
    try:
        if not isinstance(endpoint,str): return False
        url=urlsplit(endpoint)
        return (url.scheme in ('http','https') and bool(url.hostname) and url.username is None
                and url.password is None and not url.fragment and url.port!=0
                and not any(c.isspace() or ord(c)<32 for c in endpoint))
    except (ValueError,TypeError):
        return False


def fallback_endpoints(primary,setting):
    """Auto never forwards a custom/private endpoint's query to a third party."""
    if not isinstance(setting,str): raise ValueError('Invalid fallback endpoints')
    if setting.strip()=='auto':
        candidates=PUBLIC_ENDPOINTS if primary in PUBLIC_ENDPOINTS else ()
    else:
        candidates=re.split(r'[\s,]+',setting.strip()) if setting.strip() else ()
    if len(candidates)>10 or any(not valid_endpoint(x) for x in candidates):
        raise ValueError('Invalid fallback endpoints')
    return tuple(dict.fromkeys((primary,*candidates)))

# A single source of truth for both the local and HTTP extraction contracts.
NODE_TAGS = ('barrier','foot','access','motorcar','motor_vehicle','vehicle',
             'highway','access:conditional','motor_vehicle:conditional','motorcar:conditional',
             'vehicle:conditional','locked','motorroad','foot:conditional')
EXCEPTION_BASE = ('access','foot','motorcar','motor_vehicle','vehicle')
EXCEPTION_TAGS = frozenset(k for k in NODE_TAGS if k.split(':')[0] in EXCEPTION_BASE)
RESTRICTION_SUFFIXES = ('motorcar','motor_vehicle','vehicle')
RESTRICTIONS = frozenset(('restriction',*(f'restriction:{v}' for v in RESTRICTION_SUFFIXES)))


def rounded_bbox(b):
    return tuple((floor(v*1e6) if i<2 else ceil(v*1e6))/1e6 for i,v in enumerate(b))


def query_for(b, timeout=120):
    coords=','.join(f'{v:.6f}' for v in rounded_bbox(b))
    line_types='|'.join(sorted(LINE_BARRIERS))
    exceptional_nodes=(f'node["barrier"~"^(kerb|entrance)$"]'
                       f'[~"^({"|".join(EXCEPTION_BASE)})(:conditional)?$"~".*"]({coords});')
    tagged=''.join(f'node.nodes["{k}"];' for k in NODE_TAGS)
    restriction_types='|'.join(':'+v for v in RESTRICTION_SUFFIXES)
    return (f'[out:json][timeout:{timeout}][maxsize:134217728];'
            f'(way["highway"]({coords});way["barrier"]["barrier"~"^({line_types})$"]({coords});)->.ways;'
            f'(node(w.ways);node["barrier"]["barrier"!~"^(kerb|entrance)$"]({coords});{exceptional_nodes})->.nodes;'
            f'({tagged})->.tagged;'
            f'rel(bw.ways)["type"~"^restriction({restriction_types})?$"]->.restrictions;'
            '(.nodes; - .tagged;)->.plain;'
            '.ways out body qt;.plain out skel qt;.tagged out body qt;.restrictions out body qt;')
