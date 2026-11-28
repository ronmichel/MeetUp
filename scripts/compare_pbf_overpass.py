#!/usr/bin/env python3
"""Compare a local tile to saved or explicitly requested Overpass data.

Run from the repository, without HA or additional packages. Requests made by
this standalone diagnostic do NOT count against the HA integration budget.
"""
import argparse
import json
import sys
import types
from pathlib import Path
from urllib.parse import urlencode
from urllib.request import Request, urlopen

root=Path(__file__).resolve().parents[1]/'custom_components'/'meetup'
pkg=types.ModuleType('meetup_compare');pkg.__path__=[str(root)];sys.modules[pkg.__name__]=pkg
from meetup_compare.pbf import PBFProvider
from meetup_compare.tile_grid import point_tile, tile_bbox
from meetup_compare.tiles import validate_raw
from meetup_compare.routing import from_osm
from meetup_compare.driving import driving_profile
from meetup_compare.osm_sources import query_for, valid_endpoint


def normalize(raw):
    def element(el):
        common={k:el[k] for k in ('type','id')}
        fields={'node':('lat','lon'),'way':('nodes',),'relation':('members',)}[el['type']]
        common.update({k:el[k] for k in fields})
        if el.get('tags'):common['tags']=el['tags']
        return common
    return {(el['type'],el['id']):element(el) for el in validate_raw(raw)['elements']}


def compare(a,b):
    aa,bb=normalize(a),normalize(b)
    return {'pbf_elements':len(aa),'overpass_elements':len(bb),
            'only_pbf':sorted(aa.keys()-bb.keys()),'only_overpass':sorted(bb.keys()-aa.keys()),
            'different':sorted(k for k in aa.keys()&bb.keys() if aa[k]!=bb[k]),
            'pbf_timestamp':a.get('osm3s',{}).get('timestamp_osm_base'),
            'overpass_timestamp':b.get('osm3s',{}).get('timestamp_osm_base'),
            'walking_edges':[len(from_osm(x).edges) for x in (a,b)],
            'car_edges':[len(driving_profile(x).graph.edges) for x in (a,b)]}


def main():
    ap=argparse.ArgumentParser(description=__doc__)
    ap.add_argument('pbf',type=Path);ap.add_argument('latitude',type=float);ap.add_argument('longitude',type=float)
    ap.add_argument('--index',type=Path,required=True)
    source=ap.add_mutually_exclusive_group(required=True)
    source.add_argument('--overpass-json',type=Path,help='raw Overpass JSON for the exact same rounded XYZ bbox')
    source.add_argument('--endpoint',help='explicitly perform one real Overpass POST')
    ap.add_argument('--historical',action='store_true',help='with endpoint, request local snapshot date (requires an attic-enabled server)')
    args=ap.parse_args();key=point_tile((args.latitude,args.longitude));box=tile_bbox(key)
    p=PBFProvider(args.pbf,args.index);record=p.tile(box,32*1024*1024)
    if record is None:ap.error('Local tile unavailable: '+p.status)
    local=record['raw']
    if args.overpass_json:
        other=json.loads(args.overpass_json.read_text());other=other.get('raw',other)
    else:
        if not valid_endpoint(args.endpoint):ap.error('Invalid endpoint')
        query=query_for(box)
        if args.historical:
            stamp=local.get('osm3s',{}).get('timestamp_osm_base')
            if not stamp:ap.error('Local snapshot timestamp unknown')
            query=query.replace('[out:json]',f'[out:json][date:"{stamp}"]',1)
        req=Request(args.endpoint,data=urlencode({'data':query}).encode(),headers={'User-Agent':'MeetUp/0.3.10 comparison (one tile)'})
        with urlopen(req,timeout=210) as response:
            body=response.read(32*1024*1024+1)
        if len(body)>32*1024*1024:ap.error('Overpass response too large')
        other=json.loads(body)
    result=compare(local,other);result['tile_yx']=key;result['bbox']=box
    print(json.dumps(result,indent=2))
    return int(bool(result['only_pbf'] or result['only_overpass'] or result['different']))

if __name__=='__main__':raise SystemExit(main())
