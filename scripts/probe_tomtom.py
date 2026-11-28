#!/usr/bin/env python3
"""Optional real Orbis diagnostic; no HA, no stored response, no key in logs.
Three requests by default. They count against the account, outside MeetUp's ledger.
Only run if the applicable TomTom license permits this processing.
"""
import argparse
from collections import Counter
from getpass import getpass
import importlib
import os
from pathlib import Path
import sys
import types
from urllib.request import Request, build_opener, HTTPRedirectHandler
from urllib.error import HTTPError
from urllib.parse import urlencode
import time

ROOT=Path(__file__).resolve().parents[1]/'custom_components'/'meetup'
package=types.ModuleType('meetup_probe');package.__path__=[str(ROOT)];sys.modules[package.__name__]=package
grid=importlib.import_module('meetup_probe.tile_grid')
mvt=importlib.import_module('meetup_probe.traffic.mvt')
ATTRIBUTES='tags(road_category,road_subcategory,relative_speed,absolute_speed,road_closure,part_of_two_way_road,left_hand_traffic,openlr)'

class NoRedirect(HTTPRedirectHandler):
    def redirect_request(self,*args,**kwargs): return None


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--lat',type=float,required=True);p.add_argument('--lon',type=float,required=True)
    p.add_argument('--zoom',type=int,choices=(12,13,14),nargs='+',default=[12,13,14])
    args=p.parse_args()
    if not -85.05<=args.lat<=85.05 or not -180<=args.lon<180: p.error('coordinates outside XYZ range')
    key=os.environ.get('TOMTOM_API_KEY') or getpass('TomTom API key (hidden): ')
    if not key or any(c.isspace() for c in key): p.error('invalid key')
    opener=build_opener(NoRedirect());failed=False
    for z in sorted(set(args.zoom)):
        tile=grid.xyz((args.lat,args.lon),z)
        url='https://api.tomtom.com/maps/orbis/traffic/flow/vector/tile/%d/%d/%d'%tile+'?'+urlencode({'apiVersion':'2','attributes':ATTRIBUTES})
        started=time.monotonic()
        try:
            with opener.open(Request(url,headers={'TomTom-Api-Key':key,'Accept-Encoding':'identity'}),timeout=8) as r:
                payload=r.read(mvt.MAX_BYTES+1)
                if len(payload)>mvt.MAX_BYTES: raise ValueError('oversized')
                features=mvt.decode(payload,tile)
                print('tile=',tile,'http=',r.status,'bytes=',len(payload),'seconds=',round(time.monotonic()-started,3),'cache_control=',r.headers.get('Cache-Control'),'age=',r.headers.get('Age'))
                print('categories=',dict(Counter(f.category for f in features)),'absolute=',sum(f.absolute is not None for f in features),'relative=',sum(f.relative is not None for f in features),'closed=',sum(f.closed for f in features),'two_way=',sum(f.two_way for f in features),'openlr=',sum(f.openlr is not None for f in features))
        except HTTPError as e:
            print('tile=',tile,'http=',e.code);failed=True
            if e.code in (401,403,429): break
        except Exception as e:
            print('tile=',tile,'error_type=',type(e).__name__);failed=True
    return int(failed)

if __name__=='__main__': sys.exit(main())
