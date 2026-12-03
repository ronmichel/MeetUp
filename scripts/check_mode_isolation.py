#!/usr/bin/env python3
"""Independent same-fixture checks against the pre-AP source tree.

Run this script twice, each time importing the chosen repository under a
private package namespace. No Home Assistant, real coordinates or HTTP.
"""
import argparse,json,sys,types
from pathlib import Path

def main():
    parser=argparse.ArgumentParser()
    parser.add_argument('--repo',required=True)
    parser.add_argument('--output',required=True)
    opt=parser.parse_args()
    pkg=types.ModuleType('mode_audit')
    pkg.__path__=[str(Path(opt.repo)/'custom_components'/'meetup')]
    sys.modules[pkg.__name__]=pkg
    from mode_audit.routing import from_osm,solve
    from mode_audit.driving import walking_profile,driving_profile,solve_profiles,CAR_CAP_KMH,strict_gps_choices
    def raw(points,ways):
        nodes=[dict(type='node',id=i+1,lat=p[0],lon=p[1]) for i,p in enumerate(points)]
        return {'elements':nodes+[dict(type='way',id=100+i,nodes=list(ids),
                  tags={'highway':'residential','maxspeed':'30',**tags})
                  for i,(ids,tags) in enumerate(ways)]}
    points=[(48.+y*.001,11.+x*.001) for y in range(3) for x in range(3)]
    ways=[((y*3+x+1,y*3+x+2),{}) for y in range(3) for x in range(2)]
    ways += [((y*3+x+1,(y+1)*3+x+1),{}) for y in range(2) for x in range(3)]
    data=raw(points,ways);g=from_osm(data)
    pp={'walking':walking_profile(g),'car':driving_profile(data)}
    rows={}
    for count in (2,3,4):
        for fixed in (False,True):
            q=[points[i] for i in (0,2,6,8)[:count]]
            foot=(1.4,)*(count-int(fixed))+((0.,) if fixed else ())
            caps=(CAR_CAP_KMH/3.6,)*(count-int(fixed))+((0.,) if fixed else ())
            modes=('car',)*(count-int(fixed))+(('stationary',) if fixed else ())
            walk=solve(g,q,max_snap=.1,speeds=foot,trace=False)
            car,_=solve_profiles(pp,q,modes,caps,.1,optimize_car_snaps=True,
                      connector_speeds=foot,car_start_walk=(False,)*count,
                      optimize_zone_target=fixed,zone_walking_graph=g)
            for name,r in (('walking',walk),('car',car)):
                assert r is not None
                rows[f'{name}-{count}-{fixed}']=[r['travel_seconds'],r['latitude'],r['longitude']]
    # A deliberately changed contract: the remote long network cannot
    # veto a small public network with the only root inside this radius.
    a=(48.,11.);b=(48.,11.0003);c=(48.005,11.);d=(48.005,11.02)
    car=driving_profile(raw((a,b,c,d),[((1,2),{}),((3,4),{})]))
    nearby,_=strict_gps_choices(car,a,5.)
    with open(opt.output,'w',encoding='utf-8') as f:
        json.dump({'connected':rows,'local_public_root':bool(nearby)},f,indent=2)

if __name__=='__main__':main()
