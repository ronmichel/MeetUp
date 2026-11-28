#!/usr/bin/env python3
"""Offline native PNG/palette probe; no network, no provider data is written.
Example: python scripts/probe_raster_png.py /path/1346.png 12 2103 1346
Pillow, if installed, independently verifies the decoded RGBA buffer.
Counts describe pixels, not matched road directions or route coverage.
"""
import argparse
from collections import Counter
import importlib
from pathlib import Path
import sys
import types
from math import ceil,cos,radians

ROOT=Path(__file__).resolve().parents[1]/'custom_components'/'meetup'
package=types.ModuleType('meetup_raster_probe');package.__path__=[str(ROOT)];sys.modules[package.__name__]=package
matching=importlib.import_module(package.__name__+'.traffic.matching')
grid=importlib.import_module(package.__name__+'.tile_grid')
client=importlib.import_module(package.__name__+'.traffic.client')


def main():
    parser=argparse.ArgumentParser(description=__doc__)
    parser.add_argument('png',type=Path);parser.add_argument('z',type=int);parser.add_argument('x',type=int);parser.add_argument('y',type=int)
    args=parser.parse_args();tile=(args.z,args.x,args.y)
    if not 0<=args.z<=22 or not 0<=args.x<2**args.z or not 0<=args.y<2**args.z: parser.error('invalid tile')
    data=matching.decode_raster(args.png.read_bytes());size=matching.raster_size(data)
    try:
        from PIL import Image
    except ImportError: reference='not installed (optional)'
    else:
        with Image.open(args.png) as img: reference=img.convert('RGBA').tobytes()==data
        if not reference: raise ValueError('RGBA mismatch')
    counts=Counter(matching.green_colour(*data[i:i+4]) for i in range(0,len(data),4))
    masks=matching.green_rows(data);entries={tile:client.Tile(data,100.)};rows={tile:masks}
    old=new=0
    for y in range(3,size-3):
        for x in range(3,size-3):
            if not masks[1][y]&(1<<x): continue
            point=grid.pixel_to_latlon(*tile,(x+.5)*4096/size,(y+.5)*4096/size)
            radius=max(2,ceil(25/max(.001,40075016.686*cos(radians(point[0]))/((1<<args.z)*size))))
            if matching.raster_green_at(entries,tile,point,rows): new+=1
            if tuple(data[(y*size+x)*4:(y*size+x)*4+4])!=(*matching.GREEN_MAIN,255): continue
            if x<radius or y<radius or x+radius>=size or y+radius>=size: continue
            if all(not data[((y+dy)*size+x+dx)*4+3] or tuple(data[((y+dy)*size+x+dx)*4:((y+dy)*size+x+dx)*4+3]) in (matching.GREEN_MAIN,matching.GREEN_OUTLINE)
                   for dy in range(-radius,radius+1) for dx in range(-radius,radius+1) if dx*dx+dy*dy<=radius*radius): old+=1
    print('size=',size,'RGBA_reference_match=',reference)
    print('transparent=',counts[0],'unsafe_or_other_colour=',counts[-1],'green_fringe=',counts[1],'green_core=',counts[2])
    print('accepted_core_centres_old_exact_palette=',old,'accepted_core_centres_new=',new)
    print('No OSM map-matching, no directional coverage or actual route certificate tested.')

if __name__=='__main__': main()
