"""Offline benchmark: identical traffic observations across HA refreshes.

Run from the release root: python tests/benchmark_traffic_cache.py
Synthetic geometry only; no provider requests and no GPS logs.
"""
from dataclasses import replace
from statistics import median
from time import perf_counter
from test_traffic import Tile, Feature, Matcher, raw, profiles, BASE, xyz, pixel_to_latlon


def main():
    z,x,y=xyz(BASE);points=[];ways=[];tiles={}
    # Two adjacent tiles, 24x24 intersection grid each, ~2k road edges.
    for tx in (x,x+1):
        tile=(z,tx,y);features=[];offset=len(points)
        n=24
        for row in range(n):
            for col in range(n):
                points.append(pixel_to_latlon(*tile,160+col*160,160+row*160))
        for row in range(n):
            ids=tuple(offset+row*n+col+1 for col in range(n))
            ways.append((ids,{'maxspeed':'36'}))
            features.append(Feature(tuple(points[i-1] for i in ids),'residential',.5,18.,False,True))
        for col in range(n):
            ids=tuple(offset+row*n+col+1 for row in range(n))
            ways.append((ids,{'maxspeed':'36'}))
            features.append(Feature(tuple(points[i-1] for i in ids),'residential',.8,28.8,False,True))
        tiles[tile]=tuple(features)
    profile=profiles(raw(points,ways))['car'];cold=[];warm=[];changed=[]
    refresh_cold=[];refresh_cached=[]
    for repeat in range(5):
        matcher=Matcher(profile)
        entries={k:Tile(v,300.) for k,v in tiles.items()}
        start=perf_counter();expected=matcher.observations(entries,{});cold.append(perf_counter()-start)
        for _ in range(10):
            start=perf_counter();result=matcher.observations(entries,{});warm.append(perf_counter()-start)
            assert result==expected
        k=next(iter(entries));entries[k]=Tile(tiles[k],300.)
        start=perf_counter();result=matcher.observations(entries,{});changed.append(perf_counter()-start)
        assert result==expected
        # New HTTP tiles, different traffic speeds, identical polylines.
        fresh={k:tuple(replace(f,absolute=f.absolute*.75,relative=f.relative*.75) for f in v) for k,v in tiles.items()}
        new_entries={k:Tile(v,360.) for k,v in fresh.items()}
        uncached=Matcher(profile);uncached.geometry_cache_limit=0
        start=perf_counter();reference=uncached.observations(new_entries,{});refresh_cold.append(perf_counter()-start)
        hits,misses=matcher.geometry_hits,matcher.geometry_misses
        start=perf_counter();actual=matcher.observations(new_entries,{});refresh_cached.append(perf_counter()-start)
        assert actual==reference and actual!=expected
        assert matcher.geometry_hits-hits==sum(len(f.points)-1 for v in tiles.values() for f in v)
        assert matcher.geometry_misses==misses
    print('Synthetic OSM edges:',len(matcher.profile.graph.edges))
    print('Traffic features:',sum(map(len,tiles.values())))
    print('Polyline segments:',sum(len(f.points)-1 for v in tiles.values() for f in v))
    print('Cold (all tiles changed) median seconds: %.6f'%median(cold))
    print('Warm (same tiles) median seconds: %.6f'%median(warm))
    print('One tile changed median seconds: %.6f'%median(changed))
    print('All observation outputs identical for equal input.')
    print('TRAFFIC_GEOMETRY_REFRESH uncached_s=%.6f reused_s=%.6f hits=%d estimated_bytes=%d identical=True'%(median(refresh_cold),median(refresh_cached),sum(map(len,tiles.values())),matcher.geometry_cache_bytes))
    # Expand outside the full feature candidate domain. The unchanged grid
    # and matches may be reused, but the cold expanded graph remains the
    # reference for all observations and pieces.
    expanded_points=list(points);expanded_ways=list(ways)
    distant=(z,x+4,y);offset=len(expanded_points);n=24
    for row in range(n):
        for col in range(n): expanded_points.append(pixel_to_latlon(*distant,160+col*160,160+row*160))
    for row in range(n):
        expanded_ways.append((tuple(offset+row*n+col+1 for col in range(n)),{'maxspeed':'36'}))
    expanded=profiles(raw(expanded_points,expanded_ways))['car']
    cold_expansion=[];reuse_expansion=[]
    for _ in range(3):
        entries={k:Tile(v,300.) for k,v in tiles.items()}
        old=Matcher(matcher.profile);old.observations(entries,{})
        frozen={('vector',k):v for k,v in entries.items()}
        original={k:tuple(v) for k,v in old.edge_grid.items()}
        start=perf_counter()
        cold_matcher=Matcher(expanded);reference=cold_matcher.observations(entries,{})
        cold_expansion.append(perf_counter()-start)
        start=perf_counter()
        new=Matcher(expanded,old.zoom,old)
        assert new.transfer_vector_cache(old,frozen)==len(entries)
        actual=new.observations(entries,{})
        reuse_expansion.append(perf_counter()-start)
        assert actual==reference
        assert original=={k:tuple(v) for k,v in old.edge_grid.items()}
    print('TRAFFIC_EXPANSION_COMPARISON cold_s=%.6f reused_s=%.6f transferred=%d identical=True'%(median(cold_expansion),median(reuse_expansion),len(entries)))

if __name__=='__main__': main()
