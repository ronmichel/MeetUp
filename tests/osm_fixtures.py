"""Synthetic Overpass fixtures; never imported by the integration."""

def subset_raw(raw,bbox):
    """Simulate an Overpass tile response for a synthetic graph. Keep whole ways and all
    referenced nodes. A way bbox intersection is a conservative superset."""
    s,w,n,e=bbox
    nodes={x['id']:x for x in raw['elements'] if x['type']=='node'}
    ways=[]
    used=set()
    for way in raw['elements']:
        if way['type']!='way':
            continue
        ids=way.get('nodes',[])
        coords=[(nodes[i]['lat'],nodes[i]['lon']) for i in ids if i in nodes]
        if not coords:
            continue
        if min(p[0] for p in coords)<=n and max(p[0] for p in coords)>=s and min(p[1] for p in coords)<=e and max(p[1] for p in coords)>=w:
            ways.append(way)
            used.update(ids)
    return {'osm3s':raw.get('osm3s',{}),'elements':ways+[nodes[i] for i in sorted(used) if i in nodes]}



def coverage_for_bbox(bbox):
    """Use actual grid cells for synthetic coverage, never a rectangle fallback."""
    import test_tiles  # initializes the dependency-free test package
    from tile_test.search import TileCoverage
    return TileCoverage(frozenset(tiles_for(bbox)))


def tiles_for(bbox):
    """All cells intersecting the positive-area interior of a rectangle."""
    from tile_test.tile_grid import xyz, tile_bbox
    s,w,n,e=bbox
    if not (s<n and w<e):
        raise ValueError('Invalid tile coverage rectangle')
    _, x0,y0=xyz((n,w)); _,x1,y1=xyz((s,e))
    out=[]
    for y in range(max(0,y0-1),y1+2):
        for x in range(max(0,x0-1),x1+2):
            try: a,b,c,d=tile_bbox((y,x))
            except ValueError: continue
            if min(n,c)-max(s,a)>1e-10 and min(e,d)-max(w,b)>1e-10:
                out.append((y,x))
                if len(out)>256: raise ValueError('Too many tiles')
    return out
