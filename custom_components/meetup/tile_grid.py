"""Common XYZ/Web Mercator grid; routing distances remain spherical metres.

OSM uses z13. Its internal key is (y, x), for row-major sorting; the public
XYZ helpers use (z, x, y). No old grid compatibility or wrapping of routes.
"""
from math import atan, asinh, degrees, floor, pi, radians, sinh, tan

OSM_ZOOM = 13
CACHE_SCHEMA = f"xyz{OSM_ZOOM}-safety1"
ROW_COUNT = 1 << OSM_ZOOM
MERCATOR_LIMIT = degrees(atan(sinh(pi)))
MAX_TILE_SIDE_M = 5000  # z13 reaches ~4.89 km at the equator
MAX_TILE_AREA_KM2 = 25.0


def xyz(point, z=OSM_ZOOM):
    lat, lon = point
    if not (-MERCATOR_LIMIT <= lat <= MERCATOR_LIMIT and -180 <= lon <= 180):
        raise ValueError('Outside Web Mercator grid')
    n = 1 << z
    return (z, min(n-1, max(0, floor((lon+180)/360*n))),
            min(n-1, max(0, floor((1-asinh(tan(radians(lat)))/pi)/2*n))))


def pixel_to_latlon(z, x, y, px=0., py=0., extent=4096.):
    n = 1 << z
    return (degrees(atan(sinh(pi*(1-2*(y+py/extent)/n)))),
            (x+px/extent)/n*360-180)


def xyz_bbox(z, x, y):
    n = 1 << z
    if type(x) is not int or type(y) is not int or not (0 <= x < n and 0 <= y < n):
        raise ValueError('Invalid XYZ tile')
    north, west = pixel_to_latlon(z, x, y)
    south, east = pixel_to_latlon(z, x+1, y+1)
    return south, west, north, east


def tile_bbox(key):
    y, x = key
    return xyz_bbox(OSM_ZOOM, x, y)


def point_tile(point):
    lat, lon = point
    if not (-85 < lat < 85 and -180 < lon < 180):
        raise ValueError('Polar regions / antimeridian not supported')
    _, x, y = xyz(point)
    return y, x


def segment_xyz_tiles(a, b, z=OSM_ZOOM):
    """Conservative tiles touched by a spherical segment (including seams).

    Break the arc at latitude extrema, then at the integer x/y grid
    crossings on each monotone piece. No full bounding rectangle downloads.
    This utility is for future path-based traffic selection; it is not used
    by the OSM frontier proof. Antimeridian/polar segments are unsupported.
    """
    from math import atan2, ceil, cos, sin, sqrt
    from .routing import unit_vector, cross, norm, dot, interpolate
    if abs(a[1]-b[1])>180:
        raise ValueError('Antimeridian segment not supported')
    aa,bb=unit_vector(a),unit_vector(b)
    normal=cross(aa,bb); size=norm(normal)
    angle=atan2(size,dot(aa,bb))
    if angle>=pi-1e-10: raise ValueError('Antipodal segment not supported')
    n=1<<z; eps=1e-8
    def xy(t):
        lat,lon=interpolate(a,b,t)
        if not (-MERCATOR_LIMIT<=lat<=MERCATOR_LIMIT and -180<=lon<=180):
            raise ValueError('Segment outside Web Mercator grid')
        return (lon+180)/360*n,(1-asinh(tan(radians(lat)))/pi)/2*n
    cuts=[0.,1.]
    if size>1e-15:
        tangent=tuple(v/size for v in cross(normal,aa))
        theta=atan2(tangent[2],aa[2])
        for k in (-1,0,1,2):
            t=(theta+k*pi)/angle
            if 0<t<1: cuts.append(t)
    cuts=sorted(set(cuts)); crossings=set(cuts)
    for l,r in zip(cuts,cuts[1:]):
        p,q=xy(l),xy(r)
        for axis in (0,1):
            lo,hi=sorted((p[axis],q[axis]))
            if hi-lo<=eps: continue
            increasing=q[axis]>p[axis]
            for grid in range(max(1,ceil(lo)),min(n-1,floor(hi))+1):
                if not lo<grid<hi: continue
                left,right=l,r
                for _ in range(48):
                    mid=(left+right)/2
                    if (xy(mid)[axis]<grid)==increasing: left=mid
                    else: right=mid
                crossings.add((left+right)/2)
    ts=sorted(crossings); result=set()
    for t in [*ts,*((l+r)/2 for l,r in zip(ts,ts[1:]))]:
        x,y=xy(t)
        for ix in range(floor(x-eps),floor(x+eps)+1):
            for iy in range(floor(y-eps),floor(y+eps)+1):
                if 0<=ix<n and 0<=iy<n: result.add((z,ix,iy))
    return frozenset(result)
