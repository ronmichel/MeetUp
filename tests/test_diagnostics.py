import importlib.util
import sys
import types
import unittest
from datetime import datetime, timezone
from pathlib import Path

# Import the pure modules without executing the HA-dependent package __init__.
root=Path(__file__).parents[1]/'custom_components/meetup'
pkg=types.ModuleType('meeting_test'); pkg.__path__=[str(root)]; sys.modules[pkg.__name__]=pkg
from meeting_test.routing import distance, interpolate
from meeting_test.bounds import source_metadata
from osm_fixtures import coverage_for_bbox
from test_tiles import tile_bbox
from tile_test.search import point_tile

class DiagnosticTests(unittest.TestCase):
    def test_synthetic_interior_certificate(self):
        # Independently chosen synthetic positions and costs.
        k=point_tile((48., 30.)); s,w,n,e=tile_bbox(k)
        points=[(s+.025,w+.018),(s+.002,w+.031),(s+.0249,w+.0181)]
        b=(s-.03,w-.04,s+.06,w+.06)
        coverage=coverage_for_bbox(b)
        result=coverage.certificate(points,{'travel_seconds':2000.,'snap_m':[10.,25.,8.]},speeds=(1.,)*3)
        print('Synthetic interior certificate:',result)
        self.assertTrue(result['checked'])
        self.assertGreater(result['escape_lower_seconds'],2000.)

    def test_crossing_possible(self):
        b=(0,0,.01,.01)
        coverage=coverage_for_bbox(b)
        # A point close to an actual tile boundary permits a crossing.
        south, west, north, east=coverage.bbox
        points=[(south+.00001,west+.001),(south+.00002,west+.002),(south+.00003,west+.003)]
        self.assertFalse(coverage.certificate(points,{'travel_seconds':500,'snap_m':[0]*3},speeds=(1.,)*3)['checked'])

    def test_snap_outside_or_uncovered(self):
        b=(0,0,.1,.1)
        coverage=coverage_for_bbox(b)
        s,w,n,e=coverage.bbox
        self.assertFalse(coverage.certificate([(.05,.05),(.05,.06),(.05,e+.01)],{'travel_seconds':100,'snap_m':[0]*3},speeds=(1.,)*3)['checked'])
        self.assertFalse(coverage.certificate([(.05,.05),(.05,.06),(.05,.07)],{'travel_seconds':100,'snap_m':[1,1,50000]},speeds=(1.,)*3)['checked'])

    def test_geodesic_split(self):
        a,b=(48,11),(48.1,11.15)
        for t in (.1,.5,.9):
            p=interpolate(a,b,t)
            self.assertAlmostEqual(distance(a,p),t*distance(a,b),places=6)
            self.assertAlmostEqual(distance(p,b),(1-t)*distance(a,b),places=6)

    def test_source_age(self):
        now=datetime(2026,11,24,16,tzinfo=timezone.utc).timestamp()
        data=source_metadata({'osm3s':{'timestamp_osm_base':'2026-07-28T02:16:18Z'}},now,7)
        self.assertEqual(data['osm_data_status'],'stale')
        self.assertGreater(data['osm_data_age_hours'],119*24)
        self.assertEqual(source_metadata({'osm3s':{'timestamp_osm_base':'2026-11-24T15:00:00Z'}},now,7)['osm_data_status'],'fresh')
        for bad in (None,'nonsense','2026-11-25T00:00:00Z','2026-11-24T15:00:00'):
            self.assertEqual(source_metadata({'osm3s':{'timestamp_osm_base':bad}},now,7)['osm_data_status'],'unknown')

if __name__=='__main__': unittest.main()
