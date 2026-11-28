"""Fresh-install and release contracts, independent of a running HA instance."""
import inspect
import json
import struct
import tempfile
import unittest
from pathlib import Path

import test_tiles as fixtures
from test_second_audit import load_ui, CountingStore
from test_proximity import BASE, east
from tile_test import routing
from tile_test.const import DOMAIN, VERSION, DEFAULTS, configured_speeds
from tile_test.search import point_tile
from tile_test.tiles import valid_record

ROOT = Path(__file__).resolve().parents[1] / 'custom_components' / 'meetup'


class FreshInstallTests(unittest.TestCase):
    def test_release_domain_and_local_brand(self):
        manifest = json.loads((ROOT / 'manifest.json').read_text())
        self.assertEqual((manifest['domain'], manifest['name'], manifest['version']), (DOMAIN, 'MeetUp', VERSION))
        self.assertEqual(DOMAIN, ROOT.name)
        self.assertEqual(DEFAULTS['name'], 'MeetUp')
        self.assertEqual(manifest['requirements'], [])
        for name, size in (('icon.png', 256), ('icon@2x.png', 512)):
            png = (ROOT / 'brand' / name).read_bytes()
            self.assertEqual(png[:8], b'\x89PNG\r\n\x1a\n')
            self.assertEqual(struct.unpack('>II', png[16:24]), (size, size))
            self.assertEqual(png[25], 6)  # RGBA, preserves transparency
        for file in ('strings.json', 'translations/de.json', 'translations/en.json'):
            self.assertEqual(json.loads((ROOT / file).read_text())['config']['step']['user']['title'], 'MeetUp')
        self.assertEqual((ROOT / 'services.yaml').read_text().count('integration: meetup'), 2)

    def test_fresh_configuration_uses_individual_speeds(self):
        flow, _, _ = load_ui()
        self.assertEqual(flow.MeetUpConfigFlow.VERSION, 1)
        self.assertNotIn('speed', DEFAULTS)
        data = {'person_count':3,'tracker_1':'person.a', 'tracker_2':'person.b', 'tracker_3':'person.c', 'endpoint':'https://example.org/api'}
        self.assertEqual(flow.validate(data), {})
        self.assertEqual(configured_speeds(data), (5.,5.,5.))
        data.update(speed_1=0., speed_2=3., speed_3=7.)
        self.assertEqual(flow.validate(data), {'speed_1':'invalid_speed'})
        data['speed_1']=1.
        self.assertEqual(flow.validate(data), {})
        self.assertEqual(configured_speeds(data), (1.,3.,7.))

    def test_routing_requires_explicit_speeds(self):
        signature = inspect.signature(routing.solve)
        self.assertIs(signature.parameters['speeds'].default, inspect.Parameter.empty)
        g = routing.Graph({0:BASE, 1:east(100)}, [routing.Edge(0,1,100.)])
        with self.assertRaises(ValueError):
            routing.solve(g, [BASE,east(100)], speeds=None)
        out = routing.solve(g, [BASE,east(100)], speeds=(1.,2.))
        self.assertAlmostEqual(out['travel_seconds'], 100/3, places=5)

    def test_corrupt_tile_timestamp_rejected(self):
        k=point_tile(BASE)
        for stamp in (1e100, float('inf'), float('nan'), 0, True):
            self.assertFalse(valid_record(fixtures.record(k, when=stamp), k))


class FreshCacheTests(unittest.IsolatedAsyncioTestCase):
    async def test_incomplete_active_index_recovers_without_network(self):
        points=[BASE,east(100),east(200)]
        raw=fixtures.CoordinatorTests.road(points,[(1,2),(2,3)])
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw)
            result,checked,_=await c.search_tiles(points)
            self.assertIsNotNone(result)
            self.assertEqual(set(c.store.data), {'endpoint','tile_keys','mode_windows'})
            self.assertTrue(c.store.data['mode_windows'])
            index=c.store.data
            row,col=point_tile(BASE)
            restart,_=fixtures.CoordinatorTests().make(td,raw)
            restart.store=CountingStore();restart.store.data={'endpoint':index['endpoint'],'tile_keys':[*index['tile_keys'],[row,col+5]]}
            restart.loaded=False
            await restart.load_cache()
            self.assertIsNone(restart.graph)
            restored,_,_=await restart.search_tiles(points)
            self.assertEqual(restart.calls,[])
            self.assertAlmostEqual(restored['travel_seconds'],result['travel_seconds'],places=7)
            self.assertEqual(set(restart.store.data),{'endpoint','tile_keys','mode_windows'})
