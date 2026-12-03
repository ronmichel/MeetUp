"""Prepared disk snapshots must preserve topology, restrictions and snap geometry."""
import tempfile
import time
import unittest
from pathlib import Path
from test_car_profile import BASE,east,raw,restriction,CAR_CAP_KMH
from test_tiles import record
from tile_test.search import point_tile
from tile_test.routing import from_osm,solve
from tile_test.driving import driving_profile,walking_profile,solve_profiles
from tile_test.prepared import PreparedDisk, PREPARED_NAMESPACE

class PreparedRoundTrip(unittest.TestCase):
    def test_retired_prepared_namespace_is_discarded_not_loaded(self):
        with tempfile.TemporaryDirectory() as td:
            base=Path(td)
            retired=base/'prepared-v1';retired.mkdir();(retired/'car.bin').write_bytes(b'old')
            other=base/'pbf-index.sqlite';other.write_bytes(b'raw index')
            disk=PreparedDisk(base/PREPARED_NAMESPACE)
            self.assertIsNone(disk.load({},'car'))
            self.assertFalse(retired.exists())
            self.assertEqual(other.read_bytes(),b'raw index')
            self.assertFalse(disk.root.exists())

    def test_all_profiles_and_corruption(self):
        pts=[BASE,east(BASE,100),east(BASE,200),east(BASE,300)]
        data=raw(pts,[((1,2),{}),((2,3),{'oneway':'yes','maxspeed':'40'}),((3,4),{'maxspeed:backward':'20'})],
                 [restriction(100,101,2)])
        key=point_tile(BASE);records={key:record(key,data['elements'],when=time.time())}
        wg=from_osm(data);cp=driving_profile(data)
        pp={'walking':walking_profile(wg),'car':cp}
        _=wg.spatial_index,cp.graph.spatial_index
        _=wg.connector_guard.graph.spatial_index,cp.graph.connector_guard.graph.spatial_index
        with tempfile.TemporaryDirectory() as td:
            disk=PreparedDisk(Path(td)/PREPARED_NAMESPACE)
            for kind in ('walking','car','mixed'):
                self.assertTrue(disk.save(records,kind,wg,pp,disk.generation))
                restored=PreparedDisk(disk.root).load(records,kind)
                self.assertIsNotNone(restored,kind)
                graph,profiles=restored
                expected=cp.graph if kind=='car' else wg
                self.assertEqual(graph.nodes,expected.nodes)
                self.assertEqual(graph.edges,expected.edges)
                self.assertEqual(graph.spatial_index,expected.spatial_index)
                self.assertEqual(graph.connector_guard.kinds,expected.connector_guard.kinds)
                if profiles:
                    car=profiles['car']
                    self.assertEqual(car.arcs,cp.arcs);self.assertEqual(car.rules,cp.rules)
                    self.assertEqual(car.target_edges,cp.target_edges)
                    self.assertEqual(car.speedup_floor_times,cp.speedup_floor_times)
                    args=([pts[-1],pts[0]],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
                    old,_=solve_profiles(pp,*args);new,_=solve_profiles(profiles,*args)
                    self.assertEqual(old,new)
                else:
                    old=solve(wg,[pts[0],pts[-1]],100,speeds=[1.4,0.])
                    new=solve(graph,[pts[0],pts[-1]],100,speeds=[1.4,0.])
                    self.assertEqual(old,new)
                modified={key:{**records[key],'timestamp':records[key]['timestamp']+1}}
                self.assertIsNone(disk.load(modified,kind))
                path=disk.path(kind);body=bytearray(path.read_bytes())
                # Reject the old compiled version; raw tile data are not
                # migrated or discarded. A new compile is sufficient.
                old=bytearray(body);old[4]=4;path.write_bytes(old)
                self.assertIsNone(disk.load(records,kind))
                body[-1]^=1;path.write_bytes(body)
                self.assertIsNone(disk.load(records,kind))
                self.assertTrue(disk.save(records,kind,wg,pp,disk.generation))
                self.assertIsNotNone(PreparedDisk(disk.root).load(records,kind))
            epoch=disk.generation;disk.clear()
            self.assertFalse(disk.save(records,'car',wg,pp,epoch))
            self.assertFalse(disk.root.exists())


class PreparedActivation(unittest.IsolatedAsyncioTestCase):
    async def test_cold_activation_reads_compiled_graph_without_builder(self):
        import test_tiles as fixtures
        from unittest.mock import patch
        pts=[BASE,east(BASE,100),east(BASE,200)]
        data=raw(pts,[((1,2),{}),((2,3),{})])
        key=point_tile(BASE);records={key:record(key,data['elements'],when=time.time())}
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.settings.update(person_count=2)
            c.trackers=['person.example','zone.example']
            c.car_modes=[True,False];c.stationary_modes=[False,True];c.traffic_modes=[False,False]
            c.prepared_disk=PreparedDisk(Path(td)/PREPARED_NAMESPACE)
            profile=driving_profile(data)
            _=profile.graph.spatial_index
            self.assertTrue(c.prepared_disk.save(records,'car',profile.graph,{'car':profile},0))
            with patch.dict(type(c).activate.__globals__,{'driving_profile':lambda *a,**kw:self.fail('cold car build')}):
                await c.activate(records)
            self.assertEqual(c.graph.edges,profile.graph.edges)
            self.assertEqual(c._profiles_cache[1]['car'].arcs,profile.arcs)
            self.assertEqual(c._graph_kind,'car')
            # Different raw records cannot select a previously compiled graph.
            changed={key:{**records[key],'timestamp':records[key]['timestamp']+1}}
            c.graph=c.cache=None;c._profiles_cache=None
            await c.activate(changed)
            self.assertEqual(c.graph.edges,profile.graph.edges)
