"""Regression coverage for demand-sized tile loading."""
import tempfile
import time
import unittest
from types import SimpleNamespace
from unittest.mock import AsyncMock
import test_tiles as fixtures
from tile_test.search import point_tile
from tile_test.routing import bbox_area
from tile_test.tile_grid import tile_bbox


class LocalReads(unittest.IsolatedAsyncioTestCase):
    async def test_dense_cache_reads_only_needed_tiles(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=4000)
            y,x=point_tile((47.95,56.36))
            keys=[(y,x+i) for i in range(32)]
            records={k:{**fixtures.record(k,when=time.time()),'source':'pbf'} for k in keys}
            c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:self.fail('cached PBF needs no extraction check'))
            async def read(ks): return {k:records[k] for k in ks}
            c.read_tiles=AsyncMock(side_effect=read)
            chosen={}
            self.assertEqual(await c.local_batch(chosen,keys,4000,4),4)
            self.assertEqual(list(chosen),keys[:4])
            self.assertEqual(c.read_tiles.await_count,1)
            self.assertEqual(c.read_tiles.await_args.args[0],keys[:4])

    async def test_sparse_cache_reads_next_chunk_without_overfetch(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=4000)
            y,x=point_tile((47.95,56.36))
            keys=[(y,x+i) for i in range(32)]
            present=set(keys[2:])
            c.pbf_provider=SimpleNamespace(coverage_mask=lambda boxes:[False]*len(boxes))
            async def read(ks):
                return {k:{**fixtures.record(k,when=time.time()),'source':'pbf'} for k in ks if k in present}
            c.read_tiles=AsyncMock(side_effect=read)
            chosen={}
            self.assertEqual(await c.local_batch(chosen,keys,4000,4),4)
            self.assertEqual(list(chosen),keys[2:6])
            self.assertEqual([len(call.args[0]) for call in c.read_tiles.await_args_list],[4,2])

    async def test_area_rejected_before_disk_read(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,limit=4000)
            k=point_tile((47.95,56.36))
            c.pbf_provider=SimpleNamespace()
            c.read_tiles=AsyncMock()
            self.assertEqual(await c.local_batch({},[k],bbox_area(tile_bbox(k))/2,4),0)
            c.read_tiles.assert_not_awaited()
