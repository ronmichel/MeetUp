"""Cross-profile access and geometric connector safety regressions."""
import unittest
import math
import test_tiles
from tile_test.routing import from_osm, nearest, radius_snaps, snap, solve, SnapError, walk_allowed
from tile_test.driving import driving_profile, walking_profile, solve_profiles, CAR_CAP_KMH, directions, choices
from tile_test.tiles import merge_records, tile_bbox
from tile_test.search import point_tile
from test_car_profile import raw, profiles, restriction
from test_tiles import record, get_coordinator

# Roughly 11 metres per 0.0001 degrees at the equator.
class ConnectorSafetyTests(unittest.TestCase):
    def test_motorroad_foot_yes_and_motorway_link(self):
        for tags in ({'highway':'residential','motorroad':'yes','foot':'yes'},
                     {'highway':'motorway','foot':'yes'}, {'highway':'motorway_link','foot':'yes'}):
            self.assertFalse(walk_allowed(tags))
        self.assertTrue(walk_allowed({'highway':'trunk','foot':'yes'}))
    def test_ordinary_oneway_and_foot_directions(self):
        for tag in ('yes','-1'):
            p=profiles(raw([(0.,0.),(0.,.001)],[((1,2),{'oneway':tag})]))
            self.assertEqual(len(p['walking'].arcs),2)
            self.assertEqual(len(p['car'].arcs),1)
        p=profiles(raw([(0.,0.),(0.,.001)],[((1,2),{'oneway:foot':'-1'})]))
        self.assertEqual(len(p['walking'].arcs),1)
        self.assertFalse(p['walking'].arcs[0].forward)
        self.assertEqual(len(p['car'].arcs),2)
    def test_car_snaps_only_to_car_road(self):
        pts=[(0.,0.),(0.,.002),(.0002,0.),(.0002,.002),(.0001,0.),(.0001,.002)]
        data=raw(pts,[((1,2),{'highway':'footway'}),((3,4),{}),((5,6),{'motor_vehicle':'private'})]);p=profiles(data)
        point=(0.,.001)
        s=choices(p['car'],point,100)[0]; e=p['car'].graph.edges[s[0]]
        self.assertEqual({e.u,e.v},{3,4});self.assertGreater(s[2],20.)
        self.assertLess(nearest(p['walking'].graph,point)[2],.001)
        self.assertEqual({a.way for a in p['car'].arcs},{101})
    def test_motorway_crossing_rejected_and_same_side_fallback(self):
        pts=[(-.001,0.),(.001,0.),(-.001,.0001),(.001,.0001),(-.001,-.0004),(.001,-.0004)]
        d=raw(pts,[((1,2),{'highway':'motorway'}),((3,4),{'highway':'footway'}),((5,6),{'highway':'footway'})]);g=from_osm(d)
        p=(0.,-.00005)
        c=nearest(g,p,max_distance=100);e=g.edges[c[0]]
        self.assertEqual({e.u,e.v},{5,6});self.assertGreater(c[2],30)
        self.assertTrue(all({g.edges[j].u,g.edges[j].v}=={5,6} for j,t,o in radius_snaps(g,p,100,directed_endpoints=True)))
        # Explicit caller-supplied snap must not bypass the same guard.
        j=next(i for i,e in enumerate(g.edges) if {e.u,e.v}=={3,4})
        with self.assertRaises(SnapError): snap(g,[p],100,choices=[(j,.5,16.7)])
        with self.assertRaises(ValueError): nearest(g,p,max_distance=20)
    def test_car_can_snap_onto_own_motorway_not_across_median(self):
        pts=[(-.001,0.),(.001,0.),(-.001,.0001),(.001,.0001)]
        d=raw(pts,[((1,2),{'highway':'motorway'}),((3,4),{'highway':'motorway','oneway':'-1'})]);g=driving_profile(d).graph
        p=(0.,-.00002)
        c=nearest(g,p,max_distance=100);e=g.edges[c[0]]
        self.assertEqual({e.u,e.v},{1,2})
        self.assertEqual(len(radius_snaps(g,p,100)),1)
    def test_known_bridge_is_routable_not_air_connector(self):
        pts=[(-.001,0.),(.001,0.),(0.,-.001),(0.,.001)]
        g=from_osm(raw(pts,[((1,2),{'highway':'motorway'}),((3,4),{'highway':'footway','bridge':'yes','layer':'1'})]))
        out=solve(g,[pts[2],pts[3]],speeds=[1.,1.]); self.assertIsNotNone(out)
        self.assertGreater(out['travel_seconds'],100.)
    def test_non_highway_fence_blocks_car_and_walker(self):
        pts=[(-.001,0.),(.001,0.),(-.001,.0001),(.001,.0001)]
        d=raw(pts,[((1,2),{'highway':'','barrier':'fence'}),((3,4),{})]);p=profiles(d)
        for mode in ('car','walking'):
            g=p[mode].graph
            with self.assertRaises(ValueError): nearest(g,(0.,-.00005),max_distance=100)
            self.assertFalse(radius_snaps(g,(0.,-.00005),100))
            self.assertEqual(len(g.edges),1)
    def test_fixed_target_connector_cannot_cross_fence(self):
        pts=[(-.001,0.),(.001,0.),(-.001,.0001),(.001,.0001)]
        p=profiles(raw(pts,[((1,2),{'highway':'','barrier':'wall'}),((3,4),{})]))
        with self.assertRaises(SnapError) as err:
            solve_profiles(p,[pts[2],(0.,-.00005)],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
        self.assertEqual(err.exception.index,1)
    def test_locked_gate_neither_profile_can_override(self):
        pts=[(0.,-.001),(0.,0.),(0.,.001)]
        d=raw(pts,[((1,2,3),{})]);d['elements'][1]['tags']={'barrier':'gate','locked':'yes','foot':'yes','motorcar':'yes'}
        p=profiles(d)
        self.assertFalse(p['car'].arcs)
        self.assertIsNone(solve(p['walking'].graph,[pts[0],pts[2]],speeds=[1.,1.]))
        # Cannot snap to the opposite approach of a split terminal.
        g=p['walking'].graph; point=(0.,-.0001)
        opts=radius_snaps(g,point,50)
        self.assertTrue(opts)
        self.assertTrue(all(1 in (g.edges[j].u,g.edges[j].v) for j,_,_ in opts))
    def test_conditional_and_reversible_access_conservative(self):
        self.assertFalse(walk_allowed({'highway':'path','foot:conditional':'no @ (sunset-sunrise)'}))
        g=from_osm(raw([(0.,0.),(0.,.001)],[((1,2),{'oneway:foot':'reversible'})]))
        self.assertFalse(g.edges)
        self.assertEqual(directions({'highway':'motorway_link'}),(True,False))
        self.assertEqual(directions({'highway':'motorway_link','oneway':'no'}),(True,True))
        self.assertEqual(directions({'highway':'residential','oneway':'yes','oneway:vehicle':'no'}),(True,True))
    def test_obstacle_conflicts_and_query(self):
        k=point_tile((48.,11.));other=(k[0],k[1]+1)
        pts=[(48.,11.),(48.001,11.)]
        d=raw(pts,[((1,2),{'highway':'','barrier':'fence'})])
        newer=raw(pts,[((1,2),{'highway':'','barrier':'hedge'})]);newer['elements'][1]['lon']+=.001
        merged=merge_records({k:record(k,d['elements']),other:record(other,newer['elements'],when=2000)},tile_bbox(k),'endpoint')
        self.assertEqual(merged['tile_conflicts'],1);self.assertEqual(merged['tile_car_conflicts'],1)
        d['elements'].pop(1)
        merged=merge_records({k:record(k,d['elements'])},tile_bbox(k),'endpoint')
        self.assertEqual(merged['tile_missing_refs'],1)
        self.assertEqual(merged['tile_car_missing_refs'],1)
        q=get_coordinator().query_for(tile_bbox(k));self.assertIn('way["barrier"]',q);self.assertIn('node["barrier"]',q)

    def test_blocked_projection_can_use_safe_endpoint(self):
        pts=[(-.0001,0.),(.0001,0.),(-.001,.0001),(.001,.0001)]
        g=from_osm(raw(pts,[((1,2),{'highway':'','barrier':'fence'}),((3,4),{'highway':'footway'})]))
        p=(0.,-.0001)
        j,f,d=nearest(g,p,max_distance=150)
        self.assertIn(f,(0.,1.)); self.assertGreater(d,100.)
        self.assertEqual({x[1] for x in radius_snaps(g,p,150)},{0.,1.})
        with self.assertRaises(ValueError): nearest(g,p,max_distance=100)

    def test_optional_old_meeting_point_cannot_break_new_route(self):
        pts=[(-.001,0.),(.001,0.),(-.001,.0001),(.001,.0001)]
        g=from_osm(raw(pts,[((1,2),{'highway':'motorway'}),((3,4),{'highway':'footway'})]))
        out=solve(g,[pts[2],pts[3]],speeds=[1.,1.],preferred=(0.,-.0001))
        self.assertIsNotNone(out)
        self.assertNotIn('preferred',out)

    def test_access_priority_and_unknown_car_access(self):
        from tile_test.driving import car_allowed
        from tile_test.routing import foot_directions
        self.assertEqual(foot_directions({'highway':'path','foot':'no','foot:forward':'yes'}),(True,False))
        self.assertFalse(car_allowed({'highway':'residential','access':'unknown'}))
        self.assertFalse(car_allowed({'highway':'service','service':'driveway'}))
        self.assertTrue(car_allowed({'highway':'service','service':'driveway','motorcar':'yes'}))

    def test_standalone_obstacle_node_changes_are_conflicts(self):
        k=point_tile((48.,11.));other=(k[0],k[1]+1)
        node={'type':'node','id':1,'lat':48.,'lon':11.,'tags':{'barrier':'gate','locked':'yes'}}
        changed={**node,'tags':{'barrier':'gate','foot':'yes','motorcar':'yes'}}
        merged=merge_records({k:record(k,[node]),other:record(other,[changed],when=2000)},tile_bbox(k),'endpoint')
        self.assertEqual(merged['tile_conflicts'],1)
        self.assertEqual(merged['tile_car_conflicts'],1)

    def test_vehicle_specific_turn_relation(self):
        pts=[(0.,0.),(0.,.001),(0.,.002),(.002,.001)]
        rel=restriction(100,101,2);rel['tags']['type']='restriction:motorcar';rel['tags']['restriction:motorcar']='no_left_turn';del rel['tags']['restriction']
        p=profiles(raw(pts,[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4),{'oneway':'yes'}),((4,3),{'oneway':'yes'})],[rel]))
        out,_=solve_profiles(p,[pts[0],pts[2]],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
        self.assertEqual([a[0] for a in out['route_paths'][0]],[0,2,3])


class ConnectorCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    async def test_blocked_snap_exhausts_local_radius_without_download(self):
        import tempfile,time
        # All starts and their 100 m radii are deep inside one downloaded tile.
        k=point_tile((48.,11.));s,w,n,e=tile_bbox(k);lat,lon=(s+n)/2,(w+e)/2
        pts=[(lat-.003,lon),(lat+.003,lon),(lat-.002,lon+.0001),(lat+.002,lon+.0001)]
        data=raw(pts,[((1,2),{'highway':'motorway'}),((3,4),{'highway':'residential'})])
        sources=[(lat,lon-.00005),pts[2],pts[3]]
        with tempfile.TemporaryDirectory() as td:
            c,mod=test_tiles.CoordinatorTests().make(td,data,limit=1000)
            c.tile_disk.write(k,record(k,data['elements'],when=time.time()))
            result,checked,reason=await c.search_tiles(sources)
            self.assertIsNone(result);self.assertFalse(checked)
            self.assertTrue(c.tile_progress['search_exhausted']);self.assertEqual(c.calls,[])
            self.assertEqual(c.tile_progress['snap_failed_sources'],[1])
            self.assertIn('mapped obstacles',c.tile_progress['snap_failure_reason'])
            self.assertIn('mapped obstacles',reason)

if __name__=='__main__': unittest.main()
