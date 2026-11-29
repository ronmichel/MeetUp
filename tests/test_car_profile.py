"""Mixed-profile, XYZ and traffic-preparation regressions."""
import asyncio
import json
import math
import random
import tempfile
import time
import types
import unittest
from pathlib import Path
from unittest.mock import AsyncMock, patch

import test_tiles as fixtures
from tile_test.driving import (CAR_CAP_KMH, CONNECTOR_KMH, driving_profile,
    walking_profile, solve_profiles, speed_kmh, car_allowed, directions, stop_allowed)
from tile_test.routing import distance, from_osm, interpolate, SnapError
from tile_test.search import point_tile, TileCoverage, cell_sides
from tile_test.tile_grid import xyz, xyz_bbox, pixel_to_latlon, OSM_ZOOM
from tile_test.tiles import tile_bbox, merge_records, validate_raw
from tile_test.graph_bounds import OpenNodeIndex
from tile_test.bounds import geometric_lower_seconds
from test_proximity import BASE

def east(p, metres):
    return p[0], p[1]+math.degrees(metres/(6371008.8*math.cos(math.radians(p[0]))))


def raw(points, ways, restrictions=()):
    return {'elements': [dict(type='node', id=i+1, lat=p[0], lon=p[1]) for i,p in enumerate(points)] +
            [dict(type='way',id=100+i,nodes=list(nodes),tags={'highway':'residential',**tags}) for i,(nodes,tags) in enumerate(ways)] + list(restrictions)}


def profiles(data):
    return {'car':driving_profile(data),'walking':walking_profile(from_osm(data))}


def restriction(from_way,to_way,via,kind='no_left_turn'):
    return {'type':'relation','id':10000,'tags':{'type':'restriction','restriction':kind},
            'members':[{'type':'way','ref':from_way,'role':'from'}, {'type':'way','ref':to_way,'role':'to'}, {'type':'node','ref':via,'role':'via'}]}


class GridTests(unittest.TestCase):
    def test_xyz_roundtrip_exact_alignment(self):
        for p in [(48.,11.),(-33.,151.),(0.,0.),(84.,170.)]:
            z,x,y=xyz(p)
            self.assertEqual(z,OSM_ZOOM)
            self.assertEqual(point_tile(p),(y,x))
            b=xyz_bbox(z,x,y)
            self.assertEqual(b,tile_bbox((y,x)))
            self.assertTrue(b[0]<=p[0]<=b[2] and b[1]<=p[1]<=b[3])
            self.assertEqual(xyz(pixel_to_latlon(z,x,y,2048,2048)),(z,x,y))
            self.assertEqual(xyz_bbox(z+1,2*x,2*y)[1],b[1])
            self.assertEqual(xyz_bbox(z+1,2*x+1,2*y+1)[3],b[3])
            self.assertEqual(xyz_bbox(z+1,2*x,2*y)[2],b[2])
            self.assertEqual(xyz_bbox(z+1,2*x+1,2*y+1)[0],b[0])
    def test_frontier_neighbors_are_exact_xyz(self):
        y,x=point_tile(BASE)
        s,w,n,e=tile_bbox((y,x))
        self.assertEqual({side.neighbor for side in cell_sides((y,x))},
                         {(y+dy,x+dx) for dy in (-1,0,1) for dx in (-1,0,1) if dy or dx})
        self.assertEqual(tile_bbox((y-1,x))[0],n)
        self.assertEqual(tile_bbox((y+1,x))[2],s)
        self.assertEqual(tile_bbox((y,x-1))[3],w)
        self.assertEqual(tile_bbox((y,x+1))[1],e)
    def test_new_cache_namespace(self):
        with tempfile.TemporaryDirectory() as td:
            from hashlib import sha256
            d=fixtures.TileDisk(td,'endpoint')
            old=Path(td)/sha256(b'endpoint').hexdigest()[:24]
            self.assertNotEqual(d.root,old)
            self.assertTrue(d.root.name.startswith('xyz13-'))
    def test_outward_rounding_and_restriction_query(self):
        mod=fixtures.get_coordinator(); b=tile_bbox(point_tile(BASE)); q=mod.query_for(b)
        coords=q.split('way["highway"](')[1].split(')')[0]
        s,w,n,e=map(float,coords.split(','))
        self.assertTrue(s<=b[0] and w<=b[1] and n>=b[2] and e>=b[3])
        self.assertIn('rel(bw.ways)["type"~"^restriction(:motorcar|:motor_vehicle|:vehicle)?$"]',q)
        self.assertIn('node.nodes["motor_vehicle"]',q)
        validate_raw(raw([BASE,east(BASE,100)],[((1,2),{})], [restriction(100,100,2,'no_u_turn')]))


class CarRoutingTests(unittest.TestCase):
    def test_speed_access_and_oneways(self):
        self.assertEqual(speed_kmh({'highway':'residential'},'forward'),30)
        self.assertAlmostEqual(speed_kmh({'highway':'primary','maxspeed':'50 mph'},'forward'),80.4672)
        self.assertEqual(speed_kmh({'highway':'motorway','maxspeed':'200'},'forward'),CAR_CAP_KMH)
        self.assertEqual(speed_kmh({'highway':'residential','maxspeed':'30','maxspeed:backward':'20'},'backward'),20)
        self.assertEqual(directions({'highway':'motorway'}),(True,False))
        self.assertEqual(directions({'highway':'residential','oneway':'-1'}),(False,True))
        self.assertFalse(car_allowed({'highway':'footway'}))
        self.assertFalse(car_allowed({'highway':'service','motor_vehicle':'private'}))
        self.assertTrue(car_allowed({'highway':'service','access':'private','motorcar':'yes'}))
        self.assertFalse(car_allowed({'highway':'residential','access:conditional':'no @ (Mo-Fr)'}))
        self.assertFalse(stop_allowed({'highway':'motorway'}))
    def test_continuous_asymmetric_minimax_two_cars(self):
        pts=[BASE,east(BASE,1000)]
        p=profiles(raw(pts,[((1,2),{'maxspeed:forward':'60','maxspeed:backward':'30'})]))
        r,_=solve_profiles(p,pts,['car','car'],[CAR_CAP_KMH/3.6]*2,100)
        length=distance(*pts); expected=length/(60/3.6+30/3.6)
        self.assertAlmostEqual(r['travel_seconds'],expected,places=6)
        self.assertAlmostEqual(distance(pts[0],(r['latitude'],r['longitude'])),length*2/3,places=5)
        self.assertEqual(r['route_paths'][0][0][:2],(0,True))
        self.assertEqual(r['route_paths'][1][0][:2],(0,False))
        self.assertAlmostEqual(r['route_paths'][0][0][3],2/3)
    def test_mixed_walk_car_and_interior_start(self):
        ends=[BASE,east(BASE,1000)]; data=raw(ends,[((1,2),{'maxspeed':'36'})]); p=profiles(data)
        pts=[interpolate(*ends,.1),interpolate(*ends,.9)]
        r,_=solve_profiles(p,pts,['car','walking'],[CAR_CAP_KMH/3.6,1.],100)
        span=distance(*pts)
        self.assertAlmostEqual(r['travel_seconds'],span/11,places=5)
        self.assertAlmostEqual(r['individual_m'][0],span*10/11,places=4)
        self.assertAlmostEqual(r['individual_m'][1],span/11,places=4)
        self.assertAlmostEqual(sum(r['individual_m']),span,places=4)
    def test_fixed_target_and_partial_edges(self):
        ends=[BASE,east(BASE,1000)]; p=profiles(raw(ends,[((1,2),{'maxspeed':'36','oneway':'yes'})]))
        pts=[interpolate(*ends,.2),interpolate(*ends,.7)]
        r,_=solve_profiles(p,pts,['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
        self.assertAlmostEqual(r['travel_seconds'],distance(*pts)/10,places=5)
        self.assertEqual((r['latitude'],r['longitude']),pts[1])
        self.assertEqual(r['individual_seconds'][1],0.)
        self.assertAlmostEqual(r['route_paths'][0][0][2],.2,places=5)
        self.assertAlmostEqual(r['route_paths'][0][0][3],.7,places=5)
        reverse,_=solve_profiles(p,pts[::-1],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
        self.assertIsNone(reverse)
    def test_fixed_target_mixed_profiles_have_distinct_snaps(self):
        pts=[BASE,east(BASE,100),east(BASE,200)]
        # Stationary anchor at endpoint of road, one car and one pedestrian.
        p=profiles(raw(pts,[((1,2),{'maxspeed':'36'}),((2,3),{'maxspeed':'36'})]))
        r,_=solve_profiles(p,pts,['car','walking','stationary'],[CAR_CAP_KMH/3.6,1.,0.],100)
        self.assertAlmostEqual(r['individual_seconds'][0],distance(pts[0],pts[1])/10+distance(pts[1],pts[2])/10,places=5)
        self.assertAlmostEqual(r['individual_seconds'][1],distance(pts[1],pts[2]),places=5)
    def test_motorway_not_a_meeting_candidate(self):
        pts=[BASE,east(BASE,1000),east(BASE,1100)]
        p=profiles(raw(pts,[((1,2),{'highway':'motorway','oneway':'no'}),((2,3),{})]))
        r,_=solve_profiles(p,pts[:2],['car','car'],[CAR_CAP_KMH/3.6]*2,100)
        self.assertAlmostEqual(distance(pts[1],(r['latitude'],r['longitude'])),0,places=5)
        self.assertAlmostEqual(r['travel_seconds'],distance(pts[0],pts[1])/(120/3.6),places=5)
    def test_turn_restriction_forces_detour(self):
        pts=[BASE,east(BASE,100),east(BASE,200),(BASE[0]+.002,BASE[1]+.001)]
        ways=[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4),{'oneway':'yes'}),((4,3),{'oneway':'yes'})]
        p=profiles(raw(pts,ways,[restriction(100,101,2)]))
        r,_=solve_profiles(p,[pts[0],pts[2]],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
        expected=sum(distance(pts[a-1],pts[b-1])/(30/3.6) for a,b in ((1,2),(2,4),(4,3)))
        self.assertAlmostEqual(r['travel_seconds'],expected,places=5)
        self.assertEqual([s[0] for s in r['route_paths'][0]],[0,2,3])
    def test_only_turn_and_no_u_turn(self):
        pts=[BASE,east(BASE,100),east(BASE,200),(BASE[0]+.002,BASE[1]+.001)]
        ways=[((1,2),{'oneway':'yes'}),((2,3),{'oneway':'yes'}),((2,4),{'oneway':'yes'}),((4,3),{'oneway':'yes'})]
        p=profiles(raw(pts,ways,[restriction(100,102,2,'only_right_turn')]))
        r,_=solve_profiles(p,[pts[0],pts[2]],['car','stationary'],[CAR_CAP_KMH/3.6,0.],100)
        self.assertEqual([s[0] for s in r['route_paths'][0]],[0,2,3])
    def test_via_way_restrictions_conservatively_excluded(self):
        pts=[BASE,east(BASE,100),east(BASE,200),east(BASE,300)]
        rel=restriction(100,102,2); rel['members'][1:2]=[{'type':'way','ref':101,'role':'via'},rel['members'][1]]
        rel['members']=[m for m in rel['members'] if not (m['type']=='node' and m['role']=='via')]
        p=driving_profile(raw(pts,[((1,2),{}),((2,3),{}),((3,4),{})],[rel]))
        self.assertEqual(p.unsupported,1)
        self.assertNotIn(101,{a.way for a in p.arcs})
    def test_closed_barrier_and_private_road(self):
        pts=[BASE,east(BASE,100),east(BASE,200),east(BASE,300)]
        d=raw(pts,[((1,2,3),{}),((3,4),{'access':'private'})]);d['elements'][1]['tags']={'barrier':'bollard'}
        self.assertFalse(driving_profile(d).graph.edges)
    def test_car_graph_bound_with_shared_segment(self):
        k=point_tile(BASE); s,w,n,e=tile_bbox(k); p0=((s+n)/2,(w+e)/2)
        pts=[p0,east(p0,100),east(p0,200)]
        p=profiles(raw(pts,[((1,2),{}),((2,3),{})])); coverage=TileCoverage(frozenset({k})); speeds=[CAR_CAP_KMH/3.6,1.]
        idx=OpenNodeIndex.build(p['car'].graph,coverage); candidates=coverage.candidates([pts[0],pts[2]],speeds)
        r,b=solve_profiles(p,[pts[0],pts[2]],['car','walking'],speeds,100,index=idx,coverage=coverage,candidates=candidates)
        self.assertEqual(b['lower_seconds'],math.inf)
        self.assertTrue(coverage.certificate([pts[0],pts[2]],r,candidates,speeds=speeds,graph_bounds=b)['checked'])


class MixedCoordinatorTests(unittest.IsolatedAsyncioTestCase):
    async def test_car_switch_overrides_zero_and_walk_speed(self):
        # Centered within one XYZ cell. Three physical sources, no grouping.
        k=point_tile(BASE); s,w,n,e=tile_bbox(k); p0=((s+n)/2,(w+e)/2)
        pts=[p0,east(p0,200),east(p0,400)]
        d=raw(pts,[((1,2),{'maxspeed':'36'}),((2,3),{'maxspeed':'36'})])
        with tempfile.TemporaryDirectory() as td:
            c,mod=fixtures.CoordinatorTests().make(td,d)
            c.settings.update(interval=20,movement=5,speed_1=1,speed_2=5,speed_3=12)
            c.trackers=['a','b','c']; c.car_modes=[True,False,False];c.gps_accuracy=[4]*3
            c.positions=lambda:pts; c.last_points=None;c.last_accuracy=None;c.last_compute=None
            c.load_cache=AsyncMock(); c.detail=lambda *a:None
            out=await c._calculate()
            self.assertTrue(out['within_tolerance']); self.assertEqual(out['travel_modes'],['car','walking','walking'])
            self.assertEqual(out['stationary_persons'],[]);self.assertEqual(out['speeds_kmh'][0],CAR_CAP_KMH)
            self.assertEqual(out['uncertainty_status'],'estimated')
            self.assertEqual(out['uncertainty_method'],'gps_mixed_static_scenarios')
            self.assertAlmostEqual(max(out['individual_seconds']),out['travel_seconds'])
            previous=out['individual_seconds'][0]; c.settings['speed_1']=12
            c.last_points=None
            out2=await c._calculate()
            self.assertAlmostEqual(out2['individual_seconds'][0],previous)
            self.assertEqual(len(c.calls),1)
            c.stationary_modes=[False]*3; c._explicit_modes=set(); c._mode_listeners=set(); c._mode_started=False; c._mode_generation=0
            c.set_mode(0,'car',False)
            self.assertFalse(c.car_modes[0])
            self.assertEqual(c.model_speeds()[0],12)
    async def test_mixed_nearby_people_not_grouped(self):
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.trackers=['a','b','c'];c.car_modes=[True,False,False]
            pts=[BASE,east(BASE,2),east(BASE,100)]
            _,groups=c.make_groups(pts,[4]*3,c.model_speeds())
            self.assertEqual(groups.members,((0,),(1,),(2,)))
    def test_car_only_conflicts_detected(self):
        k=point_tile(BASE); y,x=k; pts=[BASE,east(BASE,100)]
        a=raw(pts,[((1,2),{'maxspeed':'30'})]);b=raw(pts,[((1,2),{'maxspeed':'50'})])
        records={k:fixtures.record(k,a['elements']), (y,x+1):fixtures.record((y,x+1),b['elements'])}
        data=merge_records(records,tile_bbox(k),'endpoint')
        self.assertEqual(data['tile_conflicts'],0);self.assertEqual(data['tile_car_conflicts'],1)




class IndependentReferenceTests(unittest.TestCase):
    def test_random_directed_mixed_reference_and_paths(self):
        rng=random.Random(2961)
        cap=CAR_CAP_KMH/3.6
        improved=0
        for run in range(160):
            size=rng.randrange(5,9)
            pts=[(BASE[0]+rng.uniform(-.004,.004),BASE[1]+rng.uniform(-.004,.004)) for _ in range(size)]
            ways=[]
            for u in range(size):
                for v in range(u+1,size):
                    if v==u+1 or rng.random()<.32:
                        ways.append(((u+1,v+1),{'oneway':rng.choice(['no','yes','-1']),
                                    'maxspeed:forward':str(rng.choice([15,30,50,80])),
                                    'maxspeed:backward':str(rng.choice([20,40,60,100]))}))
            p=profiles(raw(pts,ways)); count=rng.randrange(2,min(4,size)+1)
            starts=rng.sample(range(size),count)
            modes=['car']+[rng.choice(['car','walking']) for _ in range(count-1)]
            speeds=[cap if m=='car' else rng.uniform(.5,3) for m in modes]
            # Independent all-pairs Floyd-Warshall; no use of the mixed heap.
            ds=[]; all_arcs=[]
            for source,m,s in zip(starts,modes,speeds):
                graph=p[m]; matrix=[[math.inf]*size for _ in range(size)]
                for u in range(size): matrix[u][u]=0.
                arcs={}
                for a in graph.arcs:
                    w=a.base_time_s if m=='car' else a.length/s
                    matrix[a.u-1][a.v-1]=min(matrix[a.u-1][a.v-1],w)
                    arcs.setdefault(tuple(sorted((a.u,a.v))),[]).append((a.u,a.v,w))
                for k in range(size):
                    for u in range(size):
                        for v in range(size): matrix[u][v]=min(matrix[u][v],matrix[u][k]+matrix[k][v])
                ds.append(matrix[source]); all_arcs.append(arcs)
            expected=min(max(d[u] for d in ds) for u in range(size))
            vertex_expected=expected
            for u,v in set.intersection(*(set(a) for a in all_arcs)):
                lines=[]
                for d,arcs in zip(ds,all_arcs):
                    lines.append([(d[a-1] if a==u else d[a-1]+w,w if a==u else -w)
                                  for a,b,w in arcs[u,v] if math.isfinite(d[a-1])])
                if not all(lines): continue
                # All changes in the piecewise-linear envelopes occur at
                # pairwise crossings. Evaluate each including the endpoints.
                flat=[line for source_lines in lines for line in source_lines]
                xs=[0.,1.]
                for a,m in flat:
                    for b,n in flat:
                        if m!=n and 0<(b-a)/(m-n)<1: xs.append((b-a)/(m-n))
                expected=min(expected,min(max(min(a+m*x for a,m in li) for li in lines) for x in xs))
            solved,_=solve_profiles(p,[pts[i] for i in starts],modes,speeds,100)
            if math.isinf(expected): self.assertIsNone(solved); continue
            self.assertIsNotNone(solved,run)
            self.assertAlmostEqual(solved['travel_seconds'],expected,places=5,msg=f'case {run}')
            if expected<vertex_expected-1e-5: improved+=1
            for i,path in enumerate(solved['route_paths']):
                costs={(a.edge,a.forward):a.base_time_s if modes[i]=='car' else a.length/speeds[i] for a in p[modes[i]].arcs}
                self.assertAlmostEqual(sum(costs[j,f]*abs(b-a) for j,f,a,b in path)+solved['snap_m'][i]/(CONNECTOR_KMH/3.6 if modes[i]=='car' else speeds[i]),solved['individual_seconds'][i],places=5)
            # Stationary target on a physical vertex; compare exact individual
            # routes to the same all-pairs reference rows.
            anchor=starts[-1]; fixed_modes=[*modes[:-1],'stationary']; fixed_speeds=[*speeds[:-1],0.]
            fixed,_=solve_profiles(p,[pts[i] for i in starts],fixed_modes,fixed_speeds,100)
            target_times=[d[anchor] for d in ds[:-1]]
            if any(math.isinf(t) for t in target_times): self.assertIsNone(fixed)
            else:
                self.assertIsNotNone(fixed)
                self.assertAlmostEqual(fixed['travel_seconds'],max(target_times),places=5)
        self.assertGreater(improved,10)

    def test_optional_cost_snapshot_and_closed_direction(self):
        pts=[BASE,east(BASE,300)]
        p=profiles(raw(pts,[((1,2),{'maxspeed':'36'})]))
        speeds=[CAR_CAP_KMH/3.6]*2
        original,_=solve_profiles(p,pts,['car','car'],speeds,100)
        base=next(a.base_time_s for a in p['car'].arcs if a.forward)
        slow,_=solve_profiles(p,pts,['car','car'],speeds,100,car_times={(0,True):base*2})
        self.assertGreater(slow['travel_seconds'],original['travel_seconds'])
        self.assertAlmostEqual(slow['travel_seconds'],base*2/3,places=5)
        closed,_=solve_profiles(p,pts,['car','car'],speeds,100,car_times={(0,True):math.inf})
        self.assertAlmostEqual(closed['travel_seconds'],base,places=5)
        again,_=solve_profiles(p,pts,['car','car'],speeds,100)
        self.assertEqual(original,again)
        with self.assertRaises(ValueError): solve_profiles(p,pts,['car','car'],speeds,100,car_times={(0,True):.1})

    def test_path_tiles_and_spherical_crossings(self):
        from tile_test.tile_grid import segment_xyz_tiles
        rng=random.Random(19)
        for _ in range(120):
            a=(rng.uniform(-75,75),rng.uniform(-170,170)); b=(a[0]+rng.uniform(-.1,.1),a[1]+rng.uniform(-.1,.1))
            z=rng.randrange(12,16); found=segment_xyz_tiles(a,b,z)
            self.assertEqual(found,segment_xyz_tiles(b,a,z))
            for i in range(201): self.assertIn(xyz(interpolate(a,b,i/200),z),found)
        k=point_tile(BASE);s,w,n,e=tile_bbox(k)
        a=((s+n)/2,w+.2*(e-w));b=((s+n)/2,e+.8*(e-w))
        p=profiles(raw([a,b],[((1,2),{})]));
        self.assertEqual(len(p['car'].path_tiles([(0,True,0.,.2)],OSM_ZOOM)),1)
        self.assertEqual(len(p['car'].path_tiles([(0,True,0.,1.)],OSM_ZOOM)),2)
        # Segment on an exact meridian seam includes both sides.
        seam=segment_xyz_tiles((s+.1*(n-s),e),(s+.9*(n-s),e),OSM_ZOOM)
        self.assertEqual({(z,x,y) for z,x,y in seam},{(OSM_ZOOM,k[1],k[0]),(OSM_ZOOM,k[1]+1,k[0])})


class NativeSwitchTests(unittest.IsolatedAsyncioTestCase):
    async def test_switch_platform_identity_restore_and_control(self):
        import importlib,sys
        from test_second_audit import load_ui
        _,sensor,_=load_ui()
        entity=types.ModuleType('tile_test.entity');entity.MeetingEntity=sensor.MeetingEntity
        sw=types.ModuleType('homeassistant.components.switch');sw.SwitchEntity=type('SwitchEntity',(),{})
        restore=types.ModuleType('homeassistant.helpers.restore_state');restore.RestoreEntity=type('RestoreEntity',(),{});restore.ExtraStoredData=type('ExtraStoredData',(),{})
        with patch.dict(sys.modules,{'homeassistant.components.switch':sw,'homeassistant.helpers.restore_state':restore,'tile_test.entity':entity,'tile_test.sensor':sensor}):
            mod=importlib.import_module('tile_test.switch')
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td)
            c.hass.states={k:types.SimpleNamespace(attributes={'friendly_name':k}) for k in ('person.a','person.b')};c.settings['person_count']=2;c.trackers=['person.a','person.b']
            c.car_modes=[False]*2;c.stationary_modes=[False]*2;c.data={'status':'waiting_for_gps'}
            c._mode_listeners=set();c._explicit_modes=set();c._restored_modes={};c._mode_defaults=(False,False);c._mode_started=False; c._mode_generation=0
            entry=types.SimpleNamespace(entry_id='e',title='MeetUp',runtime_data=c)
            entities=[];await mod.async_setup_entry(None,entry,entities.extend)
            self.assertEqual(len(entities),8);self.assertEqual(entities[0]._attr_unique_id,'e_car_mode_1')
            a,b,traffic,mixed,other,_,_,_=entities
            self.assertTrue(a.available);self.assertFalse(a.is_on)
            writes=[]
            for i,item in enumerate(entities):
                item.entity_id=f'switch.test_{i}'
                item.async_write_ha_state=lambda item=item:writes.append((item._attr_unique_id,item.is_on))
                item.async_on_remove=lambda fn:None
                item.async_get_last_state=AsyncMock(return_value=None)
                item.async_get_last_extra_data=AsyncMock(return_value=None)
            a.async_get_last_state=AsyncMock(return_value=types.SimpleNamespace(state='on'))
            base=mod.MeetingEntity.__mro__[1]
            with patch.object(mod.MeetingEntity,'async_added_to_hass',new=AsyncMock()), patch.object(base,'_handle_coordinator_update',lambda item:item.async_write_ha_state(),create=True):
                for item in entities: await item.async_added_to_hass()
                self.assertTrue(a.is_on); self.assertFalse(b.is_on);self.assertTrue(traffic.available)
                await traffic.async_turn_on();self.assertTrue(traffic.is_on)
                self.assertTrue(mixed.available);self.assertFalse(mixed.is_on)
                await mixed.async_turn_on();self.assertTrue(mixed.is_on)
                self.assertEqual(mixed.extra_restore_state_data.as_dict(),{'preference':True})
                writes.clear(); await b.async_turn_on()
                self.assertEqual(set(writes),{('e_car_mode_1',False),('e_stationary_mode_1',True),('e_traffic_mode_1',False),('e_mixed_routing_mode_1',False)})
                self.assertTrue(b.is_on);self.assertFalse(a.is_on);self.assertFalse(traffic.available)
                writes.clear(); await b.async_turn_on();self.assertEqual(writes,[])
                await a.async_turn_on();self.assertTrue(a.is_on);self.assertFalse(b.is_on);self.assertTrue(mixed.is_on)
                await a.async_turn_off();self.assertFalse(a.is_on);self.assertFalse(b.is_on);self.assertFalse(mixed.available)
                self.assertEqual(mixed.extra_restore_state_data.as_dict(),{'preference':True})
                self.assertFalse(other.is_on)



if __name__=='__main__': unittest.main()
