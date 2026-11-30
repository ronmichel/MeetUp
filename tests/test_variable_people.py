"""2–4 physical people, general grouping, routing certificates and HA contracts."""
import importlib
import itertools
import json
import math
import random
import tempfile
import sys
import types
import unittest
from datetime import datetime, timezone, timedelta
from pathlib import Path
from unittest.mock import patch, AsyncMock

import test_tiles as fixtures
import test_proximity as proximity
from test_proximity import BASE, east
from test_travel_time import graph, reference
from test_stationary import reference_fixed
from test_second_audit import load_ui
from osm_fixtures import coverage_for_bbox
from tile_test import routing, uncertainty
from tile_test.bounds import geometric_lower_m, geometric_lower_seconds, select_time_result
from tile_test.const import entry_settings, configured_speeds, configured_trackers
from tile_test.proximity import group_positions, anchor_groups, partitions, local_result
from tile_test.search import prioritized, TileCoverage, point_tile
from tile_test.tiles import tile_bbox


def settings(n):
    return {'person_count':n, 'endpoint':'https://example.org/api',
            **{f'tracker_{i}':f'person.p{i}' for i in range(1,n+1)}}


def memberships(g, order):
    return {frozenset(order[i] for i in group) for group in g.members}


class GeneralRoutingTests(unittest.TestCase):
    def test_240_four_source_random_graphs_independent_reference(self):
        rng = random.Random(20260200)
        for n in (2, 3, 4):
            for _ in range(80 if n != 4 else 240):
                nodes = {i:(48+.001*(i//4),11+.001*(i%4)) for i in range(16)}
                links = [(i,j,*rng.choice([(True,True),(True,False),(False,True)]))
                         for i,j in itertools.combinations(nodes,2)
                         if (j-i==4 or (j-i==1 and i//4==j//4)) and rng.random()<.82]
                g = graph(nodes,links)
                available=sorted({i for link in links for i in link[:2]})
                if len(available)<n: continue
                points=[nodes[i] for i in rng.sample(available,n)]
                if rng.random()<.5:
                    a,b,*_=rng.choice(links)
                    points[0]=uncertainty.offset_point(routing.interpolate(nodes[a],nodes[b],.37),8,25)
                speeds=tuple(rng.uniform(.3,3.3) for _ in points)
                expected=reference(g,points,speeds)
                actual=routing.solve(g,points,speeds=speeds,trace=False)
                if math.isinf(expected): self.assertIsNone(actual)
                else:
                    self.assertIsNotNone(actual)
                    self.assertAlmostEqual(actual['travel_seconds'],expected,places=6)
                    self.assertLessEqual(geometric_lower_seconds(points,speeds),expected+1e-6)
                fixed=list(speeds);fixed[rng.randrange(n)]=0.
                expected=reference_fixed(g,points,fixed)
                actual=routing.solve(g,points,speeds=fixed,trace=False)
                if math.isinf(max(expected)): self.assertIsNone(actual)
                else:
                    self.assertIsNotNone(actual)
                    for a,b in zip(actual['individual_seconds'],expected):self.assertAlmostEqual(a,b,places=6)

    def test_four_source_permutations_and_fixed_anchor(self):
        p=[BASE,east(100),east(400),east(1000)];g=graph({0:p[0],1:p[-1]},[(0,1)])
        for speeds in ((1.,1.5,2.,3.),(1.,0.,2.,3.)):
            ref=routing.solve(g,p,speeds=speeds)
            for order in itertools.permutations(range(4)):
                r=routing.solve(g,[p[i] for i in order],speeds=[speeds[i] for i in order])
                self.assertAlmostEqual(r['travel_seconds'],ref['travel_seconds'],places=6)
                for j,i in enumerate(order):self.assertAlmostEqual(r['individual_seconds'][j],ref['individual_seconds'][i],places=6)

    def test_triangle_bound_and_empty_frontier(self):
        pts=[uncertainty.offset_point(BASE,1000,b) for b in (0,120,240)]+[BASE]
        pair=max(routing.distance(a,b)/2 for a,b in itertools.combinations(pts,2))
        self.assertGreater(geometric_lower_m(pts),pair+100)
        self.assertLessEqual(geometric_lower_m(pts),1000+1e-6)
        self.assertEqual(geometric_lower_m([BASE]),0.)
        self.assertEqual(prioritized([],None,100,3),[])
        with self.assertRaises(ValueError):prioritized([],None,100,-1)

    def test_four_source_frontier_bound_dense_samples(self):
        from tile_test.search import Side, side_bounds
        rng=random.Random(205)
        side=Side(None,(48.,11.),(48.03,11.))
        for _ in range(20):
            pts=[(47.99+rng.random()*.05,10.98+rng.random()*.04) for i in range(4)]
            speeds=[rng.uniform(.3,3.) for _ in pts]
            bound,clearance=side_bounds(side,pts,speeds)
            for k in range(201):
                x=(48+.03*k/200,11.)
                ds=[routing.distance(p,x) for p in pts]
                real=min(max([ds[i]/speeds[i],*((ds[i]+ds[j])/(speeds[i]+speeds[j]) for j in range(4) if j!=i)]) for i in range(4))
                self.assertLessEqual(bound,real+1e-6)
                self.assertTrue(all(c<=d+1e-6 for c,d in zip(clearance,ds)))


class GroupingTests(unittest.TestCase):
    def test_partitions_and_all_topologies_24_permutations(self):
        self.assertEqual(len(list(partitions(tuple(range(4))))),15)
        for distances,shape in [([0,100,200,300],[1,1,1,1]),([0,4,200,300],[1,1,2]),
                                ([0,4,200,204],[2,2]),([0,3,7,300],[1,3]),([0,2,5,8],[4])]:
            p=[east(d) for d in distances];a=[10,20,15,25];ids=['a','b','c','d']
            ref=group_positions(p,a,identities=ids)
            self.assertEqual(sorted(map(len,ref.members)),shape)
            for order in itertools.permutations(range(4)):
                g=group_positions([p[i] for i in order],[a[i] for i in order],identities=[ids[i] for i in order])
                self.assertEqual(memberships(g,order),memberships(ref,range(4)))
                for j,member in enumerate(g.members):
                    ref_i=next(k for k,h in enumerate(ref.members) if set(h)=={order[i] for i in member})
                    self.assertLess(routing.distance(g.points[j],ref.points[ref_i]),1e-6)
                    self.assertAlmostEqual(g.accuracy[j],ref.accuracy[ref_i],places=6)
                    for i in member:self.assertGreaterEqual(g.accuracy[j]+1e-6,routing.distance(g.points[j],p[order[i]])+a[order[i]])
        self.assertEqual(group_positions([BASE,east(100)],[10,10]).mode,'network')

    def test_hysteresis_prioritizes_valid_pair_over_reducing_sources(self):
        pts=[BASE,east(14),east(-9),east(23)];a=[10]*4
        old=((0,1),(2,),(3,))
        for order in itertools.permutations(range(4)):
            old_remap=tuple(tuple(order.index(i) for i in h) for h in old)
            g=group_positions([pts[i] for i in order],a,old_remap)
            self.assertEqual(memberships(g,order),{frozenset(h) for h in old})
        fresh=group_positions(pts,a)
        self.assertEqual(sorted(map(len,fresh.members)),[2,2])
        released=group_positions([BASE,east(16),east(-9),east(23)],a,old)
        self.assertEqual(sorted(map(len,released.members)),[2,2])

    def test_hysteresis_transitions_and_invalid_accuracy(self):
        a=[10]*4
        g=group_positions([BASE,east(3),east(6),east(9)],a)
        self.assertEqual(g.mode,'co_located')
        g=group_positions([BASE,east(3),east(6),east(20)],a,g.members)
        self.assertEqual(sorted(map(len,g.members)),[1,3])
        g=group_positions([BASE,east(4),east(100),east(104)],a,g.members)
        self.assertEqual(sorted(map(len,g.members)),[2,2])
        g=group_positions([BASE,east(14),east(100),east(116)],a,g.members)
        self.assertEqual(sorted(map(len,g.members)),[1,1,2])
        g=group_positions([BASE,east(4),east(100),east(104)],[35,10,None,10],g.members)
        self.assertEqual(g.mode,'network')
        with self.assertRaises(ValueError):g.expand([1,2])

    def test_all_stationary_masks_and_permutations(self):
        for n in (2,3,4):
            for mask in itertools.product((0.,5.),repeat=n):
                for p in ([east(2*i) for i in range(n)],[east(100*i) for i in range(n)]):
                    a=[10]*n;g=group_positions(p,a);anch=anchor_groups(p,a,g,mask)
                    for order in itertools.permutations(range(n)):
                        pp=[p[i] for i in order];ss=[mask[i] for i in order]
                        other=anchor_groups(pp,a,group_positions(pp,a),ss)
                        self.assertEqual(other is None,anch is None)
                        if anch:
                            self.assertEqual(memberships(other,order),memberships(anch,range(n)))
                            if other.mode=='co_located':
                                r=local_result(pp,a,other,ss)
                                self.assertEqual(len(r['snap_m']),n)
                                self.assertTrue(all(t==0 for t,v in zip(r['individual_seconds'],ss) if v==0))

    def test_two_stationary_unknown_accuracy_mobile_pair_retained(self):
        p=[BASE,BASE,east(100),east(105)];a=[None,None,10,10];s=(0,0,5,5)
        for order in itertools.permutations(range(4)):
            pp=[p[i] for i in order];aa=[a[i] for i in order];ss=[s[i] for i in order]
            g=anchor_groups(pp,aa,group_positions(pp,aa),ss)
            self.assertEqual(memberships(g,order),{frozenset((0,1)),frozenset((2,3))})
            self.assertEqual(g.mode,'grouped_network')


class UncertaintyTests(unittest.TestCase):
    def test_four_sources_all_88_scenarios_and_batch(self):
        p=[east(100),east(300),east(600),east(900)];a=[5,6,7,8];g=graph({0:BASE,1:east(1000)},[(0,1)])
        cases=list(uncertainty.scenarios(p,a));self.assertEqual(len(cases),88)
        for speeds in ((1.,1.5,2.,3.),(1.,0.,2.,3.)):
            r=select_time_result(routing.solve(g,p,speeds=speeds),p,{'checked':True},0,speeds)
            with patch.object(routing,'reverse_distances',wraps=routing.reverse_distances) as searches:
                u=uncertainty.estimate(g,coverage_for_bbox((47.9,10.9,48.1,11.1)),p,a,r,speeds,100)
                self.assertEqual(u['uncertainty_status'],'estimated')
                self.assertEqual(u['uncertainty_scenarios'],88)
                self.assertEqual(searches.call_count,9 if 0 in speeds else 0)
        s=(1.,0.,2.,3.)
        for q,result in zip(cases,routing.fixed_scenario_costs(g,cases,s)):
            expected=reference_fixed(g,q,s)
            for x,y in zip(result['individual_seconds'],expected):self.assertAlmostEqual(x,y,places=6)

    def test_work_limit_and_accuracy_length(self):
        self.assertEqual([uncertainty.scenario_edge_limit(n) for n in (2,3,4)],[100000,100000,47727])
        self.assertEqual(uncertainty.scenario_edge_limit(4,True),100000)
        p=[BASE,east(100),east(200),east(300)]
        result=uncertainty.estimate(types.SimpleNamespace(edges=range(47728)),None,p,[5]*4,{},(1.,)*4,100)
        self.assertEqual(result['uncertainty_status'],'graph_too_large')
        with self.assertRaises(ValueError):list(uncertainty.scenarios(p,[5]*3))


class CoordinatorTests(unittest.IsolatedAsyncioTestCase):
    def make(self,td,p,a,raw):
        c=proximity.CoordinatorProximityTests().coordinator(td,p,a,raw)
        c.settings['person_count']=len(p); c.trackers=[f'person.p{i+1}' for i in range(len(p))]
        c.settings.update({f'speed_{i+1}':3.6 for i in range(len(p))})
        c.settings['optimization_tolerance']=0
        return c

    async def test_network_and_schedule_with_two_and_four(self):
        raw=fixtures.CoordinatorTests.road([BASE,east(1000)],[(1,2)])
        for n in (2,4):
            with tempfile.TemporaryDirectory() as td:
                p=[east(100+200*i) for i in range(n)]
                c=self.make(td,p,[5]*n,raw)
                r=await c._calculate()
                self.assertEqual(r['person_count'],n);self.assertEqual(r['effective_person_count'],n)
                self.assertEqual(r['calculation_mode'],'network');self.assertTrue(r['within_tolerance'])
                self.assertEqual(len(r['individual_seconds']),n)
                self.assertEqual(r['uncertainty_scenarios'],uncertainty.scenario_count(n))
                self.assertAlmostEqual(r['travel_seconds'],100*(n-1),places=5)
                now=datetime(2026,11,25,18,tzinfo=timezone.utc)
                schedule=fixtures.get_coordinator().add_schedule(r,now)
                self.assertEqual(len(schedule['departure_timestamps']),n)
                self.assertIn('leave_now',schedule['departure_statuses'])
                self.assertIn(None,schedule['departure_timestamps'])
                # Same positions; enabling Stationary must change target.
                c.stationary_modes=[False]*(n-1)+[True]
                fixed=await c._calculate()
                self.assertEqual((fixed['latitude'],fixed['longitude']),p[-1]);self.assertEqual(fixed['individual_seconds'][-1],0)
                self.assertIsNone(fixtures.get_coordinator().add_schedule(fixed,now)['departure_timestamps'][-1])
                self.assertEqual(len(fixed['snap_m']),n)
                self.assertEqual(len(c.calls),1)
                c.stationary_modes[0]=True
                self.assertEqual((await c._calculate())['status'],'stationary_conflict')

    async def test_two_mobile_groups_and_four_physical_times(self):
        p=[east(100),east(104),east(700),east(704)]
        raw=fixtures.CoordinatorTests.road([BASE,east(1000)],[(1,2)])
        with tempfile.TemporaryDirectory() as td:
            c=self.make(td,p,[10]*4,raw);c.settings.update(speed_2=7.2,speed_4=10.8)
            r=await c._calculate()
            self.assertEqual(r['routing_groups'],[[1,2],[3,4]])
            self.assertEqual(r['effective_person_count'],2);self.assertEqual(len(r['individual_seconds']),4)
            self.assertAlmostEqual(r['travel_seconds'],300,places=5)
            self.assertAlmostEqual(r['individual_seconds'][1],150,places=5)
            self.assertAlmostEqual(r['individual_seconds'][3],100,places=5)
            self.assertEqual(r['uncertainty_scenarios'],32)

    async def test_four_source_detour_and_restart(self):
        k=point_tile((47.95,56.36));s,w,n,e=tile_bbox(k);mid=(s+n)/2; width=e-w;height=n-s
        p=[(mid,w+.2*width),(mid,w+1.8*width),(mid+.002,w+.2*width),(mid+.003,w+1.8*width)]
        road=p+[(n+.2*height,w+.2*width),(n+.2*height,w+1.8*width)]
        raw=fixtures.CoordinatorTests.road(road,[(1,3),(3,5),(5,6),(6,4),(4,2)])
        speeds=(1.,2.,.7,1.1);expected=reference(routing.from_osm(raw),p,speeds)
        with tempfile.TemporaryDirectory() as td:
            c,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            c.settings.update(person_count=4,optimization_tolerance=0,**{f'speed_{i+1}':v*3.6 for i,v in enumerate(speeds)})
            for _ in range(45):
                before=len(c.calls);r,checked,reason=await c.search_tiles(p)
                self.assertLessEqual(len(c.calls)-before,1)
                if r and r['within_tolerance']:break
            self.assertTrue(r and r['within_tolerance'],reason)
            self.assertAlmostEqual(r['travel_seconds'],expected,places=6)
            restart,_=fixtures.CoordinatorTests().make(td,raw,limit=1000)
            restart.settings.update(c.settings);restart.store.data=c.store.data
            restart.loaded=False
            await restart.load_cache(p)
            restored,_,_=await restart.search_tiles(p)
            self.assertAlmostEqual(restored['travel_seconds'],expected,places=6)
            self.assertEqual(restart.calls,[])


class ConfigAndEntitiesTests(unittest.IsolatedAsyncioTestCase):
    async def test_config_options_and_immutable_count(self):
        flow,_,_=load_ui()
        for n in (2,3,4):
            data=settings(n);data['speed_1']=3.6
            self.assertEqual(flow.validate(dict(data)),{})
            self.assertEqual(configured_speeds(data),(3.6,)+(5.,)*(n-1))
            self.assertEqual(flow.validate({**data,'tracker_2':data['tracker_1']}),{'base':'duplicate_trackers'})
            self.assertEqual(flow.validate({**data,f'speed_{n+1}':5}),{'base':'invalid_person_count'})
            combined=entry_settings(data,{'person_count':5,'speed_1':7.,f'speed_{n+1}':9.,f'tracker_{n+1}':'person.extra'})
            self.assertEqual(combined['person_count'],n);self.assertEqual(len(configured_trackers(combined)),n)
            self.assertEqual(combined['speed_1'],7.);self.assertNotIn(f'speed_{n+1}',combined)
            # Exercise both flow steps with schema generation isolated from HA selectors.
            f=flow.MeetUpConfigFlow();f.hass=types.SimpleNamespace(config_entries=types.SimpleNamespace(async_entries=lambda domain:[]))
            f.async_show_form=lambda **kw:kw;f.async_create_entry=lambda **kw:kw
            o=flow.MeetUpOptionsFlow();o.hass=f.hass;o.config_entry=types.SimpleNamespace(entry_id='self',data=data,options={})
            o.async_show_form=lambda **kw:kw;o.async_create_entry=lambda **kw:kw
            with patch.object(flow,'excluded_trackers',return_value=[]),patch.object(flow,'schema',side_effect=lambda v,c,*a,**kw:c),patch.object(flow,'source_schema',side_effect=lambda v,c,*a:c),patch.object(flow,'setup_schema',return_value='setup'):
                first=await f.async_step_user();self.assertEqual(first['step_id'],'user')
                invalid=await f.async_step_user({'name':'MeetUp','person_count':True});self.assertIn('person_count',invalid['errors'])
                second=await f.async_step_user({'name':'MeetUp','person_count':str(n)});self.assertEqual(second['step_id'],'settings');self.assertEqual(second['data_schema'],n)
                payload={k:v for k,v in data.items() if k!='person_count'}
                sources={k:v for k,v in payload.items() if k.startswith('tracker_')}
                settings_payload={k:v for k,v in payload.items() if k not in sources}
                result=await f.async_step_settings(settings_payload);self.assertEqual(result['data']['person_count'],n)
                self.assertEqual(configured_trackers(result['data']),['']*n)
                self.assertEqual((await o.async_step_init())['data_schema'],n)
                rejected=await o.async_step_settings({**settings_payload,'person_count':n+1});self.assertEqual(rejected['errors'],{'base':'invalid_person_count'})
                rejected=await o.async_step_settings({**settings_payload,'speed_1':0});self.assertEqual(rejected['errors'],{'speed_1':'invalid_speed'})
                accepted=await o.async_step_settings({**settings_payload,'speed_1':1,'max_area':1000});self.assertNotIn('person_count',accepted['data']);self.assertEqual(accepted['data']['speed_1'],1)

    def test_shared_traffic_reset_day_checked_against_effective_options(self):
        flow,_,_=load_ui()
        data={**settings(2),'traffic_api_key':'fixture-key','traffic_reset_day':7}
        entry=types.SimpleNamespace(entry_id='other',data=data,options={'traffic_reset_day':9})
        self.assertEqual(flow.validate(dict(data),entries=[entry]),{'base':'conflicting_traffic_reset_day'})
        self.assertEqual(flow.validate({**data,'traffic_reset_day':9},entries=[entry]),{})
        self.assertEqual(flow.validate(dict(data),entries=[entry],entry_id='other'),{})
        self.assertEqual(flow.validate({**data,'traffic_api_key':'different'},entries=[entry]),{})

    async def test_fresh_install_no_migration(self):
        mod=fixtures.load_integration()
        self.assertEqual(mod.CONFIG_SCHEMA, ('config_entry_only', 'meetup'))
        self.assertFalse(hasattr(mod, 'async_migrate_entry'))
        with self.assertRaises(ValueError):
            entry_settings({'tracker_1':'person.a','tracker_2':'person.b','tracker_3':'person.c'}, {})

    async def test_entity_counts_friendly_names_and_stable_ids(self):
        _,sensor,tracker=load_ui()
        for n in (2,3,4):
            trackers=configured_trackers(settings(n));states={t:types.SimpleNamespace(attributes={'friendly_name':f'Tracker Name {i+1}'}) for i,t in enumerate(trackers)}
            c=types.SimpleNamespace(trackers=trackers,hass=types.SimpleNamespace(states=states),data={})
            entry=types.SimpleNamespace(runtime_data=c,entry_id='e',title='MeetUp')
            entities=[];await sensor.async_setup_entry(c.hass,entry,entities.extend)
            await tracker.async_setup_entry(c.hass,entry,entities.extend)
            self.assertEqual(len(entities),5+6*n)
            self.assertEqual(len({e._attr_unique_id for e in entities}),len(entities))
            self.assertEqual([e.entity_id for e in entities if isinstance(e,tracker.CoordinateTracker)],
                             [f'device_tracker.meetup_coordinate_source_{i+1}' for i in range(n)])
            for i in range(n):
                for key,translation in ((f'person_{i+1}','individual_time'),(f'route_{i+1}','individual_route'),(f'departure_{i+1}','departure_time'),(f'departure_status_{i+1}','departure_status'),(f'departure_delay_{i+1}','departure_delay')):
                    entity=next(e for e in entities if e._attr_unique_id=='e_'+key)
                    self.assertEqual(entity._attr_translation_key,translation)
                    self.assertEqual(entity._attr_translation_placeholders,{'tracker':f'Tracker Name {i+1}'})
            expected={'individual_time':'travel_time','individual_route':'route_distance',
                      'departure_time':'departure_time','departure_status':'departure_status',
                      'departure_delay':'departure_delay'}
            per_slot=[e for e in entities if e._attr_translation_key in expected]
            before=[(e.entity_id,e._attr_unique_id) for e in per_slot]
            for e in per_slot:
                self.assertEqual(e.entity_id,f'sensor.meetup_{expected[e._attr_translation_key]}_{e.i+1}')
            globals_={e._attr_translation_key:e.entity_id for e in entities if isinstance(e,sensor.SensorEntity) and not hasattr(e,'i')}
            self.assertEqual(globals_,{'meeting_time':'sensor.meetup_meeting_time',
                'time_uncertainty':'sensor.meetup_meeting_time_uncertainty',
                'status':'sensor.meetup_status','meeting_timestamp':'sensor.meetup_meeting_timestamp'})
            # Change every source and name. The suggested IDs do not change,
            # even if a different device title is used when constructing them.
            c.trackers=[f'person.replacement_{i+1}' for i in range(n)]
            for i,t in enumerate(c.trackers):
                states[t]=types.SimpleNamespace(attributes={'friendly_name':f'Changed {i+1}'})
            entry.title='Another configuration title'
            new=[];await sensor.async_setup_entry(c.hass,entry,new.extend)
            self.assertEqual([(e.entity_id,e._attr_unique_id) for e in new if e._attr_translation_key in expected],before)
            self.assertTrue(all(e._attr_translation_placeholders['tracker']==f'Changed {e.i+1}' for e in new if e._attr_translation_key in expected))
            # The live name update changes registry original_name only,
            # not a custom registered ID or the persistent unique ID.
            entity=per_slot[0]
            entity.entity_id='sensor.user_custom_route'
            entity.hass=c.hass
            registry=types.SimpleNamespace(async_get=lambda eid:types.SimpleNamespace(original_name='Old name'),
                async_update_entity=unittest.mock.Mock())
            with patch.object(sensor.MeetingEntity,'name','Changed display name',create=True), patch.object(sensor.er,'async_get',return_value=registry,create=True):
                self.assertTrue(entity.sync_source_name())
            registry.async_update_entity.assert_called_once_with('sensor.user_custom_route',original_name='Changed display name')
            self.assertEqual(entity.entity_id,'sensor.user_custom_route')
            self.assertEqual(entity._attr_unique_id,before[0][1])
            c.hass=None
            self.assertEqual(sensor.source_name(c,0),c.trackers[0])

    async def test_schedule_rejects_mismatched_physical_lengths(self):
        mod=fixtures.get_coordinator();now=datetime(2026,11,25,18,tzinfo=timezone.utc)
        for n in (2,4):
            values={'person_count':n,'individual_seconds':[10.]*n,'speeds_kmh':[5.]*n}
            self.assertEqual(mod.add_schedule(values,now)['departure_statuses'],['leave_now']*n)
            self.assertNotIn('departure_timestamps',mod.add_schedule(values,now))
            self.assertNotIn('meeting_timestamp',mod.add_schedule({**values,'speeds_kmh':[5.]},now))
            self.assertNotIn('meeting_timestamp',mod.add_schedule({**values,'individual_seconds':[1.]*3},now))

    async def test_diagnostics_only_active_settings(self):
        from tile_test.diagnostics import async_get_config_entry_diagnostics
        for n in (2,3,4):
            c=types.SimpleNamespace(settings={**entry_settings(settings(n),{}),'speed_5':99},data={})
            out=await async_get_config_entry_diagnostics(None,types.SimpleNamespace(runtime_data=c))
            self.assertEqual(out['settings']['person_count'],n)
            self.assertEqual({k for k in out['settings'] if k.startswith('speed_')},{f'speed_{i}' for i in range(1,n+1)})
            self.assertNotIn('person.p',json.dumps(out))

    async def test_schema_has_only_configured_fields(self):
        flow,_,_=load_ui()
        with patch.object(flow.vol,'Required',create=True,side_effect=lambda key,**kw:key), \
             patch.object(flow.vol,'Optional',create=True,side_effect=lambda key,**kw:key), \
             patch.object(flow.vol,'Schema',create=True,side_effect=lambda fields:fields), \
             patch.object(flow.selector,'EntitySelector',create=True,side_effect=lambda x:x), \
             patch.object(flow.selector,'EntitySelectorConfig',create=True,side_effect=lambda **kw:kw), \
             patch.object(flow.selector,'NumberSelector',create=True,side_effect=lambda x:x), \
             patch.object(flow.selector,'NumberSelectorConfig',create=True,side_effect=lambda **kw:kw), \
             patch.object(flow.selector,'NumberSelectorMode',create=True,new=types.SimpleNamespace(BOX='box')), \
             patch.object(flow.selector,'TextSelector',create=True,side_effect=lambda x:x), \
             patch.object(flow.selector,'TextSelectorConfig',create=True,side_effect=lambda **kw:kw), \
             patch.object(flow.selector,'TextSelectorType',create=True,new=types.SimpleNamespace(PASSWORD='password')), \
             patch.object(flow.selector,'SelectSelector',create=True,side_effect=lambda x:x), \
             patch.object(flow.selector,'SelectSelectorConfig',create=True,side_effect=lambda **kw:kw), \
             patch.object(flow.selector,'SelectSelectorMode',create=True,new=types.SimpleNamespace(DROPDOWN='dropdown')):
            self.assertEqual(set(flow.setup_schema({})),{'name','person_count'})
            self.assertEqual(flow.setup_schema({})['person_count']['options'],['2','3','4'])
            for n in (2,3,4):
                fields=flow.schema(settings(n),n)
                self.assertNotIn('person_count',fields);self.assertNotIn('name',fields)
                self.assertEqual({k for k in fields if k.startswith('tracker_')},{f'tracker_{i}' for i in range(1,n+1)})
                self.assertEqual({k for k in fields if k.startswith('speed_')},{f'speed_{i}' for i in range(1,n+1)})
                zone_fields=flow.schema({**settings(n),'tracker_1':'zone.example'},n,include_sources=False)
                self.assertNotIn('speed_1',zone_fields);self.assertNotIn('tracker_1',zone_fields)
                self.assertIn('speed_2',zone_fields)
                self.assertIn('zone',fields['tracker_1']['domain'])
                self.assertIn('expert',fields)
                self.assertEqual(fields['expert'][0]['traffic_strategy']['translation_key'],'traffic_strategy')
                self.assertTrue(fields['expert'][1]['collapsed'])
                self.assertFalse(flow.schema(settings(n),n,errors={'base':'invalid_traffic'})['expert'][1]['collapsed'])
                self.assertFalse(flow.schema(settings(n),n,errors={'base':'conflicting_traffic_reset_day'},include_sources=False)['expert'][1]['collapsed'])

    async def test_name_fallback_from_registry_then_entity_id(self):
        _,sensor,_=load_ui()
        c=types.SimpleNamespace(trackers=['person.a','person.b'],hass=types.SimpleNamespace(states={}))
        registry=types.SimpleNamespace(async_get=lambda key:types.SimpleNamespace(name='Custom name',original_name='Original name') if key=='person.a' else None)
        with patch.object(sensor.er,'async_get',create=True,return_value=registry):
            self.assertEqual(sensor.source_name(c,0),'Custom name')
            self.assertEqual(sensor.source_name(c,1),'person.b')

    async def test_fourth_tracker_missing_invalidates_schedule(self):
        p=[east(100),east(200),east(300),east(400)]
        raw=fixtures.CoordinatorTests.road([BASE,east(1000)],[(1,2)])
        with tempfile.TemporaryDirectory() as td:
            c=CoordinatorTests().make(td,p,[5]*4,raw)
            now=datetime.now(timezone.utc)
            c.hass.states={t:types.SimpleNamespace(state='home',attributes={'latitude':p[i][0],'longitude':p[i][1],'gps_accuracy':5},last_updated=now) for i,t in enumerate(c.trackers)}
            c.positions=type(c).positions.__get__(c)
            result=await c._calculate();self.assertTrue(result['within_tolerance'])
            c.hass.states.pop(c.trackers[3])
            result=await c._calculate();self.assertEqual(result['status'],'waiting_for_gps')
            self.assertNotIn('individual_seconds',result)
            self.assertNotIn('meeting_timestamp',fixtures.get_coordinator().add_schedule(result,now))
