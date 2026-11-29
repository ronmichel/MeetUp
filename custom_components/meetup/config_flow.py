"""Configuration forms with flat, validated persisted settings."""
import logging
import re
from pathlib import PurePath

import voluptuous as vol
from homeassistant import config_entries
from homeassistant.data_entry_flow import section
from homeassistant.helpers import entity_registry as er, selector

from .const import (DEFAULTS, DOMAIN, MIN_PERSONS, MAX_PERSONS, DEFAULT_PERSONS,
                    DEFAULT_SPEED, person_count, entry_settings, default_settings, is_zone_source)

_LOGGER = logging.getLogger(__name__)

# The runtime raises the minimum area to the actual mandatory seed area.
NUMBER_FIELDS = (
    ('interval', 5, 300, int, 's'),
    ('movement', 0, 100, int, 'm'),
    ('optimization_tolerance', 0, 300, int, 's'),
    ('max_snap', 5, 500, int, 'm'),
    ('car_target_recovery_m', 0, 3000, int, 'm'),
    ('car_gps_recovery_m', 0, 1000, int, 'm'),
    ('max_area', 4, 1000, int, 'km²'),
    ('pbf_max_area', 64, 4096, int, 'km²'),
    ('cache_days', 1, 30, int, 'd'),
    ('max_gps_age_seconds', 0, 86400, int, 's'),
    ('daily_requests', 1, 1000, int, None),
    ('daily_mib', 1, 1024, int, 'MiB'),
    ('max_response_mib', 1, 128, int, 'MiB'),
    ('cache_max_mib', 0, 100000, int, 'MiB'),
    ('traffic_vector_limit', 0, 190000, int, None),
    ('traffic_raster_limit', 0, 190000, int, None),
    ('traffic_reset_day', 1, 28, int, None),
    ('traffic_ttl', 60, 300, int, 's'),
    ('traffic_zoom', 12, 14, int, None),
    ('traffic_geometry_cache_mib', 0, 128, int, 'MiB'),
)
EXPERT = frozenset({'max_snap', 'car_target_recovery_m', 'car_gps_recovery_m', 'max_area', 'pbf_max_area', 'cache_days', 'max_gps_age_seconds',
                    'daily_requests', 'daily_mib', 'max_response_mib', 'cache_max_mib', 'pbf_path', 'pbf_index_dir', 'overpass_fallbacks',
                    'traffic_vector_limit','traffic_raster_limit','traffic_reset_day','traffic_ttl','traffic_zoom','traffic_geometry_cache_mib','traffic_strategy','traffic_api_key','traffic_refresh_stationary'})


def number_fields(count):
    return (*((f'speed_{i}', 1, 12, float, 'km/h') for i in range(1, count+1)), *NUMBER_FIELDS)


def default_for(key, count):
    return DEFAULT_SPEED if key.startswith('speed_') else default_settings(count)[key]


def setup_schema(values):
    choices = [str(i) for i in range(MIN_PERSONS, MAX_PERSONS+1)]
    count = str(values.get('person_count', DEFAULT_PERSONS))
    return vol.Schema({
        vol.Required('name', default=values.get('name', DEFAULTS['name'])): str,
        vol.Required('person_count', default=count if count in choices else str(DEFAULT_PERSONS)):
            selector.SelectSelector(selector.SelectSelectorConfig(options=choices,
                                                                   mode=selector.SelectSelectorMode.DROPDOWN)),
    })


def excluded_trackers(hass):
    """Do not allow this integration's output as input (including other entries)."""
    registry = er.async_get(hass)
    outputs = {e.entity_id for entry in hass.config_entries.async_entries(DOMAIN)
               for e in er.async_entries_for_config_entry(registry, entry.entry_id)
               if e.entity_id.startswith('device_tracker.')}
    # A person may wrap a calculated tracker; reject known such inputs too.
    for state in hass.states.async_all('person'):
        if (state.attributes.get('source') in outputs or
                outputs.intersection(state.attributes.get('device_trackers') or ())):
            outputs.add(state.entity_id)
    return sorted(outputs)


def flatten(data, *, previous=None):
    """Sections change only the form payload, never storage format."""
    values = dict(data)
    expert = values.pop('expert', None)
    if isinstance(expert, dict):
        values.update({k: v for k, v in expert.items() if k in EXPERT})
    # HA may omit optional fields in a collapsed section or after clearing.
    # Preserve omissions; an explicit empty value or !clear resets a field.
    if isinstance(expert,dict) or previous is not None:
        for key in ('pbf_path','pbf_index_dir','traffic_api_key','overpass_fallbacks'):
            values.setdefault(key,(previous or {}).get(key,DEFAULTS[key]))
    for key in ('name', 'endpoint', 'traffic_api_key', 'pbf_path', 'pbf_index_dir', 'overpass_fallbacks'):
        if isinstance(values.get(key), str):
            values[key] = values[key].strip()
    for key in ('pbf_path','pbf_index_dir','traffic_api_key'):
        if values.get(key)=='!clear' and (key in data or isinstance(expert,dict) and key in expert):
            values[key]=''
    fallback=values.get('overpass_fallbacks')
    if isinstance(fallback,str) and fallback.lower() in ('auto','off'):
        values['overpass_fallbacks']='auto' if fallback.lower()=='auto' else ''
    return values


def source_fields(values, count, excluded=()):
    fields = {}
    for i in range(1, count+1):
        key = f'tracker_{i}'
        fields[vol.Required(key, **({'default': values[key]} if key in values else {}))] = selector.EntitySelector(
            selector.EntitySelectorConfig(domain=['device_tracker', 'person', 'zone'], exclude_entities=list(excluded)))
    return fields


def source_schema(values, count, excluded=()):
    return vol.Schema(source_fields(values,count,excluded))


def schema(values, count, excluded=(), errors=None, *, include_sources=True):
    fields, expert = (source_fields(values,count,excluded) if include_sources else {}), {}
    for key, lo, hi, typ, unit in number_fields(count):
        if key.startswith('speed_') and is_zone_source(values.get('tracker_'+key.split('_')[1])):
            continue
        dest = expert if key in EXPERT else fields
        kwargs = {'min': lo, 'max': hi, 'step': 1 if typ is int else 'any',
                  'mode': selector.NumberSelectorMode.BOX}
        if unit:
            kwargs['unit_of_measurement'] = unit
        default = values.get(key, default_for(key, count))
        if key.startswith('speed_') and default == 0:
            default = DEFAULT_SPEED
        dest[vol.Required(key, default=default)] = selector.NumberSelector(
            selector.NumberSelectorConfig(**kwargs))
    fields[vol.Required('endpoint', default=values.get('endpoint', DEFAULTS['endpoint']))] = str
    expert[vol.Optional('pbf_path', description={'suggested_value':values.get('pbf_path','')})] = str
    expert[vol.Optional('pbf_index_dir', description={'suggested_value':values.get('pbf_index_dir','')})] = str
    expert[vol.Optional('overpass_fallbacks', description={'suggested_value':values.get('overpass_fallbacks','auto') or 'off'})] = str
    expert[vol.Optional('traffic_api_key', description={'suggested_value':values.get('traffic_api_key','')})] = selector.TextSelector(selector.TextSelectorConfig(type=selector.TextSelectorType.PASSWORD))
    expert[vol.Required('traffic_strategy', default=values.get('traffic_strategy',DEFAULTS['traffic_strategy']))] = selector.SelectSelector(selector.SelectSelectorConfig(options=['raster_first','hybrid','vector','raster'],mode=selector.SelectSelectorMode.DROPDOWN,translation_key='traffic_strategy'))
    expert[vol.Required('traffic_refresh_stationary', default=values.get('traffic_refresh_stationary',False))] = bool
    fields[vol.Required('expert')] = section(vol.Schema(expert), {'collapsed': not (errors and (errors.get('base') in ('invalid_number','invalid_traffic','invalid_pbf_path','invalid_endpoint','conflicting_traffic_reset_day') or EXPERT.intersection(errors)))})
    return vol.Schema(fields)


def validate_sources(data,count,excluded=(),*,allow_unassigned=False):
    trackers = [data.get(f'tracker_{i}') for i in range(1,count+1)]
    if allow_unassigned: trackers=[t for t in trackers if t!='']
    if any(not isinstance(t,str) or not re.fullmatch(r'(?:device_tracker|person|zone)\.[a-z0-9_]+',t) for t in trackers):
        return {'base':'invalid_tracker'}
    if len(set(trackers))!=len(trackers): return {'base':'duplicate_trackers'}
    if any(t in excluded for t in trackers): return {'base':'self_tracking'}
    if len(trackers)==count and all(is_zone_source(t) for t in trackers): return {'base':'all_zone_sources'}
    return {}


def validate(data, excluded=(), *, count=None, allow_unassigned=False, entries=(), entry_id=None):
    """Return field-specific errors; validate submitted selectors server-side."""
    try:
        count = person_count(data) if count is None else person_count({'person_count':count})
    except ValueError:
        return {'base':'invalid_person_count'}
    if 'person_count' in data and (type(data['person_count']) is not int or data['person_count'] != count):
        return {'base':'invalid_person_count'}
    allowed = set(DEFAULTS) | {'person_count'} | {f'{p}_{i}' for p in ('tracker','speed') for i in range(1,count+1)}
    if set(data) - allowed:
        return {'base':'invalid_person_count'}
    errors=validate_sources(data,count,excluded,allow_unassigned=allow_unassigned)
    if errors: return errors
    if 'name' in data and (not isinstance(data['name'],str) or not data['name'].strip()):
        return {'name': 'invalid_name'}
    from .osm_sources import valid_endpoint, fallback_endpoints
    if not valid_endpoint(data.get('endpoint')):
        return {'endpoint':'invalid_endpoint'}
    try:
        fallback_endpoints(data['endpoint'],data.get('overpass_fallbacks','auto'))
    except ValueError:
        return {'base':'invalid_endpoint'}
    path=data.get('pbf_path','')
    if not isinstance(path,str) or (path and (not path.endswith('.pbf') or '..' in PurePath(path).parts or any(ord(c)<32 for c in path))):
        return {'base':'invalid_pbf_path'}
    index_dir=data.get('pbf_index_dir','')
    if not isinstance(index_dir,str) or '..' in PurePath(index_dir).parts or any(ord(c)<32 for c in index_dir): return {'base':'invalid_pbf_path'}
    key=data.get('traffic_api_key','')
    if not isinstance(key,str) or len(key)>256 or any(c.isspace() or ord(c)<32 for c in key): return {'base':'invalid_traffic'}
    if data.get('traffic_strategy',DEFAULTS['traffic_strategy']) not in ('raster_first','hybrid','vector','raster') or type(data.get('traffic_refresh_stationary',False)) is not bool: return {'base':'invalid_traffic'}
    for key, lo, hi, typ, _ in number_fields(count):
        if key.startswith('speed_') and is_zone_source(data.get('tracker_'+key.split('_')[1])):
            value=data.get(key,DEFAULT_SPEED)
            data[key]=float(value) if type(value) in (int,float) and lo<=value<=hi else DEFAULT_SPEED
            continue
        value = data.get(key, default_for(key, count))
        try:
            if isinstance(value, bool):
                raise ValueError
            parsed = float(value)
            if not lo <= parsed <= hi or (typ is int and not parsed.is_integer()):
                raise ValueError
            data[key] = typ(parsed)
        except (TypeError, ValueError, OverflowError):
            return {key: 'invalid_speed'} if key.startswith('speed_') else ({'base': 'invalid_number'} if key in EXPERT else {key: 'invalid_number'})
    # Same credential means the same durable TomTom account ledger.
    api_key=data.get('traffic_api_key','')
    if api_key:
        for entry in entries:
            if entry.entry_id==entry_id: continue
            other=entry_settings(entry.data,entry.options)
            if other.get('traffic_api_key')==api_key and other.get('traffic_reset_day',1)!=data['traffic_reset_day']:
                return {'base':'conflicting_traffic_reset_day'}
    return {}


class MeetUpConfigFlow(config_entries.ConfigFlow, domain=DOMAIN):
    VERSION = 1

    async def async_step_user(self, user_input=None):
        values = flatten(user_input or {})
        errors = {}
        if user_input is not None:
            name = values.get('name')
            count = values.get('person_count')
            if isinstance(count, str) and count in {str(i) for i in range(MIN_PERSONS, MAX_PERSONS+1)}:
                count = int(count)
            try:
                person_count({'person_count':count})
            except ValueError:
                errors['person_count'] = 'invalid_person_count'
            if not isinstance(name, str) or not name:
                errors['name'] = 'invalid_name'
            if not errors:
                self._user_base = {'name':name, 'person_count':count}
                self._sources={f'tracker_{i}':'' for i in range(1,count+1)}
                return await self.async_step_settings()
        return self.async_show_form(step_id='user', data_schema=setup_schema(values), errors=errors)

    async def async_step_settings(self,user_input=None):
        count=self._user_base['person_count']
        excluded=excluded_trackers(self.hass)
        values={**flatten(user_input or {}),**self._sources}
        errors={}
        if user_input is not None:
            if any(key in user_input for key in (*self._sources,'name','person_count')):
                errors={'base':'invalid_person_count'}
            else:
                errors=validate(values,excluded,count=count,allow_unassigned=True,entries=self.hass.config_entries.async_entries(DOMAIN))
            if not errors:
                return self.async_create_entry(title=self._user_base['name'],data={**values,**self._user_base})
        return self.async_show_form(step_id='settings',data_schema=schema(values,count,excluded,errors,include_sources=False),errors=errors)

    @staticmethod
    def async_get_options_flow(config_entry):
        return MeetUpOptionsFlow()


class MeetUpOptionsFlow(config_entries.OptionsFlow):
    async def async_step_init(self,user_input=None):
        count=person_count(self.config_entry.data)
        excluded=excluded_trackers(self.hass)
        self._existing=entry_settings(self.config_entry.data,self.config_entry.options)
        values=({f'tracker_{i}':self._existing.get(f'tracker_{i}','') for i in range(1,count+1)}
                if user_input is None else dict(user_input))
        if user_input is None:
            self._sources=values
            self._native_source_form=True
            return await self.async_step_settings()
        # Accept an already-open older options form, but source changes are
        # normally made using the native select entities.
        self._native_source_form=False
        errors=validate_sources(values,count,excluded,allow_unassigned=True)
        if set(values)!={f'tracker_{i}' for i in range(1,count+1)}:
            errors=errors or {'base':'invalid_person_count'}
        if not errors:
            self._sources=values
            return await self.async_step_settings()
        return self.async_show_form(step_id='init',data_schema=source_schema(values,count,excluded),errors=errors)

    async def async_step_settings(self,user_input=None):
        count=person_count(self.config_entry.data)
        excluded=excluded_trackers(self.hass)
        if getattr(self,'_native_source_form',False):
            # A selector may have changed while this options form was open.
            self._existing=entry_settings(self.config_entry.data,self.config_entry.options)
            self._sources={f'tracker_{i}':self._existing.get(f'tracker_{i}','') for i in range(1,count+1)}
        if user_input is None:
            values={**self._existing,**self._sources}
        else:
            values={**flatten(user_input,previous=self._existing),**self._sources}
            for i in range(1,count+1):
                k=f'speed_{i}'
                if is_zone_source(values.get(f'tracker_{i}')):
                    values[k]=self._existing.get(k,DEFAULT_SPEED)
                elif k not in values:
                    values[k]=self._existing.get(k,DEFAULT_SPEED)
        errors={}
        if user_input is not None:
            if any(key in user_input for key in (*self._sources,'name','person_count')):
                errors={'base':'invalid_person_count'}
            else:
                errors=validate(values,excluded,count=count,allow_unassigned=True,entries=self.hass.config_entries.async_entries(DOMAIN),entry_id=self.config_entry.entry_id)
            if not errors:
                return self.async_create_entry(title='',data=values)
        return self.async_show_form(step_id='settings',data_schema=schema(values,count,excluded,errors,include_sources=False),errors=errors)
