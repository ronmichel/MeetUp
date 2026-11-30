"""Expose estimates; bulky search diagnostics live on the status sensor."""
import logging
from .logutil import DetailLogger
from datetime import datetime
from math import isfinite
from homeassistant.components.sensor import SensorEntity, SensorDeviceClass
from homeassistant.const import UnitOfTime, UnitOfLength
from .route_geometry import collection
from homeassistant.helpers.entity import EntityCategory
from homeassistant.helpers import device_registry as dr, entity_registry as er
from .entity import MeetingEntity, source_name
from .const import DETAILS, STATUSES, DEPARTURE_STATUSES

_LOGGER = logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)

# These are estimates of travel duration, not observations of completed trips.
# Keep their ordinary HA history, without implying measured long-term statistics.
def attributes(data, keys):
    return {k: data[k] for k in keys if k in data}


def individual(data, key, index):
    values = data.get(key)
    return values[index] if isinstance(values, (list, tuple)) and 0 <= index < len(values) else None


async def async_setup_entry(hass, entry, async_add_entities):
    _DETAIL.debug('PLATFORM sensor setup: entry=%s', entry.entry_id)
    c = entry.runtime_data
    async_add_entities([MeetingTime(c, entry), MeetingStatus(c, entry), MeetingUncertainty(c, entry),
                        *[IndividualTime(c, entry, i) for i in range(len(c.trackers))],
                        *[IndividualRoute(c, entry, i) for i in range(len(c.trackers))],
                        *[DepartureStatus(c, entry, i) for i in range(len(c.trackers))],
                        *[DepartureDelay(c, entry, i) for i in range(len(c.trackers))],
                        MeetingTimestamp(c, entry),
                        *[DepartureTimestamp(c, entry, i) for i in range(len(c.trackers))]])


def rounded_seconds(value):
    return round(value) if type(value) in (int, float) and isfinite(value) and value >= 0 else None


class MeetingTime(MeetingEntity, SensorEntity):
    _attr_device_class = SensorDeviceClass.DURATION
    _attr_native_unit_of_measurement = UnitOfTime.SECONDS
    _attr_icon = 'mdi:account-group'

    def __init__(self, c, entry):
        super().__init__(c, entry, 'meeting_time', entity_domain='sensor')

    @property
    def native_value(self):
        return rounded_seconds(self.result_data.get('travel_seconds'))

    @property
    def available(self):
        return super().available and (self.result_pending or self.native_value is not None)


def display_mode(data,index):
    mode=individual(data,'travel_modes',index)
    return 'taxi' if mode=='car' and individual(data,'mixed_routing_enabled',index) else mode


class IndividualTime(MeetingEntity, SensorEntity):
    _attr_device_class = SensorDeviceClass.DURATION
    _attr_native_unit_of_measurement = UnitOfTime.SECONDS
    _attr_icon = 'mdi:walk'

    def __init__(self, c, entry, i):
        self.i = i
        super().__init__(c, entry, f'person_{i+1}', entity_domain='sensor', object_id=f'travel_time_{i+1}')
        self._attr_translation_key = 'individual_time'
        self._attr_translation_placeholders = {'tracker': source_name(c, i)}

    @property
    def native_value(self):
        return rounded_seconds(individual(self.result_data, 'individual_seconds', self.i))

    @property
    def available(self):
        return super().available and (self.result_pending or self.native_value is not None)

    @property
    def extra_state_attributes(self):
        # Configuration metadata only; geometry is on IndividualRoute.
        mode=display_mode(self.result_data,self.i)
        out={'source_tracker': getattr(self.coordinator,'requested_trackers',lambda:self.coordinator.trackers)()[self.i],
             'speed_kmh': None if mode in ('car','taxi') else individual(self.result_data, 'speeds_kmh', self.i)}
        if mode is not None: out['travel_mode']=mode
        return out

    @property
    def icon(self):
        return {'car':'mdi:car','taxi':'mdi:taxi','stationary':'mdi:map-marker'}.get(
            display_mode(self.result_data,self.i), 'mdi:walk')


class IndividualRoute(MeetingEntity, SensorEntity):
    """Distance of the published route, not distance travelled in history."""
    _attr_device_class = SensorDeviceClass.DISTANCE
    _attr_native_unit_of_measurement = UnitOfLength.KILOMETERS
    _attr_suggested_display_precision = 3
    _attr_icon = 'mdi:routes'

    def __init__(self,c,entry,i):
        self.i=i
        super().__init__(c, entry, f'route_{i+1}', entity_domain='sensor', object_id=f'route_distance_{i+1}')
        self._attr_translation_key='individual_route'
        self._attr_translation_placeholders={'tracker':source_name(c,i)}

    @property
    def native_value(self):
        data=self.result_data
        if self.result_pending or data.get('route_available') is not True:
            return None
        if individual(data,'travel_modes',self.i) not in ('walking','car'):
            return None
        value=individual(data,'individual_m',self.i)
        return value/1000 if type(value) in (int,float) and isfinite(value) and value>=0 else None

    @property
    def available(self):
        if individual(self.result_data,'travel_modes',self.i)=='stationary':
            return False
        return super().available and (self.result_pending or self.native_value is not None)

    @property
    def extra_state_attributes(self):
        if not self.available or self.native_value is None:
            return {}
        features=individual(self.result_data,'route_geometry',self.i)
        if features is None:
            return {'geometry_available':False}
        return {'geometry_available':True,'geojson':collection(features),
                **{f'geojson_{mode}':collection(f for f in features if f['properties']['mode']==mode)
                   for mode in ('foot','car','snap')},
                'grouped_start':any(self.i+1 in group and len(group)>1
                    for group in self.result_data.get('routing_groups',())),
                'travel_mode':display_mode(self.result_data,self.i)}


    @property
    def icon(self):
        return {'car':'mdi:car','taxi':'mdi:taxi','walking':'mdi:walk'}.get(
            display_mode(self.result_data,self.i),'mdi:routes')

    def coordinator_state(self):
        # Compare raw geometry only once, without building four FeatureCollections
        # on every unrelated coordinator update. MeetingEntity still copies
        # the signature after publication to guard against in-place mutations.
        value=self.native_value
        data=self.result_data
        return (self.available,value,display_mode(data,self.i),
                individual(data,'route_geometry',self.i) if value is not None else None,
                any(self.i+1 in group and len(group)>1 for group in data.get('routing_groups',())))


class DepartureStatus(MeetingEntity, SensorEntity):
    _attr_device_class = SensorDeviceClass.ENUM
    _attr_options = list(DEPARTURE_STATUSES)
    _attr_icon = 'mdi:walk'

    def __init__(self, c, entry, i):
        self.i = i
        super().__init__(c, entry, f'departure_status_{i+1}', entity_domain='sensor')
        self._attr_translation_key = 'departure_status'
        self._attr_translation_placeholders = {'tracker': source_name(c, i)}

    @property
    def native_value(self):
        return individual(self.result_data, 'departure_statuses', self.i)

    @property
    def available(self):
        return super().available and (self.result_pending or individual(self.result_data, 'departure_statuses', self.i) in DEPARTURE_STATUSES)


class DepartureDelay(MeetingEntity, SensorEntity):
    _attr_device_class = SensorDeviceClass.DURATION
    _attr_native_unit_of_measurement = UnitOfTime.SECONDS
    _attr_icon = 'mdi:timer-sand'

    def __init__(self, c, entry, i):
        self.i = i
        super().__init__(c, entry, f'departure_delay_{i+1}', entity_domain='sensor')
        self._attr_translation_key = 'departure_delay'
        self._attr_translation_placeholders = {'tracker': source_name(c, i)}

    @property
    def native_value(self):
        return individual(self.result_data, 'departure_delays_seconds', self.i)

    @property
    def available(self):
        if (individual(self.result_data, 'travel_modes', self.i) == 'stationary' or
                individual(self.result_data, 'departure_statuses', self.i) == 'stationary'):
            return False
        return super().available and (self.result_pending or (
            individual(self.result_data, 'departure_statuses', self.i) in DEPARTURE_STATUSES
            and self.native_value is not None))


class MeetingStatus(MeetingEntity, SensorEntity):
    _attr_entity_category = EntityCategory.DIAGNOSTIC
    _attr_device_class = SensorDeviceClass.ENUM
    _attr_options = list(STATUSES)
    _attr_icon = 'mdi:map-search'

    def __init__(self, c, entry):
        super().__init__(c, entry, 'status', entity_domain='sensor')

    @property
    def native_value(self):
        if self.result_data.get('mode_change_pending'):
            return None
        value = self.result_data.get('status', 'initializing')
        return value if value in STATUSES else None

    @property
    def extra_state_attributes(self):
        return attributes(self.result_data, ('reason', 'bbox', 'osm_data_timestamp', 'osm_data_status', 'lower_bound_minutes',
            'upper_bound_minutes', 'lower_bound_seconds', 'upper_bound_seconds', 'bound_scope', 'boundary_escape_lower_seconds', 'boundary_checked',
            'trackers', 'settled', 'snap_m', 'fetch_failures', 'individual_seconds', 'individual_m', 'distance_m', *DETAILS))


class MeetingUncertainty(MeetingEntity, SensorEntity):
    _attr_entity_category = EntityCategory.DIAGNOSTIC
    _attr_device_class = SensorDeviceClass.DURATION
    _attr_native_unit_of_measurement = UnitOfTime.SECONDS
    _attr_icon = 'mdi:timer-alert-outline'

    def __init__(self, c, entry):
        super().__init__(c, entry, 'time_uncertainty', entity_domain='sensor', object_id='meeting_time_uncertainty')

    @property
    def native_value(self):
        return self.result_data.get('time_uncertainty_seconds')

    @property
    def available(self):
        # A valid nominal result with missing uncertainty is unknown, not offline.
        return super().available and (self.result_pending or self.result_data.get('minutes') is not None)


class ScheduleTimestamp(MeetingEntity, SensorEntity):
    """A native HA timestamp, with timezone-aware datetime state."""
    _attr_device_class = SensorDeviceClass.TIMESTAMP
    _attr_entity_registry_enabled_default = False

    @property
    def available(self):
        # A timestamp that does not apply is deliberately unavailable.
        return super().available and (self.result_pending or self.native_value is not None)

    @staticmethod
    def parse(value):
        if not isinstance(value, str):
            return None
        try:
            parsed = datetime.fromisoformat(value)
        except ValueError:
            return None
        return parsed if parsed.utcoffset() is not None else None


class MeetingTimestamp(ScheduleTimestamp):
    _attr_icon = 'mdi:clock-check-outline'

    def __init__(self, c, entry):
        super().__init__(c, entry, 'meeting_timestamp', entity_domain='sensor')

    @property
    def native_value(self):
        return self.parse(self.result_data.get('meeting_timestamp'))

    @property
    def extra_state_attributes(self):
        return {'schedule_kind': 'meeting'}


class DepartureTimestamp(ScheduleTimestamp):
    _attr_icon = 'mdi:clock-start'

    def __init__(self, c, entry, i):
        self.i = i
        super().__init__(c, entry, f'departure_{i+1}', entity_domain='sensor', object_id=f'departure_time_{i+1}')
        self._attr_translation_key = 'departure_time'
        self._attr_translation_placeholders = {'tracker': source_name(c, i)}

    @property
    def native_value(self):
        return self.parse(individual(self.result_data, 'departure_timestamps', self.i))

    @property
    def extra_state_attributes(self):
        return {'schedule_kind': 'departure',
                'source_tracker': getattr(self.coordinator,'requested_trackers',lambda:self.coordinator.trackers)()[self.i],
                'stationary': individual(self.result_data, 'speeds_kmh', self.i) == 0}
