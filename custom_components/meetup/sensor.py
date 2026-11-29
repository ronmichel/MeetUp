"""Expose estimates; bulky search diagnostics live on the status sensor."""
import logging
from datetime import datetime
from math import isfinite
from homeassistant.components.sensor import SensorEntity, SensorDeviceClass
from homeassistant.const import UnitOfTime
from homeassistant.helpers.entity import EntityCategory
from homeassistant.helpers import device_registry as dr, entity_registry as er
from .entity import MeetingEntity
from .const import DETAILS, STATUSES, DEPARTURE_STATUSES

_LOGGER = logging.getLogger(__name__)

# These are estimates of travel duration, not observations of completed trips.
# Keep their ordinary HA history, without implying measured long-term statistics.
def attributes(data, keys):
    return {k: data[k] for k in keys if k in data}


def individual(data, key, index):
    values = data.get(key)
    return values[index] if isinstance(values, (list, tuple)) and 0 <= index < len(values) else None


def source_name(coordinator, index):
    """Prefer the HA friendly name, even if a tracker has no GPS fix yet."""
    entity_id = getattr(coordinator,'requested_trackers',lambda:coordinator.trackers)()[index]
    if not entity_id: return str(index+1)
    hass = getattr(coordinator, 'hass', None)
    if hass is not None:
        state = hass.states.get(entity_id)
        if state is not None:
            name = state.attributes.get('friendly_name')
            if isinstance(name, str) and name.strip():
                return name.strip()
        entry = er.async_get(hass).async_get(entity_id)
        if entry is not None:
            for name in (entry.name, entry.original_name):
                if isinstance(name, str) and name.strip():
                    return name.strip()
            device_id = getattr(entry, 'device_id', None)
            if device_id:
                device = dr.async_get(hass).async_get(device_id)
                if device is not None:
                    for name in (device.name_by_user, device.name):
                        if isinstance(name, str) and name.strip():
                            return name.strip()
    return entity_id


async def async_setup_entry(hass, entry, async_add_entities):
    _LOGGER.debug('PLATFORM sensor setup: entry=%s', entry.entry_id)
    c = entry.runtime_data
    async_add_entities([MeetingTime(c, entry), MeetingStatus(c, entry), MeetingUncertainty(c, entry),
                        *[IndividualTime(c, entry, i) for i in range(len(c.trackers))],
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
        super().__init__(c, entry, 'meeting_time')

    @property
    def native_value(self):
        return rounded_seconds(self.result_data.get('travel_seconds'))

    @property
    def available(self):
        return super().available and (self.result_pending or self.native_value is not None)


class IndividualTime(MeetingEntity, SensorEntity):
    _attr_device_class = SensorDeviceClass.DURATION
    _attr_native_unit_of_measurement = UnitOfTime.SECONDS
    _attr_icon = 'mdi:walk'

    def __init__(self, c, entry, i):
        self.i = i
        super().__init__(c, entry, f'person_{i+1}')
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
        # Configuration metadata only; raw route data stays on MeetingStatus.
        mode=individual(self.result_data,'travel_modes',self.i)
        out={'source_tracker': getattr(self.coordinator,'requested_trackers',lambda:self.coordinator.trackers)()[self.i],
             'speed_kmh': None if mode=='car' else individual(self.result_data, 'speeds_kmh', self.i)}
        if mode is not None: out['travel_mode']=mode
        return out

    @property
    def icon(self):
        return {'car':'mdi:car', 'stationary':'mdi:map-marker'}.get(
            individual(self.result_data,'travel_modes',self.i), 'mdi:walk')


class DepartureStatus(MeetingEntity, SensorEntity):
    _attr_device_class = SensorDeviceClass.ENUM
    _attr_options = list(DEPARTURE_STATUSES)
    _attr_icon = 'mdi:walk'

    def __init__(self, c, entry, i):
        self.i = i
        super().__init__(c, entry, f'departure_status_{i+1}')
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
        super().__init__(c, entry, f'departure_delay_{i+1}')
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
        super().__init__(c, entry, 'status')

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
        super().__init__(c, entry, 'time_uncertainty')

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
        super().__init__(c, entry, 'meeting_timestamp')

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
        super().__init__(c, entry, f'departure_{i+1}')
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
