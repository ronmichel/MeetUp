import logging
from .logutil import DetailLogger
from homeassistant.components.device_tracker import TrackerEntity, SourceType
from homeassistant.core import callback
from .entity import MeetingEntity, source_name
from .const import MAX_PERSONS
from .slots import slot_source,slot_controls_current


_LOGGER = logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)


async def async_setup_entry(hass,entry,async_add_entities):
    _DETAIL.debug("PLATFORM device_tracker setup: entry=%s",entry.entry_id)
    c=entry.runtime_data
    async_add_entities([MeetingTracker(c,entry),*[CoordinateTracker(c,entry,i) for i in range(MAX_PERSONS)]])


class MeetingTracker(MeetingEntity,TrackerEntity):
    _attr_source_type=SourceType.GPS
    _attr_icon='mdi:map-marker-account'
    def __init__(self,c,entry):
        super().__init__(c,entry,'location',entity_domain='device_tracker',object_id='meeting_point')
    @property
    def latitude(self):
        return self.result_data.get('latitude')
    @property
    def longitude(self):
        return self.result_data.get('longitude')
    @property
    def location_accuracy(self):
        # The HA TrackerEntity uses 0 as unknown by convention. Keep the
        # explicit estimate/unknown status available in extra attributes.
        value=self.result_data.get('meeting_accuracy_m')
        return int(value) if value is not None else 0
    @property
    def available(self):
        return super().available and (self.result_pending or (self.latitude is not None and self.longitude is not None))
    @property
    def state(self):
        # TrackerEntity may otherwise fall back to not_home without GPS.
        return None if self.result_pending else getattr(super(), 'state', None)
    def coordinator_state(self):
        return (self.available, getattr(self, 'state', None), self.latitude, self.longitude, self.location_accuracy, self.extra_state_attributes)
    @property
    def extra_state_attributes(self):
        d=self.result_data
        a=dict(super().extra_state_attributes or {})
        a.update({k:d[k] for k in ('fixed_target', 'calculation_mode', 'status', 'uncertainty_status') if k in d})
        a['route_available'] = d.get('individual_seconds') is not None
        if self.latitude is not None and self.longitude is not None:
            a['google_maps_url']=f'https://www.google.com/maps/search/?api=1&query={self.latitude:.7f},{self.longitude:.7f}'
            a['osm_url']=f'https://www.openstreetmap.org/?mlat={self.latitude:.7f}&mlon={self.longitude:.7f}#map=18/{self.latitude:.7f}/{self.longitude:.7f}'
        return a


class CoordinateTracker(MeetingEntity,TrackerEntity):
    """Live read-only mirror of a slot, independent of routing results."""
    _attr_source_type=SourceType.GPS
    _attr_icon='mdi:map-marker-account'

    def __init__(self,c,entry,i):
        self.i=i
        super().__init__(c,entry,f'coordinate_tracker_{i+1}',entity_domain='device_tracker',
                         object_id=f'coordinate_source_{i+1}')
        self._attr_translation_key='coordinate_source'
        self._attr_translation_placeholders={'tracker':source_name(c,i)}
        self._watched_source=None
        self._unsubscribe_source=None

    @property
    def source_entity(self):
        return slot_source(self.coordinator,self.i) if slot_controls_current(self.coordinator,self.i) else ''

    def _source_state(self):
        hass=getattr(self.coordinator,'hass',None)
        return hass.states.get(self.source_entity) if hass is not None and self.source_entity else None

    def _sample(self):
        state=self._source_state()
        if state is None:return None
        try:
            return self.coordinator.read_source(self.source_entity,state)
        except (KeyError,ValueError,TypeError,OverflowError):
            return None

    @property
    def latitude(self):
        sample=self._sample()
        return sample[0][0] if sample is not None else None

    @property
    def longitude(self):
        sample=self._sample()
        return sample[0][1] if sample is not None else None

    @property
    def location_accuracy(self):
        sample=self._sample()
        return (sample[1] or 0) if sample is not None else 0

    @property
    def entity_picture(self):
        state=self._source_state()
        return state.attributes.get('entity_picture') if state is not None else None

    @property
    def available(self):
        return self._sample() is not None

    @property
    def extra_state_attributes(self):
        return {'source_tracker':self.source_entity or None}

    def coordinator_state(self):
        return (self.source_entity,self._sample(),self.entity_picture,self.extra_state_attributes)

    def _unbind_source(self):
        if self._unsubscribe_source is not None:
            self._unsubscribe_source()
            self._unsubscribe_source=None

    @callback
    def _source_changed(self,event):
        self._handle_coordinator_update()

    @callback
    def _sync_source(self):
        self._handle_coordinator_update()

    @callback
    def _handle_coordinator_update(self):
        source=self.source_entity
        if source!=self._watched_source:
            self._unbind_source()
            self._watched_source=source
            if source:
                from homeassistant.helpers.event import async_track_state_change_event
                self._unsubscribe_source=async_track_state_change_event(self.hass,[source],self._source_changed)
        super()._handle_coordinator_update()

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        self.async_on_remove(self._unbind_source)
        self.async_on_remove(self.coordinator.add_mode_listener(self._sync_source))
        self._sync_source()
