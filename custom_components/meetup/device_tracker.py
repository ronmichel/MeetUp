import logging
from .logutil import DetailLogger
from homeassistant.components.device_tracker import TrackerEntity, SourceType
from .entity import MeetingEntity


_LOGGER = logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)


async def async_setup_entry(hass,entry,async_add_entities):
    _DETAIL.debug("PLATFORM device_tracker setup: entry=%s",entry.entry_id)
    async_add_entities([MeetingTracker(entry.runtime_data,entry)])


class MeetingTracker(MeetingEntity,TrackerEntity):
    _attr_source_type=SourceType.GPS
    _attr_icon='mdi:map-marker-account'
    def __init__(self,c,entry):
        super().__init__(c,entry,'location')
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
