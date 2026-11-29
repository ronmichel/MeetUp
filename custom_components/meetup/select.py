"""One stable, native HA select per coordinate slot."""
from homeassistant.components.select import SelectEntity
from homeassistant.exceptions import HomeAssistantError
from homeassistant.core import callback
from homeassistant.helpers.event import async_track_state_added_domain, async_track_state_removed_domain
from .entity import MeetingEntity
from .const import DEFAULT_SPEED, entry_settings, is_zone_source, configured_trackers
from .config_flow import excluded_trackers, validate_sources
from .sensor import source_name

UNASSIGNED='__unassigned__'
DOMAINS=('person','device_tracker','zone')


async def async_setup_entry(hass,entry,async_add_entities):
    c=entry.runtime_data
    async_add_entities([SourceSelect(c,entry,i) for i in range(len(c.trackers))])


class SourceSelect(MeetingEntity,SelectEntity):
    _attr_icon='mdi:map-marker-account'

    def __init__(self,c,entry,i):
        self.i=i
        self._entry=entry
        super().__init__(c,entry,f'source_{i+1}')
        self._attr_translation_key='source'
        self._attr_translation_placeholders={'slot':str(i+1)}

    @property
    def available(self):
        return True

    @property
    def current_option(self):
        return self.coordinator.requested_trackers()[self.i] or UNASSIGNED

    @property
    def options(self):
        selected=configured_trackers(entry_settings(self._entry.data,self._entry.options))
        excluded=set(excluded_trackers(self.hass))|{t for i,t in enumerate(selected) if i!=self.i and t}
        candidates={s.entity_id for domain in DOMAINS for s in self.hass.states.async_all(domain)}
        own=selected[self.i]
        if own: candidates.add(own)  # unavailable sources remain selectable
        if all(is_zone_source(t) for i,t in enumerate(selected) if i!=self.i):
            candidates={t for t in candidates if not is_zone_source(t)}
        return [UNASSIGNED,*sorted(candidates-excluded|({own} if own else set()))]

    @property
    def extra_state_attributes(self):
        return {'source_tracker':self.coordinator.requested_trackers()[self.i] or None,
                'source_name':source_name(self.coordinator,self.i)}

    def coordinator_state(self):
        return self.current_option,tuple(self.options),self.extra_state_attributes

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))
        self.async_on_remove(async_track_state_added_domain(self.hass,DOMAINS,self._source_list_changed))
        self.async_on_remove(async_track_state_removed_domain(self.hass,DOMAINS,self._source_list_changed))

    @callback
    def _source_list_changed(self,event):
        self._handle_coordinator_update()

    async def async_select_option(self,option):
        if option not in self.options:
            raise HomeAssistantError('Invalid or already selected coordinate source')
        entity='' if option==UNASSIGNED else option
        entry=self._entry
        settings=entry_settings(entry.data,entry.options)
        key=f'tracker_{self.i+1}';speed=f'speed_{self.i+1}'
        if settings.get(key,'')==entity: return
        settings[key]=entity
        # Keep the mobile walking preference when a slot temporarily uses a zone.
        mobile_speed=entry.options.get(speed,entry.data.get(speed,DEFAULT_SPEED)) or DEFAULT_SPEED
        if not is_zone_source(entity) and not settings.get(speed):
            settings[speed]=mobile_speed
        if validate_sources(settings,len(self.coordinator.trackers),excluded_trackers(self.hass),allow_unassigned=True):
            raise HomeAssistantError('Invalid or duplicate coordinate source')
        # Persist through the normal options listener, which applies this change
        # in-place. No RestoreEntity race and no separate helper configuration.
        options={**entry.options,key:entity,speed:mobile_speed if is_zone_source(entity) else settings.get(speed,DEFAULT_SPEED)}
        self.hass.config_entries.async_update_entry(entry,options=options)
