"""One stable, native HA select per coordinate slot."""
from homeassistant.components.select import SelectEntity
from homeassistant.exceptions import HomeAssistantError
from homeassistant.core import callback
from homeassistant.helpers.restore_state import RestoreEntity, ExtraStoredData
from homeassistant.helpers.event import async_track_state_added_domain, async_track_state_removed_domain
from .entity import MeetingEntity
from .const import DEFAULT_SPEED, MAX_PERSONS, entry_settings, is_zone_source, configured_trackers
from .slots import slot_active,slot_source,preference,persist_preference,desired_count,desired_settings,notify_slot_edit,slot_controls_current,draft_source
from .config_flow import excluded_trackers, validate_sources
from .sensor import source_name

UNASSIGNED='__unassigned__'
DOMAINS=('person','device_tracker','zone')
TRAVEL_OPTIONS=('stationary','walking','car','taxi')


async def async_setup_entry(hass,entry,async_add_entities):
    c=entry.runtime_data
    async_add_entities([SourceSelect(c,entry,i) for i in range(MAX_PERSONS)]+
                       [TravelModeSelect(c,entry,i) for i in range(MAX_PERSONS)])


class SourceSelect(MeetingEntity,SelectEntity):
    _attr_icon='mdi:map-marker-account'

    def __init__(self,c,entry,i):
        self.i=i
        self._entry=entry
        super().__init__(c,entry,f'source_{i+1}',entity_domain='select',object_id=f'coordinate_source_{i+1}')
        # Always load these four setup controls. Registry hiding does not
        # trigger a reload; unavailable controls cannot change inactive slots.
        self._attr_entity_registry_enabled_default=True
        self._attr_entity_registry_visible_default=i<desired_count(entry)
        self._attr_translation_key='source'
        self._attr_translation_placeholders={'slot':str(i+1)}

    @property
    def available(self):
        return self.i<desired_count(self._entry)

    @property
    def current_option(self):
        return (draft_source(self._entry,self.i) if self.available else '') or UNASSIGNED

    @property
    def options(self):
        if not self.available:return [UNASSIGNED]
        selected=configured_trackers(desired_settings(self._entry))
        catalog=getattr(getattr(self.coordinator,'slot_configuration',None),'catalog',None)
        if catalog is None:
            candidates={s.entity_id for domain in DOMAINS for s in self.hass.states.async_all(domain)}
            excluded=set(excluded_trackers(self.hass))
        else:
            snapshot=catalog.snapshot()
            cache=getattr(self,'_source_options_cache',None)
            if cache is not None and cache[0] is snapshot and cache[1]==tuple(selected):return list(cache[2])
            candidates,excluded=map(set,snapshot)
        excluded.update(t for i,t in enumerate(selected) if i!=self.i and t)
        own=selected[self.i]
        if own: candidates.add(own)  # unavailable sources remain selectable
        if all(is_zone_source(t) for i,t in enumerate(selected) if i!=self.i):
            candidates={t for t in candidates if not is_zone_source(t)}
        result=[UNASSIGNED,*sorted(candidates-excluded|({own} if own else set()))]
        if catalog is not None:self._source_options_cache=(snapshot,tuple(selected),tuple(result))
        return result

    @property
    def extra_state_attributes(self):
        source=self.current_option
        state=self.hass.states.get(source) if hasattr(self.hass.states,'get') and source!=UNASSIGNED else None
        return {'source_tracker':source if source!=UNASSIGNED else None,
                'source_name':state.attributes.get('friendly_name',source) if state is not None else source if source!=UNASSIGNED else str(self.i+1)}

    def coordinator_state(self):
        return self.available,self.current_option,tuple(self.options),self.extra_state_attributes

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))
        if getattr(self.coordinator,'slot_configuration',None) is None:
            self.async_on_remove(async_track_state_added_domain(self.hass,DOMAINS,self._source_list_changed))
            self.async_on_remove(async_track_state_removed_domain(self.hass,DOMAINS,self._source_list_changed))

    @callback
    def _source_list_changed(self,event):
        self._handle_coordinator_update()

    async def async_select_option(self,option):
        if not self.available or option not in self.options:
            raise HomeAssistantError('Invalid or already selected coordinate source')
        entity='' if option==UNASSIGNED else option
        entry=self._entry
        settings=desired_settings(entry)
        if self.i>=settings['person_count']:
            raise HomeAssistantError('Coordinate slot is inactive')
        key=f'tracker_{self.i+1}';speed=f'speed_{self.i+1}'
        if settings.get(key,'')==entity: return
        settings[key]=entity
        # Keep the mobile walking preference when a slot temporarily uses a zone.
        mobile_speed=entry.options.get(speed,entry.data.get(speed,DEFAULT_SPEED)) or DEFAULT_SPEED
        if not is_zone_source(entity) and not settings.get(speed):
            settings[speed]=mobile_speed
        if validate_sources(settings,settings['person_count'],excluded_trackers(self.hass),allow_unassigned=True):
            raise HomeAssistantError('Invalid or duplicate coordinate source')
        # Persist through the normal options listener, which applies this change
        # in-place. No RestoreEntity race and no separate helper configuration.
        write_key=f'draft_{key}' if getattr(self.coordinator,'slot_configuration',None) is not None else key
        options={**entry.options,write_key:entity,speed:mobile_speed if is_zone_source(entity) else settings.get(speed,DEFAULT_SPEED)}
        self.hass.config_entries.async_update_entry(entry,options=options)
        notify_slot_edit(self.coordinator)


class TravelModeRestoreData(ExtraStoredData):
    def __init__(self,preference):
        self.preference=preference

    def as_dict(self):
        return {'preference':self.preference}


class TravelModeSelect(MeetingEntity,SelectEntity,RestoreEntity):
    """Four UI options, mapped onto the existing three routing profiles."""

    def __init__(self,c,entry,i):
        self.i=i
        self._entry=entry
        super().__init__(c,entry,f'travel_mode_{i+1}',entity_domain='select')
        self._attr_translation_key='travel_mode'
        self._attr_translation_placeholders={'tracker':source_name(c,i)}

    @property
    def available(self):
        return slot_controls_current(self.coordinator,self.i) and bool(slot_source(self.coordinator,self.i))

    @property
    def options(self):
        return [] if not slot_active(self.coordinator,self.i) else ['stationary'] if self.coordinator.requested_source_is_zone(self.i) else list(TRAVEL_OPTIONS)

    @property
    def current_option(self):
        if not slot_active(self.coordinator,self.i):return None
        mode=self.coordinator.requested_modes()[self.i]
        return 'taxi' if mode=='car' and self.coordinator.requested_mixed_routing()[self.i] else mode

    @property
    def icon(self):
        return {'stationary':'mdi:map-marker','walking':'mdi:walk','car':'mdi:car','taxi':'mdi:taxi'}.get(self.current_option,'mdi:walk')

    @property
    def extra_restore_state_data(self):
        # A forced stationary zone or unavailable source must not overwrite
        # the latent mobile selection on shutdown.
        return TravelModeRestoreData(self.coordinator.travel_mode_preference(self.i) if slot_active(self.coordinator,self.i) else preference(self._entry,f'mode_{self.i+1}','walking'))

    def coordinator_state(self):
        return self.available,self.current_option,tuple(self.options),self.extra_restore_state_data.preference

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        mode=preference(self._entry,f'mode_{self.i+1}')
        if mode not in TRAVEL_OPTIONS and slot_active(self.coordinator,self.i):
            saved=await self.async_get_last_extra_data()
            mode=saved.as_dict().get('preference') if saved is not None else None
        if mode not in TRAVEL_OPTIONS and slot_active(self.coordinator,self.i):
            previous=await self.async_get_last_state()
            if previous is not None and previous.state in TRAVEL_OPTIONS and not self.coordinator.requested_source_is_zone(self.i):
                mode=previous.state
        if slot_active(self.coordinator,self.i) and mode in TRAVEL_OPTIONS:
            self.coordinator.set_travel_mode(self.i,mode,restore=True)
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))
        self.async_write_ha_state()
        self._last_coordinator_signature=self.coordinator_state()

    async def async_select_option(self,option):
        if not self.available or option not in self.options:
            raise HomeAssistantError('Invalid travel mode for the selected coordinate source')
        if self.coordinator.requested_source_is_zone(self.i):return
        self.coordinator.set_travel_mode(self.i,option)
        persist_preference(self,self._entry,f'mode_{self.i+1}',option)
