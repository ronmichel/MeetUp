"""Native input-box controls for active source count and walking speed."""
from math import isfinite
from homeassistant.components.number import NumberEntity, NumberMode
from homeassistant.exceptions import HomeAssistantError
from .const import DEFAULT_PERSONS,DEFAULT_SPEED,MIN_PERSONS,MAX_PERSONS,entry_settings,is_zone_source
from .entity import MeetingEntity,source_name
from .config_flow import excluded_trackers,validate_sources
from .slots import slot_active,slot_source,preference,desired_count,desired_settings,notify_slot_edit,slot_controls_current,draft_source


async def async_setup_entry(hass,entry,async_add_entities):
    c=entry.runtime_data
    async_add_entities([SourceCount(c,entry),*[WalkingSpeed(c,entry,i) for i in range(MAX_PERSONS)]])


class ConfigNumber(MeetingEntity,NumberEntity):
    _attr_mode=NumberMode.BOX

    def __init__(self,c,entry,key):
        self._entry=entry
        super().__init__(c,entry,key,entity_domain='number')

    @property
    def available(self):
        return True

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))

    def _save(self,changes):
        options={**self._entry.options,**changes}
        if options!=self._entry.options:
            self.hass.config_entries.async_update_entry(self._entry,options=options)
            notify_slot_edit(self.coordinator)
            self._handle_coordinator_update()


class SourceCount(ConfigNumber):
    _attr_native_min_value=MIN_PERSONS
    _attr_native_max_value=MAX_PERSONS
    _attr_native_step=1
    _attr_icon='mdi:account-multiple'

    def __init__(self,c,entry):
        super().__init__(c,entry,'coordinate_source_count')

    @property
    def native_value(self):
        return desired_count(self._entry)

    async def async_set_native_value(self,value):
        if type(value) not in (int,float) or not isfinite(value) or not MIN_PERSONS<=value<=MAX_PERSONS or int(value)!=value:
            raise HomeAssistantError('Select an integer source count from 2 to 4')
        count=int(value)
        old=int(self.native_value)
        if old==count:return
        changes={'desired_person_count':count}
        proposed=entry_settings(self._entry.data,{**self._entry.options,'person_count':count})
        for i in range(1,count+1):proposed[f'tracker_{i}']=draft_source(self._entry,i-1)
        # Keep inactive slot preferences. If an active source was assigned
        # while another slot was disabled, clear only the newly activated
        # duplicate (or newly excluded feedback source).
        excluded=set(excluded_trackers(self.hass))
        used=set()
        for i in range(1,count+1):
            key=f'tracker_{i}'
            source=proposed.get(key,'')
            if i>old and source and (source in used or source in excluded):
                changes[f'draft_{key}']=proposed[key]=''
                source=''
            if source:used.add(source)
        if getattr(self.coordinator,'slot_configuration',None) is None and validate_sources(proposed,count,excluded,allow_unassigned=True):
            raise HomeAssistantError('Active sources must be distinct and cannot all be zones')
        # This is a draft count, not the routing dimension. The lifecycle
        # controller commits it only when every requested source is assigned.
        self._save(changes)


class WalkingSpeed(ConfigNumber):
    _attr_native_min_value=1.
    _attr_native_max_value=12.
    _attr_native_step=.1
    _attr_native_unit_of_measurement='km/h'
    _attr_icon='mdi:walk'

    def __init__(self,c,entry,i):
        self.i=i
        super().__init__(c,entry,f'walking_speed_{i+1}')
        self._attr_translation_key='walking_speed'
        self._attr_translation_placeholders={'tracker':source_name(c,i)}

    @property
    def available(self):
        return (slot_active(self.coordinator,self.i)
                and self.i<desired_count(self._entry)
                and slot_controls_current(self.coordinator,self.i)
                and not is_zone_source(slot_source(self.coordinator,self.i)))

    @property
    def native_value(self):
        return preference(self._entry,f'speed_{self.i+1}',DEFAULT_SPEED)

    async def async_set_native_value(self,value):
        if not self.available:
            raise HomeAssistantError('Walking speed is unavailable for this source')
        if type(value) not in (int,float) or not isfinite(value) or not 1<=value<=12:
            raise HomeAssistantError('Walking speed must be between 1 and 12 km/h')
        self._save({f'speed_{self.i+1}':float(value)})
