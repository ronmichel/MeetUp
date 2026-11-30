"""Traffic preference, shared by Car and Taxi."""
from homeassistant.components.switch import SwitchEntity
from homeassistant.helpers.restore_state import RestoreEntity, ExtraStoredData
from .entity import MeetingEntity
from .sensor import source_name
from .const import is_zone_source, MAX_PERSONS
from .slots import slot_active,slot_source,preference,persist_preference,slot_controls_current


async def async_setup_entry(hass, entry, async_add_entities):
    c=entry.runtime_data
    async_add_entities([TrafficMode(c,entry,i) for i in range(MAX_PERSONS)])


class ModeRestoreData(ExtraStoredData):
    def __init__(self,preference):
        self.preference=bool(preference)

    def as_dict(self):
        return {'preference':self.preference}


class TrafficMode(MeetingEntity, SwitchEntity, RestoreEntity):
    _attr_icon='mdi:traffic-light'
    mode='traffic'

    def __init__(self,c,entry,i):
        self.i=i
        self._entry=entry
        super().__init__(c,entry,f'traffic_mode_{i+1}',entity_domain='switch')
        self._attr_translation_key='traffic_mode'
        self._attr_translation_placeholders={'tracker':source_name(c,i)}

    @property
    def available(self):
        source=slot_source(self.coordinator,self.i)
        return slot_controls_current(self.coordinator,self.i) and bool(source) and not is_zone_source(source) and self.coordinator.requested_modes()[self.i]=='car'

    @property
    def is_on(self):
        return slot_active(self.coordinator,self.i) and self.coordinator.requested_traffic()[self.i]

    @property
    def extra_state_attributes(self):
        modes=getattr(self.coordinator,'traffic_modes',())
        return {'traffic_preference':bool(modes[self.i]) if len(modes)>self.i else bool(preference(self._entry,f'traffic_{self.i+1}',False))}

    def coordinator_state(self):
        return self.available,self.is_on,self.extra_state_attributes

    @property
    def extra_restore_state_data(self):
        return ModeRestoreData(self.extra_state_attributes['traffic_preference'])

    async def _restore_preference(self,key):
        saved=await self.async_get_last_extra_data()
        if saved is not None:
            value=saved.as_dict().get('preference')
            if type(value) is bool:return value
        previous=await self.async_get_last_state()
        value=getattr(previous,'attributes',{}).get(key)
        if type(value) is bool:return value
        state=previous.state if previous is not None else None
        return state=='on' if state in ('on','off') and not is_zone_source(slot_source(self.coordinator,self.i)) else None

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        saved=preference(self._entry,f'traffic_{self.i+1}')
        if type(saved) is not bool and slot_active(self.coordinator,self.i):
            saved=await self._restore_preference('traffic_preference')
        if slot_active(self.coordinator,self.i) and type(saved) is bool:self.coordinator.set_traffic(self.i,saved,restore=True)
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))
        self.async_write_ha_state()
        self._last_coordinator_signature=self.coordinator_state()

    async def async_turn_on(self,**kwargs):
        if self.available:
            self.coordinator.set_traffic(self.i,True)
            persist_preference(self,self._entry,f'traffic_{self.i+1}',True)

    async def async_turn_off(self,**kwargs):
        if self.available:
            self.coordinator.set_traffic(self.i,False)
            persist_preference(self,self._entry,f'traffic_{self.i+1}',False)
