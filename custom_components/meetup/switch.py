"""Mutually exclusive per-person travel mode controls."""
from homeassistant.components.switch import SwitchEntity
from homeassistant.helpers.restore_state import RestoreEntity, ExtraStoredData
from .entity import MeetingEntity
from .sensor import source_name
from .const import is_zone_source


async def async_setup_entry(hass, entry, async_add_entities):
    c = entry.runtime_data
    async_add_entities([cls(c, entry, i) for i in range(len(c.trackers))
                        for cls in (CarMode, StationaryMode, TrafficMode, MixedRouting)])


class ModeRestoreData(ExtraStoredData):
    def __init__(self,preference):
        self.preference=bool(preference)

    def as_dict(self):
        return {'preference':self.preference}


class ModeSwitch(MeetingEntity, SwitchEntity, RestoreEntity):
    def __init__(self, c, entry, i):
        self.i = i
        key = self.mode + '_mode'
        super().__init__(c, entry, f'{key}_{i+1}', entity_domain='switch')
        self._attr_translation_key = key
        self._attr_translation_placeholders = {'tracker': source_name(c, i)}

    @property
    def available(self):
        return bool(getattr(self.coordinator,'requested_trackers',lambda:self.coordinator.trackers)()[self.i]) and not is_zone_source(getattr(self.coordinator,'requested_trackers',lambda:self.coordinator.trackers)()[self.i])

    @property
    def is_on(self):
        return self.coordinator.requested_modes()[self.i] == self.mode

    @property
    def extra_state_attributes(self):
        modes=getattr(self.coordinator,'car_modes' if self.mode=='car' else 'stationary_modes',())
        return {'mode_preference':bool(modes[self.i]) if len(modes)>self.i else False}

    def coordinator_state(self):
        return (self.available, self.is_on, self.extra_state_attributes)

    @property
    def extra_restore_state_data(self):
        # HA omits extra_state_attributes for unavailable entities; the
        # RestoreEntity extra-data channel preserves the latent preference.
        key={'traffic':'traffic_preference','mixed_routing':'mixed_routing_preference'}.get(self.mode,'mode_preference')
        return ModeRestoreData(self.extra_state_attributes[key])

    async def _restore_preference(self,key):
        saved=await self.async_get_last_extra_data()
        if saved is not None:
            value=saved.as_dict().get('preference')
            if type(value) is bool: return value
        previous=await self.async_get_last_state()
        value=getattr(previous,'attributes',{}).get(key)
        if type(value) is bool: return value
        state=previous.state if previous is not None else None
        return state=='on' if state in ('on','off') and not is_zone_source(self.coordinator.trackers[self.i]) else None

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        self.coordinator.restore_mode(self.i,self.mode,await self._restore_preference('mode_preference'))
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))
        self.async_write_ha_state()
        self._last_coordinator_signature = self.coordinator_state()

    async def async_turn_on(self, **kwargs):
        self.coordinator.set_mode(self.i, self.mode, True)

    async def async_turn_off(self, **kwargs):
        self.coordinator.set_mode(self.i, self.mode, False)


class CarMode(ModeSwitch):
    mode = 'car'
    _attr_icon = 'mdi:car'


class StationaryMode(ModeSwitch):
    mode = 'stationary'
    _attr_icon = 'mdi:map-marker'


class TrafficMode(ModeSwitch):
    mode = 'traffic'
    _attr_icon = 'mdi:traffic-light'

    @property
    def available(self):
        return super().available and self.coordinator.requested_modes()[self.i]=='car'

    @property
    def is_on(self):
        return self.coordinator.requested_traffic()[self.i]

    @property
    def extra_state_attributes(self):
        modes=getattr(self.coordinator,'traffic_modes',())
        return {'traffic_preference':bool(modes[self.i]) if len(modes)>self.i else False}

    async def async_added_to_hass(self):
        await MeetingEntity.async_added_to_hass(self)
        preference=await self._restore_preference('traffic_preference')
        if type(preference) is bool: self.coordinator.set_traffic(self.i,preference,restore=True)
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))
        self.async_write_ha_state()
        self._last_coordinator_signature=self.coordinator_state()

    def coordinator_state(self):
        return (self.available,self.is_on,self.extra_state_attributes)

    async def async_turn_on(self,**kwargs):
        self.coordinator.set_traffic(self.i,True)

    async def async_turn_off(self,**kwargs):
        self.coordinator.set_traffic(self.i,False)


class MixedRouting(ModeSwitch):
    """Allow physical walking to a car attachment; fixed targets are independent."""
    mode = 'mixed_routing'
    _attr_icon = 'mdi:walk'

    @property
    def available(self):
        return super().available and self.coordinator.requested_modes()[self.i]=='car'

    @property
    def is_on(self):
        return self.coordinator.requested_mixed_routing()[self.i]

    @property
    def extra_state_attributes(self):
        modes=getattr(self.coordinator,'mixed_routing_modes',())
        return {'mixed_routing_preference':bool(modes[self.i]) if len(modes)>self.i else False}

    async def async_added_to_hass(self):
        await MeetingEntity.async_added_to_hass(self)
        preference=await self._restore_preference('mixed_routing_preference')
        if type(preference) is bool: self.coordinator.set_mixed_routing(self.i,preference,restore=True)
        self.async_on_remove(self.coordinator.add_mode_listener(self._handle_coordinator_update))
        self.async_write_ha_state()
        self._last_coordinator_signature=self.coordinator_state()

    async def async_turn_on(self,**kwargs):
        self.coordinator.set_mixed_routing(self.i,True)

    async def async_turn_off(self,**kwargs):
        self.coordinator.set_mixed_routing(self.i,False)
