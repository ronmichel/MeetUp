"""Shared entity identity and lightweight update handling."""
import logging
from .logutil import DetailLogger
from copy import deepcopy
from homeassistant.core import callback
from homeassistant.const import MATCH_ALL
from homeassistant.helpers.device_registry import DeviceInfo, DeviceEntryType
from homeassistant.helpers import device_registry as dr, entity_registry as er
from homeassistant.helpers.update_coordinator import CoordinatorEntity
from .const import DOMAIN, ATTRIBUTION, VERSION
from .slots import slot_active,slot_source,pending_slot_data

_LOGGER = logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)


def source_name(coordinator, index):
    """Prefer the HA friendly name, even if a tracker has no GPS fix yet."""
    entity_id = slot_source(coordinator,index)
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


class MeetingEntity(CoordinatorEntity):
    _attr_has_entity_name = True
    _attr_attribution = ATTRIBUTION
    # History retains the native state and HA's essential metadata, not our
    # auxiliary diagnostics. Suppressing changing states is a separate concern.
    _unrecorded_attributes = frozenset({MATCH_ALL})

    def __init__(self, coordinator, entry, key, *, entity_domain=None, object_id=None):
        super().__init__(coordinator)
        if hasattr(self,'i') and not slot_active(coordinator,self.i):
            self._attr_entity_registry_visible_default=False
        self._attr_unique_id = f'{entry.entry_id}_{key}'
        # HA treats a pre-registration entity_id as a suggestion. The
        # registry remains authoritative for existing entries and resolves
        # collisions across independent MeetUp configurations. Never derive
        # this suggestion from a source name, language or device title.
        if entity_domain is not None:
            self.entity_id = f'{entity_domain}.{DOMAIN}_{object_id or key}'
        self._attr_translation_key = key
        self._attr_device_info = DeviceInfo(
            identifiers={(DOMAIN, entry.entry_id)}, name=entry.title,
            manufacturer='OpenStreetMap / local routing', model='Minimax travel-time rendezvous',
            entry_type=DeviceEntryType.SERVICE, sw_version=VERSION)

    @property
    def result_data(self):
        return pending_slot_data(self.coordinator) or self.coordinator.data or {}

    @property
    def result_pending(self):
        data = self.result_data
        return bool(data.get('mode_change_pending') or data.get('traffic_result_hidden') or data.get('slot_configuration_pending'))

    @property
    def available(self):
        # HA represents a None native value on an available entity as unknown.
        return (not hasattr(self,'i') or slot_active(self.coordinator,self.i)) and (self.result_pending or super().available)

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        _DETAIL.debug('ENTITY registered: %s', self.entity_id)

    def coordinator_state(self):
        """Only the dynamic fields published by this particular entity."""
        return self.available, getattr(self, 'native_value', None), self.extra_state_attributes

    def sync_source_name(self):
        """Update only the integration-provided name; never rename entity IDs."""
        placeholders=getattr(self,'_attr_translation_placeholders',{})
        if 'tracker' not in placeholders or not hasattr(self,'i'):
            return False
        name=source_name(self.coordinator,self.i)
        if name==placeholders['tracker']: return False
        self._attr_translation_placeholders={**placeholders,'tracker':name}
        # HA caches the translated name and placeholders on the Entity.
        self.__dict__.pop('translation_placeholders',None)
        self.__dict__.pop('name',None)
        registry=er.async_get(self.hass)
        registered=registry.async_get(self.entity_id)
        if registered is not None and registered.original_name!=self.name:
            registry.async_update_entity(self.entity_id,original_name=self.name)
        return True

    @callback
    def _handle_coordinator_update(self):
        # Coordinator equality covers all entities together. A change to a
        # different sensor's diagnostics must not write this entity again.
        name_changed=self.sync_source_name()
        signature = self.coordinator_state()
        if not name_changed and signature == getattr(self, '_last_coordinator_signature', None):
            return
        super()._handle_coordinator_update()
        # Own the values; a later mutation of coordinator data cannot mutate
        # the comparison baseline. Cache only after a successful write.
        self._last_coordinator_signature = deepcopy(signature)
        _DETAIL.debug('ENTITY publish: entity=%s available=%s status=%s',
                      self.entity_id, self.available, self.result_data.get('status'))
