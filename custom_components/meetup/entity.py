"""Shared entity identity and lightweight update handling."""
import logging
from copy import deepcopy
from homeassistant.core import callback
from homeassistant.const import MATCH_ALL
from homeassistant.helpers.device_registry import DeviceInfo, DeviceEntryType
from homeassistant.helpers.update_coordinator import CoordinatorEntity
from .const import DOMAIN, ATTRIBUTION, VERSION

_LOGGER = logging.getLogger(__name__)


class MeetingEntity(CoordinatorEntity):
    _attr_has_entity_name = True
    _attr_attribution = ATTRIBUTION
    # History retains the native state and HA's essential metadata, not our
    # auxiliary diagnostics. Suppressing changing states is a separate concern.
    _unrecorded_attributes = frozenset({MATCH_ALL})

    def __init__(self, coordinator, entry, key):
        super().__init__(coordinator)
        self._attr_unique_id = f'{entry.entry_id}_{key}'
        self._attr_translation_key = key
        self._attr_device_info = DeviceInfo(
            identifiers={(DOMAIN, entry.entry_id)}, name=entry.title,
            manufacturer='OpenStreetMap / local routing', model='Minimax travel-time rendezvous',
            entry_type=DeviceEntryType.SERVICE, sw_version=VERSION)

    @property
    def result_data(self):
        return self.coordinator.data or {}

    @property
    def result_pending(self):
        data = self.result_data
        return bool(data.get('mode_change_pending') or data.get('traffic_result_hidden'))

    @property
    def available(self):
        # HA represents a None native value on an available entity as unknown.
        return self.result_pending or super().available

    async def async_added_to_hass(self):
        await super().async_added_to_hass()
        _LOGGER.debug('ENTITY registered: %s', self.entity_id)

    def coordinator_state(self):
        """Only the dynamic fields published by this particular entity."""
        return self.available, getattr(self, 'native_value', None), self.extra_state_attributes

    @callback
    def _handle_coordinator_update(self):
        # Coordinator equality covers all entities together. A change to a
        # different sensor's diagnostics must not write this entity again.
        signature = self.coordinator_state()
        if signature == getattr(self, '_last_coordinator_signature', None):
            return
        super()._handle_coordinator_update()
        # Own the values; a later mutation of coordinator data cannot mutate
        # the comparison baseline. Cache only after a successful write.
        self._last_coordinator_signature = deepcopy(signature)
        _LOGGER.debug('ENTITY publish: entity=%s available=%s status=%s',
                      self.entity_id, self.available, self.result_data.get('status'))
