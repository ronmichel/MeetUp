"""MeetUp integration."""
import logging
from .logutil import DetailLogger
import shutil
from pathlib import Path
from homeassistant.helpers import config_validation as cv
from .const import PLATFORMS, DOMAIN
from .slots import sync_slot_registry,restore_slot_preferences,sync_source_controls,desired_count,SlotConfiguration
from .coordinator import MeetingCoordinator
from .tile_grid import CACHE_SCHEMA

_LOGGER = logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)
CONFIG_SCHEMA = cv.config_entry_only_config_schema(DOMAIN)


async def async_setup(hass, config):
    """Register manual maintenance actions; require a specific config entry."""
    import voluptuous as vol
    from homeassistant.exceptions import HomeAssistantError
    from homeassistant.config_entries import ConfigEntryState
    from homeassistant.helpers.service import async_register_admin_service

    async def dispatch(call):
        entry=hass.config_entries.async_get_entry(call.data['config_entry_id'])
        if (entry is None or entry.domain != DOMAIN or entry.state is not ConfigEntryState.LOADED
                or not getattr(entry, 'runtime_data', None)):
            raise HomeAssistantError('MeetUp entry is not loaded')
        coordinator=entry.runtime_data
        if call.service=='clear_cache':
            await coordinator.clear_cached_maps()
        else:
            await coordinator.force_recalculate()

    schema=vol.Schema({vol.Required('config_entry_id'):str})
    hass.services.async_register(DOMAIN,'recalculate',dispatch,schema=schema)
    async_register_admin_service(hass,DOMAIN,'clear_cache',dispatch,schema=schema)
    return True


async def async_setup_entry(hass, entry):
    _LOGGER.debug('SETUP begin: entry=%s title=%r', entry.entry_id, entry.title)
    coordinator = MeetingCoordinator(hass, entry)
    entry.runtime_data = coordinator
    try:
        restore_slot_preferences(coordinator,entry)
        sync_slot_registry(hass,entry,coordinator.person_count)
        coordinator.slot_configuration=SlotConfiguration(hass,entry,coordinator)
        _DETAIL.debug('SETUP forwarding platforms: %r', PLATFORMS)
        await hass.config_entries.async_forward_entry_setups(entry, PLATFORMS)
        _DETAIL.debug('SETUP platforms forwarded; starting listeners')
        entry.async_on_unload(coordinator.start())
        entry.async_on_unload(entry.add_update_listener(_reload))
        entry.async_on_unload(coordinator.slot_configuration.close)
        coordinator.slot_configuration.start()
        coordinator.slot_configuration.changed()
        _DETAIL.debug('SETUP scheduling initial refresh')
        entry.async_create_background_task(hass, coordinator.async_request_refresh(), 'initial OSM meeting calculation')
    except BaseException:
        # HA may never call async_unload_entry on a failed/cancelled setup.
        # Release just this registration; in-flight shared clients retain
        # their ledger owner through the existing deferred-release mechanism.
        controller=getattr(coordinator,'slot_configuration',None)
        if controller is not None:controller.close()
        if hasattr(coordinator,'async_stop_sources'): await coordinator.async_stop_sources()
        from .traffic.client import release_client
        release_client(hass,getattr(coordinator,'traffic_client',None),entry.entry_id)
        release=getattr(getattr(coordinator,"tile_disk",None),"release",None)
        if release is not None:release(entry.entry_id)
        raise
    _LOGGER.debug('SETUP complete: entry=%s', entry.entry_id)
    return True


async def _reload(hass, entry):
    from .const import entry_settings
    coordinator=getattr(entry,'runtime_data',None)
    controller=getattr(coordinator,'slot_configuration',None)
    if controller is not None:
        if controller.closed or controller.global_reload_requested:return
        from .const import DEFAULTS
        current=coordinator._configured_settings
        proposed=entry_settings(entry.data,entry.options)
        if all(current.get(k)==proposed.get(k) for k in DEFAULTS):
            controller.changed()
            return
        controller.global_reload_requested=True
    elif coordinator is not None and coordinator.request_source_settings(entry_settings(entry.data,entry.options)):
        return
    _LOGGER.debug('RELOAD requested: entry=%s', entry.entry_id)
    try:
        ok=await hass.config_entries.async_reload(entry.entry_id)
        if not ok and controller is not None:controller.global_reload_failed()
    except Exception:
        if controller is not None:controller.global_reload_failed()
        raise
    finally:
        if controller is not None:controller.global_reload_requested=False


async def async_unload_entry(hass, entry):
    _LOGGER.debug('UNLOAD begin: entry=%s', entry.entry_id)
    coordinator=getattr(entry,'runtime_data',None)
    controller=getattr(coordinator,'slot_configuration',None)
    if controller is not None:controller.close()
    try:
        result = await hass.config_entries.async_unload_platforms(entry, PLATFORMS)
    except BaseException:
        if controller is not None:controller.resume()
        raise
    if not result and controller is not None:controller.resume()
    if result:
        if coordinator is not None and hasattr(coordinator,'async_stop_sources'): await coordinator.async_stop_sources()
        disk=getattr(coordinator,'prepared_disk',None)
        if disk is not None:
            await hass.async_add_executor_job(disk.invalidate)
        from .traffic.client import release_client
        release_client(hass,getattr(getattr(entry,'runtime_data',None),'traffic_client',None),entry.entry_id)
        release=getattr(getattr(coordinator,'tile_disk',None),'release',None)
        if release is not None:release(entry.entry_id)
    _LOGGER.debug('UNLOAD complete: entry=%s result=%s', entry.entry_id, result)
    return result


async def async_remove_entry(hass, entry):
    from homeassistant.helpers.storage import Store
    _LOGGER.debug('REMOVE deleting map and budget: entry=%s', entry.entry_id)
    await Store(hass, 1, f'{DOMAIN}.{entry.entry_id}.{CACHE_SCHEMA}').async_remove()
    # Removal only: discard obsolete active indices without reading them.
    for suffix in ('', '.xyz13'):
        await Store(hass, 1, f'{DOMAIN}.{entry.entry_id}{suffix}').async_remove()
    await Store(hass, 1, f'{DOMAIN}.{entry.entry_id}.budget').async_remove()
    last=not any(other.entry_id!=entry.entry_id for other in hass.config_entries.async_entries(DOMAIN))
    shared=hass.data.get('meetup_osm_disks',{})
    # Never remove a shared cache while any other config entry exists, even
    # if disabled. Retain registry objects but reset their cached disk stats.
    def remove_tiles():
        roots=[Path(hass.config.path('.storage',f'{DOMAIN}.{entry.entry_id}.tiles'))]
        if last and not any(disk.has_owners() for disk in tuple(shared.values())):
            roots.append(Path(hass.config.path('.storage',f'{DOMAIN}.shared.tiles')))
        for root in roots:
            try:
                if root.exists(): shutil.rmtree(root)
            except OSError:
                _LOGGER.warning("Unable to remove tile cache %s", root, exc_info=True)
        if len(roots)>1:
            for disk in shared.values(): disk._stats=None
    await hass.async_add_executor_job(remove_tiles)
    _LOGGER.debug('REMOVE complete')
