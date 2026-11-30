"""Four permanent entity slots; active routing still has 2–4 sources."""
from .const import DOMAIN,MAX_PERSONS

# Unique-id prefixes, not mutable entity IDs. The departure timestamp
# remains optional independently of slot activation.
SLOT_KEYS=('person','route','departure_status','departure_delay','departure',
           'coordinate_tracker','source','travel_mode','traffic_mode','walking_speed')


def slot_active(coordinator,index):
    return index<len(getattr(coordinator,'requested_trackers',lambda:coordinator.trackers)())


def slot_source(coordinator,index):
    trackers=getattr(coordinator,'requested_trackers',lambda:coordinator.trackers)()
    return trackers[index] if index<len(trackers) else ''


def preference(entry,key,default=None):
    return getattr(entry,'options',{}).get(key,getattr(entry,'data',{}).get(key,default))


def persist_preference(entity,entry,key,value):
    # A config entry owns the preference even when its entity is disabled
    # for longer than HA's RestoreEntity retention period.
    hass=getattr(entity,'hass',None)
    if hass is not None and hasattr(entry,'options') and preference(entry,key)!=value:
        hass.config_entries.async_update_entry(entry,options={**entry.options,key:value})


def sync_slot_registry(hass,entry,count):
    """Adjust existing registry entries before forwarding platforms.

    New entries get their default-disabled flag from MeetingEntity. Keep
    user-disabled entities disabled, and remember optional timestamps that
    were manually enabled before deactivating their slot.
    """
    from homeassistant.helpers import entity_registry as er
    registry=er.async_get(hass)
    disabler=er.RegistryEntryDisabler.INTEGRATION
    slots={f'{entry.entry_id}_{key}_{i}':(i,key=='departure')
           for i in range(1,MAX_PERSONS+1) for key in SLOT_KEYS}
    for item in er.async_entries_for_config_entry(registry,entry.entry_id):
        slot=slots.get(item.unique_id)
        if slot is None or item.platform!=DOMAIN:continue
        i,optional=slot
        marked=bool(item.options.get(DOMAIN,{}).get('slot_was_enabled'))
        if i>count:
            if item.disabled_by is None:
                if optional and not marked:
                    registry.async_update_entity_options(item.entity_id,DOMAIN,{'slot_was_enabled':True})
                registry.async_update_entity(item.entity_id,disabled_by=disabler)
        else:
            if item.disabled_by==disabler and (not optional or marked):
                registry.async_update_entity(item.entity_id,disabled_by=None)
            if marked:
                registry.async_update_entity_options(item.entity_id,DOMAIN,None)


def restore_slot_preferences(coordinator,entry):
    """Apply saved preferences before any platform is registered.

    A user may disable the corresponding select or switch independently;
    that must not alter the routing mode on restart.
    """
    for i in range(coordinator.person_count):
        mode=preference(entry,f'mode_{i+1}')
        traffic=preference(entry,f'traffic_{i+1}')
        if mode in ('stationary','walking','car','taxi'):
            coordinator.set_travel_mode(i,mode,restore=True)
        if type(traffic) is bool:
            coordinator.set_traffic(i,traffic,restore=True)
