"""Four permanent entity slots; active routing still has 2–4 sources."""
from .const import DOMAIN,MAX_PERSONS,DEFAULT_PERSONS,entry_settings,configured_trackers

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


def desired_count(entry):
    return preference(entry,'desired_person_count',preference(entry,'person_count',DEFAULT_PERSONS))


def desired_settings(entry):
    return entry_settings(entry.data,{**entry.options,'person_count':desired_count(entry)})


def pending_slot_data(coordinator):
    controller=getattr(coordinator,'slot_configuration',None)
    if controller is None:return None
    return controller.pending_data()


def slot_controls_current(coordinator,index):
    """Do not edit/mirror an obsolete active source during a draft change."""
    controller=getattr(coordinator,'slot_configuration',None)
    if controller is None:return True
    entry=controller.entry
    return (index<desired_count(entry) and
            preference(entry,f'tracker_{index+1}','')==slot_source(coordinator,index))


def notify_slot_edit(coordinator):
    controller=getattr(coordinator,'slot_configuration',None)
    if controller is not None:controller.changed()


def sync_source_controls(hass,entry,count):
    """Hide inactive setup controls, without enabling a disabled entity live."""
    from homeassistant.helpers import entity_registry as er
    registry=er.async_get(hass)
    slots={f'{entry.entry_id}_source_{i}':i for i in range(1,MAX_PERSONS+1)}
    hider=er.RegistryEntryHider.INTEGRATION
    for item in er.async_entries_for_config_entry(registry,entry.entry_id):
        i=slots.get(item.unique_id)
        if i is None or item.platform!=DOMAIN:continue
        if i>count and item.hidden_by is None:
            registry.async_update_entity(item.entity_id,hidden_by=hider)
        elif i<=count and item.hidden_by==hider:
            registry.async_update_entity(item.entity_id,hidden_by=None)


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
    enabled=False
    for item in er.async_entries_for_config_entry(registry,entry.entry_id):
        slot=slots.get(item.unique_id)
        if slot is None or item.platform!=DOMAIN:continue
        i,optional=slot
        # Setup selects must be available before a new solver can be started.
        if item.unique_id==f'{entry.entry_id}_source_{i}':
            if item.disabled_by==disabler:
                registry.async_update_entity(item.entity_id,disabled_by=None)
                enabled=True
            continue
        marked=bool(item.options.get(DOMAIN,{}).get('slot_was_enabled'))
        if i>count:
            if item.disabled_by is None:
                if optional and not marked:
                    registry.async_update_entity_options(item.entity_id,DOMAIN,{'slot_was_enabled':True})
                registry.async_update_entity(item.entity_id,disabled_by=disabler)
        else:
            if item.disabled_by==disabler and (not optional or marked):
                registry.async_update_entity(item.entity_id,disabled_by=None)
                enabled=True
            if marked:
                registry.async_update_entity_options(item.entity_id,DOMAIN,None)
    return enabled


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


class SlotConfiguration:
    """Stage input edits separately from the immutable live routing dimension.

    Re-enabling registry entries schedules a native HA reload (30 seconds on
    current Core). Do not schedule a competing explicit reload. If no entry
    needed enabling, schedule one ourselves. No private HA reload hooks.
    """
    DEBOUNCE_SECONDS=2.

    def __init__(self,hass,entry,coordinator):
        self.hass=hass
        self.entry=entry
        self.coordinator=coordinator
        self.timer=None
        self.signature=None
        self.was_pending=False
        self.reload_requested=False
        self.prepared_count=coordinator.person_count
        self.closed=False

    def pending_data(self):
        desired=desired_count(self.entry)
        active=self.coordinator.person_count
        if desired==active and not self.reload_requested:
            return None
        trackers=configured_trackers(desired_settings(self.entry))
        missing=[i+1 for i,t in enumerate(trackers) if not t]
        return {'status':'waiting_for_sources' if missing else 'initializing',
                'reason':'Select all requested coordinate sources' if missing else 'Coordinate source configuration changing',
                'slot_configuration_pending':True,'route_available':False,
                'person_count':active,'desired_person_count':desired,
                'unassigned_source_slots':missing}

    def _cancel_timer(self):
        if self.timer is not None:
            self.timer.cancel()
            self.timer=None

    def close(self):
        self.closed=True
        self._cancel_timer()

    def resume(self):
        """Resume staging if Home Assistant could not unload the platforms."""
        if not self.closed:return
        self.closed=False
        self.signature=None
        self.changed()

    def changed(self):
        """Synchronous staging; called both by controls and the options listener."""
        # Ignore option callbacks from an unloading/obsolete coordinator.
        if self.closed:return True
        desired=desired_count(self.entry)
        trackers=tuple(configured_trackers(desired_settings(self.entry)))
        sig=(desired,trackers)
        pending=desired!=self.coordinator.person_count or self.reload_requested
        if sig!=self.signature or pending!=self.was_pending:
            previous=self.signature
            self.signature=sig
            self._cancel_timer()
            if previous is None or previous[0]!=desired:
                sync_source_controls(self.hass,self.entry,desired)
            transition=pending!=self.was_pending
            self.was_pending=pending
            if transition:
                # The existing generation/cancellation mechanism invalidates
                # a running worker; its next refresh is gated by pending_data.
                self.coordinator._mode_changed()
            else:
                notify=getattr(self.coordinator,'async_update_listeners',None)
                if notify is not None:notify()
                # Coordinate mirrors also need to rebind when a draft edit
                # changes which of the applied sources may still be shown.
                for listener in tuple(getattr(self.coordinator,'_mode_listeners',())):listener()
            if pending and all(trackers):
                if self.reload_requested:
                    # An already scheduled native reload can run at any
                    # moment. Update its target now, not after another timer.
                    self.commit()
                else:
                    self.timer=self.hass.loop.call_later(self.DEBOUNCE_SECONDS,self.commit)
            elif self.reload_requested:
                # A previously complete transaction already requested a HA
                # reload. Do not start it with a subsequently incomplete count.
                self._set_committed(self.coordinator.person_count)
                self.prepared_count=self.coordinator.person_count
                sync_slot_registry(self.hass,self.entry,self.prepared_count)
        return pending

    def _set_committed(self,count):
        if preference(self.entry,'person_count',DEFAULT_PERSONS)!=count:
            self.hass.config_entries.async_update_entry(self.entry,
                options={**self.entry.options,'person_count':count})

    def commit(self):
        self._cancel_timer()
        if self.closed:return
        from .config_flow import excluded_trackers,validate_sources
        proposed=desired_settings(self.entry)
        count=proposed['person_count']
        # Revalidate at the actual commit boundary (sources can change
        # while the user is editing or the debounce timer is running).
        if validate_sources(proposed,count,excluded_trackers(self.hass)):
            if self.reload_requested:
                self._set_committed(self.coordinator.person_count)
                self.prepared_count=self.coordinator.person_count
                sync_slot_registry(self.hass,self.entry,self.prepared_count)
            return
        if count==self.coordinator.person_count and not self.reload_requested:return
        if self.reload_requested and self.prepared_count==count and preference(self.entry,'person_count')==count:return
        was_requested=self.reload_requested
        self.reload_requested=True
        self.prepared_count=count
        self._set_committed(count)
        enabled=sync_slot_registry(self.hass,self.entry,count)
        # Registry enables are handled and coalesced by HA itself. When
        # shrinking (or all affected entities were manually disabled), no
        # native reload is scheduled, so explicitly request it once.
        if not enabled and not was_requested:
            self.hass.config_entries.async_schedule_reload(self.entry.entry_id)
        notify=getattr(self.coordinator,'async_update_listeners',None)
        if notify is not None:notify()
