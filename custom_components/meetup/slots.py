"""Permanent UI slots and a transactional, reload-free routing dimension."""
import logging
from .const import DOMAIN,MAX_PERSONS,DEFAULT_PERSONS,DEFAULTS,entry_settings,configured_trackers
_LOGGER=logging.getLogger(__name__)
SOURCE_ERRORS={
    'all_zone_sources':'At least one coordinate source must be mobile (person or device tracker).',
    'duplicate_trackers':'Select a different coordinate source for each slot.',
    'self_tracking':'MeetUp output trackers, including persons using them, cannot be coordinate sources.',
    'invalid_tracker':'Select a valid person, device tracker or zone.',
    'global_reload_failed':'Global configuration reload failed. Reload the integration or change its settings again.',
}
SLOT_KEYS=('person','route','departure_status','departure_delay','departure',
           'coordinate_tracker','source','travel_mode','traffic_mode','walking_speed')


def slot_active(coordinator,index):
    return 0<=index<len(getattr(coordinator,'requested_trackers',lambda:coordinator.trackers)())


def slot_source(coordinator,index):
    trackers=getattr(coordinator,'requested_trackers',lambda:coordinator.trackers)()
    return trackers[index] if 0<=index<len(trackers) else ''


def preference(entry,key,default=None):
    return getattr(entry,'options',{}).get(key,getattr(entry,'data',{}).get(key,default))


def persist_preference(entity,entry,key,value):
    hass=getattr(entity,'hass',None)
    if hass is not None and hasattr(entry,'options') and preference(entry,key)!=value:
        hass.config_entries.async_update_entry(entry,options={**entry.options,key:value})


def desired_count(entry):
    return preference(entry,'desired_person_count',preference(entry,'person_count',DEFAULT_PERSONS))


def draft_source(entry,index):
    return preference(entry,f'draft_tracker_{index+1}',preference(entry,f'tracker_{index+1}',''))


def desired_settings(entry):
    count=desired_count(entry)
    options={**entry.options,'person_count':count}
    for i in range(count):options[f'tracker_{i+1}']=draft_source(entry,i)
    settings=entry_settings(entry.data,options)
    settings['max_area']=entry_settings(entry.data,entry.options)['max_area']
    return settings


def pending_slot_data(coordinator):
    controller=getattr(coordinator,'slot_configuration',None)
    return controller.pending_data() if controller is not None else None


def slot_controls_current(coordinator,index):
    if not slot_active(coordinator,index):return False
    controller=getattr(coordinator,'slot_configuration',None)
    if controller is not None and controller.pending is not None and controller.ready is None:
        entry=controller.entry
        return index<desired_count(entry) and draft_source(entry,index)==slot_source(coordinator,index)
    return True


def notify_slot_edit(coordinator):
    controller=getattr(coordinator,'slot_configuration',None)
    if controller is not None:controller.changed()


def sync_source_controls(hass,entry,count):
    sync_slot_registry(hass,entry,preference(entry,'person_count',DEFAULT_PERSONS),desired=count)


def sync_slot_registry(hass,entry,count,*,desired=None):
    """Visibility only. Never change disabled_by during a slot edit."""
    from homeassistant.helpers import entity_registry as er
    registry=er.async_get(hass)
    hider=er.RegistryEntryHider.INTEGRATION
    desired=desired_count(entry) if desired is None else desired
    slots={f'{entry.entry_id}_{key}_{i}':(i,key) for i in range(1,MAX_PERSONS+1) for key in SLOT_KEYS}
    for item in er.async_entries_for_config_entry(registry,entry.entry_id):
        slot=slots.get(item.unique_id)
        if slot is None or item.platform!=DOMAIN:continue
        i,key=slot
        visible=i<=(desired if key=='source' else count)
        if not visible and item.hidden_by is None:
            registry.async_update_entity(item.entity_id,hidden_by=hider)
        elif visible and item.hidden_by==hider:
            registry.async_update_entity(item.entity_id,hidden_by=None)


def restore_slot_preferences(coordinator,entry):
    for i in range(coordinator.person_count):
        mode=preference(entry,f'mode_{i+1}')
        traffic=preference(entry,f'traffic_{i+1}')
        if mode in ('stationary','walking','car','taxi'):
            coordinator.set_travel_mode(i,mode,restore=True)
        if type(traffic) is bool:
            coordinator.set_traffic(i,traffic,restore=True)


class SourceCatalog:
    """One cached catalog per HA instance; no scans on ordinary GPS updates."""
    def __init__(self,hass):
        self.hass=hass
        self.cached=None
        self.listeners=set()
        self.unsubscribe=[]
        self.handle=None

    def snapshot(self):
        if self.cached is None:
            from .config_flow import excluded_trackers
            excluded=frozenset(excluded_trackers(self.hass))
            candidates=frozenset(state.entity_id for domain in ('person','device_tracker','zone')
                                 for state in self.hass.states.async_all(domain))
            self.cached=(candidates,excluded)
        return self.cached

    @staticmethod
    def relevant_state(data):
        entity=data.get('entity_id','')
        if not entity.startswith(('person.','device_tracker.','zone.')):return False
        old,new=data.get('old_state'),data.get('new_state')
        if old is None or new is None:return True
        return entity.startswith('person.') and any(
            old.attributes.get(k)!=new.attributes.get(k) for k in ('source','device_trackers'))

    @staticmethod
    def relevant_registry(data):
        entity=data.get('entity_id','')
        if not entity.startswith(('person.','device_tracker.','zone.')):return False
        return data.get('action') in ('create','remove') or bool(
            {'entity_id','config_entry_id'} & data.get('changes',{}).keys())

    def start(self):
        from homeassistant.core import callback
        listener=callback(lambda event:self.invalidate())
        try:
            self.unsubscribe.append(self.hass.bus.async_listen('state_changed',listener,event_filter=callback(self.relevant_state)))
            self.unsubscribe.append(self.hass.bus.async_listen('entity_registry_updated',listener,event_filter=callback(self.relevant_registry)))
        except BaseException:
            self.close()
            raise

    def invalidate(self):
        self.cached=None
        if self.handle is None:self.handle=self.hass.loop.call_soon(self.publish)

    def publish(self):
        self.handle=None
        for listener in tuple(self.listeners):
            try:listener()
            except Exception:_LOGGER.exception('Source catalog listener failed')

    def close(self):
        if self.handle is not None:self.handle.cancel();self.handle=None
        for unsubscribe in self.unsubscribe:unsubscribe()
        self.unsubscribe.clear()


def acquire_catalog(hass,listener):
    catalog=hass.data.get('meetup_source_catalog')
    if catalog is None:
        catalog=SourceCatalog(hass)
        catalog.start()
        hass.data['meetup_source_catalog']=catalog
    catalog.listeners.add(listener)
    return catalog


def release_catalog(hass,catalog,listener):
    catalog.listeners.discard(listener)
    if not catalog.listeners:
        catalog.close()
        if hass.data.get('meetup_source_catalog') is catalog:hass.data.pop('meetup_source_catalog')


class SlotConfiguration:
    """Persist independent drafts; consume complete generations under lock."""
    DEBOUNCE_SECONDS=.5

    def __init__(self,hass,entry,coordinator):
        self.hass=hass
        self.entry=entry
        self.coordinator=coordinator
        self.timer=None
        self.signature=None
        self.generation=0
        self.ready=None
        self.pending=None
        self.closed=False
        self.visible=None
        self.catalog=None
        self.global_reload_requested=False
        self.initialized=False

    def start(self):
        if self.catalog is None:self.catalog=acquire_catalog(self.hass,self.catalog_changed)

    def catalog_changed(self):
        if self.closed or not self.initialized:return
        # Revalidate a completed/invalid draft, or an active configuration
        # whose person wrapper may now refer to a MeetUp output.
        # Even if the draft did not change, selectable options may have.
        self.changed(revalidate=True)
        self._notify()

    def global_reload_failed(self):
        if not self.closed:
            self._cancel_timer()
            self.ready=None
            self.signature=None
            self._status(desired_settings(self.entry),'global_reload_failed')
            self._notify()

    def pending_data(self):
        return self.pending

    def _cancel_timer(self):
        if self.timer is not None:self.timer.cancel();self.timer=None

    def close(self):
        self.closed=True
        self.initialized=False
        self._cancel_timer()
        self.ready=None
        if self.catalog is not None:
            release_catalog(self.hass,self.catalog,self.catalog_changed)
            self.catalog=None

    def resume(self):
        if not self.closed:return
        self.closed=False
        self.global_reload_requested=False
        self.signature=None
        self.start()
        self.changed()

    def _notify(self):
        notify=getattr(self.coordinator,'async_update_listeners',None)
        if notify is not None:notify()
        for listener in tuple(getattr(self.coordinator,'_mode_listeners',())):
            try:listener()
            except Exception:_LOGGER.exception('Slot configuration listener failed')

    def _status(self,proposed,error=None):
        count=proposed['person_count']
        missing=[i+1 for i,t in enumerate(configured_trackers(proposed)) if not t]
        self.pending={'status':'waiting_for_sources' if missing else 'configuration_invalid' if error else 'initializing',
                      'reason':'Select all requested coordinate sources' if missing else SOURCE_ERRORS.get(error,'Invalid source configuration.') if error else 'Applying coordinate sources',
                      'slot_configuration_pending':True,'route_available':False,
                      'person_count':self.coordinator.person_count,'desired_person_count':count,
                      'unassigned_source_slots':missing}
        if error and not missing:self.pending['configuration_error']=error

    def _validate(self,proposed,*,fresh=False):
        from .config_flow import excluded_trackers,validate_sources
        excluded=excluded_trackers(self.hass) if fresh or self.catalog is None else self.catalog.snapshot()[1]
        return validate_sources(proposed,proposed['person_count'],excluded)

    def _visibility(self):
        key=(self.coordinator.person_count,desired_count(self.entry))
        if key!=self.visible:
            self.visible=key
            sync_slot_registry(self.hass,self.entry,key[0],desired=key[1])

    @staticmethod
    def _signature(proposed):
        count=proposed['person_count']
        return (count,tuple(configured_trackers(proposed)),
                tuple(proposed[f'speed_{i+1}'] for i in range(count)))

    def changed(self,*,revalidate=False):
        if self.closed:return True
        self.initialized=True
        proposed=desired_settings(self.entry)
        count=proposed['person_count']
        trackers=tuple(configured_trackers(proposed))
        sig=self._signature(proposed)
        if sig==self.signature and not revalidate:return self.pending is not None
        if sig==self.signature and revalidate and (self.timer is not None or self.ready is not None):return True
        edited=sig!=self.signature
        self.signature=sig
        self.generation+=1
        self.ready=None
        self._cancel_timer()
        current=getattr(self.coordinator,'_configured_settings',None) or entry_settings(self.entry.data,self.entry.options)
        active=tuple(configured_trackers(current))
        changed=(count!=self.coordinator.person_count or trackers!=active or
                 any(proposed.get(f'speed_{i+1}')!=current.get(f'speed_{i+1}') for i in range(count)))
        previous=self.pending
        missing=not all(trackers)
        error=self._validate(proposed) if not missing else {}
        if missing or error or changed:
            self._status(proposed,next(iter(error.values()),None))
            if not missing and not error:
                if count==self.coordinator.person_count:self.ready=self.generation
                else:self.timer=self.hass.loop.call_later(self.DEBOUNCE_SECONDS,self.commit,self.generation)
        else:self.pending=None
        self._visibility()
        if previous is not None or self.pending is not None:
            if previous is None or self.pending is None or self.ready is not None:self.coordinator._mode_changed()
            elif edited or previous!=self.pending:self._notify()
        return self.pending is not None

    def commit(self,generation=None):
        if self.closed or (generation is not None and generation!=self.generation):return
        self._cancel_timer()
        proposed=desired_settings(self.entry)
        if self._signature(proposed)!=self.signature:
            self.changed()
            return
        error=self._validate(proposed,fresh=True)
        if error:
            self.ready=None
            self._status(proposed,next(iter(error.values())))
            self._notify()
            return
        self.ready=self.generation
        self.coordinator._mode_changed()

    def apply_ready(self):
        """Under maintenance lock, with no awaits or active solver snapshot."""
        if self.closed or self.ready is None or self.ready!=self.generation:return False
        proposed=desired_settings(self.entry)
        if self._signature(proposed)!=self.signature:
            self.changed()
            return False
        current=getattr(self.coordinator,'_configured_settings',None) or self.coordinator.settings
        if any(current.get(k)!=proposed.get(k) for k in DEFAULTS):
            # Do not accidentally mark unrelated global options as applied.
            return False
        error=self._validate(proposed,fresh=True)
        if error:
            self.ready=None
            self._status(proposed,next(iter(error.values())))
            self._notify()
            return False
        options={**self.entry.options,'person_count':proposed['person_count'],'max_area':proposed['max_area']}
        for i,source in enumerate(configured_trackers(proposed),1):options[f'tracker_{i}']=source
        self.coordinator.apply_slot_configuration(proposed,self.entry)
        # Keep the explicit status during the hand-off to the new calculation.
        self.coordinator.data={**self.coordinator.pending_mode_data(),
                               'slot_configuration_pending':True}
        self.ready=None
        self.pending=None
        if options!=self.entry.options:self.hass.config_entries.async_update_entry(self.entry,options=options)
        self._visibility()
        self._notify()
        return True
