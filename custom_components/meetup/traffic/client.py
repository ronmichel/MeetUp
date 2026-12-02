"""Account-key shared RAM cache and fail-closed persistent request ledger."""
import asyncio
from collections import OrderedDict, Counter
from dataclasses import dataclass, field
from weakref import WeakKeyDictionary
from datetime import datetime, timezone
from email.utils import parsedate_to_datetime
from hashlib import sha256
import logging
import re
import time
from math import isfinite
from sys import getsizeof
from aiohttp import ClientTimeout
from .mvt import decode, MAX_BYTES
from ..cancellation import drain_owned_task

from ..logutil import DetailLogger, run_debug
from ..slowlog import capture_message
_LOG=logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)
MAX_CACHE_BYTES=64*1024*1024
ATTRIBUTES='tags(road_category,road_subcategory,relative_speed,absolute_speed,road_closure,part_of_two_way_road,left_hand_traffic,openlr)'


def period(now, day):
    d=datetime.fromtimestamp(now,timezone.utc)
    year,month=d.year,d.month
    if d.day<day:
        month-=1
        if not month: year-=1;month=12
    return f'{year:04d}-{month:02d}-{day:02d}'


def ttl(headers, limit=300, now=None):
    now=time.time() if now is None else now
    getall=getattr(headers,'getall',None)
    cc=(','.join(getall('Cache-Control',())) if getall else headers.get('Cache-Control','')).lower()
    if 'no-store' in cc or 'no-cache' in cc: return 0.
    ages=re.findall(r'(?:^|,)\s*max-age\s*=\s*"?(\d+)',cc)
    if not ages: return 0.
    try:
        age=float(headers.get('Age','0'))
        if not isfinite(age) or age<0: return 0.
        if headers.get('Date'):
            date=parsedate_to_datetime(headers['Date'])
            if date.tzinfo is None: date=date.replace(tzinfo=timezone.utc)
            age=max(age,now-date.timestamp())
        return max(0.,min(limit,min(map(int,ages))-age))
    except (ValueError,TypeError,OverflowError): return 0.

def payload_bytes(data):
    """Conservative structural estimate, not process-wide RSS accounting."""
    if isinstance(data,(bytes,bytearray)): return getsizeof(data)
    return getsizeof(data)+sum(256+112*len(f.points)+len(f.category)*4+
                               (len(f.openlr)*4 if f.openlr else 0) for f in data)


@dataclass(frozen=True)
class Tile:
    data: object
    expires: float
    received: float | None = None
    # Derived data belongs to the HTTP tile, not to a permanent graph cache.
    # Weak matcher keys drop old graph generations automatically.
    derived: object = field(default_factory=WeakKeyDictionary, compare=False, repr=False)
    token: object = field(default_factory=object, compare=False, repr=False)
    size_bytes: int | None = field(default=None,compare=False,repr=False)

    def __post_init__(self):
        if self.size_bytes is None: object.__setattr__(self,"size_bytes",payload_bytes(self.data))

    def limited(self, limit):
        expiry = self.expires if self.received is None else min(self.expires, self.received + limit)
        return self if expiry == self.expires else Tile(self.data, expiry, self.received, self.derived, self.token,self.size_bytes)


class Client:
    def __init__(self, session, store, key, *, clock=time.monotonic, wall=time.time):
        self.session=session;self.store=store;self._key=key
        self.clock=clock; self.wall=wall; self.lock=asyncio.Lock()
        self.cache=OrderedDict(); self.used={};self.loaded=False;self.period=None
        self.next_request=0.;self.backoff={};self.disabled=False
        self.reset_day=None
        self.refs=0
        self.registrations={}
        self.limits={"vector":190000,"raster":190000}
        self._purge_handle=None
        self._released=False
        self._release_task=None
        self._inflight={}  # one HTTP request per tile; account-wide concurrency cap
        self._waiters={}
        self.lifetimes={}  # bounded format-level TTL statistics, no geometry

    def get(self,kind,tile,limit=300):
        key=(kind,tile); value=self.cache.get(key)
        if value and value.expires>self.clock():
            limited=value.limited(limit)
            if limited.expires>self.clock():
                self.cache.move_to_end(key)
                return limited
            return None
        if value: self.cache.pop(key,None)
        return None

    def purge(self):
        for k,v in list(self.cache.items()):
            if v.expires<=self.clock(): self.cache.pop(k,None)
        self.trim_cache()

    def trim_cache(self):
        total=sum(t.size_bytes for t in self.cache.values())
        while self.cache and (len(self.cache)>128 or total>MAX_CACHE_BYTES):
            _,tile=self.cache.popitem(last=False);total-=tile.size_bytes

    def schedule_purge(self):
        if self._purge_handle: self._purge_handle.cancel();self._purge_handle=None
        if self.cache:
            self._purge_handle=asyncio.get_running_loop().call_later(max(.001,min(v.expires for v in self.cache.values())-self.clock()),self.expire)

    def expire(self):
        self._purge_handle=None;self.purge();self.schedule_purge()

    def update_limits(self):
        self.refs=len(self.registrations)
        self.limits={kind:min((v[kind] for v in self.registrations.values()),default=190000)
                     for kind in ('vector','raster')}

    def register(self,entry_id,settings):
        self._released=False
        settings=settings or {}
        self.registrations[entry_id]={kind:settings.get('traffic_'+kind+'_limit',190000)
                                      for kind in ('vector','raster')}
        self.registrations[entry_id]['day']=settings.get('traffic_reset_day',1)
        self.update_limits()
        # Explicit setup/reload may retry an earlier authentication failure.
        if self.disabled:
            self.disabled=False
            self.backoff.clear()

    async def _save_ledger(self,payload):
        # A cancelled reservation must not leave the durable ledger ahead
        # of RAM, or release the lock while the store is still writing.
        task=asyncio.create_task(self.store.async_save(payload))
        return await drain_owned_task(task)

    async def reserve(self,kind,limit,day):
        days={v['day'] for v in self.registrations.values()}
        if days and days!={day}: raise ValueError("conflicting traffic reset days")
        current=period(self.wall(),day)
        if not self.loaded:
            raw=await self.store.async_load()
            if raw is not None:
                if not isinstance(raw,dict) or type(raw.get('day')) is not int or not 1<=raw['day']<=28 or not isinstance(raw.get('period'),str) or not isinstance(raw.get('used'),dict): raise ValueError('invalid traffic ledger')
                if any(type(raw['used'].get(k)) is not int or raw['used'][k]<0 for k in ('vector','raster')): raise ValueError('invalid traffic counts')
                old_start=datetime.strptime(raw['period'],'%Y-%m-%d').replace(tzinfo=timezone.utc)
                if old_start.day!=raw['day'] or old_start.timestamp()>self.wall(): raise ValueError('invalid traffic period')
                self.period=raw['period'];self.used=dict(raw['used']);self.reset_day=raw['day']
            self.loaded=True
        if self.reset_day is not None and self.reset_day!=day:
            # Retain usage until the NEXT new reset boundary, including a
            # live shared-client reconfiguration. Commit before changing RAM.
            cancelled=await self._save_ledger({'day':day,'period':current,'used':self.used})
            self.period=current
            self.reset_day=day
            if cancelled: raise asyncio.CancelledError
        self.reset_day=day
        if self.period is None or current>self.period:
            self.period=current;self.used={'vector':0,'raster':0}
        if current<self.period or self.used.get(kind,0)>=min(190000,limit,self.limits[kind]): return False
        new={**self.used,kind:self.used[kind]+1}
        cancelled=await self._save_ledger({'day':day,'period':current,'used':new})
        self.used=new
        if cancelled: raise asyncio.CancelledError
        return True

    async def fetch(self,kind,tile,settings,*,cache_only=False,deadline=None,metrics=None,refresh_before=None,allow_network=lambda:True):
        if metrics is not None: metrics["network_seconds"]=0.
        item=(kind,tile)
        entry,status,task,owned=await self._launch(item,settings,cache_only,deadline,metrics,allow_network,refresh_before=refresh_before)
        if status is not None: return entry,status
        try:
            return await self._await_download(item,task,owned,settings,deadline)
        finally:
            await self._release_waiters((task,))

    async def _release_waiters(self,tasks):
        cancelled=[]
        # Drop references before awaiting; shared downloads outlive any
        # individual waiter, but abandoned downloads are still cancelled.
        for task in tasks:
            count=self._waiters[task]-1
            if count:
                self._waiters[task]=count
            else:
                self._waiters.pop(task)
                if not task.done():
                    task.cancel();cancelled.append(task)
        if cancelled: await asyncio.gather(*cancelled,return_exceptions=True)

    async def _launch(self,item,settings,cache_only,deadline,metrics,allow_network=lambda:True,*,refresh_before=None):
        """Authorize one request under the ledger lock; never wait for HTTP there."""
        kind,tile=item
        while True:
            if self._released or not allow_network(): return None,'cache_only',None,False
            # All cache mutations run synchronously on this event loop.
            # Hits need not wait even for a slow durable ledger reservation.
            hit=self.get(kind,tile,settings.get('traffic_ttl',300))
            if hit and (refresh_before is None or hit.expires>refresh_before): return hit,'cache_hit',None,False
            if cache_only: return None,'cache_only',None,False
            async with self.lock:
                if self._released or not allow_network(): return None,'cache_only',None,False
                hit=self.get(kind,tile,settings.get('traffic_ttl',300))
                if hit and (refresh_before is None or hit.expires>refresh_before): return hit,'cache_hit',None,False
                existing=self._inflight.get(item)
                if existing is not None and not existing.done() and not existing.cancelling():
                    self._waiters[existing]+=1
                    return None,None,existing,False
                active=[task for task in self._inflight.values() if not task.done()]
                if len(active)<3 and not (existing is not None and not existing.done()):
                    entry,status=await self._prepare(kind,tile,settings,False,deadline,allow_network,refresh_before=refresh_before)
                    if status is not None: return entry,status,None,False
                    task=asyncio.create_task(self._download(kind,tile,settings,deadline,metrics))
                    self._inflight[item]=task
                    self._waiters[task]=1
                    def finished(done):
                        if self._inflight.get(item) is done: self._inflight.pop(item,None)
                    task.add_done_callback(finished)
                    return None,None,task,True
            # The global cap is also enforced across multiple config entries.
            # A wait never holds the ledger lock or consumes a reservation.
            timeout=None if deadline is None else max(0.,deadline-self.clock())
            if timeout==0.: return None,'time_limit',None,False
            done,_=await asyncio.wait(active,timeout=timeout,return_when=asyncio.FIRST_COMPLETED)
            if not done: return None,'time_limit',None,False

    async def _await_download(self,item,task,owned,settings,deadline):
        if owned: return await asyncio.shield(task)
        # A joined request is not charged to the caller's HTTP budget. It
        # cannot cancel another entry's HTTP request on timeout/unload.
        timeout=None if deadline is None else max(0.,deadline-self.clock())
        done,_=await asyncio.wait((task,),timeout=timeout)
        if not done: return None,'time_limit'
        if task.cancelled(): return None,'fetch_error'
        entry,status=task.result()
        if entry is None: return None,status
        limit=settings.get('traffic_ttl',300)
        hit=self.get(*item,limit)
        if hit is None:
            hit=entry.limited(limit)
            if hit.expires<=self.clock(): return None,'time_limit'
        return hit,'cache_hit'

    async def _prepare(self,kind,tile,settings,cache_only,deadline,allow_network=lambda:True,*,refresh_before=None):
        """Serialize cache lookup, rate spacing and durable quota reservation."""
        if self._released or not allow_network(): return None,'cache_only'
        self.purge()
        hit=self.get(kind,tile,settings.get('traffic_ttl',300))
        if hit and (refresh_before is None or hit.expires>refresh_before):
            _DETAIL.debug('TRAFFIC cache hit format=%s tile=%s remaining_ttl=%.1f',kind,tile,hit.expires-self.clock())
            return hit,'cache_hit'
        if cache_only: return None,'cache_only'
        if self.disabled: return None,'auth_disabled'
        if self.clock()<self.backoff.get(kind,0): return None,'backoff'
        if deadline is not None and self.clock()+.25>=deadline: return None,'time_limit'
        delay=max(0.,self.next_request-self.clock())
        if deadline is not None and self.clock()+delay+.1>=deadline: return None,'time_limit'
        if delay: await asyncio.sleep(delay)
        if self._released or not allow_network(): return None,'cache_only'
        if self.disabled: return None,'auth_disabled'
        if self.clock()<self.backoff.get(kind,0): return None,'backoff'
        if deadline is not None and self.clock()+.1>=deadline: return None,'time_limit'
        try:
            if not await self.reserve(kind,settings.get('traffic_'+kind+'_limit',190000),settings.get('traffic_reset_day',1)):
                return None,'budget_exhausted'
        except Exception as exc:
            capture_message(_LOG.name,'TRAFFIC ledger blocked (%s)',type(exc).__name__,level='WARNING')
            _LOG.warning('TRAFFIC ledger blocked (%s)',type(exc).__name__);return None,'ledger_error'
        # Reservation is durable; if storage was slow, keep the conservative
        # reservation but do not issue an HTTP request after the deadline.
        if deadline is not None and self.clock()+.1>=deadline: return None,'time_limit'
        if self._released or not allow_network(): return None,'cache_only'
        if self.disabled: return None,'auth_disabled'
        if self.clock()<self.backoff.get(kind,0): return None,'backoff'
        self.next_request=self.clock()+.25
        return None,None

    async def _download(self,kind,tile,settings,deadline,metrics):
        z,x,y=tile
        url=f'https://api.tomtom.com/maps/orbis/traffic/flow/{kind}/tile/{z}/{x}/{y}'
        params={'apiVersion':'2'}
        if kind=='vector': params['attributes']=ATTRIBUTES
        else: params.update(style='light',tileSize='512')
        started=self.clock()
        network_finished=False
        try:
            timeout=8. if deadline is None else min(8.,max(.1,deadline-self.clock()))
            async with self.session.get(url,params=params,headers={'TomTom-Api-Key':self._key},timeout=ClientTimeout(total=timeout,ceil_threshold=60),allow_redirects=False) as r:
                code=r.status
                if code!=200:
                    if code in (401,403): self.disabled=True
                    self.backoff[kind]=max(self.backoff.get(kind,0),self.clock()+(300 if code==429 else 60))
                    capture_message(_LOG.name,'TRAFFIC HTTP %s format=%s tile=%s used=%s',code,kind,tile,self.used.get(kind),level='WARNING')
                    _LOG.warning('TRAFFIC HTTP %s format=%s tile=%s used=%s',code,kind,tile,self.used.get(kind))
                    return None,'http_'+str(code)
                data=bytearray()
                async for chunk in r.content.iter_chunked(65536):
                    data.extend(chunk)
                    if len(data)>MAX_BYTES: raise ValueError('response too large')
                lifetime=ttl(r.headers,300,self.wall())
                received=self.clock()
            if metrics is not None: metrics["network_seconds"]=max(0.,self.clock()-started)
            network_finished=True
            if lifetime<=0: return None,'cache_not_permitted'
            if kind=='vector':
                payload=await asyncio.to_thread(decode,bytes(data),tile)
                if _DETAIL.isEnabledFor(logging.DEBUG):
                    _DETAIL.debug('TRAFFIC vector summary tile=%s categories=%s absolute=%d relative=%d closures=%d two_way=%d openlr=%d',tile,dict(Counter(f.category for f in payload)),sum(f.absolute is not None for f in payload),sum(f.relative is not None for f in payload),sum(f.closed for f in payload),sum(f.two_way for f in payload),sum(f.openlr is not None for f in payload))
            else:
                from .matching import decode_raster,raster_size
                payload=await asyncio.to_thread(decode_raster,bytes(data))
                _DETAIL.debug("TRAFFIC raster summary tile=%s size=%s",tile,raster_size(payload))
            entry=Tile(payload,received+lifetime,received)
            old=self.lifetimes.get(kind,lifetime)
            self.lifetimes[kind]=.8*old+.2*lifetime
            if entry.expires>self.clock():
                self.cache[kind,tile]=entry
                self.trim_cache()
                self.schedule_purge()
            _DETAIL.debug('TRAFFIC HTTP 200 format=%s tile=%s bytes=%d items=%d ttl=%.1fs elapsed=%.3fs used=%d',kind,tile,len(data),len(payload),lifetime,self.clock()-started,self.used[kind])
            elapsed=self.clock()-started
            if elapsed>=1.:
                run_debug(_LOG,'TRAFFIC HTTP done format=%s bytes=%d network_s=%.3f total_s=%.3f',kind,len(data),received-started,elapsed)
            limited=entry.limited(settings.get('traffic_ttl',300))
            # Fresh at receipt, pinned only by the current search. Expired
            # entries never re-enter the shared cache.
            return limited,'downloaded'
        except Exception as exc:
            self.backoff[kind]=max(self.backoff.get(kind,0),self.clock()+60)
            # Never print exception text, response body, request headers or key.
            capture_message(_LOG.name,'TRAFFIC fetch failed format=%s tile=%s error_type=%s elapsed=%.3fs retry_s=%.1f',kind,tile,type(exc).__name__,self.clock()-started,max(0.,self.backoff[kind]-self.clock()),level='WARNING')
            _LOG.warning('TRAFFIC fetch failed format=%s tile=%s error_type=%s elapsed=%.3fs retry_s=%.1f',kind,tile,type(exc).__name__,self.clock()-started,max(0.,self.backoff[kind]-self.clock()))
            return None,'fetch_error'
        finally:
            if metrics is not None and not network_finished:
                metrics['network_seconds']=max(0.,self.clock()-started)


    async def fetch_batch(self,items,settings,*,remaining,allow_network=lambda:True,refresh_before=None):
        """Pipeline at most three distinct already-authorized requests.

        Only reservations and launch decisions hold the account lock.
        Quota reservations and start spacing remain serialized. Each request
        receives a conservative share of the remaining aggregate HTTP budget.
        A terminal failure stops new launches; already-started requests count
        and any successful tiles remain available.
        """
        items=list(dict.fromkeys(items))
        if not 1<=len(items)<=3: raise ValueError("invalid traffic batch size")
        if remaining<=0: return []
        share=remaining/len(items)
        pending=[];results={}
        terminal={'auth_disabled','http_401','http_403','ledger_error','time_limit'}
        try:
            for item in items:
                if not allow_network(): break
                if any(task.done() and not task.cancelled() and task.result()[1] in terminal for _,task,_,_,_ in pending): break
                deadline=self.clock()+share
                metrics={}
                entry,status,task,owned=await self._launch(item,settings,False,deadline,metrics,allow_network,refresh_before=refresh_before)
                if status is not None:
                    results[item]=(entry,status,0.)
                    if status in terminal: break
                    continue
                pending.append((item,task,metrics,owned,deadline))
                # Let the HTTP request begin before preparing the next one.
                await asyncio.sleep(0)
            for item,task,metrics,owned,deadline in pending:
                entry,status=await self._await_download(item,task,owned,settings,deadline)
                results[item]=(entry,status,metrics.get('network_seconds',0.) if owned else 0.)
        finally:
            await self._release_waiters(tuple(task for _,task,_,_,_ in pending))
        return [(kind,tile,*results[kind,tile]) for kind,tile in items if (kind,tile) in results]


def shared_client(hass,session,key,store_factory,settings=None,*,entry_id=None):
    digest=sha256(key.encode()).hexdigest()
    clients=hass.data.setdefault('meetup_traffic_clients',{})
    if digest not in clients: clients[digest]=Client(session,store_factory(digest),key)
    client=clients[digest]
    client.register(entry_id if entry_id is not None else object(),settings)
    return client


def release_client(hass,client,entry_id=None):
    if client is None: return
    if entry_id is None:
        entry_id=next(iter(client.registrations),None)
    client.registrations.pop(entry_id,None)
    client.update_limits()
    if client.refs: return
    client._released=True
    if client.lock.locked() or client._inflight:
        # Retain the ledger owner until all reservations AND HTTP work drain.
        # Do not hold the account lock while waiting for network completion.
        if client._release_task is None or client._release_task.done():
            async def finish():
                while True:
                    async with client.lock:
                        if client.refs: return
                        active=[t for t in client._inflight.values() if not t.done()]
                        if not active:
                            _discard_client(hass,client)
                            return
                    await asyncio.gather(*(asyncio.shield(t) for t in active),return_exceptions=True)
            client._release_task=asyncio.create_task(finish())
        return
    _discard_client(hass,client)


def _discard_client(hass,client):
    clients=hass.data.get('meetup_traffic_clients',{})
    for digest,c in tuple(clients.items()):
        if c is client: clients.pop(digest,None)
    if client._purge_handle: client._purge_handle.cancel();client._purge_handle=None
    client.cache.clear()
    # Keep the persistent quota ledger, including across a configuration reload.

