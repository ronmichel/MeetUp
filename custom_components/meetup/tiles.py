"""Permanent bounded geographic tile cache, independent of Home Assistant."""
import gzip
import json
import logging
from .logutil import run_debug
import os
import tempfile
import time
import shutil
from datetime import datetime
from hashlib import sha256
from math import ceil, cos, floor, isfinite, radians
from pathlib import Path
from threading import RLock,Lock
import re
import zlib
from .routing import R, way_allowed, blocked, foot_directions
from .connector import obstacle_way, obstacle_signature

_LOGGER = logging.getLogger(__name__)
from .tile_grid import tile_bbox, MAX_TILE_SIDE_M, OSM_ZOOM, CACHE_SCHEMA

def stamp(raw):
    try:
        v=raw['osm3s']['timestamp_osm_base']
        t=datetime.fromisoformat(v.replace('Z','+00:00'))
        if t.tzinfo is not None:
            return t.timestamp(),v
    except (KeyError,TypeError,AttributeError,ValueError,OverflowError,OSError):
        pass
    return None,None


def validate_raw(raw):
    """Reject malformed or partial server replies before replacing a tile.

    Missing node references are diagnosed by merge_records separately:
    a mixed snapshot can still be useful, but cannot be certified as fresh.
    """
    if not isinstance(raw, dict) or 'remark' in raw or not isinstance(raw.get('elements'), list):
        raise ValueError('Incomplete or invalid OSM response')
    for element in raw['elements']:
        if not isinstance(element, dict) or type(element.get('id')) is not int:
            raise ValueError('OSM element without integer ID')
        tags = element.get('tags', {})
        if not isinstance(tags, dict) or not all(isinstance(k, str) and isinstance(v, str) for k,v in tags.items()):
            raise ValueError('Invalid OSM tags')
        if element.get('type') == 'node':
            try:
                lat, lon = element['lat'], element['lon']
                valid = type(lat) in (int, float) and type(lon) in (int, float) and isfinite(lat) and isfinite(lon) and -90 <= lat <= 90 and -180 <= lon <= 180
            except (TypeError, KeyError, ValueError, OverflowError):
                valid = False
            if not valid:
                raise ValueError('Invalid OSM node coordinates')
        elif element.get('type') == 'way':
            refs = element.get('nodes')
            if not isinstance(refs, list) or not all(type(n) is int for n in refs):
                raise ValueError('Invalid OSM way references')
        elif element.get('type') == 'relation':
            members=element.get('members')
            if not isinstance(members,list) or any(not isinstance(m,dict) or m.get('type') not in ('node','way','relation') or type(m.get('ref')) is not int or not isinstance(m.get('role'),str) for m in members):
                raise ValueError('Invalid OSM relation members')
        else:
            raise ValueError('Unexpected OSM element type')
    return raw


def valid_record(record, key):
    if not isinstance(record, dict) or record.get('bbox') != list(tile_bbox(key)):
        return False
    try:
        if type(record['timestamp']) not in (int,float) or not isfinite(record['timestamp']) or not 0 < record['timestamp'] <= 253402300799:
            return False
        validate_raw(record['raw'])
        return True
    except (KeyError, TypeError, ValueError, OverflowError):
        return False


def _immutable(*args,**kwargs):
    raise TypeError('OSM tile raw data is immutable')


class FrozenDict(dict):
    __slots__=()
    __setitem__=__delitem__=clear=pop=popitem=setdefault=update=__ior__=_immutable


class FrozenList(list):
    __slots__=()
    __setitem__=__delitem__=append=extend=insert=remove=pop=clear=sort=reverse=__iadd__=__imul__=_immutable


def freeze_json(value):
    if isinstance(value,(FrozenDict,FrozenList)): return value
    if isinstance(value,dict): return FrozenDict((k,freeze_json(v)) for k,v in value.items())
    if isinstance(value,list): return FrozenList(freeze_json(v) for v in value)
    return value


def _stat_identity(st):
    return (st.st_dev,st.st_ino,st.st_size,st.st_mtime_ns,st.st_ctime_ns)


class FingerprintedRecord(dict):
    """Validated disk snapshot with immutable nested JSON and cached SHA256.

    Top-level edits (e.g. age simulation/maintenance) invalidate the digest;
    nested in-place edits are forbidden so a prepared graph key cannot be stale.
    """
    __slots__=('fingerprint','decoded_bytes','disk_identity')

    def __init__(self,record,encoded):
        super().__init__((k,freeze_json(v)) for k,v in record.items())
        self.fingerprint=sha256(encoded).digest();self.decoded_bytes=len(encoded);self.disk_identity=None

    def __setitem__(self,key,value):
        self.fingerprint=self.decoded_bytes=None
        super().__setitem__(key,freeze_json(value))
    def __delitem__(self,key):
        self.fingerprint=self.decoded_bytes=None;super().__delitem__(key)
    def update(self,*args,**kwargs):
        for k,v in dict(*args,**kwargs).items():self[k]=v
    def __ior__(self,other):self.update(other);return self
    def clear(self):self.fingerprint=self.decoded_bytes=None;super().clear()
    def pop(self,*args):self.fingerprint=self.decoded_bytes=None;return super().pop(*args)
    def popitem(self):self.fingerprint=self.decoded_bytes=None;return super().popitem()
    def setdefault(self,key,value=None):
        if key not in self:self[key]=value
        return self[key]


def record_fingerprint(record):
    if isinstance(record,FingerprintedRecord) and record.fingerprint is not None:
        return record.fingerprint
    return sha256(json.dumps(record,ensure_ascii=False,separators=(',',':'),allow_nan=False).encode('utf8')).digest()


class TileDisk:
    """Gzipped JSON, atomic replacement; all methods must run in executor."""
    def __init__(self, root, endpoint, touch_on_read=False):
        self.base=Path(root)
        self.root=self.base/CACHE_SCHEMA
        self._migrated=False
        self._stats=None
        self.touch_on_read=touch_on_read

    def migrate(self):
        """Import all compatible legacy namespaces once; newest OSM snapshot wins.

        Leave legacy files intact until the atomic completion marker is written.
        A failed migration can be retried without losing the original records.
        """
        if self._migrated:
            return
        marker=self.base/f'.{CACHE_SCHEMA}-migration-done'
        if not marker.exists():
            imported=0
            for directory in sorted(self.base.glob(f'{CACHE_SCHEMA}-*')):
                if not directory.is_dir() or not re.fullmatch(r'[0-9a-f]{24}',directory.name[len(CACHE_SCHEMA)+1:]):
                    continue
                for path in directory.glob('*.json.gz'):
                    try:
                        key=tuple(map(int,path.name[:-8].split('_')))
                        with gzip.open(path,'rt',encoding='utf8') as f:
                            record=json.load(f)
                        if not valid_record(record,key):
                            continue
                        nodes={el['id'] for el in record['raw']['elements'] if el['type']=='node'}
                        if any(ref not in nodes for el in record['raw']['elements'] if el['type']=='way' for ref in el['nodes']):
                            continue
                    except (EOFError,ValueError,TypeError,IndexError,RecursionError,zlib.error):
                        continue
                    except OSError as exc:
                        if isinstance(exc,gzip.BadGzipFile):
                            continue
                        raise
                    current=self._read(key)
                    def priority(r):
                        t,_=stamp(r['raw'])
                        return (t if t is not None else float('-inf'),r['timestamp'])
                    if current is None or priority(record)>priority(current):
                        self._write(key,record)
                        imported+=1
            self.base.mkdir(parents=True,exist_ok=True)
            marker.touch()
            if imported: _LOGGER.info("Migrated %d compatible OSM tiles into server-independent cache",imported)
        # Old copies are only removed after all writes succeeded.
        for directory in self.base.glob(f'{CACHE_SCHEMA}-*'):
            if directory.is_dir() and re.fullmatch(r'[0-9a-f]{24}',directory.name[len(CACHE_SCHEMA)+1:]):
                try: shutil.rmtree(directory)
                except OSError: _LOGGER.warning("Could not remove migrated legacy OSM tile namespace",exc_info=True)
        self._migrated=True
        self._stats=None

    def path(self,key):
        return self.root/f'{key[0]}_{key[1]}.json.gz'

    def read(self,key):
        self.migrate()
        return self._read(key)

    def _read(self,key):
        try:
            with self.path(key).open('rb') as raw:
                before=os.fstat(raw.fileno())
                with gzip.GzipFile(fileobj=raw,mode='rb') as f:
                    encoded=f.read()
                record=json.loads(encoded)
                if not valid_record(record,key):
                    raise ValueError('Invalid tile record')
                result=FingerprintedRecord(record,encoded)
                after=os.fstat(raw.fileno())
                if _stat_identity(before)==_stat_identity(after):
                    if self.touch_on_read and time.time()-after.st_mtime>3600:
                        # Touch the decoded inode, not a possibly replaced path.
                        try:
                            os.utime(raw.fileno(),None)
                            after=os.fstat(raw.fileno())
                        except (OSError,TypeError,ValueError,NotImplementedError):
                            run_debug(_LOGGER,'Could not update tile access time',exc_info=True)
                    result.disk_identity=_stat_identity(after)
            return result
        except FileNotFoundError:
            return None
        except (OSError,EOFError,ValueError,TypeError,RecursionError,zlib.error):
            _LOGGER.warning('TILE corrupt/unreadable %s; will fetch again',key,exc_info=True)
            return None

    def read_many(self,keys):
        result={}
        for k in keys:
            record=self.read(k)
            if record is not None:
                result[k]=record
        return result

    def read_many_cached(self,keys,memo):
        """Small search-scoped positive cache; validate disk identity on reuse."""
        result={}
        def identity(key):
            try:
                st=self.path(key).stat()
                return _stat_identity(st)
            except OSError:return None
        self.migrate()
        for key in keys:
            before=identity(key)
            old=memo.pop(key,None)
            if old is not None and before is not None and old[0]==before and old[1].fingerprint is not None:
                record=old[1]
            else:
                record=self.read(key)
            if record is None:continue
            result[key]=record
            after=identity(key)
            size=getattr(record,'decoded_bytes',None)
            if after is not None and getattr(record,'disk_identity',None)==after and getattr(record,'fingerprint',None) is not None and size is not None and size<=8*1024*1024:
                memo[key]=(after,record)
                while len(memo)>12 or sum(v[1].decoded_bytes or 0 for v in memo.values())>8*1024*1024:
                    memo.popitem(last=False)
        return result

    def stats(self):
        self.migrate()
        if self._stats is not None:
            return dict(self._stats)
        count=size=0
        for path in self.root.glob('*.json.gz'):
            try:
                size+=path.stat().st_size
                count+=1
            except FileNotFoundError:
                pass
        self._stats={'tile_cache_total':count,'tile_cache_size_bytes':size}
        return dict(self._stats)

    def prune(self,max_bytes,protected):
        """Evict oldest inactive tiles only; active coverage is a soft floor."""
        if not max_bytes or self.stats()['tile_cache_size_bytes']<=max_bytes:
            return 0
        protected={self.path(k) for k in protected}
        entries=[]
        for path in self.root.glob('*.json.gz'):
            if path not in protected:
                try:
                    st=path.stat()
                    entries.append((st.st_mtime,path,st.st_size))
                except FileNotFoundError:
                    pass
        removed=0
        for _,path,size in sorted(entries):
            if self._stats['tile_cache_size_bytes']<=max_bytes:
                break
            try:
                path.unlink()
            except FileNotFoundError:
                # File was externally removed since stat; reconcile counters
                # without reporting it as an eviction performed by us.
                pass
            except OSError:
                _LOGGER.warning('Could not evict inactive cache tile',exc_info=True)
                continue
            else:
                removed += 1
            self._stats['tile_cache_size_bytes']=max(0,self._stats['tile_cache_size_bytes']-size)
            self._stats['tile_cache_total']=max(0,self._stats['tile_cache_total']-1)
        return removed

    def clear(self):
        """Remove shared tiles, not the request budget or PBF index."""
        if self.root.exists():
            shutil.rmtree(self.root)
        for directory in self.base.glob(f'{CACHE_SCHEMA}-*'):
            if directory.is_dir() and re.fullmatch(r'[0-9a-f]{24}',directory.name[len(CACHE_SCHEMA)+1:]):
                shutil.rmtree(directory)
        self._migrated=True
        self._stats={'tile_cache_total':0,'tile_cache_size_bytes':0}

    def write(self,key,record):
        self.migrate()
        return self._write(key,record)

    def _write(self,key,record):
        if not valid_record(record,key):
            raise ValueError('Invalid tile record')
        self.root.mkdir(parents=True,exist_ok=True)
        old_size=None
        try:
            old_size=self.path(key).stat().st_size
        except FileNotFoundError:
            pass
        fd,name=tempfile.mkstemp(prefix='.tile-',dir=self.root)
        try:
            with os.fdopen(fd,'wb') as f:
                with gzip.GzipFile(fileobj=f,mode='wb',compresslevel=3 if record.get('source')=='pbf' else 6) as z:
                    encoded=json.dumps(record,ensure_ascii=False,separators=(',',':'),allow_nan=False).encode('utf8')
                    z.write(encoded)
                f.flush()
                os.fsync(f.fileno())
                new_size=os.fstat(f.fileno()).st_size
            os.replace(name,self.path(key))
            if self._stats is not None:
                self._stats['tile_cache_total'] += int(old_size is None)
                self._stats['tile_cache_size_bytes'] = max(0,self._stats['tile_cache_size_bytes'] + new_size-(old_size or 0))
        finally:
            if os.path.exists(name):
                os.unlink(name)
        return FingerprintedRecord(record,encoded)


class SharedTileDisk(TileDisk):
    """One raw cache per compatible source scope, with serialized disk I/O.

    Each coordinator owns its active graph and protects its own active keys.
    A clear operation may delete shared inactive data but cannot remove a
    different loaded coordinator's protected working set.
    """
    def __init__(self,root,endpoint,touch_on_read=False):
        super().__init__(root,endpoint,touch_on_read)
        self._migrated=True  # fresh shared namespace, no legacy migration
        self._disk_lock=RLock();self._owners_lock=Lock();self._protected={}

    def protect(self,owner,keys):
        with self._owners_lock:self._protected[owner]=frozenset(keys)

    def release(self,owner):
        with self._owners_lock:self._protected.pop(owner,None)

    def has_owners(self):
        with self._owners_lock: return bool(self._protected)

    def protected(self,except_owner=None):
        with self._owners_lock:
            return set().union(*(keys for owner,keys in self._protected.items() if owner!=except_owner))

    def read(self,key):
        with self._disk_lock:return super().read(key)
    def read_many(self,keys):
        with self._disk_lock:return super().read_many(keys)
    def read_many_cached(self,keys,memo):
        with self._disk_lock:return super().read_many_cached(keys,memo)
    def write(self,key,record):
        with self._disk_lock:return super().write(key,record)
    def stats(self):
        with self._disk_lock:return super().stats()
    def prune(self,max_bytes,protected):
        with self._disk_lock:return super().prune(max_bytes,set(protected)|self.protected())
    def clear_for(self,owner):
        with self._disk_lock:
            self.release(owner)
            protected={self.path(k) for k in self.protected()}
            for path in self.root.glob('*.json.gz'):
                if path not in protected:path.unlink(missing_ok=True)
            self._stats=None
    def clear(self):
        with self._disk_lock:
            # Preserve live working sets even if invoked without an owner.
            protected={self.path(k) for k in self.protected()}
            for path in self.root.glob('*.json.gz'):
                if path not in protected:path.unlink(missing_ok=True)
            self._stats=None


def shared_tile_disk(hass,settings):
    from .osm_sources import PUBLIC_ENDPOINTS, fallback_endpoints
    path=settings.get('pbf_path','')
    endpoints=fallback_endpoints(settings['endpoint'],settings.get('overpass_fallbacks','auto'))
    # Public providers expose the same OSM dataset. Custom/private sources
    # can expose different maps; never let them contaminate a public scope.
    # Hash the complete ordered pool without leaking endpoint credentials.
    provider=('public' if all(e in PUBLIC_ENDPOINTS for e in endpoints)
              else sha256(json.dumps(endpoints,separators=(',',':')).encode()).hexdigest())
    if path:
        source=os.path.normpath(path if os.path.isabs(path) else hass.config.path(path))
        scope='pbf-'+sha256(json.dumps([source,provider],separators=(',',':')).encode()).hexdigest()[:32]
    else:scope='overpass-'+provider
    root=hass.config.path('.storage','meetup.shared.tiles',scope)
    registry=hass.data.setdefault('meetup_osm_disks',{})
    if scope not in registry:
        registry[scope]=SharedTileDisk(root,settings['endpoint'],bool(settings.get('cache_max_mib')))
    disk=registry[scope]
    if settings.get('cache_max_mib'):disk.touch_on_read=True
    return disk


def routing_signature(element):
    """Only fields consumed by from_osm affect routing equivalence."""
    tags=element.get('tags',{})
    if element['type']=='node':
        return (element['lat'],element['lon'],blocked(tags))
    if element['type']=='relation':
        return (False,)  # walking does not consume motorcar restrictions
    obstacle=obstacle_signature(element)
    if not way_allowed(element):
        return (False,obstacle)
    return (tuple(element.get('nodes',[])), True, obstacle, *foot_directions(tags))


def merge_records(records,bbox,endpoint):
    """Deduplicate full ways and nodes by (type,id), prefer newest source.
    Report conflicting versions, use oldest source/download for freshness."""
    if not records:
        raise ValueError('No tiles to merge')
    elements={}
    conflicts=set()
    car_conflicts=set()
    from .driving import car_allowed, car_blocked, directions, speed_kmh, stop_allowed
    def car_signature(el):
        tags=el.get('tags',{})
        if el['type']=='node': return (el['lat'],el['lon'],car_blocked(tags))
        if el['type']=='relation': return (el.get('members'),tags)
        if not car_allowed(tags): return (False,obstacle_signature(el))
        return (tuple(el['nodes']),directions(tags),speed_kmh(tags,'forward'),speed_kmh(tags,'backward'),stop_allowed(tags),obstacle_signature(el))
    stamps=[]
    seen=set()
    duplicates=0
    owners={}
    duplicate_owners={}
    # Include walkable references from *all* source versions, not just the
    # winning way version: a way may have become inaccessible meanwhile.
    def routing_nodes():
        walkable_nodes = {ref for record in records.values()
                          for el in record['raw']['elements']
                          if el['type'] == 'way' and (way_allowed(el) or obstacle_way(el.get('tags',{})))
                          for ref in el['nodes']}
        car_nodes={ref for record in records.values() for el in record['raw']['elements'] if el['type']=='way' and (car_allowed(el.get('tags',{})) or obstacle_way(el.get('tags',{}))) for ref in el['nodes']}
        # Standalone mapped barrier nodes are also used by the connector guard.
        walkable_nodes.update(el['id'] for record in records.values() for el in record['raw']['elements']
                              if el['type']=='node' and blocked(el.get('tags',{})))
        car_nodes.update(el['id'] for record in records.values() for el in record['raw']['elements']
                         if el['type']=='node' and car_blocked(el.get('tags',{})))
        return walkable_nodes,car_nodes
    walkable_nodes=car_nodes=None
    def priority(item):
        key,record=item
        t,_=stamp(record['raw'])
        return (t if t is not None else float('-inf'),record['timestamp'],key)
    for key,record in sorted(records.items(),key=priority):
        t,v=stamp(record['raw'])
        stamps.append((t,v))
        if v is not None:
            seen.add(v)
        for el in record['raw']['elements']:
            ident=(el['type'],el['id'])
            if ident in elements:
                duplicates+=1
                keys=duplicate_owners.setdefault(ident,{owners[ident]})
                keys.add(key)
                if el == elements[ident]:
                    # Identical PBF/full-way overlap: no profile signatures needed.
                    elements[ident]=el;owners[ident]=key
                    continue
                if walkable_nodes is None: walkable_nodes,car_nodes=routing_nodes()
                relevant = el['type'] != 'node' or el['id'] in walkable_nodes
                if relevant and (ident in conflicts or routing_signature(elements[ident]) != routing_signature(el)):
                    conflicts.add(ident)
                car_relevant=el['type']!='node' or el['id'] in car_nodes
                if car_relevant and (ident in car_conflicts or car_signature(elements[ident])!=car_signature(el)):
                    car_conflicts.add(ident)
            elements[ident]=el
            owners[ident]=key
    conflict_keys = {key for ident in conflicts for key in duplicate_owners[ident]}
    # Never certify an unknown source as fresh; choose oldest actual timestamp.
    oldest=min(stamps,key=lambda x:x[0])[1] if all(t is not None for t,v in stamps) else None
    newest=max((x for x in stamps if x[0] is not None),default=(None,None),key=lambda x:x[0])[1]
    raw={'elements':list(elements.values()),'osm3s':{'timestamp_osm_base':oldest}}
    # Missing referenced nodes indicate broken/incompatible source snapshots.
    nodes={ident[1] for ident in elements if ident[0]=='node'}
    missing=0
    car_missing=0
    car_missing_keys=set()
    missing_keys=set()
    for ident,el in elements.items():
        if el['type']!='way': continue
        count=sum(i not in nodes for i in el.get('nodes',[]))
        if not count: continue
        obstacle=obstacle_way(el.get('tags',{}))
        if way_allowed(el) or obstacle:
            missing+=count;missing_keys.add(owners[ident])
        if car_allowed(el.get('tags',{})) or obstacle:
            car_missing+=count;car_missing_keys.add(owners[ident])
    return {'bbox':list(bbox),'timestamp':min(r['timestamp'] for r in records.values()),'endpoint':endpoint,'raw':raw,
            'tile_signature':[[*k,records[k]['timestamp']] for k in sorted(records)],'tile_count':len(records),'tile_keys':[list(k) for k in sorted(records)],'tile_conflicts':len(conflicts),'tile_conflict_keys':[list(k) for k in sorted(conflict_keys)],'tile_missing_refs':missing,'tile_missing_ref_keys':[list(k) for k in sorted(missing_keys)],'tile_duplicates':duplicates,
            'tile_car_conflicts':len(car_conflicts),'tile_car_conflict_keys':[list(k) for k in sorted({key for ident in car_conflicts for key in duplicate_owners[ident]})],
            'tile_car_missing_refs':car_missing,'tile_car_missing_ref_keys':[list(k) for k in sorted(car_missing_keys)],
            'tile_snapshot_mixed':len(seen)>1 or any(t is None for t,v in stamps),'osm_data_newest_timestamp':newest}


class MergeBuilder:
    """Bounded append-only merge index; cold merge is the correctness fallback.

    Records owned by the coordinator are immutable snapshots. Identity is
    required for retained tiles; replacements, conflicts, reordered priorities
    and missing references take the original reference implementation.
    """
    MAX_ELEMENTS=650_000

    def __init__(self):
        self.clear()

    def clear(self):
        self.records={}
        self.elements={}
        self.metadata=None
        self.max_priority=None
        self.incremental=False

    @staticmethod
    def priority(key,record):
        t,_=stamp(record['raw'])
        return (t if t is not None else float('-inf'),record['timestamp'],key)

    def merge(self,records,bbox,endpoint,*,cold_merge=merge_records):
        self.incremental=False
        previous=self.records
        if (self.metadata is not None and previous.keys()<=records.keys()
                and all(records[k] is r for k,r in previous.items())):
            new=sorted(records.keys()-previous.keys(),key=lambda k:self.priority(k,records[k]))
            if not new or self.priority(new[0],records[new[0]])>=self.max_priority:
                added={};duplicates=0;safe=True
                for k in new:
                    for el in records[k]['raw']['elements']:
                        ident=(el['type'],el['id'])
                        old=added.get(ident,self.elements.get(ident))
                        if old is not None:
                            if old!=el:
                                safe=False;break
                            duplicates+=1
                        else: added[ident]=el
                    if not safe: break
                if safe and len(self.elements)+len(added)<=self.MAX_ELEMENTS:
                    # Every old relevant reference was present. Reject any
                    # unknown new reference, even for an irrelevant way, and
                    # let the full merge classify it.
                    safe=all(('node',ref) in added or ('node',ref) in self.elements
                             for el in added.values() if el['type']=='way' for ref in el['nodes'])
                else: safe=False
                if safe:
                    self.elements.update(added)
                    keys=sorted(records)
                    stamps=[stamp(records[k]['raw']) for k in sorted(records,key=lambda k:self.priority(k,records[k]))]
                    oldest=min(stamps,key=lambda x:x[0])[1] if all(t is not None for t,v in stamps) else None
                    newest=max((x for x in stamps if x[0] is not None),default=(None,None),key=lambda x:x[0])[1]
                    raw={'elements':list(self.elements.values()),'osm3s':{'timestamp_osm_base':oldest}}
                    result={**self.metadata,'bbox':list(bbox),'endpoint':endpoint,
                            'timestamp':min(r['timestamp'] for r in records.values()),
                            'tile_signature':[[*k,records[k]['timestamp']] for k in keys],
                            'tile_count':len(keys),'tile_keys':[list(k) for k in keys],
                            'tile_duplicates':self.metadata['tile_duplicates']+duplicates,
                            'tile_snapshot_mixed':len({v for _,v in stamps if v is not None})>1 or any(t is None for t,v in stamps),
                            'osm_data_newest_timestamp':newest,'raw':raw}
                    self.records=dict(records);self.metadata={k:v for k,v in result.items() if k!='raw'}
                    if new:self.max_priority=self.priority(new[-1],records[new[-1]])
                    self.incremental=True
                    return result
        result=cold_merge(records,bbox,endpoint)
        self.clear()
        if (not any(result[k] for k in ('tile_conflicts','tile_car_conflicts','tile_missing_refs','tile_car_missing_refs'))
                and len(result['raw']['elements'])<=self.MAX_ELEMENTS):
            elements={(el['type'],el['id']):el for el in result['raw']['elements']}
            # A formerly irrelevant conflicting node could become relevant
            # when a later way references it. Retain only exact duplicates.
            if any(elements[(el['type'],el['id'])]!=el for record in records.values()
                   for el in record['raw']['elements']):
                return result
            self.records=dict(records)
            self.elements=elements
            self.metadata={k:v for k,v in result.items() if k!='raw'}
            self.max_priority=max(self.priority(k,r) for k,r in records.items())
        return result
