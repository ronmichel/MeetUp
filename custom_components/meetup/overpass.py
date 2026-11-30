"""Pure Overpass response validation, retry and rolling-budget helpers."""
import json
import logging
from .logutil import DetailLogger
import time
from datetime import timezone
from email.utils import parsedate_to_datetime
from math import isfinite

from .osm_sources import query_for as osm_query_for
from .tiles import validate_raw

_LOGGER=logging.getLogger(__name__)
_DETAIL=DetailLogger(__name__)
MAX_RETRY_AFTER=86400
QUERY_TIMEOUT=120

class OSMResponseError(ValueError):
    """Safe, locally constructed response validation message."""


class FetchDeferred(ValueError):
    """Normal retry/budget deferral, not a network failure."""


def retry_delay(failures):
    return min(3600, 120 * 2 ** min(max(0, failures - 1), 5))


def retry_after_seconds(value, now):
    """Parse delta-seconds or an HTTP date without using local time.

    RFC mail-style -0000 dates parse as naive UTC. Treat them as UTC,
    never as the host's timezone. Invalid headers do not override backoff.
    """
    try:
        delay = float(value)
    except (TypeError, ValueError):
        try:
            date = parsedate_to_datetime(value)
            if date.tzinfo is None:
                date = date.replace(tzinfo=timezone.utc)
            delay = date.timestamp() - now
        except (ValueError, TypeError, OverflowError, OSError):
            return 0.
    return min(MAX_RETRY_AFTER, max(0., delay)) if isfinite(delay) else 0.


def sanitize_budget(value):
    """Recover valid rolling-budget records without trusting storage types."""
    value = value if isinstance(value, dict) else {}

    def numeric(v):
        return type(v) in (int, float) and 0 <= v <= 2**53 and isfinite(v)

    def sequence(v):
        return v if isinstance(v, (tuple, list)) else ()

    now = time.time()
    # A future timestamp (clock correction/corruption) must not reserve
    # rolling budget for years; retain its charge for at most the next day.
    times = [min(t, now) for t in sequence(value.get('fetch_times')) if numeric(t)]
    downloads = [[min(row[0], now), row[1]] for row in sequence(value.get('downloads'))
                 if isinstance(row, (tuple, list)) and len(row) == 2
                 and all(numeric(v) for v in row)]
    failures = value.get('fetch_failures', 0)
    next_fetch = value.get('next_fetch', 0.)
    return {'endpoint': value.get('endpoint') if isinstance(value.get('endpoint'), str) else None,
            'fetch_times': times, 'downloads': downloads,
            'fetch_failures': failures if type(failures) is int and failures >= 0 else 0,
            'next_fetch': next_fetch if numeric(next_fetch) else 0.}


def query_for(b):
    return osm_query_for(b, QUERY_TIMEOUT)


def parse_map(payload):
    """Validate the response without building a graph twice per download."""
    _DETAIL.debug('OSM parse: decoding JSON (%d bytes)', len(payload))
    try:
        raw = json.loads(payload)
    except (ValueError, RecursionError):
        raise OSMResponseError('Invalid Overpass JSON') from None
    if isinstance(raw, dict) and 'remark' in raw:
        raise OSMResponseError('Incomplete Overpass response (server remark)')
    try:
        validate_raw(raw)
    except ValueError as exc:
        raise OSMResponseError(str(exc)) from None
    # The query explicitly requests every referenced node. Refuse a partial
    # response before it can overwrite a complete cached tile.
    nodes={el['id'] for el in raw['elements'] if el['type']=='node'}
    if any(ref not in nodes for el in raw['elements'] if el['type']=='way' for ref in el['nodes']):
        raise OSMResponseError('Overpass response missing referenced way nodes')
    _DETAIL.debug('OSM parse: %d elements', len(raw['elements']))
    return raw



