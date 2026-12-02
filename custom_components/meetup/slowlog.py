"""Bounded, refresh-local diagnostic capture; no disk writes for fast runs."""
from collections import deque
from contextvars import ContextVar
from datetime import datetime, timezone
from hashlib import sha256
from pathlib import Path
from threading import Lock
from time import monotonic
import os
import re
import tempfile
import uuid

SLOW_REFRESH_SECONDS=30.
MAX_CAPTURE_BYTES=8*1024*1024
MAX_LINE_BYTES=64*1024
MAX_RECORDS=20000
MAX_FILES=20
CAPTURE=ContextVar('meetup_slow_refresh_capture',default=None)
_WRITE_LOCK=Lock()
# Never persist credentials from exception strings or endpoint URLs.
_URL_QUERY=re.compile(r'(https?://[^\s?\'"]+)\?[^\s\'"]+',re.I)
_URL_AUTH=re.compile(r'(https?://)[^/\s@]+@',re.I)
_SECRET_FIELD=re.compile(r'(?i)(["\']?\b(?:api[_-]?key|access[_-]?token|refresh[_-]?token|token|password|authorization|client[_-]?secret)\b["\']?\s*[:=]\s*)(?:"[^"]*"|\'[^\']*\'|[^\s,;}]+)')
_BEARER=re.compile(r'(?i)\bBearer\s+[^\s,;\'"]+')


class SlowRefreshCapture:
    def __init__(self,entry,run,version,*,started=None,secrets=(),limit=MAX_CAPTURE_BYTES):
        self.started=monotonic() if started is None else started
        self.utc=datetime.now(timezone.utc)
        self.entry=sha256(str(entry).encode()).hexdigest()[:10]
        self.run=run
        self.version=version
        self.filename=(f'meetup-slow-{self.utc:%Y%m%dT%H%M%S.%fZ}-'
                       f'{self.entry}-run{self.run:04d}-{uuid.uuid4().hex[:8]}.log')
        self.destination=None
        self.final_written=False
        self.checkpoint_requested=False
        self.secrets=tuple(str(s) for s in secrets if s)
        self.limit=limit
        self.head=[];self.tail=deque()
        self.head_bytes=self.tail_bytes=0
        self.dropped=0
        self.closed=False
        self.lock=Lock()

    def redact(self,message):
        for secret in self.secrets:
            message=message.replace(secret,'[REDACTED]')
        message=_URL_AUTH.sub(r'\1[REDACTED]@',message)
        message=_URL_QUERY.sub(r'\1?[REDACTED]',message)
        message=_BEARER.sub('Bearer [REDACTED]',message)
        return _SECRET_FIELD.sub(r'\1[REDACTED]',message)

    def append(self,name,message,args=(),*,level='DEBUG'):
        if self.closed:return
        try:
            if args:
                message=message%(args[0] if len(args)==1 and isinstance(args[0],dict) else args)
            message=self.redact(str(message))
            stamp=datetime.now(timezone.utc).isoformat(timespec='milliseconds')
            elapsed=max(0.,monotonic()-self.started)
            line=f'{stamp} +{elapsed:9.3f}s {level} {name}: {message}\n'.encode('utf-8','replace')
            maximum=min(MAX_LINE_BYTES,max(1,self.limit//4))
            if len(line)>maximum:
                marker=b' ... [record truncated]\n'
                line=line[:max(0,maximum-len(marker))]+marker[:maximum]
            with self.lock:
                if self.closed:return
                if not self.tail and not self.dropped and len(self.head)<MAX_RECORDS//4 and self.head_bytes+len(line)<=self.limit//4:
                    self.head.append(line);self.head_bytes+=len(line)
                else:
                    self.tail.append(line);self.tail_bytes+=len(line)
                    while self.tail and (self.head_bytes+self.tail_bytes>self.limit or len(self.tail)>MAX_RECORDS-len(self.head)):
                        self.tail_bytes-=len(self.tail.popleft());self.dropped+=1
        except Exception:
            # Diagnostics must not change routing or raise on a log argument.
            return

    def _payload(self,elapsed,outcome):
        header=(f'MeetUp {self.version} | run={self.run:04d} | entry={self.entry}\n'
                f'Started UTC: {self.utc.isoformat()}\n'
                f'Duration: {elapsed:.3f}s | outcome={outcome}\n'
                'Private diagnostic: may contain exact GPS coordinates and entity identifiers.\n\n').encode()
        gap=(f'\n[... {self.dropped} intermediate records omitted: buffer limit ...]\n\n'.encode()
             if self.dropped else b'')
        return (header,*self.head,gap,*self.tail)

    def checkpoint(self,elapsed):
        """One interim snapshot for a still-running slow computation."""
        with self.lock:
            if self.closed or self.checkpoint_requested or elapsed<=SLOW_REFRESH_SECONDS:return None
            self.checkpoint_requested=True
            return self._payload(elapsed,'running')

    def close(self,elapsed,outcome):
        """Freeze only slow runs; release memory and credentials on every path."""
        with self.lock:
            self.closed=True
            payload=self._payload(elapsed,outcome) if elapsed>SLOW_REFRESH_SECONDS else None
            self.head.clear();self.tail.clear()
            self.head_bytes=self.tail_bytes=0
            self.secrets=()
        return payload


def active():
    capture=CAPTURE.get()
    return capture is not None and not capture.closed


def capture_message(name,message,*args,level='DEBUG'):
    capture=CAPTURE.get()
    if capture is not None and not capture.closed:
        capture.append(name,message,args,level=level)


def save_slow_refresh(capture,payload,directories,final=True):
    """Write one complete UTF-8 file atomically, retaining only recent logs.

    A media mount is optional. Do not create a missing /media root; use
    the private configuration fallback if it is absent or not writable.
    """
    last_error=None
    with _WRITE_LOCK:
        # A late checkpoint must never replace a completed log.
        if capture.final_written:return capture.destination
        folders=list(map(Path,directories))
        if capture.destination is not None:
            folders=list(dict.fromkeys([capture.destination.parent,*folders]))
        for folder in folders:
            temporary=None
            try:
                if folder==Path('/media/meetup') and not folder.parent.is_dir():raise OSError('media mount unavailable')
                folder.mkdir(mode=0o700,parents=True,exist_ok=True)
                with tempfile.NamedTemporaryFile(dir=folder,prefix='.meetup-',suffix='.tmp',delete=False) as handle:
                    temporary=Path(handle.name)
                    handle.writelines(payload)
                destination=folder/capture.filename
                os.replace(temporary,destination)
                temporary=None
                capture.destination=destination
                capture.final_written=final
                # Only rotate files owned by this feature; never other logs.
                try:
                    files=sorted(folder.glob('meetup-slow-*.log'),key=lambda p:p.name,reverse=True)
                    for old in files[MAX_FILES:]:
                        old.unlink(missing_ok=True)
                except OSError:
                    pass
                return destination
            except OSError as exc:
                last_error=exc
            finally:
                if temporary is not None:
                    try:temporary.unlink(missing_ok=True)
                    except OSError:pass
    if last_error is not None:raise last_error
    raise OSError('No slow log directory configured')
