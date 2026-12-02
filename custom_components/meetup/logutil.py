"""Opt-in verbose diagnostics and bounded refresh progress logging."""
import asyncio
import logging
import re
import time
from contextvars import ContextVar
from functools import wraps
from .slowlog import CAPTURE, active as capture_active, capture_message

RUN_CONTEXT=ContextVar("meetup_log_run",default=None)
ROOT_DETAIL=logging.getLogger(__package__+".detail")
HEARTBEAT_SECONDS=15.
SUMMARY_INTERVAL=60.
SLOW_PHASE_SECONDS=2.


def debug_enabled(logger):
    return capture_active() or logger.isEnabledFor(logging.DEBUG)


def run_debug(logger,message,*args,**kwargs):
    """Correlate ordinary module summaries with the originating refresh."""
    context=RUN_CONTEXT.get()
    if context is not None:
        message="[%s run=%04d] "+message
        args=(*context,*args)
    capture_message(logger.name,message,*args)
    logger.debug(message,*args,**kwargs)


def captured_executor(execute,fn,*args):
    """Explicitly propagate only the refresh trace across executor threads."""
    if not capture_active():return execute(fn,*args)
    capture=CAPTURE.get();context=RUN_CONTEXT.get()
    def work():
        a=CAPTURE.set(capture);b=RUN_CONTEXT.set(context)
        try:return fn(*args)
        finally:
            RUN_CONTEXT.reset(b);CAPTURE.reset(a)
    return execute(work)


class DetailLogger:
    """Inherited integration DEBUG must not enable high-volume trace output."""
    def __init__(self,name):
        self.logger=logging.getLogger(name+".detail")

    def target(self):
        for logger in (self.logger,ROOT_DETAIL):
            if 0<logger.level<=logging.DEBUG and logger.isEnabledFor(logging.DEBUG):
                return logger
        return None

    def isEnabledFor(self,level):
        return level==logging.DEBUG and (capture_active() or self.target() is not None)

    def debug(self,message,*args,**kwargs):
        context=RUN_CONTEXT.get()
        if context is not None:
            message="[%s run=%04d] "+message
            args=(*context,*args)
        capture_message(self.logger.name,message,*args)
        logger=self.target()
        if logger is not None:logger.debug(message,*args,**kwargs)


class QuietCoordinatorRefresh(logging.Filter):
    """Only suppress HA's redundant fast successful coordinator message."""
    pattern=re.compile(r"^Finished fetching meetup data in ([0-9]+(?:\.[0-9]+)?) seconds \(success: True\)$")
    def filter(self,record):
        if record.levelno!=logging.DEBUG or record.exc_info:
            return True
        if not isinstance(record.msg,str) or not record.msg.startswith("Finished fetching "):
            return True
        match=self.pattern.fullmatch(record.getMessage())
        return not match or float(match.group(1))>=1.


def install_quiet_refresh_filter(logger):
    if not any(getattr(f,'name',None)=='meetup_quiet_coordinator_refresh' for f in logger.filters):
        logger.addFilter(QuietCoordinatorRefresh('meetup_quiet_coordinator_refresh'))


class RefreshTrace:
    """Report waiting stages at bounded intervals; no background worker."""
    def __init__(self,coordinator,on_heartbeat=None):
        self.coordinator=coordinator
        self.on_heartbeat=on_heartbeat
        self.owner=asyncio.current_task()
        self.loop=asyncio.get_running_loop()
        self.started=self.phase_started=time.monotonic()
        self.phase="calculate"
        self.child_seconds=0.
        self.handle=self.loop.call_later(HEARTBEAT_SECONDS,self.heartbeat)

    def heartbeat(self):
        now=time.monotonic()
        self.coordinator.log("WAIT refresh elapsed=%.1fs phase=%s phase_elapsed=%.1fs",
                             now-self.started,self.phase,now-self.phase_started)
        if self.on_heartbeat is not None:self.on_heartbeat(now)
        self.handle=self.loop.call_later(HEARTBEAT_SECONDS,self.heartbeat)

    def close(self):
        self.handle.cancel()


def logged_phase(name):
    """Nested phases are visible to the watchdog; slow phases get one summary."""
    def decorate(fn):
        @wraps(fn)
        async def wrapped(self,*args,**kwargs):
            trace=getattr(self,"_refresh_trace",None)
            if trace is None or asyncio.current_task() is not trace.owner:
                return await fn(self,*args,**kwargs)
            old=(trace.phase,trace.phase_started,trace.child_seconds)
            trace.phase=name
            trace.phase_started=time.monotonic()
            trace.child_seconds=0.
            outcome="ok"
            capture_message(__name__,"PHASE begin %s",name)
            try:
                return await fn(self,*args,**kwargs)
            except BaseException as exc:
                outcome=type(exc).__name__
                raise
            finally:
                elapsed=time.monotonic()-trace.phase_started
                own=max(0.,elapsed-trace.child_seconds)
                trace.phase,trace.phase_started,trace.child_seconds=old
                trace.child_seconds+=elapsed
                # Parent phase sums remain useful only when they add
                # significant unaccounted work, or report an error.
                capture_message(__name__,"PHASE end %s elapsed=%.3fs own_s=%.3fs outcome=%s",name,elapsed,own,outcome)
                if elapsed>=SLOW_PHASE_SECONDS and (own>=SLOW_PHASE_SECONDS or outcome!="ok"):
                    self.log("PHASE %s elapsed=%.3fs own_s=%.3fs outcome=%s",name,elapsed,own,outcome)
        return wrapped
    return decorate


def refresh_summary_due(previous,data,elapsed,now):
    """Log changed outcomes, slow work, or a periodic idle heartbeat."""
    signature=tuple(data.get(k) for k in (
        "status","model_status","calculation_mode","travel_seconds",
        "optimality_gap_seconds","search_pending","reason","traffic_status",
        "traffic_reason","gps_age_status","position_quality","gps_missing_sources","gps_stale_sources",
        "uncertainty_status"))
    if previous is None or elapsed>=1. or previous[0]!=signature or now-previous[1]>=SUMMARY_INTERVAL:
        return (signature,now)
    return None
