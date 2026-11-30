"""Opt-in verbose diagnostics and bounded refresh progress logging."""
import asyncio
import logging
import time
from contextvars import ContextVar
from functools import wraps

RUN_CONTEXT=ContextVar("meetup_log_run",default=None)
ROOT_DETAIL=logging.getLogger(__package__+".detail")
HEARTBEAT_SECONDS=15.
SUMMARY_INTERVAL=60.
SLOW_PHASE_SECONDS=2.


def run_debug(logger,message,*args):
    """Correlate ordinary module summaries with the originating refresh."""
    context=RUN_CONTEXT.get()
    if context is not None:
        message="[%s run=%04d] "+message
        args=(*context,*args)
    logger.debug(message,*args)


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
        return level==logging.DEBUG and self.target() is not None

    def debug(self,message,*args,**kwargs):
        logger=self.target()
        if logger is not None:
            context=RUN_CONTEXT.get()
            if context is not None:
                message="[%s run=%04d] "+message
                args=(*context,*args)
            logger.debug(message,*args,**kwargs)


class RefreshTrace:
    """Report waiting stages at bounded intervals; no background worker."""
    def __init__(self,coordinator):
        self.coordinator=coordinator
        self.owner=asyncio.current_task()
        self.loop=asyncio.get_running_loop()
        self.started=self.phase_started=time.monotonic()
        self.phase="calculate"
        self.handle=self.loop.call_later(HEARTBEAT_SECONDS,self.heartbeat)

    def heartbeat(self):
        now=time.monotonic()
        self.coordinator.log("WAIT refresh elapsed=%.1fs phase=%s phase_elapsed=%.1fs",
                             now-self.started,self.phase,now-self.phase_started)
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
            old=(trace.phase,trace.phase_started)
            trace.phase=name
            trace.phase_started=time.monotonic()
            outcome="ok"
            try:
                return await fn(self,*args,**kwargs)
            except BaseException as exc:
                outcome=type(exc).__name__
                raise
            finally:
                elapsed=time.monotonic()-trace.phase_started
                trace.phase,trace.phase_started=old
                if elapsed>=SLOW_PHASE_SECONDS:
                    self.log("PHASE %s elapsed=%.3fs outcome=%s",name,elapsed,outcome)
        return wrapped
    return decorate


def refresh_summary_due(previous,data,elapsed,now):
    """Log changed outcomes, slow work, or a periodic idle heartbeat."""
    signature=tuple(data.get(k) for k in (
        "status","model_status","calculation_mode","travel_seconds",
        "optimality_gap_seconds","search_pending","reason","traffic_status",
        "traffic_reason","gps_age_status","position_quality","gps_missing_sources","gps_stale_sources"))
    if previous is None or elapsed>=1. or previous[0]!=signature or now-previous[1]>=SUMMARY_INTERVAL:
        return (signature,now)
    return None
