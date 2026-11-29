"""Thread-safe cooperative cancellation of superseded computations."""
import asyncio


class SearchSuperseded(ValueError):
    """No result or partial proof may be published after this exception."""


def check_cancelled(cancel):
    if cancel is not None and cancel():
        raise SearchSuperseded('Coordinate source or travel mode changed; recalculating')



async def drain_owned_task(task,on_cancel=None):
    """Drain an owned worker even if its caller is cancelled repeatedly.

    Return whether cancellation was requested so the owner can first commit
    its accounting or release its resources. Never swallow a worker failure.
    """
    cancelled=False
    while not task.done():
        try:
            await asyncio.shield(task)
        except asyncio.CancelledError:
            if task.cancelled(): raise
            cancelled=True
            if on_cancel is not None: on_cancel()
    task.result()
    return cancelled
