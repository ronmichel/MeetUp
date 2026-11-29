"""Thread-safe cooperative cancellation of superseded computations."""


class SearchSuperseded(ValueError):
    """No result or partial proof may be published after this exception."""


def check_cancelled(cancel):
    if cancel is not None and cancel():
        raise SearchSuperseded('Coordinate source or travel mode changed; recalculating')
