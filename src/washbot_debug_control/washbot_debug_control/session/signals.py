"""Scoped SIGINT/SIGTERM conversion, restoring the caller's signal handlers."""
import signal
import threading
from contextlib import contextmanager
from ..model import ControlError, FailureCode


def stop_signals():
    return (signal.SIGINT, signal.SIGTERM) + ((signal.SIGHUP,) if hasattr(signal, "SIGHUP") else ())


def shield_cleanup():
    if threading.current_thread() is threading.main_thread():
        for number in stop_signals():
            signal.signal(number, signal.SIG_IGN)


@contextmanager
def interruption_scope():
    if threading.current_thread() is not threading.main_thread():
        yield
        return
    previous = {}
    def interrupted(number, frame):
        # Ignore repeated signals while unwinding stop/cleanup.
        for value in previous:
            signal.signal(value, signal.SIG_IGN)
        raise ControlError(FailureCode.USER_ABORT, f'Received {signal.Signals(number).name}')
    try:
        for number in stop_signals():
            previous[number] = signal.getsignal(number)
            signal.signal(number, interrupted)
        yield
    finally:
        for number, handler in previous.items():
            signal.signal(number, handler)
