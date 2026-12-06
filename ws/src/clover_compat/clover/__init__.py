"""Clover ROS 1 Python API compatibility (`from clover import srv, long_callback`)."""

from __future__ import annotations

import functools
import importlib
import queue
import threading
from typing import Any, Callable


def __getattr__(name: str) -> Any:
    if name in {"srv", "msg"}:
        return importlib.import_module(f".{name}", __name__)
    raise AttributeError(f"module {__name__!r} has no attribute {name!r}")


def long_callback(fn: Callable[..., Any]) -> Callable[..., None]:
    """Run slow subscriber callbacks in a background thread, always processing the latest message."""
    latest: queue.Queue[tuple[tuple[Any, ...], dict[str, Any]]] = queue.Queue(maxsize=1)

    def _worker() -> None:
        while True:
            args, kwargs = latest.get()
            try:
                fn(*args, **kwargs)
            except Exception as exc:
                try:
                    import rospy
                    rospy.logerr("Exception in long_callback %s: %s", fn.__name__, exc)
                except Exception:
                    pass

    thread = threading.Thread(target=_worker, name=f"long-cb-{fn.__name__}", daemon=True)
    thread.start()

    @functools.wraps(fn)
    def _wrapper(*args: Any, **kwargs: Any) -> None:
        try:
            latest.get_nowait()
        except queue.Empty:
            pass
        try:
            latest.put_nowait((args, kwargs))
        except queue.Full:
            pass

    return _wrapper


__all__ = ["long_callback", "msg", "srv"]
