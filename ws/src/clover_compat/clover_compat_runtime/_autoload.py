"""Lightweight lazy import hook installed via clover_compat.pth."""

from __future__ import annotations

import builtins
import os


_INSTALLED = False
_TARGETS = {"tf2_ros", "tf2_geometry_msgs", "geometry_msgs", "mavros"}


def install_compat_hooks() -> None:
    global _INSTALLED
    if _INSTALLED or os.environ.get("CLOVER_DISABLE_COMPAT") == "1":
        return
    _INSTALLED = True

    orig_import = builtins.__import__

    def _compat_import(name, globals=None, locals=None, fromlist=(), level=0):
        module = orig_import(name, globals, locals, fromlist, level)
        if level == 0:
            root = name.split(".", 1)[0]
            if root in _TARGETS:
                try:
                    if root == "geometry_msgs":
                        from ._coerce import patch_common_geometry_msgs
                        patch_common_geometry_msgs()
                    elif root == "tf2_ros":
                        from ._tf_patch import patch_tf2_ros
                        patch_tf2_ros()
                    elif root == "tf2_geometry_msgs":
                        from ._tf_patch import patch_tf2_geometry_msgs
                        patch_tf2_geometry_msgs()
                    elif root == "mavros":
                        from ._tf_patch import patch_mavros_mavlink
                        patch_mavros_mavlink()
                except Exception:
                    pass
        return module

    builtins.__import__ = _compat_import


try:
    install_compat_hooks()
except Exception:
    pass
