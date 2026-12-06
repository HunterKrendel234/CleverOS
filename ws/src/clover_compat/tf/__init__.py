"""ROS 1 tf compatibility module (tf.transformations, TransformListener, TransformBroadcaster)."""

from __future__ import annotations

from typing import Any, Sequence

from . import transformations


class TransformListener:
    """ROS 1 tf.TransformListener backed by tf2_ros.Buffer + TransformListener."""

    def __init__(self, *_args: Any, **_kwargs: Any) -> None:
        from clover_compat_runtime._tf_patch import patch_tf2_ros
        import tf2_ros

        patch_tf2_ros()
        self._buffer = tf2_ros.Buffer()
        self._listener = tf2_ros.TransformListener(self._buffer)

    def lookupTransform(self, target_frame: str, source_frame: str, time: Any = None):
        tr = self._buffer.lookup_transform(target_frame, source_frame, time)
        t = tr.transform.translation
        r = tr.transform.rotation
        return [t.x, t.y, t.z], [r.x, r.y, r.z, r.w]

    def waitForTransform(self, target_frame: str, source_frame: str, time: Any, timeout: Any) -> None:
        self._buffer.lookup_transform(target_frame, source_frame, time, timeout)

    def canTransform(self, target_frame: str, source_frame: str, time: Any = None) -> bool:
        return bool(self._buffer.can_transform(target_frame, source_frame, time))


class TransformBroadcaster:
    """ROS 1 tf.TransformBroadcaster backed by tf2_ros.TransformBroadcaster."""

    def __init__(self) -> None:
        from clover_compat_runtime._runtime import RUNTIME
        import tf2_ros

        self._broadcaster = tf2_ros.TransformBroadcaster(RUNTIME.ensure_node())

    def sendTransform(
        self,
        translation: Sequence[float],
        rotation: Sequence[float],
        time: Any,
        child: str,
        parent: str,
    ) -> None:
        from geometry_msgs.msg import TransformStamped

        msg = TransformStamped()
        msg.header.frame_id = str(parent)
        if hasattr(time, "sec") and hasattr(time, "nanosec"):
            msg.header.stamp.sec = int(time.sec)
            msg.header.stamp.nanosec = int(time.nanosec)
        msg.child_frame_id = str(child)
        msg.transform.translation.x = float(translation[0])
        msg.transform.translation.y = float(translation[1])
        msg.transform.translation.z = float(translation[2])
        msg.transform.rotation.x = float(rotation[0])
        msg.transform.rotation.y = float(rotation[1])
        msg.transform.rotation.z = float(rotation[2])
        msg.transform.rotation.w = float(rotation[3])
        self._broadcaster.sendTransform(msg)


__all__ = ["TransformBroadcaster", "TransformListener", "transformations"]
