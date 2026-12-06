"""Automatic ROS 1 -> ROS 2 message field coercion (int/numpy -> float, Time/Duration)."""

from __future__ import annotations

from typing import Any


_FLOAT_TYPES = {"float", "double", "float32", "float64"}
_INT_TYPES = {"int8", "uint8", "int16", "uint16", "int32", "uint32", "int64", "uint64", "octet", "byte"}


def coerce_value(value: Any, field_type: str) -> Any:
    """Coerce Python/NumPy scalars and compat Time/Duration to strict ROS 2 field types."""
    if value is None:
        return None
    if field_type in _FLOAT_TYPES:
        return float(value)
    if field_type in _INT_TYPES:
        return int(value)
    if field_type == "boolean":
        return bool(value)
    if field_type == "string":
        return str(value)
    if field_type == "builtin_interfaces/Time":
        if hasattr(value, "sec") and hasattr(value, "nanosec"):
            try:
                from builtin_interfaces.msg import Time as Ros2Time
                if not isinstance(value, Ros2Time):
                    return Ros2Time(sec=int(value.sec), nanosec=int(value.nanosec))
            except ImportError:
                pass
        return value
    if field_type == "builtin_interfaces/Duration":
        if hasattr(value, "sec") and hasattr(value, "nanosec"):
            try:
                from builtin_interfaces.msg import Duration as Ros2Duration
                if not isinstance(value, Ros2Duration):
                    return Ros2Duration(sec=int(value.sec), nanosec=int(value.nanosec))
            except ImportError:
                pass
        return value
    return value


def populate_ros_message(msg: Any, *args: Any, **kwargs: Any) -> Any:
    """Populate a ROS 2 message or service request using positional and/or keyword args."""
    field_types: dict[str, str] = {}
    if hasattr(msg, "get_fields_and_field_types"):
        field_types = msg.get_fields_and_field_types()
    field_names = list(field_types.keys())

    if len(args) == 1 and not kwargs and isinstance(args[0], type(msg)):
        return args[0]

    for index, value in enumerate(args):
        if index >= len(field_names):
            raise TypeError(f"{type(msg).__name__} takes at most {len(field_names)} positional arguments")
        name = field_names[index]
        if value is not None:
            setattr(msg, name, coerce_value(value, field_types[name]))

    for name, value in kwargs.items():
        if value is None:
            continue
        if name in field_types:
            setattr(msg, name, coerce_value(value, field_types[name]))
        elif hasattr(msg, name):
            setattr(msg, name, value)
        else:
            raise TypeError(f"{type(msg).__name__} has no field '{name}'")
    return msg


_PATCHED_MSG_CLASSES: set[type] = set()


def patch_message_class(cls: type) -> None:
    """Allow int/numpy numeric assignment to float fields on ROS 2 message classes (like ROS 1)."""
    if cls in _PATCHED_MSG_CLASSES or not hasattr(cls, "get_fields_and_field_types"):
        return
    try:
        field_types = cls.get_fields_and_field_types()
    except Exception:
        return

    for field_name, field_type in field_types.items():
        if field_type not in _FLOAT_TYPES and field_type not in _INT_TYPES:
            continue
        prop = getattr(cls, field_name, None)
        if not isinstance(prop, property) or prop.fset is None:
            continue
        orig_fset = prop.fset
        cast_fn = float if field_type in _FLOAT_TYPES else int

        def _make_setter(setter, caster):
            def _wrapped(self, value):
                try:
                    return setter(self, value)
                except AssertionError:
                    return setter(self, caster(value))
            return _wrapped

        setattr(cls, field_name, property(prop.fget, _make_setter(orig_fset, cast_fn), prop.fdel, prop.__doc__))

    _PATCHED_MSG_CLASSES.add(cls)


def patch_common_geometry_msgs() -> None:
    """Relax float/int field setters on common geometry_msgs types used in ROS 1 Clover code."""
    try:
        import geometry_msgs.msg as gm
    except ImportError:
        return
    for name in (
        "Point",
        "Point32",
        "Vector3",
        "Quaternion",
        "Pose",
        "PoseStamped",
        "PointStamped",
        "Vector3Stamped",
        "QuaternionStamped",
        "Twist",
        "TwistStamped",
        "Transform",
        "TransformStamped",
    ):
        cls = getattr(gm, name, None)
        if cls is not None:
            patch_message_class(cls)
