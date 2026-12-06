"""ROS 1 dynamic_reconfigure.client.Client backed by ROS 2 SetParameters / GetParameters."""

from __future__ import annotations

import threading
from typing import Any, Callable

from clover_compat_runtime._runtime import RUNTIME


def _to_ros_param(name: str, value: Any):
    from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue

    pv = ParameterValue()
    if isinstance(value, bool):
        pv.type = ParameterType.PARAMETER_BOOL
        pv.bool_value = value
    elif isinstance(value, int):
        pv.type = ParameterType.PARAMETER_INTEGER
        pv.integer_value = value
    elif isinstance(value, float):
        pv.type = ParameterType.PARAMETER_DOUBLE
        pv.double_value = value
    else:
        pv.type = ParameterType.PARAMETER_STRING
        pv.string_value = str(value)
    return Parameter(name=str(name), value=pv)


class Client:
    """Drop-in replacement for `dynamic_reconfigure.client.Client(node_name)`."""

    def __init__(
        self,
        name: str,
        timeout: float | None = 5.0,
        config_callback: Callable[[dict[str, Any]], None] | None = None,
        description_callback: Callable[[Any], None] | None = None,
    ) -> None:
        del description_callback
        from rcl_interfaces.srv import GetParameters, SetParameters

        self.name = "/" + str(name).lstrip("/")
        self._timeout = 5.0 if timeout is None else float(timeout)
        self._config_callback = config_callback
        self._node = RUNTIME.ensure_node()
        self._set_client = self._node.create_client(
            SetParameters, f"{self.name}/set_parameters", callback_group=RUNTIME.callback_group
        )
        self._get_client = self._node.create_client(
            GetParameters, f"{self.name}/get_parameters", callback_group=RUNTIME.callback_group
        )

    def update_configuration(self, changes: dict[str, Any]) -> dict[str, Any]:
        from rcl_interfaces.srv import SetParameters

        if not self._set_client.wait_for_service(timeout_sec=self._timeout):
            raise RuntimeError(f"Parameter service {self.name}/set_parameters unavailable")
        req = SetParameters.Request(parameters=[_to_ros_param(k, v) for k, v in changes.items()])
        future = self._set_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(self._timeout):
            raise TimeoutError(f"Timed out updating parameters on {self.name}")
        result = future.result()
        for (key, _), status in zip(changes.items(), result.results):
            if not status.successful:
                raise RuntimeError(f"Failed to set parameter '{key}' on {self.name}: {status.reason}")
        if self._config_callback is not None:
            self._config_callback(dict(changes))
        return dict(changes)

    def get_configuration(self, names: list[str] | None = None, timeout: float | None = None) -> dict[str, Any]:
        from rcl_interfaces.msg import ParameterType
        from rcl_interfaces.srv import GetParameters

        if not names:
            return {}
        wait_sec = self._timeout if timeout is None else float(timeout)
        if not self._get_client.wait_for_service(timeout_sec=wait_sec):
            raise RuntimeError(f"Parameter service {self.name}/get_parameters unavailable")
        req = GetParameters.Request(names=list(names))
        future = self._get_client.call_async(req)
        done = threading.Event()
        future.add_done_callback(lambda _f: done.set())
        if not done.wait(wait_sec):
            raise TimeoutError(f"Timed out reading parameters from {self.name}")
        out: dict[str, Any] = {}
        for key, pv in zip(names, future.result().values):
            if pv.type == ParameterType.PARAMETER_BOOL:
                out[key] = pv.bool_value
            elif pv.type == ParameterType.PARAMETER_INTEGER:
                out[key] = pv.integer_value
            elif pv.type == ParameterType.PARAMETER_DOUBLE:
                out[key] = pv.double_value
            elif pv.type == ParameterType.PARAMETER_STRING:
                out[key] = pv.string_value
        return out

    def close(self) -> None:
        for cli in (self._set_client, self._get_client):
            try:
                self._node.destroy_client(cli)
            except Exception:
                pass
