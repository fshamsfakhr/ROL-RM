"""Transfer arm ownership through ros2_control and follow external switches."""
import json
import time

import numpy as np

from ..constants import ARM_CONTROLLERS, NS, OWNER, PREFIX
from .reference import normalize_quaternion


class ControllerModes:
    def __init__(self, node, arm, group, clock):
        from controller_manager_msgs.msg import ControllerManagerActivity
        from controller_manager_msgs.srv import ListControllers, SwitchController
        from rclpy.qos import DurabilityPolicy, QoSProfile
        from std_srvs.srv import SetBool, Trigger

        self.arm, self.clock = arm, clock
        self.active = self.switching = self.closed = False
        self.states = {}
        self.epoch = -1
        self.future = None
        self.list_request = ListControllers.Request
        self.switch_request = SwitchController.Request
        self.list_client = node.create_client(ListControllers, NS + "/controller_manager/list_controllers")
        self.switch_client = node.create_client(SwitchController, NS + "/controller_manager/switch_controller")
        node.create_subscription(ControllerManagerActivity, NS + "/controller_manager/activity",
                                 self._activity, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        node.create_service(SetBool, PREFIX + "/enable", self._enable)
        for mode in ARM_CONTROLLERS:
            node.create_service(Trigger, NS + "/select_controller/" + mode,
                                self._select(mode), callback_group=group)

    def close(self):
        self.closed = True
        if self.future is not None:
            self.future.cancel()

    def _activity(self, message):
        stamp = message.header.stamp.sec * 1_000_000_000 + message.header.stamp.nanosec
        if self.closed or stamp <= self.epoch:
            return
        self.epoch = stamp
        self.states = {c.name: c.state.label for c in message.controllers}
        active = any(c.name == OWNER and c.state.id == 3 for c in message.controllers)
        if active != self.active:
            self.active = active
            self.arm.set_enabled(active)

    def _enable(self, request, response):
        if request.data and not self.active:
            response.success = False
            response.message = "Activate arm_cartesian_controller first"
            return response
        self.arm.set_enabled(request.data)
        response.success = True
        response.message = "Cartesian impedance enabled" if self.arm.enabled else "Cartesian impedance disabled"
        return response

    async def _switch(self, selected):
        if self.states.get(selected) != "inactive" or not self.switch_client.service_is_ready():
            raise RuntimeError(selected + " is not ready")
        active = [n for n in ARM_CONTROLLERS.values() if n != selected and self.states.get(n) == "active"]
        request = self.switch_request(activate_controllers=[selected], deactivate_controllers=active,
                                      strictness=self.switch_request.STRICT, activate_asap=True)
        request.timeout.sec = 2
        start = time.perf_counter()
        # Retain Cartesian gravity hold until the manager commits.
        self.future = self.switch_client.call_async(request)
        result = await self.future
        elapsed = time.perf_counter() - start
        if self.closed:
            return elapsed
        if not result.ok:
            raise RuntimeError("Controller manager rejected the switch: " + result.message)
        # Ignore delayed snapshots from before the committed switch.
        self.epoch = max(self.epoch, round(self.clock() * 1e9))
        self.states.update({n: "active" if n == selected else "inactive" for n in ARM_CONTROLLERS.values()})
        return elapsed

    def _select(self, mode):
        async def callback(_request, response):
            if self.switching or self.closed:
                response.success = False
                response.message = "A controller switch is already in progress or the scene is closing"
                return response
            self.switching = True
            started = time.perf_counter()
            selected = ARM_CONTROLLERS[mode]
            try:
                if not self.states:
                    if not self.list_client.service_is_ready():
                        raise RuntimeError("Controller manager is not ready")
                    self.future = self.list_client.call_async(self.list_request())
                    result = await self.future
                    if self.closed:
                        return response
                    self.states = {c.name: c.state for c in result.controller}
                switched = self.states.get(selected) != "active"
                elapsed = await self._switch(selected) if switched else 0.
                if self.closed:
                    return response
                self.active = selected == OWNER
                self.arm.set_enabled(self.active)
                pose = self.arm.pose()
                response.success = True
                response.message = json.dumps({**self.arm.model, "mode": mode, "switched": switched,
                    "switch_seconds": elapsed, "total_seconds": time.perf_counter() - started,
                    "current_pose": np.r_[pose[:3], normalize_quaternion(pose[3:])].tolist()})
            except Exception as error:
                response.success, response.message = False, str(error)
            finally:
                self.switching = False
                self.future = None
            return response
        return callback
