"""MAVLink connection wrapper filtering by system ID."""

import time

from pymavlink import mavutil


class VehicleConnection:
    """Filter a MAVLink link so reads and commands target one system ID."""

    def __init__(self, link, system_id):
        self.link = link
        self.target_system = system_id
        self.target_component = mavutil.mavlink.MAV_COMP_ID_AUTOPILOT1
        self.mav = link.mav
        self.last = {}      # latest message of each type
        self.events = []    # STATUSTEXT / COMMAND_ACK / PARAM_VALUE since last take_events()
        self.listener = None  # optional callback(system_id, message) for every message

    def poll(self):
        """Drain every pending message without blocking; keep the newest of each type."""
        count = 0
        while True:
            message = self.link.recv_match(blocking=False)
            if message is None:
                return count
            kind = message.get_type()
            if kind == 'BAD_DATA' or message.get_srcSystem() != self.target_system:
                continue
            self.last[kind] = message
            if self.listener is not None:
                self.listener(self.target_system, message)
            if kind in ('STATUSTEXT', 'COMMAND_ACK', 'PARAM_VALUE'):
                self.events.append(message)
            count += 1

    def take_events(self):
        events, self.events = self.events, []
        return events

    @property
    def armed(self):
        heartbeat = self.last.get('HEARTBEAT')
        return bool(heartbeat and heartbeat.base_mode
                    & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

    def set_param(self, name, value):
        self.mav.param_set_send(
            self.target_system, self.target_component, name.encode(),
            float(value), mavutil.mavlink.MAV_PARAM_TYPE_INT32)

    def recv_match(self, type=None, blocking=False, timeout=None):
        deadline = None if timeout is None else time.monotonic() + timeout
        while True:
            remaining = None if deadline is None else max(0.0, deadline - time.monotonic())
            message = self.link.recv_match(
                type=type, blocking=blocking, timeout=remaining)
            if message is None:
                return None
            if message.get_srcSystem() == self.target_system:
                return message
            if deadline is not None and time.monotonic() >= deadline:
                return None

    def mode_mapping(self):
        previous = self.link.sysid
        self.link.sysid = self.target_system
        try:
            return self.link.mode_mapping()
        finally:
            self.link.sysid = previous

    def set_mode(self, custom_mode):
        self.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_DO_SET_MODE, 0,
            mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED,
            custom_mode, 0, 0, 0, 0, 0)

    def arducopter_arm(self):
        self._arm_command(1)

    def arducopter_disarm(self):
        self._arm_command(0)

    def _arm_command(self, arm):
        self.mav.command_long_send(
            self.target_system, self.target_component,
            mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, 0,
            arm, 0, 0, 0, 0, 0, 0)
