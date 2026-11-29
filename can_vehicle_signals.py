"""DBC control mappings and CARLA signal values, independent of transport/UI."""

from __future__ import annotations

from dataclasses import dataclass
import math


@dataclass(frozen=True)
class ControlSignal:
    can_id: int
    attribute: str
    fallback: float | int | bool
    scale: float = 1
    offset: float = 0

    def encode(self, controls):
        value = controls[self.attribute]
        if self.scale != 1:
            return round((value + self.offset) * self.scale)
        return value if self.attribute == "gear" else int(value)

    def decode(self, value):
        return value / self.scale - self.offset if self.scale != 1 else value


CONTROL_SIGNALS = {
    "THROTTLE": ControlSignal(0x600, "throttle", 0.0, 255),
    "BRAKE": ControlSignal(0x601, "brake", 0.0, 255),
    "STEER": ControlSignal(0x602, "steer", 0.0, 127.5, 1),
    "REVERSE": ControlSignal(0x603, "reverse", False),
    "HAND_BRAKE": ControlSignal(0x604, "hand_brake", False),
    "MANUAL_TRANSMISSION": ControlSignal(0x606, "manual_gear_shift", False),
    "GEAR": ControlSignal(0x607, "gear", 1),
}
CONTROL_IDS = {name: control.can_id for name, control in CONTROL_SIGNALS.items()}
TELEMETRY_MESSAGES = {"GNSS", "IMU_ACCEL", "IMU_GYRO", "IMU_COMPASS"}


def bounded_value(signal, value):
    """Use a finite value within the DBC signal's declared physical range."""
    if value is None or not math.isfinite(float(value)):
        value = 0
    if signal.minimum is not None:
        value = max(signal.minimum, value)
    if signal.maximum is not None:
        value = min(signal.maximum, value)
    return value


def telemetry_values(name, world, vehicle):
    if name == "GNSS":
        geo = world.get_map().transform_to_geolocation(vehicle.get_location())
        return {"GNSS_LAT_signal": geo.latitude, "GNSS_LON_signal": geo.longitude}
    if name in {"IMU_ACCEL", "IMU_GYRO"}:
        vector = (
            vehicle.get_acceleration() if name == "IMU_ACCEL" else vehicle.get_angular_velocity()
        )
        return {f"{name}_{axis}_signal": getattr(vector, axis.lower()) for axis in "XYZ"}
    if name == "IMU_COMPASS":
        yaw = vehicle.get_transform().rotation.yaw
        return {"IMU_COMPASS_signal": (yaw + 90.0) % 360.0}
    raise ValueError(f"Unsupported telemetry message: {name}")
