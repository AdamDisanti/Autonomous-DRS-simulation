"""Demonstration-only actuator plant (one per aero channel).

SYNTHETIC MODEL. A rate-limited position with a command delay. It is not
bench-characterized and says nothing about real servo/BLDC behavior.

Deliberately conservative physics:
  - with no supply, no comms, a jam, or no command, the element does NOT move.
    Unpowered backdrive / spring return is unknown, so it is never invented.
  - the output sensor reports the true element position unless failed.
  - each end-of-travel limit switch is pressed when the true element position
    is within limit_switch_trip_deg of that end, unless a stuck fault overrides it.
"""
from __future__ import annotations

import math
from dataclasses import dataclass, field

# injectable fault flags, all plain bools (used by the scenario runner and dashboard)
FAULTS = ("jammed", "sensor_failed", "comms_lost", "supply_lost",
          "hdf_switch_stuck_released", "hdf_switch_stuck_pressed",
          "ld_switch_stuck_released", "ld_switch_stuck_pressed")


@dataclass
class ChannelPlant:
    name: str
    position_deg: float = 0.0
    max_rate_dps: float = 150.0
    command_delay_ms: int = 10
    hdf_end_deg: float = 0.0
    ld_end_deg: float = 25.0
    limit_switch_trip_deg: float = 0.5

    # injectable faults
    jammed: bool = False
    sensor_failed: bool = False
    comms_lost: bool = False
    supply_lost: bool = False  # this branch only
    # limit switch faults: "released" = dead switch / broken wire, "pressed" = stuck or shorted
    hdf_switch_stuck_released: bool = False
    hdf_switch_stuck_pressed: bool = False
    ld_switch_stuck_released: bool = False
    ld_switch_stuck_pressed: bool = False

    _last_cmd: float = field(default=math.nan, repr=False)
    _cmd_since_ms: int = field(default=0, repr=False)

    def sensor_reading(self) -> tuple[float, bool]:
        """(measured_output_deg, output_sensor_ok) as the controller would see it."""
        if self.sensor_failed:
            return math.nan, False
        return self.position_deg, True

    def clear_faults(self) -> None:
        for f in FAULTS:
            setattr(self, f, False)

    def limit_switches(self) -> tuple[bool, bool]:
        """(hdf_pressed, ld_pressed) as the controller would read them."""
        def read(end_deg: float, stuck_pressed: bool, stuck_released: bool) -> bool:
            if stuck_pressed:
                return True
            if stuck_released:
                return False
            return abs(self.position_deg - end_deg) <= self.limit_switch_trip_deg

        return (read(self.hdf_end_deg, self.hdf_switch_stuck_pressed, self.hdf_switch_stuck_released),
                read(self.ld_end_deg, self.ld_switch_stuck_pressed, self.ld_switch_stuck_released))

    def step(self, command_deg: float, command_enabled: bool, system_supply_ok: bool,
             now_ms: int, dt_ms: int) -> None:
        if math.isnan(command_deg) or not command_enabled:
            self._last_cmd = math.nan
            return
        if command_deg != self._last_cmd:
            self._last_cmd = command_deg
            self._cmd_since_ms = now_ms
        powered = system_supply_ok and not self.supply_lost
        if not powered or self.comms_lost or self.jammed:
            return
        if now_ms - self._cmd_since_ms < self.command_delay_ms:
            return
        max_step = self.max_rate_dps * dt_ms / 1000.0
        err = command_deg - self.position_deg
        self.position_deg += max(-max_step, min(max_step, err))
