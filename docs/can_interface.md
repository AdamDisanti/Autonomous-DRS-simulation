# Vehicle CAN interface (what we know, what's TBD)

Vehicle network: **1 Mbit/s Classical CAN** with the MoTeC M150 ECU and C125 dash/logger. The ESP32-S3 will join
it through its TWAI controller and an external transceiver. No production DBC exists yet, so nothing here invents
a frame layout.

## Evidence (2026-07-13 C125 export, `car_data/motec_logged/`)

- The dash receives the ECU's **"M1 General" CAN stream with base ID `0x640`**. The export has channels
  `M1 General 0x640 Version No` = **4** and `CAN Comms Diag 0x640` = 0 (no comms errors).
- `Comms CAN 1 Diag` = 0, `PLM 1 CAN Diag` = 0: a PLM (power module) appears in the dash configuration.
- GPS reaches the dash on RS232 (`Comms RS232 Diag`), not CAN. The g-forces are probably the C125's internal
  accelerometer, and the wheel speed, heave/roll pots and brake pressure may be wired straight to dash inputs.
  **Channels measured by the dash are not on the M150's 0x640 stream**, so the ESP32 can only see them if the C125
  is configured to transmit them.

## Plan for the ESP32 receive side

1. Get the **M1 General (v4) message layout** for base 0x640: export it from MoTeC M1 Tune (the ECU package's CAN
   transmit / "M1 General" template) or from the C125's Dash Manager receive configuration. It defines the IDs,
   byte offsets, scaling and rates for the ECU channels (rpm, throttle, coolant, oil, fuel pressure, lambda, gear,
   warnings, …). About 99% of it is expected to stay fixed.
2. For dash-measured channels (FL wheel speed, rear brake pressure, g, heave/roll, GPS), add a **C125 CAN transmit
   template** on a free ID range and document it here. Same for any new sensors (steering, tire temp/pressure,
   front brake), whichever device they connect to.
3. Put the ESP32 in TWAI **listen-only** mode for the vehicle bus until the team agrees it may transmit
   (decision kr27-02ARCH-dec says the ESP32 will eventually send DRS status to MoTeC for logging).
4. Write the decode table as data (id, start bit, length, scale, offset, unit → pit wall channel id), so a template
   change is a config edit, not a firmware rewrite.

## Still needed from the team

- The M1 General v4 layout (or a copy of the M1 package / Dash Manager config).
- Which device each sensor is wired to, and the C125's current transmit configuration, if any.
- Bus load headroom for an added C125 transmit template and the ESP32's DRS status frames.
