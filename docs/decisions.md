# Decisions log

Records what has been decided, who decided it, and what is still open.
Authority order follows `CLAUDE.md`: team/advisor decisions > COPoP chart > M2 EDS > proposals.

## How records are named

Records use the same format as the aero group's sims (for example `kr27-01LD-iter`), so a report can cite
them directly: **`kr27-<NN><SUBJECT>-<kind>`**.

- **`kr27`:** the car.
- **`NN`:** the record's number within its subject (01, 02, …).
- **`SUBJECT`:** what it is about.
  - `ARCH`: architecture
  - `STATE`: state machine
  - `INH`: driver inhibit
  - `ACT`: actuators and sensing
  - `SIG`: vehicle signals
  - `CFG`: configuration
  - `TLM`: telemetry and pit wall
  - `UI`: dashboard
  - `AERO`: aero map
  - `ZONE`: DRS zones
  - `LAP`: lap-time sim
  - `TRIG`: DRS trigger studies
  - `HW`: hardware studies
  - `SWITCH`: switching studies
- **`kind`:**
  - `dec`: a team decision
  - `tbc`: placeholder behavior to be confirmed
  - `iter`: a MATLAB study iteration

**Simulation runs** you can replay on the pit wall (`car_data/matlab_simulated/`) use the same pattern
with the DRS strategy and the track in place of the kind: **`kr27-<NN><STRATEGY>-<track>`**, e.g.
`kr27-01ZONE-autocross`.
- `ZONE`: DRS zones, the primary strategy (kr27-01ZONE-dec), with the reactive backup.
- `REACT`: reactive thresholds only (the old strategy, kept as a reference).
- `BASE`: fixed aero, no DRS (vehicle baseline).

One run over both tracks shares its number (`kr27-02ZONE-autocross` and `kr27-02ZONE-endurance`). Each
run folder has a `run.json` (strategy, aero map, lap time, gain vs locked HDF, date, how it was made), and
the pit wall's run list shows that line. New runs are named automatically (`sim/active_aero_sim/run_names.py`);
the same name is used for the raw workbench output in `results/drs_workbench/pitwall/`. Study folders in
`results/drs_workbench/studies/` are named with their study ID (`kr27-04ZONE-iter`).

Until 2026-12-04 these were numbered D1–D21 and P1–P23. The new IDs replace them everywhere (the old ones
map one-to-one in the order of the tables below).

### MATLAB study iterations

| ID | Study folder (`results/drs_workbench/studies/`) | What it ran |
|---|---|---|
| kr27-01TRIG-iter | `kr27-01TRIG-iter` (was `2026-11-11_team2kg_round1`) | DRS trigger settings, preliminary aero map (kr27-01AERO-dec), 2 kg **Results removed 2026-12-04** (preliminary aero map, superseded; the reactive reference kept is kr27-02TRIG-iter / kr27-03HW-iter / kr27-01SWITCH-iter). |
| kr27-01HW-iter | `kr27-01HW-iter` (was `2026-11-11_hardware`) | mass × actuator time × drag cut **Results removed 2026-12-04** (preliminary aero map, superseded; the reactive reference kept is kr27-02TRIG-iter / kr27-03HW-iter / kr27-01SWITCH-iter). |
| kr27-02HW-iter | `kr27-02HW-iter` (was `2026-11-12_gap_70-80whp`) | 70–80 whp gap study (instant actuator, power sweep, fixed wings) **Results removed 2026-12-04** (preliminary aero map, superseded; the reactive reference kept is kr27-02TRIG-iter / kr27-03HW-iter / kr27-01SWITCH-iter). |
| kr27-02TRIG-iter | `kr27-02TRIG-iter` | DRS trigger settings, AoA aero map (kr27-02AERO-dec) |
| kr27-03HW-iter | `kr27-03HW-iter` | mass × actuator time × drag cut, AoA map |
| kr27-01SWITCH-iter | `kr27-01SWITCH-iter` | lap time vs switching quality; perfect-preview DRS zones benchmark |
| kr27-01ZONE-iter | `kr27-01ZONE-iter` | distance-based DRS zones (kr27-01ZONE-dec): zone map, corner-exit gates, position error |
| kr27-02ZONE-iter | `kr27-02ZONE-iter` | zones on straights only (reference lap below 0.6 / 1.0 g) and pre-close variants (evidence; kr27-01ZONE-dec keeps no pre-close) |
| kr27-03ZONE-iter | `kr27-03ZONE-iter` | refinement: straights limit 0.8–1.2 g, zones ≥ 0.25–0.5 s, pre-close none/all, 150 ms actuator. **Result (endurance, no pre-close, 2 kg / 300 ms):** straights < 1.0 g, ≥ 0.5 s stays the default: +0.191 s vs locked, 0 cancelled, 2.7 s/lap rear-light cornering. < 0.8 g trades ~0.03 s for 40–60% less rear-light time (the balance-conservative option). < 1.2 g gains +0.017 s but adds rear-light time. Zones shorter than 0.4 s cause cancellations and unsettled laps. A 150 ms actuator adds ~0.03 s (+0.220). Autocross stays ≈ break-even vs no hardware (best −0.005 s). Same aero map as M3 Table 20. |
| kr27-04ZONE-iter | `kr27-04ZONE-iter` | debounce: the default rule still re-opened DRS < 1 s after closing 4×/lap on endurance, in clusters of short straights. **Result:** a zone-map gap rule (zones ≥ 1 s apart, each cluster keeps its longest straight) cuts that to 1×/lap for 0.004 s (+0.187 vs +0.191); ≥ 2 s apart removes it for 0.045 s. A controller re-open lockout is worse (1 s lockout: still 4×, −0.018 s). Autocross was already clean. 1 s gap adopted as the default map rule. |

New studies are named with their ID, e.g. `aero.py matlab study zones --name kr27-02ZONE-iter`.

## Decided — 2026-10-28 (software lead, via Claude Code session)

| ID | Topic | Decision |
|---|---|---|
| kr27-01ARCH-dec | Purpose | Preliminary placeholder software + state-switching simulation, to understand the implementation before the car. Not vehicle code yet. |
| kr27-02ARCH-dec | Architecture | ESP32 handles low-level control. ESP32 ↔ MoTeC M150 over CAN **in both directions**: reads vehicle data, publishes state/faults/positions for logging. |
| kr27-03ARCH-dec | Language | Supervisor core in **portable C99** (`core/`), with no ESP-IDF calls, no malloc and injected time. Python drives it for simulation through ctypes. |
| kr27-01STATE-dec | State model | Code states mirror the **COPoP flowchart one-to-one** (8 states). |
| kr27-01UI-dec | Sim UI | Scripted scenarios + plots **and** a live local web dashboard. |
| kr27-02STATE-dec | INHIBITED output | Block LD, **request HDF**, report confirmed / unconfirmed from the output sensors. |
| kr27-03STATE-dec | Inhibit exit | Releasing the switch (or inputs recovering) → **WAIT_FOR_VALID_INPUTS**, never straight to HDF/LD. |
| kr27-01INH-dec | Driver switch model | Software digital input. Separately, a **sim-only actuator power-cut** toggle models a hard power kill. |
| kr27-04STATE-dec | Fallback recovery | **Split by fault type.** CAN/input faults auto-recover after a stable window. Actuator/sensor/mechanical faults latch until a deliberate reset, and the reset only clears faults whose condition is gone. |
| kr27-05STATE-dec | Missing CAN data | **One signal stale/invalid → INHIBITED. Whole bus silent → COMMANDED_FALLBACK** (recoverable). |
| kr27-06STATE-dec | Actuator power cut | → **COMMANDED_FALLBACK**, latched. Position reported UNCONFIRMED/UNKNOWN; passive return to HDF is never assumed. |
| kr27-01ACT-dec | Channels | 3 (FRONT_LEFT, FRONT_RIGHT, REAR_MAIN), configurable to 4. |
| kr27-02ACT-dec | Limit switches | One end-of-travel switch at **each end** (HDF and LD) of every linkage set: FL, FR, rear. Each switch can be marked not installed in config. |
| kr27-03ACT-dec | Position confirmation | `CONFIRMED` needs the output sensor in tolerance **AND** that end's switch pressed. A pressed switch alone never confirms (failed sensor → `UNKNOWN`). A switch/sensor mismatch that outlasts `limit_switches.debounce_ms` latches `LIMIT_SWITCH` with a per-channel cause (`BOTH_PRESSED`, `PRESSED_AWAY`, `NOT_PRESSED_AT_END`), cleared like other latched faults (kr27-04STATE-dec). |
| kr27-01TLM-dec | Live telemetry link (2026-11-05) | ESP32 → laptop uses one transport-agnostic framed message format. **USB serial first** (bench/pits), then **ESP32-S3 Wi-Fi (UDP)** for on-car runs; a dedicated radio may be added later without changing the laptop side. |
| kr27-02TLM-dec | Live telemetry view (2026-11-05) | Live mode goes in **this repo's pit-wall dashboard**, alongside the DRS view. Sessions are recorded as CSV in the Apex Delta canonical format (`Lap sim/apex_delta/public/demo-real.csv` columns) so they still load in Apex Delta for MATLAB comparison. |
| kr27-03TLM-dec | Pit wall + car data (2026-11-05) | Pit wall is a second tab in the dashboard, same styling. All car data lives in a local, gitignored `car_data/` folder that separates MoTeC-measured data from MATLAB-calculated data; the old `additional car data/` folder was merged in and deleted. Apex Delta (`Lap sim/apex_delta/`) is reference only; the DRS workbench (`Lap sim/drs_workbench/`) is the runnable MATLAB lap sim. |
| kr27-01AERO-dec | Preliminary aero map + hardware targets (team, 2026-11-10) | **HD:** CL 4.01, CD 1.55, 48.5% front, A 1.102 m² (CL·A 4.419, CD·A 1.708 m²). **LD:** CL 2.54, CD 0.93, 64.8% front, A 1.0078 m² (CL·A 2.560, CD·A 0.937 m²). So LD cuts drag area 45.1% and downforce 42.1%; rear-axle downforce drops 60%, front 23%, and balance moves 16.3 points forward. **Actuator transition:** not yet determined; target ≈300 ms (F1-like), matching R.ACT.1. **Added mass:** 3 kg max, 2 kg preferred (R.SYS.1). Preliminary values from the aero group; the team believed they were in the earlier upload, but a 2026-11-10 search found only HD 4.01/1.55 (in 7 workbench presets, with different area, balance and LD). Confirmed 2026-11-11: front % is aero balance (share of total-car downforce on the front axle), and the reference area really changes between modes because the flaps move, so CL·A / CD·A per mode and the 45.1% drag-area cut stand. | `Lap sim/drs_workbench/configs/team-preliminary-2026-11-10*.json` |
| kr27-02AERO-dec | Updated aero map from angle-of-attack sweeps (team, 2026-11-29) | **HDF:** CL 4.016, CD 1.577, 52% front, A 1.106 m² (CL·A 4.442, CD·A 1.744 m²). **LD (close estimate, not final):** CL 3.0, CD 1.0, 62% front, A 0.963 m² (CL·A 2.889, CD·A 0.963 m²). LD cuts drag area 44.8% and downforce 35.0%; balance moves 10 points forward. Supersedes kr27-01AERO-dec's aero values (kr27-01AERO-dec's actuator and mass targets still stand). First workbench runs: `results/drs_workbench/pitwall/aoa-sweep-2026-11-29_*`, replayable as `kr27-01REACT-autocross` / `kr27-01REACT-endurance`. | Teammate's AoA sweep values, given 2026-11-29 |
| kr27-01ZONE-dec | DRS switching strategy (team, 2026-12-04) | **Distance/GPS DRS zones are the primary switching method**; the reactive thresholds sit behind them. Inside a mapped zone, DRS may open early on corner exit (zone gates: lateral g, throttle, a lower minimum speed, short debounce) instead of waiting for straight-line conditions. **No pre-closing:** a zone ending does not close DRS. Closing is on the defined braking threshold, plus the existing immediate stability/hold closes (lateral g, steering, yaw, throttle lift), never delayed. **Fallback** when position is invalid or no zone map is loaded: reactive thresholds with a long opening delay (study range 350–500 ms). Basis: `results/drs_workbench/studies/2026-12-04_switching` (lap-time-only settings start 53 openings per endurance lap with 31 cancelled; perfect-preview zones get about 3× the reactive switching gain at the same opening count). Numeric values stay simulation-only (kr27-01CFG-dec). Open: rear downforce drops about half in LD while balance moves 10 points forward, so the corner-exit lateral-g gate needs a deliberate, test-day-validated choice; brake sensing for the close trigger (only rear pressure is fitted, kr27-03SIG-tbc); position source and its CAN path (open decision 6); 2027 rules on automatic aero / GPS use. | User direction 2026-12-04 |
| kr27-01CFG-dec | Thresholds | Real config (`config/controls_thresholds.json`) is all TBD, and the core refuses to leave POWER_ON_INIT with it. Demo values live only in `config/simulation_example_only.json`. |

## Placeholder behavior Claude chose — please confirm or change

These were needed to make the simulation run. They are **not** team decisions yet.

| ID | Placeholder | Where |
|---|---|---|
| kr27-01STATE-tbc | WAIT_FOR_VALID_INPUTS and SERVICE command **nothing** (`target = NONE`, outputs not driven). After an inhibit release the wings are not actively held during WAIT. Should WAIT hold HDF instead? | `aero_core.c: target_for_state` |
| kr27-02STATE-tbc | Service mode has no motion commands at all (calibration moves TBD). Service can only be selected on the first tick after power-on. | `aero_core.c` |
| kr27-03STATE-tbc | Manual inhibit outranks latched faults (state shows INHIBITED; the latched fault reappears as FALLBACK on release). Actuator power loss outranks manual inhibit. | `decide_running` |
| kr27-01ACT-tbc | One channel failing (e.g. FRONT_LEFT comms) → fallback still commands the **healthy** channels to HDF. This can leave a left/right asymmetry. **Open decision #3 in CLAUDE.md.** | `test_one_front_channel_comms_loss_latches` |
| kr27-04STATE-tbc | The fault reset input source is unspecified (driver button? MoTeC display? power cycle?). | `aero_inputs_t.fault_reset_request` |
| kr27-02ACT-tbc | Motion monitoring checks "did the output sensor (and end switch) reach the command within `motion_timeout_ms`". Motor-vs-output disagreement and current/stall detection come in Phase 4. | `aero_tick` step 6 |
| kr27-01SIG-tbc | Only 6 vehicle signals (speed, throttle, brake, steering, yaw rate, lateral accel). Wheel speeds and the cross-checks between them aren't modeled yet. | `aero_signal_id_t` |
| kr27-03ACT-tbc | Limit switches are read on supervisor GPIO, so they still read with actuator branch power or comms lost. If they end up wired through the actuator controller instead, they go stale with comms. | `sim.py` step |
| kr27-04ACT-tbc | The HDF / LD command positions are taken to be the switch locations (ends of travel). If HDF/LD are set short of the hard stops, the switches would need their own calibrated positions. | `check_limit_switches` |
| kr27-05ACT-tbc | Switch polarity (NO vs NC) and broken-wire behavior are the adapter's job; the core only sees "pressed". NC wiring is worth considering: a cut wire then reads "pressed" everywhere and is caught as `PRESSED_AWAY` / `BOTH_PRESSED`. | `aero_channel_feedback_t` |
| kr27-06ACT-tbc | A dead switch at the target end also latches `MOTION_TIMEOUT` once `motion_timeout_ms` expires, because the channel can never confirm. `LIMIT_SWITCH` fires first (debounce is shorter) and names the cause. | `aero_tick` step 6 |
| kr27-01TLM-tbc | Pit-wall alarm thresholds (coolant, oil/fuel pressure, lambda, battery) are TBD in the real config. The sim config has synthetic values picked so the 2026-07-13 log runs clean. Oil/fuel/lambda/battery alarms only apply above a minimum rpm. | `config/*.json: pitwall_alarms` |
| kr27-02SIG-tbc | The car has no steering or yaw sensor, so the mock ESP32 **estimates** both from lateral g and speed (bicycle model, 1.5748 m wheelbase, 4.62:1) to feed the supervisor. Shown as "estimate" everywhere. The real car needs sensors, or a team decision on whether the supervisor can run without them. | `mock_esp32.estimate_steering_yaw` |
| kr27-03SIG-tbc | The supervisor's single brake input is fed **rear** brake pressure (front is not measured). | `mock_esp32._run_supervisor` |
| kr27-02TLM-tbc | ECU oil/fuel pressure warning flags decode identically and stay on at normal pressures, so the pit wall shows them as info only, never as alarms, until the M1 General layout is confirmed. | `channels.py: motec_suspect` |
| kr27-03TLM-tbc | Telemetry frame v1 (binary, CRC-16, COBS on serial, 50/10/2 Hz groups, float32 values incl. GPS) and default links (921600 baud, UDP 5005). | `docs/telemetry_protocol.md` |
| kr27-04TLM-tbc | Pit-wall **DRS opening speed slider** (15–120 km/h, mock ESP32 only) changes the running supervisor through `aero_update_config()`; exit speed follows with the configured hysteresis gap (3 m/s). Test value only. A real board would need a command channel for this, which doesn't exist yet. | `PitWallService.control: ld_entry_kmh` |
| kr27-01LAP-tbc | Pit-wall **lap-time sim**: the throttle / brake / steering boxes set the workbench's LD *entry* gates (steering = road-wheel angle, as the workbench uses); every related exit and immediate-HD threshold moves by the same amount, keeping the team config's gaps (speed exit −10 km/h, throttle exit/abort −10 %, brake abort +2 %, steering exit +0.8° / abort +1°). Lateral-g gates, dwells and a 0.3 s flap transition are fixed. These boxes drive the lap sims only, **not** the replay's C supervisor (its brake is in bar and steering in rad). The Python model's grip/power are tuned to the workbench's locked-HD laps and are not measured. | `sim/active_aero_sim/lapsim.py`, `lapsim_matlab.py` |
| kr27-05TLM-tbc | **MATLAB sim** pit-wall source: lap-sim values are used as-is (throttle = the solver's TPS demand, steering wheel = road-wheel angle × 4.62). Sensors the lap sim doesn't model use synthetic models: tire temperature from per-corner sliding power (lap average ≈ 75 °C) and pressure from temperature (10.4 psi cold at 25 °C); brakes 2000 kPa at 100% of the lap's brake proxy with the front/rear split from tire Fx; engine temps/pressures/lambda/battery from rpm and throttle; GPS from track x/y around a placeholder origin. All arbitrary, all tagged *synthetic*. | `sim/pitwall/matlab_source.py` |
| kr27-06TLM-tbc | Pit-wall **satellite map** (2026-11-05): Esri World Imagery tiles through a server proxy (`/api/tiles/z/x/y`) with an on-disk cache in `results/map_tiles/`, so it works offline after one online viewing. The credit line is drawn on the map. USGS imagery (public domain) was checked first but only goes to zoom 16, which is too coarse for a parking lot. Hidden when GPS is synthetic. Display aid only; nothing reads it. | `sim/pitwall/map_tiles.py` |
| kr27-01ZONE-tbc | **DRS zones in the core (kr27-01ZONE-dec):** losing the position while DRS is open does **not** close it; the LD period keeps the zone hold thresholds (speed/throttle) and still closes on braking or any stability limit. Without a position, no new zone opening; the reactive fallback applies. A stale estimate is trusted until `zones.input_timeout_ms`. The zone gates must sit inside the `hdf_*` stability limits (the core refuses the config otherwise). | `aero_core.c: decide_running, zone_status` |
| kr27-02ZONE-tbc | Sim config (synthetic): reactive fallback opening delay raised 150 → **400 ms** to match kr27-01ZONE-dec's long delay; zone gates 12 m/s, throttle 0.6, 3.5 m/s², 0.08 rad, 0.20 rad/s, 50 ms. The DRS simulator's **autocross lap mode** runs on zones built from its own synthetic lap (full-throttle stretches ≥ 1 s); manual drive has no position, so it shows the reactive fallback. | `config/simulation_example_only.json`, `zones.zones_from_synthetic_lap` |
| kr27-03ZONE-tbc | Zone map rule (sim/tooling, pit wall replay, `scripts/drs_zone_map.py`): **straights**: power-on stretches of a reference lap that also stay below **1.0 g** lateral, kept when **≥ 0.5 s** (best of kr27-02ZONE-iter: 0 cancelled openings). The earlier power-on-only rule (kr27-01ZONE-iter) opened and cancelled inside corner sequences. The team may prefer zones drawn from the course map by hand. Maps are JSON (`config/drs_zones/`). | `sim/active_aero_sim/zones.py` |
| kr27-04ZONE-tbc | **On-car zone calibration (team idea, 2026-12-04):** the driver runs a fast lap with DRS closed; the MoTeC log of that lap maps the track; the straights where LD makes the car faster become the zone map, loaded for the course the car is running. Tooling: `scripts/drs_calibrate.py <MoTeC lap CSV> --name <track>` finds the straights (kr27-03ZONE-tbc rule), scores each with the quick lap model on the logged line (curvature = lateral g / speed²; leave-one-out gain), drops zones under 2 ms, writes `config/drs_zones/<name>.json` (+ `--plot`). It warns when the reference lap is not a clean flying lap (the 2026-07-13 Lot D export has ~19 s standing still, so it is a tooling demo only). **Open for the team:** (1) where the reference lap comes from at competition: autocross runs are scarce, so a practice day, the first endurance lap with DRS closed, or a walked GPS course map; (2) how the map reaches the ESP32 (USB service port before the session, or the ESP32 builds it itself from lap 1); (3) the position origin: Distance must reset at the same start line every lap (GPS start line or beacon), and drift is corrected each lap; (4) gate the calibration on GPS quality. | `scripts/drs_calibrate.py`, `sim/active_aero_sim/zones.py` |
| kr27-05STATE-tbc | A recovered latched fault still waits `fault_recovery_stable_ms`, then goes through WAIT (`inputs_stable_ms`) before HDF. | `decide_running` |

## Conflicts found in the DRS workbench handoff (2026-11-05), need a team decision

- The workbench (`Lap sim/drs_workbench/engine/AVD_ActiveAero.m`) moves the wings back to HD at 180 °/s **with no power**. This
  conflicts with kr27-06STATE-dec and CLAUDE.md: passive return must not be assumed until demonstrated.
- ~~Aero maps disagree~~ — superseded by kr27-01AERO-dec (team preliminary map). Older maps for reference: workbench presets HD 4.1/1.55 + LD 1.5/0.7; KR26 CFD brief 2.91/1.31 (fixed aero, earlier car); vehicle workbook DRS multipliers 0.8/0.85 (placeholders). kr27-01AERO-dec's 45% drag-area cut is below the M2 60% target (R.AER.1).
- Workbench thresholds (LD entry 60 km/h, steering in degrees, brake in %) differ in units and values from the
  supervisor's sim config (LD entry 20 m/s = 72 km/h, steering rad, brake bar). With the sim config, the real
  2026-07-13 Lot D lap never qualifies for LD: the car is above 72 km/h for only 0.4 s, mostly while cornering.

## Still open (from CLAUDE.md §13, unchanged)

Driver override wiring; passive HDF on power loss; mixed/asymmetric states; actuator models/protocols;
output sensor placement and calibration; real CAN DBC and update rates; all thresholds; fault severity
classes; independent watchdog; power distribution details; competition rule sign-off.
