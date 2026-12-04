# UCF Knights Racing — Active Aero Supervisor (preliminary)

> **SIMULATION ONLY.** This is placeholder software for understanding the supervisory state machine
> before vehicle integration. Thresholds and actuator physics are synthetic. Nothing here is validated,
> fail-safe, or vehicle-ready. An HDF *command* is never treated as proof of an HDF *position*.

The supervisor decides when the aero elements should be in **high downforce (HDF)** or **reduced drag (LD)**.
It also decides how to react when the driver inhibits the system, inputs go bad, or an actuator fails.
The decision logic is a **portable C core** meant to move onto the ESP32 later. Python drives that
same C code with simulated vehicle signals and simulated actuators.

```
 vehicle signals ─▶ ┌──────────────────────┐ ─▶ commands ─▶ actuator plant (sim)
 (MoTeC over CAN)   │  C core (aero_core)  │                    │
 driver switch ───▶ │  validate → faults → │ ◀── output-sensor feedback
 power / comms ───▶ │  priority → state    │ ─▶ state/faults/positions ─▶ MoTeC logging (Phase 2)
                    └──────────────────────┘
```

## Getting started

> **TL;DR:** install Python 3.11+ from [python.org](https://www.python.org/downloads/), get the code, then
> double-click **`start-windows.bat`** (Windows) or **`start-mac.command`** (Mac). The first run sets
> everything up in 1–2 minutes and opens the dashboard in your browser.

Python 3.11+ is the only thing you install yourself. The C compiler and every other package are downloaded
automatically into the project folder the first time you run it. Nothing is installed system-wide.

### Windows

1. **Install Python.** Download the latest Python 3 from
   [python.org/downloads](https://www.python.org/downloads/) and run the installer with its default options.
   This also installs the `py` command the project uses.
2. **Get the code.** Either:
   - with [Git for Windows](https://git-scm.com/download/win): `git clone https://github.com/AdamDisanti/Autonomous-DRS-simulation.git`, or
   - on GitHub, *Code → Download ZIP*, then right-click the ZIP → *Extract All*.
3. **Start the simulator.** Open the project folder in File Explorer and double-click **`start-windows.bat`**.
   If Windows shows "Windows protected your PC" (common after a ZIP download), click *More info → Run anyway*.
4. **Wait for the first-time setup.** A black window shows progress. The first run takes 1–2 minutes and needs
   internet. When it's done, the dashboard opens in your browser at `http://127.0.0.1:8050`.
5. **Keep the black window open** while you use the dashboard. Close it (or press Ctrl+C) to stop the simulator.

Next time, just double-click `start-windows.bat` again; it starts in a few seconds.

To use a terminal instead: in File Explorer, click the folder's address bar, type `powershell`, and press Enter.
Then run `py aero.py` (or any command listed below, with `py` in place of `python`).

### Mac

1. **Install Python.** Download the latest Python 3 from [python.org/downloads](https://www.python.org/downloads/)
   and run the installer. Don't rely on the `python3` that comes with Xcode; it is too old.
2. **Get the code:** `git clone https://github.com/AdamDisanti/Autonomous-DRS-simulation.git` in Terminal, or on GitHub use *Code → Download ZIP* and unzip it.
3. **Start the simulator:** double-click **`start-mac.command`**. The first time, macOS may block it: right-click
   it → *Open* → *Open*. Or, in Terminal inside the project folder, run `python3 aero.py`.
4. The first run takes 1–2 minutes and needs internet, then the dashboard opens in your browser. Keep the
   Terminal window open while you use it; close it or press Ctrl+C to stop.

### Getting updates

After pulling new code (`git pull`) or downloading a new ZIP, start the simulator the same way. `aero.py`
notices changed C code or package versions and rebuilds or reinstalls on its own.

### Other commands

Run these in a terminal in the project folder (use `py` on Windows and `python3` on Mac in place of `python`):

```bash
python aero.py setup        # reinstall/rebuild and run every test; do this if something seems broken
python aero.py test         # C smoke test + pytest suite
python aero.py scenarios    # run every scripted scenario -> results/<id>/{trace.csv,result.json,timeline.png}
python aero.py clean        # delete .venv, build and results; the next run starts from scratch
python aero.py dashboard --port 8060 --no-browser   # pick a port / don't open a browser tab
```

On a Mac the dashboard opens in a **new Safari window on your current desktop**. To use your default browser
instead (e.g. Chrome), run `AERO_BROWSER=default python3 aero.py`. The first time, macOS may ask to let
Terminal / VS Code control Safari. If you decline, it falls back to the default browser.

### If something goes wrong

- *"Python was not found"*, *"'py' is not recognized"* or *"needs Python 3.11 or newer"*: install Python from
  python.org (step 1), then open a **new** terminal window or double-click the launcher again.
- *The black window flashes and closes, or shows "Press any key"*: read the message just above that prompt. It
  usually says what to do.
- *"aero_core.dll is in use"*: a simulator is already running. Close its window first.
- *Pip install fails*: check your internet connection (some campus or guest Wi-Fi networks block downloads),
  then run setup again.
- *Mac says the .command file "cannot be opened"*: right-click it → Open → Open. If the file isn't executable
  after a ZIP download, run `python3 aero.py` from Terminal instead.
- *Anything else*: run `python aero.py clean`, then `python aero.py setup`, and send the output to the software lead.

### Dashboard

The dashboard has four tabs: **DRS simulator** (the supervisor sandbox), **Aero elements** (front and rear wing
linkage side views), **Actuator testing** (can a motor make a given move?) and **Pit wall** (live telemetry).

#### Pit wall tab

**Lap sim panel: DRS zones first.** The lap-time panel runs DRS zones by default: zones come from the car's
own locked-HDF lap, DRS opens inside them, and the reactive thresholds are the backup (also run alone for
comparison). "Reactive only" runs the old strategy. **Check in MATLAB** does the same on the patched
workbench: reference lap, zone map, then the active lap.

**Calibrating zones from a MoTeC lap** (kr27-04ZONE-tbc): export one closed-wing lap from i2, then
`python3 scripts/drs_calibrate.py <lap.csv> --name <track> --plot`.

**DRS zones in the replay.** The mock ESP32 builds a zone map from the replayed lap (straights below 1.0 g,
at least 0.5 s), tracks the position from the C125 Distance channel (or the lap sim's distance), and runs the
supervisor on zones.
- **Track map:** zones are drawn as green bands.
- **Active aero card:** shows the zone status, the current zone and the track position.
- **Telemetry:** carries them on channels 111 and 144–146.
- **Test injection:** "GPS / track position lost" shows the reactive fallback.

Every pit wall section is a card. Drag a card's title bar to move it (the others make room on a 12-column grid),
drag its bottom-right corner to resize it (double-click the corner for automatic height), ▾ collapses it and ✕
hides it. The **View** panel on the left lists every card with a show/hide tick box, plus collapse/expand all
and reset; « folds the panel into a thin rail. The layout is saved in the browser (per computer).

Live data path: MoTeC M150/C125 → CAN → ESP32 → laptop. Until the firmware exists, the **Mock ESP32** source replays
the real 2026-07-13 Lot D MoTeC log (from `car_data/`, or a synthetic lap if you don't have that folder) through the
same C supervisor, packed in the real telemetry frame format. The **MATLAB sim** source replays a MATLAB lap-sim run
from `car_data/matlab_simulated/` instead, so **every** panel is populated: channels tagged *matlab* come from the
lap sim, and channels tagged *synthetic* are simple made-up models for sensors it doesn't calculate (engine temps
and pressures, lambda, battery, tire temps and pressures, brake pressures, GPS position). Switch the source to
**USB serial** or **Wi-Fi (UDP)** for a real board. Replay sources open **ready at t = 0**: press **▶ Start**;
**⟲ Reset to start** rewinds. The tab shows:

- **Connection:** link state, frames/s, loss, corrupt frames, ESP32 restarts, **● Record** (CSV in the Apex Delta
  format), and replay controls.
- **Driver:** speed, rpm, gear, throttle pedal/plate, front/rear brake, steering; **Alerts** list.
- **Engine:** coolant, oil temp, oil pressure, fuel pressure, lambda/AFR, battery, with alarm zones.
- **Tires & wheels:** temp, pressure and wheel speed per corner. Most corners read "no sensor" today.
- **Active aero:** state, reason, per-wing position and limit switches, faults; GPS track map; G-G plot.
- **Lap-time sim** (in the Active aero card): type HDF and LD **Cl, Cd, aero balance (front %) and reference
  area**, plus the DRS-open **throttle ≥, brake ≤ and steering ≤** limits next to the *DRS opens above* slider
  (which sets the lap sim's speed trigger too), pick a track and press **▶ Rerun lap sim** (or Enter). You get the
  lap time, the change from the previous run, the gain over the same car locked in HDF, how often the DRS opened,
  and a speed-vs-distance chart. Defaults are the team aero map (kr27-02AERO-dec, from angle-of-attack sweeps; LD is an estimate) and the workbench's triggers. The model
  ([sim/active_aero_sim/lapsim.py](sim/active_aero_sim/lapsim.py)) is a quick point-mass sim tuned to the MATLAB
  workbench's locked-HDF laps, so trust the differences between runs more than absolute times. **Check in MATLAB**
  runs the same inputs on the friend's workbench in the background (about a minute; needs MATLAB and the local
  `Lap sim/` folder) and draws its speed trace on the same chart. The Autocross/Endurance tracks are read from
  `car_data/tracks/lapsim_*.csv` (racing lines extracted from workbench runs); without `car_data/` only the
  invented synthetic track is offered.
- **Satellite map:** the GPS trace is drawn over Esri satellite imagery (toggle *Satellite* on the map card).
  Tiles are saved to `results/map_tiles/` as they are viewed, so open the MoTeC replay once while online and
  the parking lot still shows at the track without internet. It is turned off for the MATLAB source, whose GPS
  is made up.
- **Test injections:** link drop/loss/corruption, MoTeC CAN silence, engine faults, DRS inhibit/power/jam.
- **All channels:** every catalog channel with value, status (live / estimate / suspect / no sensor), age and MoTeC
  source. **Metric / US** toggle in the header.

Channels marked *estimate* (steering, yaw rate) are computed, not measured: the car has no such sensors yet.
`python scripts/mock_esp32.py --udp 127.0.0.1:5005` sends mock frames over real UDP to test that path. See
[docs/telemetry_protocol.md](docs/telemetry_protocol.md) and [docs/can_interface.md](docs/can_interface.md).

#### MATLAB lap sims

The team's DRS lap-time reference is the MATLAB **DRS workbench**. It runs headless on Windows, macOS or Linux:
`aero.py matlab doctor` checks the setup, `aero.py matlab run --name x --hd 4.016,1.577,52,1.106 --ld 3,1,62,0.963`
runs an aero map on both tracks (DRS working / locked in HDF / no hardware), and `aero.py matlab study ...` runs the
parallel trigger and hardware studies. The workbench is not in git (licensed tire data): one teammate runs
`aero.py matlab pack` and the others `aero.py matlab install <zip>`. Full guide:
[docs/matlab_sims.md](docs/matlab_sims.md).

#### Aero elements tab

Side views of the front-left, front-right and rear wings with their actuators and linkages: **FW3** on the
front (the servo turns FA3, couplers drive FA2 and FA4) and **RW2** on the rear (motor crank, bellcrank, RB2 and
ganged RA2-RA4). The geometry is **traced from the concept sketches, not CAD**
(`config/aero_linkages_example_only.json`).
- **Pit wall replay playing (or a live ESP32):** the elements follow the ESP32's output sensor; the dashed
  outline is the command.
- **Otherwise, DRS simulator running:** they follow the simulator's plant, with per-channel fault buttons.
- **Neither running:** grab any element, coupler or the bellcrank and drag it along its path of motion. This
  only moves the drawing.

The same drawings are on the pit wall as the **Aero elements** card. Details: [docs/actuator_sim.md](docs/actuator_sim.md).

#### Actuator testing tab

Checks whether a servo can swing a wing through a given angle with a given acceleration and deceleration time.
Enter peak torque, max RPM, the wing's moment of inertia, accel and decel times and the travel. The tab
computes the velocity profile (adding a cruise at max RPM if the move would otherwise exceed it), the torque
each phase needs (τ = Jα), and whether the motor can do it. A move that needs more torque than the motor has
is marked **not feasible** with the torque it would need; the requested profile is never changed to fit. Three
linked charts show position, speed and torque against time, with the motor limits drawn in. It assumes direct
drive with no aero load, friction or rotor inertia, so a feasible result is a best case. An **electrical
estimate** adds supply voltage, wiring resistance, Kt and winding resistance, and charts motor and supply
current, wiring voltage drop, the voltage the motor needs against what reaches it, and supply power, with
RMS currents, energy and heat per move and the energy braking sends back into the supply. The physics is in
`sim/active_aero_sim/motion_profile.py`.

#### DRS simulator tab

The DRS simulator is a pit-wall style page with two modes:

- **Manual drive:** you set speed, throttle, brake and steering with sliders or presets.
- **Autocross run:** a synthetic ~50 s lap (`sim/active_aero_sim/track.py`, arbitrary numbers) drives the
  inputs. The track map colours itself by supervisor state as the car goes round, and a summary appears at the
  finish. Use pause (space bar) and 0.5×–8× speed.

In both modes you can inject faults at any time: inhibit switch (`i` key), power cut, CAN silence, stale or
corrupt signals, ESP32 crash, and per-actuator jam / sensor / comms / branch-power / dead or stuck limit
switch faults. The dots next to each gauge's HDF and LD labels are the limit switches: filled when
pressed, with a red ring when the switch disagrees with the output sensor. Panels:
- **Car side view:** component placement and a wiring overlay that reacts to faults.
- **Supervisor state:** shown with a plain-English reason, plus a mini COPoP chart.
- **Signal flow:** one 5 ms tick.
- **Actuator gauges:** command vs measured position for each wing.
- **Telemetry chart** and **state-change log**.

### How the build works

`aero.py` compiles `core/src/aero_core.c` with [zig](https://ziglang.org/)'s C compiler, which pip installs
from the `ziglang` package into `.venv`. That gives everyone the same compiler version on every OS, with no
Xcode, Visual Studio, MSYS2, CMake or make. Flags are `-std=c99 -O2 -Wall -Wextra -Wpedantic -Wshadow
-Werror` (plus `-target <arch>-macos` on Macs, so zig uses its own macOS stubs), so any warning fails the build. Output goes to `build/aero_core.{dll,dylib,so}` (loaded by the
simulator through ctypes) and `build/test_core_c` (the plain-C smoke test). The ESP32 build will use ESP-IDF's
own build system (Phase 6).

## States (mirrors the COPoP flowchart)

| State | Commands | Leaves when |
|---|---|---|
| POWER_ON_INIT | nothing | config complete → WAIT (or SERVICE if selected at power-on). A TBD config never leaves. |
| SERVICE_CALIBRATION | nothing (service moves TBD) | service exit → WAIT |
| WAIT_FOR_VALID_INPUTS | nothing | all required signals fresh + valid for `inputs_stable_ms` → HDF |
| HIGH_DOWNFORCE | HDF | inside a DRS zone, zone gates held for `zones.entry_debounce_ms` → LD; without a valid position, reactive LD conditions held for `ld_entry_debounce_ms` → LD |
| REDUCED_DRAG | LD | conditions drop below exit thresholds, or brake/steer/yaw/lat demand → HDF **on the same tick** |
| INTERMEDIATE_VARIABLE_AERO | — | unreachable (feature disabled; a config enabling it is rejected) |
| INHIBITED | HDF, then reports confirmed/unconfirmed | switch released or inputs recovered → WAIT |
| COMMANDED_FALLBACK | HDF if actuator power is present | CAN fault: auto-recovers after `fault_recovery_stable_ms`. Latched fault: deliberate reset, and only once the condition is gone. |

**Priority each tick (first match wins), applied from WAIT, HDF, LD, INHIBITED and FALLBACK:**

1. Actuator power lost → FALLBACK
2. Manual inhibit → INHIBITED
3. Latched fault → FALLBACK
4. Whole CAN bus silent → FALLBACK
5. Required signal stale/invalid → INHIBITED (WAIT just keeps waiting)
6. Braking / steering / yaw / lateral demand → HDF
7. LD eligible + debounced → LD: inside a DRS zone on the zone gates, or on the reactive gates when there is no
   valid position (see below)
8. Otherwise → HDF

**DRS zones (decision kr27-01ZONE-dec).** DRS zones based on distance or GPS are the primary way of switching. The position
estimate and zone map live outside the core. The core gets `aero_zone_input_t`: inside a zone or not, and whether
the position can be trusted.
- **Opening:** with a valid, fresh position, DRS opens only inside a zone. The zone gates
  (`zones.entry_*`: speed, throttle, lateral g, steering, yaw) can open it on corner exit, earlier than the
  reactive gates, but must sit inside the `hdf_*` stability limits.
- **Closing:** a zone ending does **not** close DRS. Braking and the stability limits close it on the same tick,
  and an LD period opened in a zone is held with `zones.exit_*`.
- **Fallback:** with no position (never received, invalid, or older than `zones.input_timeout_ms`), the reactive
  gates and the long `ld_entry_debounce_ms` delay apply.
- **Reporting:** the output reports `zone_status` and `ld_via_zone`.

Zone maps (`sim/active_aero_sim/zones.py`) are built from a reference lap: power-on stretches from corner exit to the next
brake application. Evidence: `aero.py matlab study switching` and `study zones` ([docs/matlab_sims.md](docs/matlab_sims.md)).

**Position status per channel** comes from the independent output sensor plus the end-of-travel limit
switch for that end: `REQUESTED → IN_MOTION → CONFIRMED`, where `CONFIRMED` needs the sensor in tolerance
**and** the switch pressed. Otherwise it's `UNCONFIRMED` (timeout, or no power to move) or `UNKNOWN`
(sensor failed; a pressed switch alone never confirms). A channel that stays `UNCONFIRMED` while being
driven latches `MOTION_TIMEOUT`.

**Limit switches:** one at each end of travel (HDF and LD) for FL, FR and the rear wing. Each is set in
`limit_switches` in the config. Every tick the core cross-checks them against the output sensor. A
switch must be pressed within `expect_pressed_deg` of its end and released beyond `expect_released_deg`,
and both switches must never be pressed at once. A mismatch that lasts `debounce_ms` latches
`LIMIT_SWITCH`, and the cause is reported per channel (`ls_fault_cause`). Bench calibration rule:
`expect_pressed_deg` must sit inside the switch's real trip point and `expect_released_deg` outside its
release point, or normal travel will look like a fault.

See [docs/decisions.md](docs/decisions.md) for what is decided, what is a placeholder, and what is open.

## Layout

```
CLAUDE.md                         project context (read first)
aero.py                           setup / build / test / run entry point (all platforms)
start-windows.bat, start-mac.command   double-click launchers for aero.py
requirements.txt                  pinned Python packages, incl. the zig C compiler
core/                             portable C99, intended for the ESP32
  include/aero_core.h             types, config, inputs/outputs, API
  src/aero_core.c                 the state machine
  tests/test_core.c               plain-C smoke test (no Python needed)
config/
  controls_thresholds.json        REAL config: all TBD (core refuses to run)
  simulation_example_only.json    SYNTHETIC values for demos/tests only
  aero_linkages_example_only.json  FW3 / RW2 linkage geometry traced from concept sketches (not CAD)
sim/active_aero_sim/              Python simulation (all decisions come from the C core)
  core.py                         ctypes binding (layout checked against C at load)
  sim.py                          Sim: vehicle signals + C core + plants, one tick at a time
  plant.py                        synthetic rate-limited actuator; never invents motion
  scenario.py                     JSON scenario runner + expectation checks
  invariants.py                   safety-logic properties checked on every trace
  plot.py                         timeline PNGs
  track.py                        synthetic ~50 s autocross lap (arbitrary numbers)
sim/scenarios/                    10 scripted scenarios (lap, inhibit, CAN, power cut, jam, dead switch, ...)
sim/active_aero_sim/linkage.py    FW3 / RW2 linkage kinematics for the Aero elements views
sim/active_aero_sim/motion_profile.py  servo move feasibility for the Actuator testing tab
sim/dashboard/                    live web dashboard (stdlib server, index.html, aeroviz/actuators/pitlayout/motor/lapsim .js/.css)
sim/pitwall/                      live telemetry: channel catalog, frame protocol, MoTeC reader,
                                  mock ESP32, receiver/alarms/recorder, dashboard service
tests/                            pytest suite (drives the C core)
scripts/run_scenario.py           CLI scenario runner
scripts/motec_channel_inventory.py  verify which channels in a MoTeC export carry real data
scripts/mock_esp32.py             mock ESP32 over real UDP / serial
scripts/assetto_corsa/            KR27 driver-training car for Assetto Corsa (48/80 whp); see its README
car_data/                         LOCAL ONLY (gitignored): MoTeC logs, MATLAB outputs, vehicle data; see its README
docs/                             context PDF, decisions log
```

## Writing a scenario

Copy a file in `sim/scenarios/`. Vehicle keyframes are linearly interpolated per signal, so put a
keyframe wherever a signal should hold a value. Fault events: `manual_inhibit`, `power_cut`,
`can_silence`, `controller_dead`, `signal_stale`, `signal_source_invalid`, `signal_override`, `noise`,
`jam`, `sensor_fail`, `comms_loss`, `branch_power_loss`, `switch_stuck` (`end`: HDF/LD, `pressed`:
true/false), `fault_reset`, `service_exit`, and for DRS zones `position_lost`, `position_stale`, `position_bias`
(`value` m). `"zones": "synthetic"` (autocross profile) or `{"zones_m": [[start, end], ...]}` adds a zone map; the
position comes from the lap profile or `position_m` keyframes. Expectations can check the state/reason/target/limit-switch
fault at a time, or assert that a state never occurs inside a window.
See the docstring in [scenario.py](sim/active_aero_sim/scenario.py).

## Path to the ESP32

`aero_core.c/.h` uses no OS calls, no allocation, no stdio and no wall clock. On the ESP32, a FreeRTOS task
would, every tick:

1. fill `aero_inputs_t` from TWAI CAN frames (MoTeC), the inhibit GPIO, supply sensing and actuator feedback,
   plus the DRS zone input from a position estimator (wheel-speed distance corrected by GPS, against the zone map)
2. call `aero_tick(&sup, &in, esp_timer_get_time() / 1000)`
3. send `channel_command_deg[]` to the actuator adapters only if `command_enabled`
4. pack the state, reason, faults and positions into CAN frames for MoTeC logging

Steps 1, 3 and 4 are the Phase 2/6 adapters. The core itself should compile unchanged with ESP-IDF.

## Roadmap

- **Pit wall (started):** telemetry protocol v1, mock ESP32, USB/UDP receivers, recorder. Next: ESP32 firmware
  sending frames over USB, then Wi-Fi; decode the M1 General 0x640 stream once its layout is supplied.
- **Phase 2:** mock CAN layer (placeholder IDs and frame packing for MoTeC → ESP32 inputs and ESP32 → MoTeC status), per-signal update rates, wheel speeds.
- **Phase 3–4:** richer plant (motor encoder vs output sensor through the linkage, current; the Aero elements tab
  is the starting point, see [docs/actuator_sim.md](docs/actuator_sim.md)) and fault monitors (linkage disconnect, stall/jam via current, frozen sensor, asymmetry policy). End-of-travel limit switches are done.
- **Phase 5:** CSV log playback, regression reports.
- **Phase 6:** ESP-IDF project wrapping the same core, watchdog, measured loop timing.

## Contributing

Work on a branch and open a pull request into `main` (`git switch -c my-feature`, commit,
`git push -u origin my-feature`). Run `python aero.py test` first. Don't commit CAD, `car_data/` or
`Lap sim/` (all gitignored); the GitHub repo is public. Start with `CLAUDE.md` and `docs/decisions.md`.
Working on actuator/linkage visualization? Start at [docs/actuator_sim.md](docs/actuator_sim.md).
