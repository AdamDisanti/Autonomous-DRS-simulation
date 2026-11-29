# Actuator and linkage visualizer: starting point

This is the handoff for building out the **Aero elements** tab: a view of each aero element, its actuator
and its linkage, driven by the same simulation as the DRS simulator tab. A minimal working version
already exists so you can start by changing things rather than wiring things up.

> Same rules as the rest of the repo (see `CLAUDE.md`): this is simulation only. All geometry is
> invented until the mechanical team gives us real pivots and lengths. Never show or imply motion
> that the plant didn't produce, and never treat a command as a position.

## Get running (about 5 minutes)

1. Install Python 3.11+ from python.org.
2. `git clone https://github.com/AdamDisanti/Autonomous-DRS-simulation.git`
3. Double-click `start-windows.bat` or `start-mac.command` (or run `py aero.py` / `python3 aero.py`).
   The first run downloads the C compiler and packages into the project folder, builds the core, and
   opens the dashboard at `http://127.0.0.1:8050`.
4. Click the **Aero elements** tab. Use the **Straight** and **Hard brake** presets to move the wings between HDF
   and LD, then try the per-channel fault buttons (Jam is the most interesting one).

Run `python aero.py test` before you push. It runs the C smoke test and the whole pytest suite.

## Actuator testing tab

The **Actuator testing** tab was built from your servo motion simulator spec. It answers one question: can a
motor with this peak torque and max RPM swing this inertia through this angle in this accel/decel profile?
It's stateless and separate from the live simulation. On top of the six motion inputs, an **Electrical
estimate** section takes four more: supply voltage, supply wiring resistance (out and back), Kt and winding
resistance.

```
sim/active_aero_sim/motion_profile.py   the physics: solve(inputs) -> profile, torques, feasibility, series
sim/dashboard/motor.js, motor.css       the tab: six inputs, verdict, results, three linked charts
tests/test_motion_profile.py            hand-calculation, cruise, infeasible, bad-input and endpoint tests
```

How the profile is built: peak speed comes from the travel and the two times, `θ = ω_peak (t_acc + t_dec) / 2`.
If that's above max RPM, the move accelerates to max RPM in the requested time, cruises, and decelerates in the
requested time; the cruise covers whatever travel is left. Torque per phase is `τ = J α`. If either is above
peak torque, the move is reported not feasible with the torque it needs. The profile is never changed to fit.
"Fastest possible move" is a reference: full torque both ways, capped at max RPM.

Electrical model (DC-motor equivalent): motor current `I = τ / Kt`, voltage the motor needs
`V = I R_winding + Kt ω`, and a lossless driver, so the supply current satisfies
`V I = (V_s − I_s R_wiring) I_s`. The move is electrically infeasible if the motor needs more voltage than
reaches it, or more power than the wiring can pass (`V_s² / 4 R_wiring`). Inductance, driver losses, controller
idle current and current limits are ignored. Braking power is assumed to flow back into the supply, which a
boost converter usually can't accept, so the page reports that energy rather than hiding it. A test checks the
energy balance: energy drawn minus energy returned equals winding plus wiring heat.

The page posts the six inputs to `POST /api/motion` on every edit:
`{peak_torque_nm, max_rpm, inertia_kgm2, accel_ms, decel_ms, travel_deg}`. It gets back the results and a
`series` of `t_ms, pos_deg, rpm, torque_nm`, with both sides of each torque step, or `{errors: {field: message}}`.
With the electrical inputs (`supply_v, wiring_ohm, kt_nm_per_a, winding_ohm`) it also returns an `electrical`
summary and adds `motor_current_a, supply_current_a, wiring_drop_v, motor_voltage_v, actuator_voltage_v, power_w`
to the series.

Natural next steps once the Aero elements tab has a motor model: add the gear ratio and linkage mechanical
advantage, the aero hinge moment and the rotor inertia, so the same check works for the real loaded wing.

## Aero elements tab: what's there now

```
config/linkage_geometry_example_only.json   placeholder geometry per channel (edit this freely)
sim/active_aero_sim/linkage.py              four-bar solver: element angle -> joint positions
sim/dashboard/server.py                     LiveSim.actuators() and GET /api/actuators
sim/dashboard/actuators.js                  the tab: SVG side views, readouts, fault buttons
sim/dashboard/actuators.css                 its styles (uses the colour tokens from index.html)
tests/test_linkage.py                       solver and endpoint tests
```

Each channel is drawn as a planar four-bar in the element's side view:

```
motor shaft O2 ──crank──▶ A ──coupler (pushrod)──▶ B ◀──horn── element pivot O4
```

Frame: x rearward, z up, millimetres, origin at the element pivot. The horn is rigid with the element,
so the plant's element position fixes B, and `linkage.py` solves the crank angle that closes the loop.
The readouts show command, output sensor, sim ground truth, motor crank angle relative to HDF, and the
transmission angle (coupler to horn). A transmission angle near 0° or 180° means the motor has
almost no leverage on the element.

**Important:** the linkage is solved backwards for display (element drives crank). The plant in
`sim/active_aero_sim/plant.py` still moves the element angle directly. There is no motor model yet.

### The `/api/actuators` contract

Polled every 100 ms while the tab is open. Fields per channel:

| Field | Meaning |
|---|---|
| `channel` | `FRONT_LEFT`, `FRONT_RIGHT`, `REAR_MAIN` (`REAR_AUX` if the config has 4 channels) |
| `cmd` | commanded element position (deg, 0 = HDF end), `null` when nothing is commanded |
| `sensor` | output position sensor as the controller sees it, `null` if the sensor has failed |
| `true_deg` | sim-only ground truth. The real car has no such thing. |
| `status` | `NOT_COMMANDED / REQUESTED / IN_MOTION / CONFIRMED / UNCONFIRMED / UNKNOWN` from the C core |
| `ls_hdf`, `ls_ld`, `ls_fault` | limit switch states and the core's cross-check result |
| `faults` | injected plant faults (`jammed`, `sensor_failed`, ...) |
| `pose` | solved joints at the true position: `pivot, le, te, horn, crank_pin, motor` (mm), plus `element_deg`, `crank_deg`, `motor_rel_deg`, `transmission_deg` |
| `command_pose` | the same at the commanded position (the dashed ghost), or `null` |
| `hdf`, `ld` | poses at the two ends of travel (for the travel arc and limit switch markers) |
| `error` | present instead of the poses if the linkage can't close (bad geometry) |

The top level also has `t_ms`, `state`, `reason`, `mode`, `paused`, `speed` and `actuator_power`.
Faults are injected by posting to `/api/control` (see `LiveSim.control` in `server.py`).

## Ideas for where to take it

Roughly in the order that pays off for the rest of the project (CLAUDE.md §12, Phase 3):

1. **Motor-driven plant.** Make the motor the thing that moves (rate-limited motor angle), map it through
   the linkage to the element, and report `motor_reported_position` separately from the output sensor.
   That's what the core needs for the motor-vs-output disagreement monitor (CLAUDE.md §8, item 4).
2. **Linkage faults.** Detached pushrod (motor moves, wing doesn't), slipping coupling, bent rod (changed
   coupler length). Each one should show up as a visible disagreement between motor and wing.
3. **Load and current.** An aero hinge moment on the element (synthetic, labelled as such), the motor torque
   needed through the linkage's mechanical advantage, and a current estimate. The transmission angle is
   already computed, so this is a short step from there.
4. **Real geometry.** When the mechanical team has pivots and lengths, put them in a new config file (keep
   the `_example_only` one for tests) and say where each number came from.
5. **Better visuals.** Element profiles from the actual airfoil coordinates, a whole-car view with all
   elements together, a time-history strip of motor vs element angle, or scrubbing through a recorded run.

Ask for the CAD-derived numbers (pivot locations, horn and crank lengths, motor mounting, travel stops)
instead of guessing them. Placeholder values must stay clearly labelled as invented.

## Working together without conflicts

- Work on a branch and open a pull request into `main`:
  `git switch -c actuator-viz`, commit, `git push -u origin actuator-viz`, then open the PR on GitHub.
- Your files are the ones listed above. Keep each tab's code in its own `.js` / `.css` rather than
  `index.html`, which changes often. The only hooks in `index.html` are the tab buttons, the empty
  `<main id="viewAct">` / `<main id="viewMotor">`, the `/static/` includes and the `pollAct` / `showMotor`
  dispatch in `setTab`.
- These scripts share one global scope with `index.html`'s script. Prefix new top-level names (`act…` in
  `actuators.js`, `motor…` in `motor.js`) to avoid name clashes, which stop the whole page from loading.
- If you change `/api/actuators` or `/api/motion`, update this doc and `tests/test_linkage.py` /
  `tests/test_motion_profile.py`.
- The C core (`core/`) is the supervisor that goes on the ESP32. Changes there need the software lead's review.
- Never commit CAD files, `car_data/`, or anything from `Lap sim/`. `.gitignore` already covers these. Note
  that the GitHub repo is public.
