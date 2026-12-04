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
config/aero_linkages_example_only.json   FW3 / RW2 geometry traced from the concept sketches (edit freely)
sim/active_aero_sim/linkage.py           solves each linkage and tabulates every body's rotation over the travel
sim/dashboard/server.py                  GET /api/aero/geometry, /api/actuators; pit wall: /api/pitwall/aero
sim/dashboard/aeroviz.js, aeroviz.css    the drawing (one panel per channel), live or dragged by hand
sim/dashboard/actuators.js, .css         the tab: source selection, readouts, fault buttons
tests/test_linkage.py                    rigid couplers, exact HDF/LD angles, no reversal, endpoints
```

The pit wall's **Aero elements** card uses the same `aeroviz.js` panels (`renderPitAero`).

### Mechanisms

| Channel | Mechanism | Driver | Chain |
|---|---|---|---|
| FRONT_LEFT, FRONT_RIGHT | **FW3** direct middle-element drive | servo on FA3's pivot | FA3 → FA2, FA3 → FA4 |
| REAR_MAIN (and REAR_AUX if configured) | **RW2** (B3-26) | motor inside the main element | crank → bellcrank → RB2; bellcrank → RA2 → RA3 → RA4 |

Frame: side view, nose left, x rearward, y up, sketch units (roughly mm, scale unknown). One travel
parameter `u` runs each mechanism: the driver turns linearly from the HDF end (`u = 0`) to the LD end
(`u = 1`) and every other body follows through the couplers, so flap angles are not linear in `u`.

The sketches give pivots and element angles but not coupler lengths or every horn direction. In the config,
each pin's `offset_deg` is either set or `null`; `linkage.py` solves the `null` ones so each coupler has the same
length at HDF and at LD (two-position synthesis). Both ends then land exactly on the configured `hdf_deg` /
`ld_deg`. Where both pins of a coupler are free, it tries the driving pin every 5° and keeps the layout with the
best transmission angle. A layout is rejected (`LinkageError`, shown on the page) if a coupler can't close
somewhere in the travel, a body reverses direction on the way (the element would overshoot), or the
transmission angle drops below 15° (no leverage).

### Where the motion comes from

| Condition | Solid elements | Dashed outline |
|---|---|---|
| Pit wall replay playing, or a live ESP32 link | ESP32 output sensor (hidden when there is no reading) | command |
| Otherwise the DRS simulator running (not paused) | plant position (sim ground truth) | command |
| Neither running | wherever you drag them | — |

The plant's position in degrees (`hdf_position_deg` → `ld_position_deg` in the sim config) is mapped linearly
onto `u`. Dragging by hand finds the `u` whose position of the grabbed point is closest to the mouse. It only
changes the drawing and never sends anything to a simulator.

### Endpoints

- `GET /api/aero/geometry`: re-read on every request, so config edits show on a page refresh. It returns
  `channels` (channel → mechanism) and, per mechanism, `outline`, `bodies` (fixed: `shape`; moving: `pivot`,
  `pins`, `shape` at the HDF pose, and `rot`, the rotation from HDF in degrees at 101 values of `u`),
  `couplers` (`length`, `min_transmission_deg`) and `driver`. If the geometry can't be solved it returns
  `error` instead.
- `GET /api/actuators`, per channel: `cmd`, `sensor`, `true_deg`, `status`, `ls_hdf`, `ls_ld`, `ls_fault`,
  `faults`, `hdf_position_deg`, `ld_position_deg`. Top level: `t_ms`, `state`, `reason`, `mode`, `paused`,
  `speed`, `actuator_power`.
- `GET /api/pitwall/aero`: `running`, `kind`, `started`, `paused`, `link`, `drs` (the decoded DRS block with per-channel
  `cmd`, `sensor`, `status`, limit switches), and `aero` (`hdf_position_deg`, `ld_position_deg`).

There is still no motor model: the plant moves the output directly, and the linkage only shows how it would look.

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
