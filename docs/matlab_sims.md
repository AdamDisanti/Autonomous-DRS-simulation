# MATLAB lap sims (DRS workbench)

The MATLAB lap sim is the friend's **DRS Engineering Workbench**: a quasi-static lap sim with tire data and an
active-aero controller. It is the team's reference for DRS lap-time questions. The dashboard's quick Python lap sim is
tuned to it but runs about 1.5× high on DRS gains. Everything below works the same on Windows, macOS and Linux
through `aero.py`. On Windows type `py aero.py …`; on macOS, `python3 aero.py …`.

## One-time setup (new computer)

1. **MATLAB:** any recent release with **base MATLAB only**; no toolboxes needed. The team reference was made with
   R2026b. It is found automatically in the standard install folder (`C:\Program Files\MATLAB\R20xxx`,
   `/Applications/MATLAB_R20xxx.app`). If it lives somewhere else, set `MATLAB_EXE` to the full path of
   `matlab.exe` / `matlab`.
2. **The workbench is not in git.** It contains licensed tire data (LCO / TTC) and GPL MATLAB code, so it travels
   as a zip inside the team:
   - Whoever has it runs `aero.py matlab pack`. That writes `results/share/active-aero-matlab-kit-<date>.zip`
     (about 50 MB: the workbench plus the Python lap sim's track files). Send it privately (shared drive, not a public
     link, never git).
   - The teammate runs `aero.py matlab install <path to the zip>`. It unpacks into `Lap sim/drs_workbench/` and
     `car_data/tracks/`, both gitignored.
3. **Check:** `aero.py matlab doctor --validate`. It checks MATLAB, the workbench, the configs and the tracks,
   then runs the team config's autocross lap locked in HDF. It must reproduce **41.240 s ± 0.01 s**
   (`config/workbench/reference_laps.json`). PASS means this computer gives the same answers as everyone else's.
   Add `--full` to also run the workbench's own `W_Validate`.

Windows tips: clone the repo somewhere short and **outside OneDrive** (e.g. `C:\fsae\embedded-software`): runs write
many files, sync clients lock them, and long paths can pass Windows' 260-character limit. Long studies keep the PC
from sleeping on their own, but leave it plugged in.

## Running sims

| Task | Command | Time |
|---|---|---|
| One aero map, both tracks, all three cases | `aero.py matlab run --name <name> --hd Cl,Cd,front%,area --ld Cl,Cd,front%,area` | 2–6 min |
| Same aero, different DRS triggers | `aero.py matlab run --name <name> --speed 50 --throttle 40 --brake 3 --steer 5` | 2–6 min |
| Only one track | add `--tracks autocross` | ~1 min |
| Trigger study (60 settings × 2 tracks) | `aero.py matlab study run --name <date>_round1` | ~30 min on 10 workers |
| Hardware sweep (mass × actuator speed × drag cut) | `aero.py matlab study hardware --name <name> --candidates-from <round1 study> --candidate-ids c15 c26 --power-whp 80` | ~40 min |
| Distance-based DRS zones (kr27-01ZONE-dec): fixed zone map from a reference lap, corner-exit gates, position error | `aero.py matlab study zones --name <date>_zones` | ~30 min |
| When should DRS switch? Lap time **and** switching quality, plus a DRS-zones benchmark | `aero.py matlab study switching --name <date>_switching` | ~1 h on 10 workers |
| Watch a study | `aero.py matlab study watch` (newest) or `... watch <name>` | |
| Rebuild the Python lap sim's tracks | `aero.py matlab tracks` | |

- `run` starts from the team's current config, `config/workbench/team-aoa-2026-11-29.json` (decision kr27-02AERO-dec), unless
  you pass `--config`. Aero values are entered the way the aero group reports them, each mode with its own
  reference area; LD is re-referenced to the HDF area keeping Cl·A and Cd·A. Trigger overrides move each related
  exit threshold by the same amount, so the config's hysteresis gaps stay.
- Every `run` does three laps per track:
  - **DRS working** (`active`);
  - **hardware fitted but locked in HDF** (`locked_hd`);
  - **no DRS hardware** (`static_hd`).

  It prints the gains and saves `results/drs_workbench/runs/<name>/summary.md`. "DRS vs no hardware" is the number
  that decides whether DRS is worth fitting.
- Each DRS-working lap is copied into the dashboard's replay list: **Pit wall → MATLAB sim →
  `kr27-<NN><REACT|ZONE>-<track>` (labelled with its lap time and gain; see docs/decisions.md "How records are named")**. There the C supervisor runs with the same triggers.
- Studies use every core and GB the computer can spare (`doctor` prints the number); `--workers N` overrides it.

## The switching study

Lap time alone is the wrong target for DRS switching. The workbench charges nothing for a switch, so a lap-time-only
search picks settings that start opening for every scrap of straight. With the 2026-11-29 team config, autocross
starts 20 openings per lap and 15 are cancelled before the flaps reach LD. `study switching` scores both:

- **Reactive grid:** 2 trigger sets (team config; the Nov 29 endurance winner) × opening delay (25–500 ms) × re-open
  lockout (0–2 s) × lateral-g opening gate (0.3/0.5/0.8 g). Closing is never delayed: exit gates, exit dwell and
  the immediate-HD guards stay as configured.
- **DRS zones benchmark:** perfect preview. LD only on stretches inside the hold limits that last at least N s. It
  either closes early, so the flaps are home when the stretch ends, or starts closing at its end, like reactive DRS.
  A car can't do this reactively. It shows what known zones (GPS) could gain, and what an opening of a given
  length is worth.
- **Every opening is measured:** commanded, reached LD, told to close, back at HD; the time held at full LD; and the
  time and highest lateral g with the flaps not at HD while braking or above the closing lateral-g limit.

The report (`report.md`) gives, per course:
- the switching gain (vs the same hardware locked at HD) and the gain vs no hardware;
- the value of each opening by its hold time;
- the **knee**: the shortest hold that keeps 90% of the zones gain;
- the fastest reactive setting meeting it;
- trade-off charts (`trade_off_<course>.png`).

`openings.csv` lists every opening.

The two new controller features live in a patch, `scripts/workbench_patch.py`. It writes a patched copy of
`AVD_ActiveAero.m` into `results/drs_workbench/patched_engine/` and leaves the workbench untouched. With both
features off the patched copy reproduces the reference laps, and every switching study checks that. If the
workbench changes, the patch refuses to build.

## Reading the numbers

- These are **research estimates** from a quasi-static lap sim with ideal sensors, not validated predictions. Never
  copy thresholds from a study into firmware defaults (CLAUDE.md §4).
- `*` / "not converged" means the DRS pattern and the speed profile kept nudging each other. The result is
  usually within ±0.01 s; the hardware study shows the spread.
- The workbench assumes the wing **returns to HDF on its own** when unpowered (180°/s). That is unproven (CLAUDE.md
  open decision 2), so ignore its fault-case results.
- The **ideal benchmark** in study reports is biased high: it skips a final tire-response refinement step. On
  2026-11-12 the bias was about 0.41 s per endurance lap and 0.08 s on autocross. Subtract it before calling
  anything a share of the best possible.
- Endurance is about 10 laps, so multiply per-lap gains by 10 for the event.

## Where things are

| Path | What | In git? |
|---|---|---|
| `config/workbench/*.json` | Team workbench configs (aero map, vehicle, controller); reference laps | yes |
| `scripts/matlab_sims.py` | `aero.py matlab` commands | yes |
| `scripts/drs_study.py`, `scripts/matlab/*.m` | Parallel studies; MATLAB entry points | yes |
| `sim/active_aero_sim/matlab_env.py` | Finds MATLAB / workbench on any OS, keeps the computer awake | yes |
| `Lap sim/drs_workbench/` | The workbench itself | **no**: kit zip |
| `results/drs_workbench/{runs,studies,validate}/` | Outputs | no |
| `car_data/matlab_simulated/kr27-*` | Runs copied for the dashboard replay | no |

A new team aero map: copy the current config in `config/workbench/` to a new dated file, change `aero`, record the
values as a decision in `docs/decisions.md`, and point `matlab_env.CURRENT_CONFIG` at it. Then rerun
`doctor --validate`. If the reference lap changes, regenerate `reference_laps.json` from a `run` with the new config.
