---
name: matlab-sims
description: Run the team's MATLAB DRS workbench lap sims (lap times for an aero map or DRS trigger setting, trigger studies, hardware mass/actuator sweeps) on this computer, Windows or macOS, through `aero.py matlab`. Use when asked to run MATLAB sims, rerun lap times with new Cl/Cd/aero balance, check DRS gains, set up MATLAB on a new machine, or install/share the workbench kit.
---

# MATLAB lap sims

Full guide: `docs/matlab_sims.md`. Read it before a study or when anything below fails.

Use `py aero.py ...` on Windows and `python3 aero.py ...` on macOS. All commands run from the repo root.

1. **Always start with** `aero.py matlab doctor`. Fix any MISS line before running anything:
   - **No MATLAB:** the user installs base MATLAB, or sets `MATLAB_EXE`.
   - **No workbench:** it is NOT in git (licensed tire data). Ask the user for the team's MATLAB kit zip (a teammate
     makes it with `aero.py matlab pack`), then `aero.py matlab install <zip>`. Never commit `Lap sim/`,
     `car_data/` or the zip, and never upload them anywhere.
   - On a computer's first use, also run `aero.py matlab doctor --validate`. It must PASS (41.240 s reference)
     before you trust its numbers.
2. **New aero values** (each mode: Cl, Cd, front %, reference area, as the aero group gives them):
   `aero.py matlab run --name <short-name> --hd 4.016,1.577,52,1.106 --ld 3,1,62,0.963`
   - Triggers: `--speed --throttle --brake --steer` (km/h, %, %, road-wheel degrees).
   - Defaults come from `config/workbench/team-aoa-2026-11-29.json`.
   - Takes 2–6 minutes. Run it in the background and wait for it; don't poll.
3. **Report** the table it prints (also in `results/drs_workbench/runs/<name>/summary.md`):
   - Lead with "DRS vs no hardware" per lap, and per endurance event (× about 10 laps).
   - Say the results are research estimates, and that LD values may be estimates.
   - Tell the user the laps are watchable in the dashboard: Pit wall → MATLAB sim → `kr27-<NN><REACT|ZONE>-<track>` (the run prints its name).
4. **Studies** (trigger tuning, mass/actuator sweeps): `aero.py matlab study run|hardware|watch ...`.
   **When should DRS switch?** (opening delay, re-open lockout, lateral-g gate, DRS-zones benchmark; scores
   lap time *and* switching quality): `aero.py matlab study switching --name <date>_switching` (~1 h), then read
   its `report.md`. Lap-time-only rankings reward chatter; use this one for switching decisions.
   - 30–60 minutes each. Check with the user before starting one.
   - When reading ideal-benchmark numbers, subtract its bias (docs/matlab_sims.md).
5. **If the team's aero map itself changes** (not just a what-if):
   - Add a new dated config under `config/workbench/` and a decision row in `docs/decisions.md`.
   - Update `matlab_env.CURRENT_CONFIG`, and ask the user before changing `reference_laps.json`.
