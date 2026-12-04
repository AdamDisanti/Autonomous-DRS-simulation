"""UCF patch for the DRS workbench's active-aero controller (Lap sim/drs_workbench/engine/AVD_ActiveAero.m).

The workbench is not in git (licensed tire data, GPL MATLAB), so instead of editing it this script writes
a patched copy of AVD_ActiveAero.m into a gitignored folder. Studies put that folder first on the MATLAB
path, so it shadows the original. The original files are never changed.

The patch adds two things to the binary HD/LD controller, both off by default. With them off, the patched
controller gives the same laps as the original (checked by every switching study):

  timing.ld_min_hd_s        minimum time after a DRS close command before DRS may open again
                            (0 = off). Only delays opening; closing is never delayed.
  timing.zone_preview       perfect-preview "DRS zones" BENCHMARK. Uses the whole lap trace, so it
                            knows how long each straight will last. A zone is a stretch where the
                            controller's LD hold limits (exit gates + immediate-HD guards) hold for at
                            least timing.zone_min_window_s and long enough to open and close fully. LD is
                            requested from the start of the stretch until timing.zone_close_lead_s
                            before its end (-1 = the HD return travel time), so the flaps are back at
                            HD when the stretch ends. Not a controller a car could run reactively; it
                            shows what known DRS zones (e.g. GPS) could gain.

  timing.zone_map_enabled   DISTANCE-BASED DRS ZONES (decision kr27-01ZONE-dec): timing.zone_map_m is an N x 2 list of
                            [start, end] track distances (m). Inside a zone (position = station distance +
                            timing.zone_position_bias_m, to test GPS error) DRS may open when the zone gates
                            hold (thresholds.zone_enter_*: speed, throttle, lateral g, steering; brake as the
                            LD entry gate), after timing.ld_enter_s. Outside zones it never opens. Closing is
                            unchanged: the LD exit gates and the immediate-HD guards. A zone ending does not
                            close DRS, unless the zone's optional 3rd column is > 0: then DRS starts closing
                            one HD-return travel time before the zone end (pre-close, for studies only;
                            kr27-01ZONE-dec says no pre-close).

Every edit is anchored on exact text in the original file; if the workbench changes, the patch
refuses to build instead of guessing.

    python3 scripts/workbench_patch.py            # build (or rebuild) and print the folder
"""
from __future__ import annotations

import hashlib
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "sim"))
from active_aero_sim import matlab_env  # noqa: E402

SOURCE = matlab_env.WORKBENCH / "engine" / "AVD_ActiveAero.m"
PATCHED_DIR = ROOT / "results" / "drs_workbench" / "patched_engine"
TAG = "% UCF patch (scripts/workbench_patch.py)"

EDITS: list[tuple[str, str, str]] = [
    ("zone gate defaults",
     "    'immediate_hd_throttle_pct',20);\n",
     "    'immediate_hd_throttle_pct',20, ...\n"
     "    'zone_enter_speed_kmh',60, ...\n"
     "    'zone_enter_throttle_pct',75, ...\n"
     "    'zone_enter_max_abs_ay_g',0.3, ...\n"
     f"    'zone_enter_max_abs_steer_deg',3); {TAG}\n"),
    ("timing defaults",
     "    'tracking_error_s',0.200);\n",
     "    'tracking_error_s',0.200, ...\n"
     "    'ld_min_hd_s',0, ...\n"
     "    'zone_preview',false, ...\n"
     "    'zone_min_window_s',0, ...\n"
     "    'zone_close_lead_s',-1, ...\n"
     "    'zone_map_enabled',false, ...\n"
     "    'zone_map_m',zeros(0,2), ...\n"
     f"    'zone_position_bias_m',0); {TAG}\n"),
    ("controller state",
     "ctrl.dwell = struct('md_enter',0,'md_exit',0,'ld_enter',0,'ld_exit',0,'corner_enter',0);\nend\n",
     "ctrl.dwell = struct('md_enter',0,'md_exit',0,'ld_enter',0,'ld_exit',0,'corner_enter',0);\n"
     f"ctrl.hd_since_ld_s = inf; {TAG}: time since the last DRS close command\n"
     f"ctrl.ucf_zone_end = inf; ctrl.ucf_zone_pre = false; {TAG}: zone of the current opening\nend\n"),
    ("lockout clock",
     "inputs = normalize_inputs(inputs);\nfaults = fault_constants();\n",
     "inputs = normalize_inputs(inputs);\nfaults = fault_constants();\n"
     f"ctrl.hd_since_ld_s = ctrl.hd_since_ld_s + dt; {TAG}\n"),
    ("zone input default",
     "inputs = default_field(inputs,'fault_type',\"NONE\");\n",
     "inputs = default_field(inputs,'fault_type',\"NONE\");\n"
     f"inputs = default_field(inputs,'zone_ld',false); {TAG}\n"
     f"inputs = default_field(inputs,'distance_m',NaN); {TAG}\n"),
    ("lockout start",
     "function ctrl = start_transition(ctrl,target_state,target_mode,angles)\nctrl.state = \"TRANSITION\";\n",
     "function ctrl = start_transition(ctrl,target_state,target_mode,angles)\n"
     f"{TAG}: a close command (from LD, or aborting an opening) restarts the re-open lockout\n"
     "if string(target_mode) == \"HD\" && (ctrl.base_mode == \"LD\" || ctrl.transition_target_mode == \"LD\")\n"
     "    ctrl.hd_since_ld_s = 0;\n"
     "end\n"
     "ctrl.state = \"TRANSITION\";\n"),
    ("binary entry gate",
     "            abs(inputs.steering_deg) <= t.ld_enter_max_abs_steer_deg;\n"
     "        [ctrl.dwell.ld_enter,fire_ld] = dwell_step(ctrl.dwell.ld_enter,ld_ok,dt,cfg.timing.ld_enter_s);\n",
     "            abs(inputs.steering_deg) <= t.ld_enter_max_abs_steer_deg;\n"
     f"        if cfg.timing.zone_preview, ld_ok = ~immediate_hd && inputs.zone_ld; end {TAG}\n"
     "        if cfg.timing.zone_map_enabled\n"
     "            ld_ok = ~immediate_hd && ucf_in_zone(inputs.distance_m+cfg.timing.zone_position_bias_m,cfg.timing.zone_map_m) && ...\n"
     "                speed_used >= t.zone_enter_speed_kmh && inputs.throttle_pct >= t.zone_enter_throttle_pct && ...\n"
     "                inputs.brake_pct <= t.ld_enter_max_brake_pct && abs(inputs.ay_g) <= t.zone_enter_max_abs_ay_g && ...\n"
     f"                abs(inputs.steering_deg) <= t.zone_enter_max_abs_steer_deg; {TAG}\n"
     "        end\n"
     f"        ld_ok = ld_ok && ctrl.hd_since_ld_s >= cfg.timing.ld_min_hd_s; {TAG}\n"
     "        [ctrl.dwell.ld_enter,fire_ld] = dwell_step(ctrl.dwell.ld_enter,ld_ok,dt,cfg.timing.ld_enter_s);\n"),
    ("zone of an opening",
     "        if fire_ld, ctrl = start_transition(ctrl,\"AUTO_LD\",\"LD\",cfg.modes.LD.angles_deg); end\n",
     "        if fire_ld, ctrl = start_transition(ctrl,\"AUTO_LD\",\"LD\",cfg.modes.LD.angles_deg); end\n"
     "        if fire_ld && cfg.timing.zone_map_enabled\n"
     "            [ctrl.ucf_zone_end,ctrl.ucf_zone_pre] = ucf_zone_of(inputs.distance_m+cfg.timing.zone_position_bias_m,cfg.timing.zone_map_m);\n"
     f"        end {TAG}\n"),
    ("binary exit gate",
     "            abs(inputs.steering_deg) > t.ld_exit_abs_steer_deg;\n"
     "        [ctrl.dwell.ld_exit,fire_hd] = dwell_step(ctrl.dwell.ld_exit,ld_exit,dt,cfg.timing.ld_exit_s);\n",
     "            abs(inputs.steering_deg) > t.ld_exit_abs_steer_deg;\n"
     f"        if cfg.timing.zone_preview, ld_exit = ~inputs.zone_ld; end {TAG}\n"
     "        if cfg.timing.zone_map_enabled && ctrl.ucf_zone_pre && inputs.distance_m+cfg.timing.zone_position_bias_m+ ...\n"
     f"                inputs.speed_kmh/3.6*ucf_close_lead(cfg) >= ctrl.ucf_zone_end, ld_exit = true; end {TAG}: pre-close\n"
     "        [ctrl.dwell.ld_exit,fire_hd] = dwell_step(ctrl.dwell.ld_exit,ld_exit,dt,cfg.timing.ld_exit_s);\n"),
    ("zone precompute",
     "if string(cfg.controller_sampling_mode) == \"fixed_clock\"\n"
     "    [profile,summary] = simulate_fixed_clock(",
     f"zone_ld = false(n,1); {TAG}\n"
     "if cfg.timing.zone_preview\n"
     "    if string(cfg.controller_sampling_mode) == \"fixed_clock\"\n"
     "        error('AVD_ActiveAero:ZonePreview','DRS zone preview needs station_substeps sampling.');\n"
     "    end\n"
     "    zone_ld = ucf_zone_preview(time,v,ax,tps,brake_pct,ay,steer_deg,cfg);\n"
     "end\n"
     "if string(cfg.controller_sampling_mode) == \"fixed_clock\"\n"
     "    [profile,summary] = simulate_fixed_clock("),
    ("zone input",
     "        'hd_abort',false, ...\n        'fault_type',fault_type_at_time(cfg,time(i)));\n",
     "        'hd_abort',false, ...\n"
     f"        'zone_ld',zone_ld(i), ... {TAG}\n"
     f"        'distance_m',ucf_station_distance(tr,i,n), ... {TAG}\n"
     "        'fault_type',fault_type_at_time(cfg,time(i)));\n"),
]

ZONE_FUNCTION = f"""
%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function d = ucf_station_distance(tr,i,n)
{TAG}: track distance of station i (m), NaN when the track has none
d = NaN;
if isstruct(tr) && isfield(tr,'s') && numel(tr.s) == n, d = tr.s(i); end
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function tf = ucf_in_zone(d,zones)
{TAG}: inside any [start end] distance zone
tf = false;
if isempty(zones) || ~isfinite(d), return; end
if isvector(zones), zones = reshape(zones,1,[]); end  % one zone: a row [start end (preclose)]
tf = any(d >= zones(:,1) & d <= zones(:,2));
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function [zone_end,pre] = ucf_zone_of(d,zones)
{TAG}: end distance of the zone containing d, and whether that zone pre-closes (3rd column > 0)
zone_end = inf; pre = false;
if isempty(zones) || ~isfinite(d), return; end
if isvector(zones), zones = reshape(zones,1,[]); end
k = find(d >= zones(:,1) & d <= zones(:,2),1);
if isempty(k), return; end
zone_end = zones(k,2);
pre = size(zones,2) >= 3 && zones(k,3) > 0;
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function s = ucf_close_lead(cfg)
{TAG}: time for the flaps to travel back to HD (s)
s = max(abs(cfg.modes.LD.angles_deg))/cfg.actuator.hd_return_command_slew_deg_s;
end

%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%%
function zone = ucf_zone_preview(time,v,ax,tps,brake_pct,ay,steer_deg,cfg)
{TAG}
% Perfect-preview DRS zones (BENCHMARK: needs the whole lap in advance).
% A stretch qualifies where the controller's LD *hold* limits (the exit gates and the immediate-HD
% guards: the same envelope the reactive controller may stay open in) hold at every station, for at
% least zone_min_window_s and long enough to fully open and close again. LD is requested from the
% start of the stretch until zone_close_lead_s before its end, so the flaps are home when it ends.
t = cfg.thresholds;
ok = v(:)*3.6 >= t.ld_exit_speed_kmh & 100*tps(:) >= t.ld_exit_throttle_pct & ...
    100*tps(:) >= t.immediate_hd_throttle_pct & brake_pct(:) <= t.ld_enter_max_brake_pct & ...
    brake_pct(:) < t.immediate_hd_brake_pct & ax(:)/9.81 > t.immediate_hd_ax_g & ...
    abs(ay(:)/9.81) <= t.ld_exit_abs_ay_g & abs(ay(:)/9.81) < t.immediate_hd_abs_ay_g & ...
    abs(steer_deg(:)) <= t.ld_exit_abs_steer_deg & abs(steer_deg(:)) < t.immediate_hd_abs_steer_deg;
travel = max(abs(cfg.modes.LD.angles_deg));
lead = cfg.timing.zone_close_lead_s;
if lead < 0
    lead = travel/cfg.actuator.hd_return_command_slew_deg_s;
end
open_s = travel/cfg.actuator.normal_command_slew_deg_s;
tt = time(:);
zone = false(numel(tt),1);
edges = diff([false; ok; false]);
starts = find(edges == 1);
stops = find(edges == -1)-1;
for k = 1:numel(starts)
    t0 = tt(starts(k)); t1 = tt(stops(k));
    if t1-t0 >= cfg.timing.zone_min_window_s && t1-t0 >= open_s+lead
        idx = starts(k):stops(k);
        zone(idx) = tt(idx) < t1-lead;
    end
end
end
"""


def source_hash() -> str:
    return hashlib.sha256(SOURCE.read_bytes()).hexdigest()[:16]


def patched_text(text: str) -> str:
    for name, anchor, new in EDITS:
        n = text.count(anchor)
        if n != 1:
            raise SystemExit(f"workbench patch: anchor '{name}' found {n} times in {SOURCE.name} (expected 1). "
                             "The workbench changed; update scripts/workbench_patch.py.")
        text = text.replace(anchor, new)
    return text + ZONE_FUNCTION


def build(dst: Path = PATCHED_DIR) -> Path:
    """Write the patched AVD_ActiveAero.m into `dst` (only rewritten when the source or patch changed)."""
    if not SOURCE.exists():
        raise SystemExit(f"workbench not found: {SOURCE} (run `aero.py matlab install <kit zip>`)")
    text = SOURCE.read_text(encoding="utf-8")
    header = (f"% PATCHED COPY of Lap sim/drs_workbench/engine/AVD_ActiveAero.m (source sha256 {source_hash()}),\n"
              "% written by scripts/workbench_patch.py. Do not edit; do not commit (GPL workbench code).\n")
    out = header + patched_text(text)
    dst.mkdir(parents=True, exist_ok=True)
    path = dst / "AVD_ActiveAero.m"
    if not path.exists() or path.read_text(encoding="utf-8") != out:
        path.write_text(out, encoding="utf-8")
    return dst


if __name__ == "__main__":
    print(build())
