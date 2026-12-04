function summary = run_drs_workbench(workbench_root, config_json, out_root, scenarios, patched_dir)
%RUN_DRS_WORKBENCH Run the DRS workbench lap sim (Lap sim/drs_workbench) for any saved config JSON.
% Same path as the workbench's Run_Current_DRS_Model, but the config file and output folder are
% arguments, so team configs run without editing its CURRENT_CONFIG.json. Batch example:
%   matlab -batch "addpath('scripts/matlab'); run_drs_workbench('Lap sim/drs_workbench', ...
%       'Lap sim/drs_workbench/configs/team-preliminary-2026-11-10.json', 'results/drs_workbench/team')"
% Scenarios: 'active' (DRS working), 'locked_hd' (hardware fitted, held at HD), 'static_hd' (no DRS hardware).
% Lap times are research estimates from a quasi-static model, not validated predictions.
if nargin < 4, scenarios = {'active', 'locked_hd', 'static_hd'}; end
if ischar(scenarios), scenarios = {scenarios}; end
addpath(fullfile(workbench_root, 'engine'));
% optional patched engine copy (scripts/workbench_patch.py, e.g. DRS zones) goes in front of the stock engine
if nargin >= 5 && ~isempty(patched_dir), addpath(patched_dir); end
w = jsondecode(fileread(config_json));
summary = struct('config', {}, 'scenario', {}, 'lap_time_s', {}, 'converged', {}, 'out_dir', {});
for k = 1:numel(scenarios)
    out = fullfile(out_root, scenarios{k});
    if ~exist(out, 'dir'), mkdir(out); end
    r = ArtemisVehicleDynamics_MAIN(W_Config(w, scenarios{k}, out));
    converged = true;  % static/locked runs have no controller coupling to converge
    if isfield(r.sim, 'active_aero') && isfield(r.sim.active_aero, 'coupling_converged')
        converged = logical(r.sim.active_aero.coupling_converged);
    end
    summary(end + 1) = struct('config', config_json, 'scenario', scenarios{k}, ...
        'lap_time_s', r.sim.lap_time, 'converged', converged, 'out_dir', out); %#ok<AGROW>
    fprintf('RESULT %s lap_time_s=%.6f converged=%d\n', scenarios{k}, r.sim.lap_time, converged);
end
fid = fopen(fullfile(out_root, 'summary.json'), 'w');
fprintf(fid, '%s', jsonencode(summary, 'PrettyPrint', true));
fclose(fid);
end
