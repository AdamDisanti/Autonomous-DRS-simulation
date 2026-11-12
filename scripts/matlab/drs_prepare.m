function drs_prepare(study_root, key, config_json)
%DRS_PREPARE Build the vehicle, track and resolved solver once for one (course, power) pair.
% Runs the workbench's full ArtemisVehicleDynamics_MAIN path (locked HD) and saves what
% drs_task_worker needs, like the workbench's own W_StudyPrepare does for one config.
w = jsondecode(fileread(config_json));
out = fullfile(study_root, 'prepared', key);
if ~exist(out, 'dir'), mkdir(out); end
r = ArtemisVehicleDynamics_MAIN(W_Config(w, 'locked_hd', out));
p = struct('veh', r.vehicle, 'tr', r.track, 'solver', r.config.solver, 'key', key, ...
    'locked_lap_time_s', r.sim.lap_time, 'available_peak_wheel_hp', r.vehicle.power_curve_available_peak_wheel_hp);
save(fullfile(study_root, 'prepared', [key '.mat']), 'p');
fprintf('PREPARED %s locked_lap_s=%.6f peak_whp=%.2f\n', key, r.sim.lap_time, p.available_peak_wheel_hp);
end
