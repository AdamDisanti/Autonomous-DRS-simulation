function drs_task_worker(study_root, worker)
%DRS_TASK_WORKER Parallel worker for hardware studies (scripts/drs_study.py hardware).
% Each queued task carries a full workbench config plus a kind:
%   static  no DRS hardware (active aero off)       locked  hardware fitted, held at HD
%   active  DRS controller with the task's settings ideal   workbench's ideal benchmark (LD wherever it helps)
% Vehicle/track/solver come from prepared/<key>.mat (see drs_prepare). Claim = atomic rename.
maxNumCompThreads(1);
pending = fullfile(study_root, 'queue', 'pending');
claimed = fullfile(study_root, 'queue', 'claimed');
done = fullfile(study_root, 'tasks');
cache = containers.Map();
while true
    files = dir(fullfile(pending, 'task-*.json'));
    if isempty(files), break; end
    mine = '';
    for f = files'
        dst = fullfile(claimed, sprintf('%s.w%d', f.name, worker));
        if movefile(fullfile(pending, f.name), dst), mine = dst; break; end
    end
    if isempty(mine), continue; end
    task = jsondecode(fileread(mine));
    fprintf('TASK_START %d %s %s\n', task.id, task.track, task.label);
    t0 = tic;
    row = struct('task_id', task.id, 'kind', task.kind, 'label', task.label, 'track', task.track, ...
        'tags', task.tags, 'worker', worker);
    try
        if ~isKey(cache, task.prepare_key)
            S = load(fullfile(study_root, 'prepared', [task.prepare_key '.mat']), 'p');
            cache(task.prepare_key) = S.p;
        end
        p = cache(task.prepare_key);
        row = run_task(row, task, p, fullfile(study_root, 'runs', sprintf('task_%03d', task.id)));
    catch e
        row.error = e.message;
    end
    row.wall_s = toc(t0);
    path = fullfile(done, sprintf('task-%03d.json', task.id));
    fid = fopen([path '.tmp'], 'w');
    fwrite(fid, jsonencode(row), 'char');
    fclose(fid);
    movefile([path '.tmp'], path, 'f');
    fprintf('TASK_DONE %d %.1f\n', task.id, row.wall_s);
end
fprintf('WORKER_EXIT %d\n', worker);
end

function row = run_task(row, task, p, out)
ids = struct('static', 'static_hd', 'locked', 'locked_hd', 'active', 'active', 'ideal', 'active');
if ~exist(out, 'dir'), mkdir(out); end
tc = W_Config(task.config, ids.(task.kind), out);
solver = p.solver;
solver.export_plot_data = false;
solver.output_dir = out;
solver.active_aero = merge(solver.active_aero, tc.solver.active_aero);
solver.ideal_benchmark = strcmp(task.kind, 'ideal');
sim = QN_Accel(p.veh, p.tr, solver);

row.lap_time_s = sim.lap_time;
row.available_peak_wheel_hp = p.available_peak_wheel_hp;
row.effective_mass_kg = sim.effective_vehicle_mass_kg;
row.max_speed_kmh = max(sim.v) * 3.6;
row.peak_tire_usage_pct = sim.tire.max_utilization_percent;
row.peak_transient_usage_pct = max(sim.lat_limit.transient.usage) * 100;
row.peak_steering_torque_usage_pct = max(sim.yaw.steering_torque_usage) * 100;
row.converged = true;
row.coupling_passes = 0;
row.pass_lap_times_s = [];
row.ld_time_percent = 0;
row.ld_windows = 0;
row.shortest_ld_window_s = [];
row.critical_fault_samples = 0;
if any(strcmp(task.kind, {'active', 'ideal'}))
    aa = sim.active_aero;
    row.converged = logical(aa.coupling_converged);
    row.coupling_passes = aa.coupling_passes;
    if isfield(aa, 'coupling_history') && ~isempty(aa.coupling_history)
        row.pass_lap_times_s = [aa.coupling_history.lap_time_s];
    end
    row.critical_fault_samples = sum(aa.latched_fault_bits ~= 0);
    ld = aa.base_mode(:) == "LD";
    dt = diff([sim.time(:); sim.lap_time]);
    row.ld_time_percent = 100 * sum(dt(ld)) / sim.lap_time;
    edges = diff([false; ld; false]);
    starts = find(edges == 1); stops = find(edges == -1);
    t = [sim.time(:); sim.lap_time];
    if ~isempty(starts)
        lengths = t(stops) - t(starts);
        row.ld_windows = numel(starts);
        row.shortest_ld_window_s = min(lengths);
    end
end
end

function a = merge(a, b)
% Recursive field overwrite: keep resolved defaults, apply the task's settings.
for f = fieldnames(b)'
    k = f{1};
    if isstruct(b.(k)) && isscalar(b.(k)) && isfield(a, k) && isstruct(a.(k)) && isscalar(a.(k))
        a.(k) = merge(a.(k), b.(k));
    else
        a.(k) = b.(k);
    end
end
end
