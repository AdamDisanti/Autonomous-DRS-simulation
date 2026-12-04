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
    if isfield(task, 'window_metrics') && task.window_metrics
        row.openings = opening_metrics(sim, aa, task.config);
    end
end
end

function W = opening_metrics(sim, aa, w)
% One entry per DRS opening (switching study): when it was commanded, reached LD, was told to close and was
% back at HD; how long it held full LD; and the worst conditions while the flaps were not at HD.
% Station resolution (the lap trace), so times are within one station (~50 ms) of the controller's.
t = sim.time(:); n = numel(t);
st = string(aa.state(:)); tgt = string(aa.transition_target(:)); bm = string(aa.base_mode(:));
opening = st == "TRANSITION" & tgt == "AUTO_LD";
closing = st == "TRANSITION" & tgt == "AUTO_HD";
ay = abs(sim.ay(:)) / 9.81; ax = sim.ax(:) / 9.81; bps = sim.bps(:);
brake = min(100 * abs(bps) / max(max(abs(bps)), eps), 100);  % same as the workbench controller
th = w.thresholds;
% Balance risk: rear-axle downforce relative to HD, from the profile's CL multiplier and balance shift.
% "Rear-light" = more than 25 % of the HD rear downforce gone; "cornering" = above 0.8 g lateral.
f_hd = w.aero.modes.HD.front_fraction;
rear = aa.cl_multiplier(:) .* (1 - (f_hd + aa.front_balance_shift(:))) / (1 - f_hd);
light = rear < 0.75;
W = struct('open_cmd_s', {}, 'ld_reached_s', {}, 'close_cmd_s', {}, 'hd_reached_s', {}, 'hold_s', {}, ...
    'aborted', {}, 'max_ay_g', {}, 'max_brake_pct', {}, 'min_ax_g', {}, 'outside_hold_s', {}, 'speed_kmh', {}, ...
    'open_cmd_m', {}, 'min_rear_df_ratio', {}, 'max_ay_rear_light_g', {}, 'rear_light_cornering_s', {});
i = 1;
while i <= n
    if ~(opening(i) && (i == 1 || ~opening(i - 1)))
        i = i + 1; continue
    end
    o = i; j = i;
    while j <= n && opening(j), j = j + 1; end           % end of the opening travel
    reached = j <= n && bm(j) == "LD";
    k = j;
    while k <= n && bm(k) == "LD" && ~closing(k), k = k + 1; end  % held at LD until the close command
    c = min(k, n);
    m = c;
    while m <= n && bm(m) ~= "HD", m = m + 1; end         % back at HD
    m = min(m, n);
    span = o:m;
    dt = diff([t(span); t(min(m + 1, n))]);
    outside = ay(span) > th.ld_exit_abs_ay_g | brake(span) > th.ld_enter_max_brake_pct;
    W(end + 1) = struct('open_cmd_s', t(o), 'ld_reached_s', ifelse(reached, t(min(j, n)), NaN), ...
        'close_cmd_s', t(c), 'hd_reached_s', t(m), 'hold_s', ifelse(reached, t(c) - t(min(j, n)), 0), ...
        'aborted', ~reached, 'max_ay_g', max(ay(span)), 'max_brake_pct', max(brake(span)), ...
        'min_ax_g', min(ax(span)), 'outside_hold_s', sum(dt(outside)), 'speed_kmh', 3.6 * max(sim.v(span)), ...
        'open_cmd_m', sim.distance(o), 'min_rear_df_ratio', min(rear(span)), ...
        'max_ay_rear_light_g', max([0; ay(span(light(span)))]), ...
        'rear_light_cornering_s', sum(dt(light(span) & ay(span) > 0.8))); %#ok<AGROW>
    i = m + 1;
end
end

function v = ifelse(c, a, b)
if c, v = a; else, v = b; end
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
