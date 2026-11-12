function drs_queue_worker(study_root, worker)
%DRS_QUEUE_WORKER One parallel worker for scripts/drs_study.py.
% Pulls tasks from <study_root>/queue/pending until it is empty. A task is claimed by renaming its file
% into queue/claimed (rename is atomic, so two workers never run the same task). Each task scores one
% candidate on one course with the workbench's own W_StudyCandidate, against the locked-HD / no-hardware
% references that W_StudyPrepare saved in study-prepared.mat.
maxNumCompThreads(1);  % one core per worker; parallelism comes from running several workers
S = load(fullfile(study_root, 'study-prepared.mat'), 'prepared');
prepared = S.prepared;
spec = jsondecode(fileread(fullfile(study_root, 'study-spec.json')));  % re-read: refinement rounds append candidates
pending = fullfile(study_root, 'queue', 'pending');
claimed = fullfile(study_root, 'queue', 'claimed');
done = fullfile(study_root, 'tasks');
while true
    files = dir(fullfile(pending, 'task-*.json'));
    if isempty(files), break; end
    mine = '';
    for f = files'
        dst = fullfile(claimed, sprintf('%s.w%d', f.name, worker));
        if movefile(fullfile(pending, f.name), dst), mine = dst; break; end
    end
    if isempty(mine), continue; end  % every listed task was taken meanwhile; list again
    task = jsondecode(fileread(mine));
    p = prepared{task.track_index};
    c = spec.candidates(task.candidate_index);
    fprintf('TASK_START %d %s %s\n', task.id, p.track_name, c.id);
    t0 = tic;
    try
        row = W_StudyCandidate(c, task.candidate_index, p.vehicle, p.track, p.solver, ...
            p.reference, p.static_lap_time, p.track_dir, p.track_name);
    catch e
        row = struct('candidate_id', c.id, 'name', c.name, 'track', p.track_name, 'error', e.message);
    end
    row.task_id = task.id;
    row.worker = worker;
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
