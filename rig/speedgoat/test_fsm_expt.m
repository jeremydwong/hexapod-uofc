%TEST_FSM_EXPT Run fsm_expt.m in plain MATLAB (no Simulink, no Speedgoat) on synthetic CoP.
%   Same synthetic participant as the Python emulator (rig/uofc_hexa/expt/emulator.py):
%   quiet-stance sway plus a CoP shift against the platform move that recovers over 1.5 s.
%   Checks:
%     1. Legacy return_always (trials_example.csv): every trial visits PRE_COP, HOMED,
%        MOVETGT, WAIT_COP and RETURN and ends in DONE at sp = [0 0 0].
%     2. Stationkeep (trials_stationkeep.csv): chained trials skip RETURN, min_pre_s dwell
%        is respected, last trial returns home to DONE with sp = [0 0 0].
%     3. Stop (start = 0) in HOMED at a non-zero offset glides home via RETURN to IDLE
%        without advancing the trial counter.
%     4. Pause (start = 2) in WAIT_COP lets CoP recover fully before gliding home to IDLE.
%     5. Resumed table with non-zero row-1 start pose glides there via RETURN (no onset
%        event bit 1) before PRE_COP -> HOMED -> MOVETGT.

here = fileparts(mfilename('fullpath'));
addpath(here);
P = expt_params();
cal = expt_cal();

% --- 1. Legacy return_always ---
[TT, n_trials] = load_trials(fullfile(here, 'trials_example.csv'), P);
log = run_synth(TT, n_trials, P, cal, 120);
states = log(:, 2);
fprintf('Legacy finished at t = %.1f s in state %d (5 = DONE) after %d trials\n', log(end, 1), states(end), log(end, 3));
assert(states(end) == 5, 'legacy trial list did not finish');
assert(max(abs(log(end, 4:5))) < 1e-9, 'legacy DONE must end at sp = 0');
for k = 1:n_trials
    seen = unique(states(log(:, 3) == k));
    assert(all(ismember([6 1 2 3 4], seen)), 'trial %d skipped a state', k);
end
disp('1. Legacy return_always OK: all trials visited PRE_COP, HOMED, MOVETGT, WAIT_COP and RETURN.');

% --- 2. Stationkeep (trials_stationkeep.csv) ---
[TTs, ns] = load_trials(fullfile(here, 'trials_stationkeep.csv'), P);
logs = run_synth(TTs, ns, P, cal, 120);
st_s = logs(:, 2);
ev_s = logs(:, 10);
fprintf('Stationkeep finished at t = %.1f s in state %d (5 = DONE) after %d trials\n', logs(end, 1), st_s(end), logs(end, 3));
assert(st_s(end) == 5, 'stationkeep trial list did not finish');
assert(max(abs(logs(end, 4:5))) < 1e-9, 'stationkeep DONE must end at sp = 0');
for k = 1:(ns - 1)
    seen = unique(st_s(logs(:, 3) == k));
    assert(all(ismember([6 1 2 3], seen)), 'stationkeep trial %d missing state', k);
    assert(~ismember(4, seen), 'stationkeep trial %d should skip S_RETURN', k);
end
seen_last = unique(st_s(logs(:, 3) == ns));
assert(all(ismember([6 1 2 3 4], seen_last)), 'stationkeep last trial must return home via S_RETURN');
% Verify trial 2 respected min_pre_s = 0.5 s in PRE_COP
t2_pre = logs(logs(:, 3) == 2 & st_s == 6, 1);
assert(~isempty(t2_pre) && (t2_pre(end) - t2_pre(1)) >= 0.49, 'trial 2 did not wait min_pre_s = 0.5 s');
assert(sum(bitand(round(ev_s), 8) > 0) == ns, 'expected %d trial-done events (bit 8)', ns);
disp('2. Stationkeep OK: chained trials skipped S_RETURN, min_pre_s respected, final trial returned home.');

% --- 3. Stop in HOMED at offset glides home without counting trial ---
clear fsm_expt
dt = P.dt;
stopped = false; saw_ret = false;
for i = 1:30000
    t = (i - 1) * dt;
    s_cmd = double(t >= 2.0 && ~stopped);
    [sp, st, tr] = fsm_expt(t, s_cmd, 1, [0 0], 700, TTs, ns, cal.min_fz_N, cal.noise_floor_N, P);
    if tr == 2 && st == 1 && ~stopped    % HOMED on trial 2 at offset (0, 60)
        assert(abs(sp(2) - 60) < 1e-6, 'expected offset surge 60 mm in trial 2 HOMED');
        stopped = true;
    end
    if stopped && st == 4, saw_ret = true; end
    if stopped && st == 0
        assert(saw_ret, 'abort from offset must glide home via S_RETURN');
        assert(max(abs(sp)) < 1e-9, 'IDLE after abort must be at sp = 0');
        assert(tr == 2, 'aborted trial in HOMED must not increment trial counter');
        break;
    end
end
assert(stopped && saw_ret, 'abort-from-offset check did not complete');
disp('3. Stop in HOMED at offset OK: glided home via S_RETURN to IDLE, trial unchanged.');

% --- 4. Pause (start = 2) in WAIT_COP lets recovery finish, then glides home ---
clear fsm_expt
paused = false; t_pause = 0; t_ret = 0; saw_idle = false;
for i = 1:30000
    t = (i - 1) * dt;
    if t < 2.0, s_cmd = 0;
    elseif ~paused, s_cmd = 1;
    else, s_cmd = 2;
    end
    % Keep participant off-centre for 0.8 s after pause, then centre so recovery completes naturally
    cop = [0 0];
    if paused && (t - t_pause) < 0.8, cop = [60 0]; end
    [sp, st, tr] = fsm_expt(t, s_cmd, 1, cop, 700, TTs, ns, cal.min_fz_N, cal.noise_floor_N, P);
    if tr == 1 && st == 3 && ~paused
        paused = true;
        t_pause = t;
    end
    if paused && st == 4 && t_ret == 0
        t_ret = t;
    end
    if paused && t_ret > 0 && st == 0
        assert(max(abs(sp)) < 1e-9, 'IDLE after Pause must be at sp = 0');
        saw_idle = true;
        break;
    end
end
assert(saw_idle && (t_ret - t_pause) >= 1.5, 'start=2 must wait for full WAIT_COP recovery before returning');
disp('4. Pause (start = 2) in WAIT_COP OK: recovery finished cleanly, then glided home to IDLE.');

% --- 5. Resume with non-zero row-1 start pose glides there first (no onset bit 1) ---
clear fsm_expt
TT_res = zeros(500, 12);
TT_res(1, :) = TTs(3, :);      % starts at (50, 60), step surge -100
TT_res(1, 9) = 0;
saw_glide = false; saw_pre = false;
for i = 1:20000
    t = (i - 1) * dt;
    [sp, st, ~, ~, ~, ~, ~, ev] = fsm_expt(t, double(t >= 2.0), 1, [0 0], 700, TT_res, 1, cal.min_fz_N, cal.noise_floor_N, P);
    if st == 4 && ~saw_pre
        saw_glide = true;
        assert(bitand(round(ev), 1) == 0, 'initial glide must NOT emit onset event bit 1');
    end
    if st == 6
        saw_pre = true;
        assert(abs(sp(1) - 50) < 1e-6 && abs(sp(2) - 60) < 1e-6, 'PRE_COP must hold at resumed start pose [50 60]');
        break;
    end
end
assert(saw_glide && saw_pre, 'non-zero row-1 start must glide to offset before PRE_COP');
disp('5. Resume non-zero row-1 glide OK: glided to [50 60] without onset bit 1, then PRE_COP.');

% Plot the legacy run when running interactively
if usejava('desktop')
    figure('Name', 'fsm_expt test');
    subplot(3, 1, 1); stairs(log(:, 1), states); ylabel('state'); grid on;
    yticks([0 1 2 3 4 5 6 9]); yticklabels({'IDLE', 'HOMED', 'MOVETGT', 'WAIT\_COP', 'RETURN', 'DONE', 'PRE\_COP', 'FAULT'});
    subplot(3, 1, 2); plot(log(:, 1), log(:, 4:5)); ylabel('setpoint (mm)'); legend('sway', 'surge'); grid on;
    subplot(3, 1, 3); plot(log(:, 1), log(:, 8), log(:, 1), log(:, 9)); ylabel('CoP SD (mm) / stable (s)');
    legend('CoP SD', 'stable time'); xlabel('time (s)'); grid on;
end

function log = run_synth(TT, n_trials, P, cal, t_end)
clear fsm_expt
dt = P.dt;
n = round(t_end / dt);
rng(0);
stance = [0 20]; sway = [0 0]; settled = [0 0];
tau_sway = 0.8; sway_sd = 2; gain = 0.3; recover_s = 1.5;
sp = zeros(1, 3);
log = zeros(n, 10);  % t state trial sp_sway sp_surge cop_x cop_y cop_sd stable_s events
for i = 1:n
    t = (i - 1) * dt;
    sway = sway - sway * dt / tau_sway + sway_sd * sqrt(2 * dt / tau_sway) * randn(1, 2);
    settled = settled + (sp(1:2) - settled) * dt / recover_s;
    cop = stance + sway - gain * (sp(1:2) - settled);
    [sp, state, trial, ~, stable_s, cop_sd, ~, events] = ...
        fsm_expt(t, double(t >= 2), 1, cop, 700, TT, n_trials, cal.min_fz_N, cal.noise_floor_N, P);
    log(i, :) = [t state trial sp(1) sp(2) cop cop_sd stable_s events];
    if state == 5, log = log(1:i, :); break; end
end
end
