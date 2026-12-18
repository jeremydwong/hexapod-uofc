function [TT, n] = load_trials(csv_path, P)
%LOAD_TRIALS Read a trial table CSV into the 500 x 12 matrix that fsm_expt takes.
%   [TT, n] = load_trials('trials_example.csv', expt_params())
%   For desktop tests (test_fsm_expt.m). On the Speedgoat the host sends the table
%   (hexapod-expt-run), and host_rx.m applies the same checks.
%   Columns (header names must match; order does not matter):
%     random_s                   wait at hold pose before the perturbation starts (s)
%     axis                       1 = surge (+ front), 2 = sway (+ right)
%     distance_mm                signed perturbation step from the trial's start pose (mm)
%     peak_speed_mm_s            peak speed of the smoothstep move (mm/s)
%     thresh_seconds_cop_stable  CoP must stay stable this long (s)
%     cop_radius_mm              "near centre": |CoP - centre| below this (mm)
%     cop_sd_mm                  "low variability": CoP running SD below this (mm)
%     max_wait_s                 optional: end WAIT_COP anyway after this long (s); 0 = never
%     return_mode                optional: 0 = return_always (default), 1 = return_stationkeep
%     start_sway_mm              optional: trial start sway relative to home (mm); 0 if omitted
%     start_surge_mm             optional: trial start surge relative to home (mm); 0 if omitted
%     min_pre_s                  optional: minimum PRE_COP dwell before Beep 1 (s); 0 if omitted

N_MAX = 500;
NC = 12;
tbl = readtable(csv_path);
req_cols = {'random_s', 'axis', 'distance_mm', 'peak_speed_mm_s', ...
            'thresh_seconds_cop_stable', 'cop_radius_mm', 'cop_sd_mm'};
opt_cols = {'max_wait_s', 'return_mode', 'start_sway_mm', 'start_surge_mm', 'min_pre_s'};
cols = [req_cols, opt_cols];
for j = 1:numel(opt_cols)
    if ~ismember(opt_cols{j}, tbl.Properties.VariableNames)
        tbl.(opt_cols{j}) = zeros(height(tbl), 1);
    end
end
missing = setdiff(req_cols, tbl.Properties.VariableNames);
assert(isempty(missing), 'Trial table %s is missing columns: %s', csv_path, strjoin(missing, ', '));
n = height(tbl);
assert(n >= 1 && n <= N_MAX, 'Trial table needs 1..%d rows, has %d', N_MAX, n);
TT = zeros(N_MAX, NC);
for j = 1:NC
    TT(1:n, j) = tbl.(cols{j});
end
for k = 1:n
    ax = TT(k, 2);
    assert(ax == 1 || ax == 2, 'Trial %d: axis must be 1 (surge) or 2 (sway)', k);
    lim = P.limits_mm(ax, :);
    assert(TT(k, 3) >= lim(1) && TT(k, 3) <= lim(2), ...
        'Trial %d: %g mm on axis %d is outside the safe range [%g, %g]', k, TT(k, 3), ax, lim(1), lim(2));
    assert(TT(k, 4) > 0 && TT(k, 4) <= P.max_peak_speed_mm_s, 'Trial %d: bad peak_speed_mm_s', k);
    assert(TT(k, 1) >= 0 && TT(k, 5) > 0 && TT(k, 8) >= 0, 'Trial %d: bad times', k);
    assert(TT(k, 9) == 0 || TT(k, 9) == 1, 'Trial %d: return_mode must be 0 or 1', k);
    assert(TT(k, 12) >= 0 && TT(k, 12) <= P.max_min_pre_s, 'Trial %d: bad min_pre_s', k);
    q = TT(k, 10:11);
    e = q;
    i = 3 - ax;
    e(i) = e(i) + TT(k, 3);
    assert(in_kite(q, P.limits_mm) && in_kite(e, P.limits_mm), ...
        'Trial %d: start [%.1f %.1f] or end [%.1f %.1f] outside safe kite', k, q(1), q(2), e(1), e(2));
end
end

function ok = in_kite(p, L)
ls = abs(L(2, 1 + double(p(1) >= 0)));
lu = abs(L(1, 1 + double(p(2) >= 0)));
ok = abs(p(1)) / ls + abs(p(2)) / lu <= 1 + 1e-9;
end
