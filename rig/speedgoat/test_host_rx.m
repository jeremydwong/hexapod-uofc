function test_host_rx(cmd_file, state_file)
%TEST_HOST_RX Desktop test of host_rx -> cop_from_plates -> fsm_expt -> pack_state (no Simulink).
%   test_host_rx()                       builds its own v2 command packets from trials_example.csv
%                                        and runs v2 kite, home_xyz_mm and start_code=2/3 checks
%   test_host_rx(cmd_file, state_file)   replays command bytes (168 per packet, one packet per
%                                        10 ms, e.g. written by Python) and writes every state
%                                        packet's bytes to state_file, to check both byte layouts
%   Checks: rows load, bad on-axis & off-axis kite rows are rejected, bad home rejects all rows,
%   home change clears table & widens limits for lowered home [-30 -15], table_sum includes home,
%   start_code 2 passes through, start_code 3 holds DAC 1 gate in IDLE while keeping table editable,
%   every trial runs, the state packet is 360 bytes with the right
%   magic, and cop_from_plates tares, re-tares on CAL_TARE_SEQ and puts a one-plate load at centre.

here = fileparts(mfilename('fullpath'));
addpath(here);
P = expt_params();
cal = expt_cal();
check_cop(cal, P);
if nargin < 1
    check_v2_safety(P);
end
clear host_rx fsm_expt cop_from_plates sync_ttl     % reset persistent state
dt = P.dt;
CMD_BYTES = 168;                                    % 21 doubles (v2)

if nargin < 1
    [TT, n] = load_trials(fullfile(here, 'trials_example.csv'), P);
    cmds = make_commands(TT, n, [0 0 0], P, 90);    % 90 s of commands, Start from 1 s
else
    fid = fopen(cmd_file, 'r'); raw = fread(fid, Inf, '*uint8'); fclose(fid);
    cmds = reshape(raw, CMD_BYTES, []);
    n = [];
end

% The first packet carries row 1 as sway 400 mm: it must be rejected, then replaced by
% the good row 1 on the next round.
if nargin < 1
    bad = typecast(cmds(:, 1), 'double');
    bad(8) = 2; bad(9) = 400;
    cmds(:, 1) = typecast(bad, 'uint8');
end

n_steps = size(cmds, 2) * 10;
out = zeros(360, n_steps, 'uint8');
log = zeros(n_steps, 8);                  % t state trial n_loaded n_rejected start sync_gate sync_pulse
rejected_seen = false;
for i = 1:n_steps
    t = (i - 1) * dt;
    if mod(i - 1, 10) == 0
        data = cmds(:, (i - 1) / 10 + 1); len = CMD_BYTES;
    else
        data = zeros(CMD_BYTES, 1, 'uint8'); len = 0;
    end
    [start, host_ok, TTt, n_trials, n_loaded, table_sum, cmd_seq, n_rejected, hold_gate] = host_rx(t, data, len, P);
    rejected_seen = rejected_seen || n_rejected > 0;
    volts = [zeros(12, 1); 0.9; 0.9; 1.3; 0.0];
    [~, ~, volts_z] = cop_from_plates(volts, cal.C1, cal.C2, cal.origin_mm, cal.dz_mm, 0, P);   % unloaded: no CoP,
    cop_xy = [0 20]; fz = 700;             % use a synthetic, steady participant instead
    [sp, state, trial, t_state, stable_s, cop_sd, center, events, radius, sd_thr, stable_need] = ...
        fsm_expt(t, start, host_ok, cop_xy, fz, TTt, n_trials, cal.min_fz_N, cal.noise_floor_N, P);
    [sync_gate_v, sync_pulse_v] = sync_ttl(state, events, hold_gate, P);
    out(:, i) = pack_state(t, state, trial, sp, cop_xy, cop_sd, stable_s, fz, events, t_state, center, ...
        radius, sd_thr, stable_need, n_trials, n_loaded, table_sum, host_ok, cmd_seq, n_rejected, ...
        volts_z, volts, sync_gate_v, sync_pulse_v, P);
    log(i, :) = [t state trial n_loaded n_rejected start sync_gate_v sync_pulse_v];
end

v = typecast(out(:, end), 'double');
fprintf('Final: state %d, trial %d, table %d/%d, rejected %d, table_sum %.10g, host_ok %d\n', ...
    v(5), v(6), v(23), v(22), v(27), v(24), v(25));
assert(numel(v) == 45 && v(1) == P.magic && v(2) == P.version, 'bad state packet');
assert(abs(v(40) - 0.9) < 1e-9 && abs(v(42) - 1.3) < 1e-9, 'raw aux ai13..ai16 not preserved');
if nargin < 1
    assert(rejected_seen, 'the bad row was not rejected');
    assert(v(5) == 5, 'trial list did not finish (state %d)', v(5));
    for k = 1:n
        seen = unique(log(log(:, 3) == k, 2));
        assert(all(ismember([2 3 4], seen)), 'trial %d skipped a state', k);
    end
    % Verify hardware TTL sync outputs: gate high during active states, 0 V on IDLE/DONE;
    % onset pulse emits exactly n pulses of width P.ttl_pulse_s.
    gate = log(:, 7);
    pulse = log(:, 8);
    assert(gate(1) == 0 && gate(end) == 0, 'sync_gate_v must be 0 V in IDLE and DONE');
    assert(max(gate) == P.ttl_high_V, 'sync_gate_v never reached ttl_high_V');
    rising = find(diff([0; pulse > 0]) == 1);
    assert(numel(rising) == n, 'expected %d onset TTL pulses, got %d', n, numel(rising));
    expected_samples = round(P.ttl_pulse_s / P.dt);
    assert(sum(pulse == P.ttl_high_V) == n * expected_samples, 'unexpected total TTL pulse samples');
    disp('host_rx + sync_ttl chain OK: bad row rejected, table loaded, all trials & TTL pulses OK.');
else
    fid = fopen(state_file, 'w'); fwrite(fid, out(:), 'uint8'); fclose(fid);
    fprintf('Wrote %d state packets to %s\n', n_steps, state_file);
end
end

function pkt = pack_cmd(seq, start_c, n, r, row, home, P)
v = [P.cmd_magic; P.cmd_version; seq; start_c; n; r; row(:); home(:)];
pkt = typecast(double(v), 'uint8');
end

function cmds = make_commands(TT, n, home, P, seconds)
% 100 Hz v2 command packets: rows round robin until Start at 1 s, then Start = 1.
m = round(seconds * 100);
cmds = zeros(168, m, 'uint8');
for i = 1:m
    start = double(i > 100);
    r = mod(i - 1, n) + 1;
    row = TT(r, :);
    if start, r = 0; row = zeros(1, 12); end
    cmds(:, i) = pack_cmd(i, start, n, r, row, home, P);
end
end

function check_v2_safety(P)
% Check v2 kite rejection, home_ok, home-change reset, widened low-home limits, table_sum & start=2.
clear host_rx
good_row = [1.0, 1, 100, 200, 1.0, 20, 5, 5.0, 1, 0, 0, 0];
% 1. Off-axis corner (start [200, 0] + surge 200 -> [200, 200]) must be rejected by kite
kite_bad = [1.0, 1, 200, 200, 1.0, 20, 5, 5.0, 1, 200, 0, 0];
[~, ~, ~, ~, nl, ~, ~, nr] = host_rx(0.01, pack_cmd(1, 0, 1, 1, kite_bad, [0 0 0], P), 168, P);
assert(nl == 0 && nr == 1, 'off-axis kite violation [200, 200] was not rejected');

% 2. Bad home heave (-40 mm) must reject even a gentle row
[~, ~, ~, ~, nl, ~, ~, nr] = host_rx(0.02, pack_cmd(2, 0, 1, 1, good_row, [0 0 -40], P), 168, P);
assert(nl == 0 && nr == 1, 'home heave -40 mm must reject row');

% 3. Load valid row at home [0 0 0], then change home to [0 0 -20] -> table clears and accepts +265 mm surge
[~, ~, ~, ~, nl, tsum0] = host_rx(0.03, pack_cmd(3, 0, 1, 1, good_row, [0 0 0], P), 168, P);
assert(nl == 1, 'good_row at home [0 0 0] should load');
% Change home without sending row -> clears table
[~, ~, ~, ~, nl_clr] = host_rx(0.04, pack_cmd(4, 0, 1, 0, zeros(1, 12), [0 0 -20], P), 168, P);
assert(nl_clr == 0, 'changing home must clear previously loaded rows');
wide_row = [1.0, 1, 265, 200, 1.0, 20, 5, 5.0, 0, 0, 0, 0];
[~, ~, ~, ~, nl_w, tsum_w] = host_rx(0.05, pack_cmd(5, 0, 1, 1, wide_row, [0 0 -20], P), 168, P);
assert(nl_w == 1, 'surge +265 mm should be accepted at home heave -20 mm');
expected_sum = 0 + 0 + 3 * (-20) + sum(wide_row .* (12 * 1 + (1:12)));
assert(abs(tsum_w - expected_sum) < 1e-9 && tsum_w ~= tsum0, 'table_sum must include home');

% 4. start_code = 2 passes through when table is complete & host_ok, with hold_gate = 1
[st2, ok2, ~, ~, ~, ~, ~, ~, hg2] = host_rx(0.06, pack_cmd(6, 2, 1, 0, zeros(1, 12), [0 0 -20], P), 168, P);
assert(ok2 == 1 && st2 == 2 && hg2 == 1, 'start_code = 2 must pass through host_rx with hold_gate = 1');

% 5. start_code = 3 (PAUSED-HOLD): start == 0, table IS editable, hold_gate == 1 -> sync_ttl holds +5 V in IDLE,
%    but drops to 0 V in DONE/FAULT, on start_code = 0 (Stop), or on host timeout (~host_ok).
clear sync_ttl
next_row = [1.0, 2, -120, 200, 1.0, 20, 5, 5.0, 0, 0, 0, 0];
[st3, ok3, ~, ~, nl3, tsum3, ~, ~, hg3] = host_rx(0.07, pack_cmd(7, 3, 1, 1, next_row, [0 0 -20], P), 168, P);
assert(ok3 == 1 && st3 == 0 && hg3 == 1 && nl3 == 1, 'start_code = 3 must emit start=0, hold_gate=1, and edit table');
expected_next = 0 + 0 + 3 * (-20) + sum(next_row .* (12 * 1 + (1:12)));
assert(abs(tsum3 - expected_next) < 1e-9, 'table_sum must update while start_code = 3');
[g_idle, ~] = sync_ttl(0, 0, hg3, P);
assert(g_idle == P.ttl_high_V, 'sync_ttl must hold +5 V in IDLE when hold_gate == 1');
[g_done, ~] = sync_ttl(5, 0, hg3, P);
assert(g_done == 0, 'sync_ttl must drop to 0 V in DONE even if hold_gate == 1');
[g_fault, ~] = sync_ttl(9, 0, hg3, P);
assert(g_fault == 0, 'sync_ttl must drop to 0 V in FAULT even if hold_gate == 1');

% Host timeout drops hold_gate -> 0 V in IDLE
[~, ok_to, ~, ~, ~, ~, ~, ~, hg_to] = host_rx(0.07 + P.host_timeout_s + 0.1, zeros(168, 1, 'uint8'), 0, P);
assert(ok_to == 0 && hg_to == 0, 'host timeout must clear hold_gate');
[g_to, ~] = sync_ttl(0, 0, hg_to, P);
assert(g_to == 0, 'sync_ttl must drop to 0 V on host timeout');

% Explicit Stop (start_code = 0) drops hold_gate (1 -> 0) -> 0 V in IDLE
[~, ok_re, ~, ~, ~, ~, ~, ~, hg_re] = host_rx(1.0, pack_cmd(8, 3, 1, 0, zeros(1, 12), [0 0 -20], P), 168, P);
assert(ok_re == 1 && hg_re == 1, 're-asserting start_code = 3 must restore hold_gate = 1');
[st0, ok0, ~, ~, ~, ~, ~, ~, hg0] = host_rx(1.01, pack_cmd(9, 0, 1, 0, zeros(1, 12), [0 0 -20], P), 168, P);
assert(ok0 == 1 && st0 == 0 && hg0 == 0, 'start_code = 0 must clear hold_gate');
[g_stop, ~] = sync_ttl(0, 0, hg0, P);
assert(g_stop == 0, 'sync_ttl must drop to 0 V on start_code = 0');
clear host_rx sync_ttl
disp('host_rx v2 safety checks OK: kite, bad home, home-change reset, low-home limits, table_sum, start=2/3 + hold_gate.');
end

function check_cop(cal, P)
% Tare over P.tare_s, a pure Fz on each plate lands on its centre, a tare_seq change re-zeroes.
clear cop_from_plates
cop = @(v, seq) cop_from_plates(v, cal.C1, cal.C2, cal.origin_mm, cal.dz_mm, seq, P);
n_tare = round(P.tare_s / P.dt);
offset = 0.01 * (1:12)';
for i = 1:n_tare
    cop(offset, 0);
end
[~, fz, vz] = cop(offset, 0);
assert(fz == 0 && max(abs(vz)) < 1e-12, 'tare did not zero the inputs');
for k = 1:2
    v = offset;
    v(P.plate_channels(k, 3)) = v(P.plate_channels(k, 3)) + 1;   % +1 V on plate k's Fz only
    [xy, fz] = cop(v, 0);
    assert(abs(fz - cal.C1(3, 3) * (k == 1) - cal.C2(3, 3) * (k == 2)) < 1e-9, 'plate %d Fz scale', k);
    assert(max(abs(xy - cal.origin_mm(k, :))) < 1e-9, 'plate %d CoP %s not at its centre', k, mat2str(xy));
end
shifted = offset + 0.5;                    % new empty-plate offsets, then re-tare
for i = 1:n_tare
    [~, fz] = cop(shifted, 1);
    assert(fz == 0, 'outputs must read zero while re-taring');
end
[~, fz, vz] = cop(shifted, 1);
assert(fz == 0 && max(abs(vz)) < 1e-12, 're-tare did not zero the new offsets');
clear cop_from_plates
fprintf('cop_from_plates OK: tare, per-plate Fz %g/%g N per V at centres %s mm, re-tare.\n', ...
    cal.C1(3, 3), cal.C2(3, 3), mat2str(cal.origin_mm));
end
