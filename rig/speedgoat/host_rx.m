function [start, host_ok, TT, n_trials, n_loaded, table_sum, cmd_seq, n_rejected, hold_gate] = host_rx(t, data, len, P)
%HOST_RX Decode host commands: heartbeat, Start, home and the trial table (MATLAB Function block, 1 kHz).
%
% Inputs
%   t      experiment time (s)
%   data   uint8 bytes from the UDP Receive block (width >= 168)
%   len    bytes received this step (0 when nothing arrived)
%   P      expt_params struct (block Parameter)
%
% Command packet v2: 21 little-endian doubles (168 bytes), sent by the host at ~100 Hz.
% Layout, shared with rig/uofc_hexa/expt/command.py:
%   1 magic ('HOST')  2 version (2)  3 seq (heartbeat)
%   4 start: 0 stop (table editable, hold_gate = 0), 1 run (table frozen),
%            2 pause-finishing (finish current trial, glide home and idle; hold_gate = 1),
%            3 paused-hold (start = 0 to FSM, table editable for next block/resume slice, hold_gate = 1)
%   5 n_trials  6 row (1-based, 0 = none)
%   7-18 that row: 1 random_s 2 axis 3 distance_mm 4 peak_speed_mm_s 5 thresh_seconds_cop_stable
%                  6 cop_radius_mm 7 cop_sd_mm 8 max_wait_s 9 return_mode (0 return, 1 stationkeep)
%                  10 start_sway_mm 11 start_surge_mm (start pose, relative to home) 12 min_pre_s
%   19-21 home_sway home_surge home_heave (mm): the protocol's home_xyz_mm
%
% The host cycles through the rows while start is 0 or 3 (paused-hold); the table and home only
% change while not actively running (raw_code 0 or 3), so they are frozen for the whole run.
% Every row is checked in the absolute frame (home + row): its start pose and target must lie
% inside the convex kite through the single-axis limits (P.limits_mm, or P.limits_low_mm for a
% lowered home), so every straight move between them, and back home, stays inside too. A bad row
% is not stored and counts in n_rejected; a bad home rejects every row. A home change clears the
% table (the host re-sends it). The host compares table_sum with its own copy before sending
% start = 1: home(1) + 2 home(2) + 3 home(3) + sum of TT(k,j) * (12k + j).
% The setpoint stays relative to home (fsm_expt.m): home is used only for these checks.
%
% Outputs
%   start     0 stop/paused-hold, 1 run, 2 finish trial; non-zero only when the table is complete and the host alive
%   host_ok   1 while the heartbeat (seq) has changed within P.host_timeout_s
%   TT        N_MAX x 12 trial table, columns as above
%   n_trials, n_loaded, table_sum, cmd_seq, n_rejected   echoed to the host in the state packet
%   hold_gate 1 when host_ok && raw start_code is 2 or 3 (keeps sync_ttl DAC 1 gate +5 V in IDLE across Pause)

N_MAX = 500;    % fixed sizes for code generation
CMD_N = 21;
NC = 12;

persistent tbl have bad n last_seq t_seen start_l start_c hold_l home
if isempty(tbl)
    tbl = zeros(N_MAX, NC); have = false(N_MAX, 1); bad = false(N_MAX, 1);
    n = 0; last_seq = -1; t_seen = -1e9; start_l = false; start_c = 1; hold_l = false; home = zeros(1, 3);
end

if len == 8 * CMD_N && numel(data) >= 8 * CMD_N
    v = typecast(uint8(data(1:8 * CMD_N)), 'double');
    if v(1) == P.cmd_magic && v(2) == P.cmd_version
        if v(3) ~= last_seq
            last_seq = v(3);
            t_seen = t;
        end
        rc = round(v(4));
        if ~isfinite(v(4)) || rc == 0
            raw_code = 0;
        elseif rc == 2
            raw_code = 2;
        elseif rc == 3
            raw_code = 3;
        else
            raw_code = 1;
        end
        start_l = (raw_code == 1) || (raw_code == 2);
        start_c = 1 + double(raw_code == 2);
        hold_l = (raw_code == 2) || (raw_code == 3);
        if ~start_l
            hh = reshape(v(19:21), 1, 3);
            if any(hh ~= home)
                home = hh;
                tbl(:) = 0;
                have(:) = false;
                bad(:) = false;
            end
            nn = round(v(5));
            if nn ~= n && nn >= 0 && nn <= N_MAX
                n = nn;
                tbl(:) = 0;
                have(:) = false;
                bad(:) = false;
            end
            r = round(v(6));
            if r >= 1 && r <= n
                row = reshape(v(7:18), 1, NC);
                if row_ok(row, home, P)
                    tbl(r, :) = row;
                    have(r) = true;
                    bad(r) = false;
                else
                    tbl(r, :) = 0;
                    have(r) = false;
                    bad(r) = true;
                end
            end
        end
    end
end

host_ok = double(t - t_seen < P.host_timeout_s);
n_loaded = 0; n_rejected = 0;
table_sum = home(1) + 2 * home(2) + 3 * home(3);
for k = 1:n
    n_loaded = n_loaded + double(have(k));
    n_rejected = n_rejected + double(bad(k));
    for j = 1:NC
        table_sum = table_sum + tbl(k, j) * (NC * k + j);
    end
end
loaded = n >= 1 && n_loaded == n;
start = double(start_l && loaded && host_ok) * start_c;
hold_gate = double(hold_l && (host_ok ~= 0));
TT = tbl;
n_trials = n;
cmd_seq = last_seq;
end

function ok = row_ok(row, home, P)
% 1 random_s 2 axis 3 distance_mm 4 peak_speed_mm_s 5 thresh_s 6 cop_radius_mm 7 cop_sd_mm 8 max_wait_s
% 9 return_mode 10 start_sway_mm 11 start_surge_mm 12 min_pre_s
ok = all(isfinite(row)) && (row(2) == 1 || row(2) == 2) && home_ok(home, P);
L = limits_for_home(home(3), P);
if ok
    lim = L(row(2), :);
    ok = row(3) >= lim(1) && row(3) <= lim(2) ...
        && row(4) > 0 && row(4) <= P.max_peak_speed_mm_s ...
        && row(1) >= 0 && row(5) > 0 && row(6) > 0 && row(7) > 0 && row(8) >= 0 ...
        && (row(9) == 0 || row(9) == 1) && row(12) >= 0 && row(12) <= P.max_min_pre_s;
end
if ok
    q = home(1:2) + row(10:11);     % start pose, absolute [sway surge]
    e = q;
    i = 3 - row(2);                 % axis 1 surge -> index 2, axis 2 sway -> index 1
    e(i) = e(i) + row(3);           % target, absolute
    ok = in_kite(q, L) && in_kite(e, L);
end
end

function ok = in_kite(p, L)
% Convex kite through the half-axis limits L (rows: surge, sway). Endpoints inside => the straight move is.
ls = abs(L(2, 1 + double(p(1) >= 0)));
lu = abs(L(1, 1 + double(p(2) >= 0)));
ok = abs(p(1)) / ls + abs(p(2)) / lu <= 1 + 1e-9;
end

function ok = home_ok(h, P)
ok = all(isfinite(h)) && h(3) >= P.home_heave_mm(1) && h(3) <= P.home_heave_mm(2) ...
    && max(abs(h(1:2))) <= P.home_xy_max_mm;
if ok
    ok = in_kite(h(1:2), limits_for_home(h(3), P));
end
end

function L = limits_for_home(z, P)
% Single-axis limits for this home heave: the envelope widens a little for a lowered home.
L = P.limits_mm;
if z >= P.low_home_heave_mm(1) && z <= P.low_home_heave_mm(2)
    L = P.limits_low_mm;
end
end
