function [sp, state, trial, t_state, stable_s, cop_sd, center, events, radius, sd_thr, stable_need] = ...
    fsm_expt(t, start, host_ok, cop_xy, fz_total, TT, n_trials, min_fz, noise_floor, P)
%FSM_EXPT Trial state machine for the perturbation experiment (MATLAB Function block, 1 kHz).
%
% Inputs
%   t         experiment time (s), from a Digital Clock at P.dt
%   start     run code from host_rx: 0 = stop, 1 = run, 2 = finish current trial, glide home and idle
%   host_ok   1 while the host heartbeat is alive (host_rx); 0 stops motion
%   cop_xy    [x y] combined CoP (mm), plate frame, from cop_from_plates
%   fz_total  total vertical force (N)
%   TT        trial table from host_rx (N_MAX x 12), one row per trial, columns:
%             1 random_s  2 axis (1 surge, 2 sway)  3 distance_mm (signed step from start pose)
%             4 peak_speed_mm_s  5 thresh_seconds_cop_stable  6 cop_radius_mm  7 cop_sd_mm
%             8 max_wait_s  9 return_mode (0 return_always, 1 return_stationkeep)
%             10 start_sway_mm  11 start_surge_mm (start pose relative to home)
%             12 min_pre_s (minimum PRE_COP dwell before Beep 1, feedback window)
%   n_trials  number of real rows in TT
%   min_fz    CoP gates need at least this total Fz (N); tunable CAL_MIN_FZ_N (expt_cal.m)
%   noise_floor  below this total Fz the plates are empty (N); tunable CAL_NOISE_FLOOR_N
%   P         expt_params struct (block Parameter)
%
% Outputs
%   sp        [sway surge heave] setpoint (mm) RELATIVE TO HOME; host relay sends home + sp
%   state     0 IDLE, 6 PRE_COP, 1 HOMED, 2 MOVETGT, 3 WAIT_COP, 4 RETURN, 5 DONE, 9 FAULT
%   trial     current trial (1-based)
%   t_state   time in the current state (s)
%   stable_s  how long the CoP has been continuously stable (s), in PRE_COP and WAIT_COP
%   cop_sd    running CoP standard deviation, sqrt(var_x + var_y) (mm)
%   center    CoP centre used for "near centre" (mm)
%   events    pulses, summed bits: 1 perturbation start, 2 arrived, 4 glide/return start,
%             8 trial done, 16 fault
%   radius, sd_thr, stable_need   this trial's thresholds (for the host display)
%
% Sequence per trial:
%   [optional S_RETURN glide (rkind=2) if current hold pose differs from [start_sway, start_surge]]
%   -> PRE_COP (at hold pose; wait until t_state >= min_pre_s AND CoP is continuously centred for
%     thresh_seconds_cop_stable; CoP part bypassed if unloaded or quiet-stance distance_mm == 0)
%   -> HOMED (at hold pose; host fires Beep 1 on entry; wait purely random_s with NO CoP gate
%     so anticipatory postural adjustments after Beep 1 are unconstrained)
%   -> MOVETGT (open-loop smoothstep by distance_mm along axis at peak_speed_mm_s)
%   -> WAIT_COP (at target; wait until CoP is continuously centred for thresh_seconds_cop_stable,
%     or max_wait_s if > 0; start == 0 cuts short; start == 2 lets recovery finish before returning)
%   -> if return_mode == 1 (stationkeep) && start == 1 && trial < n_trials:
%        emit trial done (events += 8), advance to next trial at current pose (keeping earned
%        stable_s credit if stability passed, resetting to 0 on timeout), skipping S_RETURN
%      else:
%        RETURN (smoothstep back to [0 0 0] at P.return_speed_mm_s) -> next trial, IDLE, or DONE.
%
% Stopping / Pausing:
%   start = 0 (Stop) aborts PRE_COP/HOMED (gliding home first if off home) and cuts WAIT_COP short.
%   start = 2 (Pause) aborts PRE_COP/HOMED (gliding home first if off home), lets an in-progress
%   MOVETGT/WAIT_COP recover fully, then glides home and idles.
%   IDLE and DONE always hold sp = [0 0 0]. host_ok = 0 freezes the setpoint (FAULT).
%
% The Python mirror rig/uofc_hexa/expt/fsm.py implements the same logic; keep them in step.

S_IDLE = 0; S_HOMED = 1; S_MOVETGT = 2; S_WAIT_COP = 3; S_RETURN = 4; S_DONE = 5; S_PRE_COP = 6; S_FAULT = 9;
R_TRIAL = 0; R_ABORT = 1; R_GLIDE = 2;

persistent st tr t_enter p0 p1 pos rkind move_T stable m v ctr last_t sp_last
if isempty(st)
    st = S_IDLE; tr = 1; t_enter = t; p0 = zeros(1, 3); p1 = zeros(1, 3); pos = zeros(1, 3);
    rkind = R_TRIAL; move_T = 1; stable = 0; m = [0 0]; v = [0 0];
    ctr = P.cop_center_mm; last_t = t; sp_last = zeros(1, 3);
end

code = start_code(start);
dt = max(t - last_t, 0);
last_t = t;
events = 0;

% Running mean and variance of the CoP (exponentially weighted, time constant cop_tau_s).
valid = fz_total >= min_fz;
if valid
    a = min(dt / P.cop_tau_s, 1);
    d = cop_xy - m;
    m = m + a * d;
    v = (1 - a) * (v + a * d .^ 2);
end
cop_sd = sqrt(v(1) + v(2));
unloaded = fz_total < noise_floor;

n = max(n_trials, 1);
k = min(max(tr, 1), n);       % row of the current trial
% CoP "in the middle" for this trial, or nobody on the plates.
centred = unloaded || (valid && sqrt(sum((cop_xy - ctr) .^ 2)) < TT(k, 6) && cop_sd < TT(k, 7));
sp = sp_last;

% Host lost while the experiment is running: freeze where we are.
if ~host_ok && (st == S_PRE_COP || st == S_HOMED || st == S_MOVETGT || st == S_WAIT_COP || st == S_RETURN)
    st = S_FAULT; t_enter = t; events = events + 16;
end

switch st
    case S_IDLE
        sp = zeros(1, 3);
        if code == 1 && host_ok && t >= P.tare_s
            if P.cop_center_auto
                ctr = m;
            else
                ctr = P.cop_center_mm;
            end
            tr = 1; k = 1;
            stable = 0;
            pos = zeros(1, 3);
            [st, p0, p1, move_T, rkind, ev] = begin_trial(k, pos, TT, P);
            events = events + ev;
            t_enter = t;
        end

    case S_PRE_COP
        % Pre-Beep 1 CoP gate at the hold pose: wait indefinitely until t_state >= min_pre_s
        % AND CoP is continuously centred for thresh_seconds_cop_stable (no timeout).
        % Empty plates (unloaded) and quiet-stance trials (distance_mm == 0) bypass the CoP part.
        sp = pos;
        if code ~= 1
            stable = 0;
            [st, pos, p0, p1, move_T, rkind, ev] = abort_to_home(pos, P);
            events = events + ev;
            t_enter = t;
        else
            if centred
                stable = stable + dt;
            else
                stable = 0;
            end
            if (t - t_enter >= TT(k, 12)) ...
                    && (unloaded || abs(TT(k, 3)) < 1e-6 || (centred && stable >= TT(k, 5)))
                stable = 0;
                st = S_HOMED; t_enter = t;
            end
        end

    case S_HOMED
        % Foreperiod starting at Beep 1: CoP is intentionally unconstrained here so
        % anticipatory postural adjustments after the warning beeps are never gated.
        sp = pos;
        if code ~= 1
            [st, pos, p0, p1, move_T, rkind, ev] = abort_to_home(pos, P);
            events = events + ev;
            t_enter = t;
        elseif t - t_enter >= TT(k, 1)
            p0 = pos;
            p1 = pos;
            idx = axis_index(TT(k, 2));
            p1(idx) = p1(idx) + TT(k, 3);
            move_T = max(P.min_move_s, 1.875 * abs(TT(k, 3)) / TT(k, 4));
            st = S_MOVETGT; t_enter = t; events = events + 1;
        end

    case S_MOVETGT
        u = (t - t_enter) / move_T;
        sp = p0 + (p1 - p0) * smoothstep(u);
        if u >= 1
            sp = p1;
            stable = 0;
            st = S_WAIT_COP; t_enter = t; events = events + 2;
        end

    case S_WAIT_COP
        sp = p1;
        if centred
            stable = stable + dt;
        else
            stable = 0;
        end
        earned = stable >= TT(k, 5);
        timed_out = TT(k, 8) > 0 && t - t_enter >= TT(k, 8);
        if earned || timed_out || code == 0
            pos = p1;
            if TT(k, 9) ~= 0 && code == 1 && tr < n_trials
                % Stationkeep: hold at target, advance directly to next trial (skip S_RETURN).
                events = events + 8;
                tr = tr + 1;
                k = min(tr, n);
                [st, p0, p1, move_T, rkind, ev] = begin_trial(k, pos, TT, P);
                events = events + ev;
                if ~earned
                    stable = 0;   % carry over CoP-stable credit only if it was earned
                end
            else
                p0 = p1;
                p1 = zeros(1, 3);
                move_T = max(P.min_move_s, 1.875 * max(abs(p1 - p0)) / P.return_speed_mm_s);
                rkind = R_TRIAL;
                st = S_RETURN;
                events = events + 4;
            end
            t_enter = t;
        end

    case S_RETURN
        u = (t - t_enter) / move_T;
        sp = p0 + (p1 - p0) * smoothstep(u);
        if u >= 1
            sp = p1;
            pos = p1;
            stable = 0;
            if rkind == R_TRIAL
                events = events + 8;
                tr = tr + 1;
                if code ~= 1
                    st = S_IDLE;
                elseif tr > n_trials
                    st = S_DONE;
                else
                    k = min(tr, n);
                    [st, p0, p1, move_T, rkind, ev] = begin_trial(k, pos, TT, P);
                    events = events + ev;
                end
            elseif rkind == R_ABORT
                pos = zeros(1, 3);
                st = S_IDLE;
            else  % R_GLIDE: reached this trial's start pose
                if code == 1
                    st = S_PRE_COP;
                else
                    [st, pos, p0, p1, move_T, rkind, ev] = abort_to_home(pos, P);
                    events = events + ev;
                end
            end
            t_enter = t;
            k = min(tr, n);
        end

    case S_DONE
        sp = zeros(1, 3);
        if code ~= 1
            st = S_IDLE; t_enter = t;
        end

    otherwise  % S_FAULT: hold the last setpoint
        sp = sp_last;
end

sp_last = sp;
state = st;
trial = min(tr, n);
t_state = t - t_enter;
stable_s = stable;
center = ctr;
radius = TT(k, 6);
sd_thr = TT(k, 7);
stable_need = TT(k, 5);
end

function [st, p0, p1, move_T, rkind, ev] = begin_trial(k, pos, TT, P)
S_RETURN = 4; S_PRE_COP = 6;
R_TRIAL = 0; R_GLIDE = 2;
q = [TT(k, 10) TT(k, 11) 0];
p0 = pos;
p1 = q;
move_T = 1;
rkind = R_TRIAL;
ev = 0;
if max(abs(q - pos)) > 0.01
    move_T = max(P.min_move_s, 1.875 * max(abs(q - pos)) / P.return_speed_mm_s);
    st = S_RETURN;
    rkind = R_GLIDE;
    ev = 4;
else
    st = S_PRE_COP;
end
end

function [st, pos_out, p0, p1, move_T, rkind, ev] = abort_to_home(pos, P)
S_IDLE = 0; S_RETURN = 4;
R_ABORT = 1;
p0 = pos;
p1 = zeros(1, 3);
move_T = 1;
rkind = R_ABORT;
ev = 0;
if max(abs(pos)) < 0.01
    pos_out = zeros(1, 3);
    st = S_IDLE;
else
    pos_out = pos;
    move_T = max(P.min_move_s, 1.875 * max(abs(pos)) / P.return_speed_mm_s);
    st = S_RETURN;
    ev = 4;
end
end

function code = start_code(start)
if ~isfinite(start) || start == 0
    code = 0;
elseif round(start) == 2
    code = 2;
else
    code = 1;
end
end

function s = smoothstep(u)
u = min(max(u, 0), 1);
s = u ^ 3 * (10 - 15 * u + 6 * u ^ 2);
end

function i = axis_index(ax)
% trial axis 1 = surge, 2 = sway -> index into [sway surge heave]
if ax == 1
    i = 2;
else
    i = 1;
end
end
