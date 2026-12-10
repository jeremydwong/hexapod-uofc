function bytes = pack_state(t, state, trial, sp, cop_xy, cop_sd, stable_s, fz_total, events, ...
    t_state, center, radius, sd_thr, stable_need, n_trials, n_loaded, table_sum, host_ok, cmd_seq, ...
    n_rejected, volts_zeroed, volts_raw, sync_gate_v, sync_pulse_v, P)
%PACK_STATE The 45-double state packet sent to the host every step (MATLAB Function block).
%   bytes (360x1 uint8) goes straight to UDP Send (host IP, port 25000). Little-endian
%   doubles; layout shared with rig/uofc_hexa/expt/packet.py (VERSION = 3):
%     1 magic   2 version   3 seq (model step count)   4 t (s)   5 state   6 trial
%     7-9  setpoint sway, surge, heave (mm)
%     10-11 CoP x, y (mm)   12 CoP SD (mm)   13 stable time (s)   14 Fz total (N)
%     15 events   16 time in state (s)   17-18 centre x, y (mm)
%     19 radius (mm)   20 SD threshold (mm)   21 stable time needed (s)
%     22 n_trials   23 n_loaded   24 table_sum   25 host_ok   26 last host seq   27 n_rejected
%     28-39 force-plate analog inputs 1-12 (zeroed V), zero-padded
%     40-43 aux / accelerometer analog inputs 13-16 (raw un-tared V), zero-padded
%     44    ao1 = sync_gate_v (Delsys Start/Stop gate, 0 / +5 V)
%     45    ao2 = sync_pulse_v (50 ms +5 V per-trial onset pulse)
v12 = zeros(12, 1);
m12 = min(numel(volts_zeroed), 12);
v12(1:m12) = volts_zeroed(1:m12);

vaux = zeros(4, 1);
if numel(volts_raw) > 12
    maux = min(numel(volts_raw) - 12, 4);
    vaux(1:maux) = volts_raw(13:(12 + maux));
end

pkt = [P.magic; P.version; round(t / P.dt); t; state; trial; sp(:); cop_xy(:); cop_sd; stable_s; ...
       fz_total; events; t_state; center(:); radius; sd_thr; stable_need; ...
       n_trials; n_loaded; table_sum; host_ok; cmd_seq; n_rejected; v12; vaux; ...
       sync_gate_v; sync_pulse_v];
bytes = typecast(pkt, 'uint8');
end
