function [sync_gate_v, sync_pulse_v] = sync_ttl(state, events, hold_gate, P)
%SYNC_TTL Hardware 0/5 V TTL sync outputs for external devices (Delsys, IMU, cameras), 1 kHz.
%
% Inputs
%   state      FSM state from fsm_expt (0 IDLE, 6 PRE_COP, 1 HOMED, 2 MOVETGT, 3 WAIT_COP, 4 RETURN, 5 DONE, 9 FAULT)
%   events     event bitmask from fsm_expt (bit 1 = perturbation start)
%   hold_gate  0/1 from host_rx (1 when host_ok && raw start_code is 2 or 3: hold gate HIGH in IDLE across Pause)
%   P          expt_params struct (block Parameter: dt, ttl_high_V, ttl_pulse_s)
%
% Outputs (wired to IO324 Analog output DAC 1 & DAC 2, +-5 V range, reset to 0 V on stop)
%   sync_gate_v   +5 V while the run is active (PRE_COP / HOMED / MOVETGT / WAIT_COP / RETURN), or
%                 while in IDLE with hold_gate ~= 0 (Pause with Hold Delsys ON). Always 0 V in
%                 DONE / FAULT, on Stop (hold_gate == 0), or when host link is lost (~host_ok).
%                 Rising edge = Start, falling edge = Stop/Done (Delsys Trigger Module Start/Stop Trigger In).
%   sync_pulse_v  +5 V pulse of width P.ttl_pulse_s (default 50 ms) on every perturbation start
%                 (events bit 1). Use for per-trial hardware markers / IMU SyncIn / drift checks.

S_IDLE = 0; S_HOMED = 1; S_MOVETGT = 2; S_WAIT_COP = 3; S_RETURN = 4; S_PRE_COP = 6;

persistent pulse_rem
if isempty(pulse_rem)
    pulse_rem = 0;
end

% Gate: HIGH throughout active trial execution, and held HIGH in IDLE when hold_gate is asserted.
active = (state == S_PRE_COP) || (state == S_HOMED) || (state == S_MOVETGT) || (state == S_WAIT_COP) || (state == S_RETURN);
gate_on = active || ((hold_gate ~= 0) && (state == S_IDLE));
if gate_on
    sync_gate_v = P.ttl_high_V;
else
    sync_gate_v = 0;
end

% Per-trial onset pulse: triggered on events bit 1 (perturbation start).
ev = round(events);
onset = mod(ev, 2) == 1;
if onset
    pulse_rem = max(round(P.ttl_pulse_s / P.dt), 1);
end

if pulse_rem > 0
    sync_pulse_v = P.ttl_high_V;
    pulse_rem = pulse_rem - 1;
else
    sync_pulse_v = 0;
end
end
