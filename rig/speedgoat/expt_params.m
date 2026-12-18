function [P, net] = expt_params()
%EXPT_PARAMS Parameters for the expt_rt model. Edit here.
%   [P, net] = expt_params()
%   P goes to the MATLAB Function blocks (block Parameter, from the base workspace).
%   net holds addresses and ports for build_expt_rt.m (kept out of P: no strings in blocks).
%   The trial table is NOT here: the host sends it over UDP before each run (host_rx.m).

P.dt = 0.001;                    % model step (s): 1 kHz

% Moves
P.return_speed_mm_s = 100;       % peak speed of the return to home (mm/s)
P.min_move_s = 0.2;              % no move shorter than this, whatever the speed

% Trial rows from the host are rejected unless they pass these checks.
% Safe single-axis targets at home height: measured limits on the M10 imitator
% (surge -306 / +273, sway +/-266 mm) minus a 25 mm margin. Rows: surge, sway.
% host_rx checks start and target poses against the convex kite through these limits.
P.limits_mm = [-281 248; -241 241];
% Widened limits when home heave is lowered into P.low_home_heave_mm (envelope at -20 mm minus 25 mm).
P.low_home_heave_mm = [-30 -15];
P.limits_low_mm = [-302 268; -259 259];
P.home_heave_mm = [-30 0];       % allowed protocol home heave range (kite margin >= 24.6 mm)
P.home_xy_max_mm = 50;           % max |home_sway|, |home_surge| (mm)
P.max_min_pre_s = 10;            % upper bound on TT col 12 (PRE_COP feedback dwell window, s)
P.max_peak_speed_mm_s = 500;
P.host_timeout_s = 0.5;          % host_ok drops if the host heartbeat stalls this long

% CoP processing
P.cop_tau_s = 0.5;               % time constant of the running mean / SD (s)
% min_fz_N and noise_floor_N are tunable: expt_cal.m.
P.tare_s = 2;                    % load cells zeroed over the first tare_s after app start (plates empty!)
P.cop_center_auto = true;        % true: centre = running mean CoP at the moment Start goes high
P.cop_center_mm = [0 0];         % used when cop_center_auto is false (plate frame, mm)

% Analog inputs on the IO324-200k (module 1). ReadForcePlates (Aug 31 autosave) reads AI 1-12 as two
% groups of 6; order within a group assumed Bertec Fx Fy Fz Mx My Mz. Channels 13-16 are aux/accelerometer
% inputs (passed through raw, un-tared to the host packet as ai13..ai16). P.plate_channels rows index into
% THIS list (position in the block's output vector), not the module's channel numbers.
P.ai_channels = 1:16;            % IO324 channels to read: 1-12 force plates (zeroed), 13-16 aux/accel (raw V)

% Force plates: gains, centres and depths are tunable (expt_cal.m, no rebuild). Channels are build-time.
P.plate_channels = [1:6; 7:12];  % row k = plate k's [Fx Fy Fz Mx My Mz] positions: 1 RIGHT (AI 1-6), 2 LEFT (AI 7-12)

% Hardware TTL sync outputs on IO324 Analog output (DAC, +-5 V range; reset to 0 V on stop).
%   AO 1 = sync_gate_v  (0->5 V rising edge on Start, 5->0 V falling edge on Done/Stop/Fault: Delsys Start/Stop)
%   AO 2 = sync_pulse_v (50 ms +5 V pulse on every perturbation onset, events bit 1: per-trial sync / IMU SyncIn)
P.ttl_enable = true;
P.ttl_ao_channels = [1 2];
P.ttl_high_V = 5.0;
P.ttl_pulse_s = 0.050;

% Packets (rig/uofc_hexa/expt/packet.py and command.py)
P.magic = 1212504129;            % 'HEXA' as a big-endian uint32: Speedgoat -> host state
P.version = 3;                   % v3: 45 doubles (360 B): adds raw ai13..ai16 + ao1 (gate) + ao2 (pulse)
P.cmd_magic = 1213157204;        % 'HOST': host -> Speedgoat command
P.cmd_version = 2;               % v2: 21 doubles (168 B): 12-col TT + home_xyz_mm + start_code 0/1/2

% Network. 192.168.7.x is the default host-target link (LABLOG 2026-10-07).
net.host_ip = '192.168.7.2';     % where the state stream goes
net.state_port = 25000;          % host listens here
net.cmd_port = 25001;            % Speedgoat listens here for host commands
end
