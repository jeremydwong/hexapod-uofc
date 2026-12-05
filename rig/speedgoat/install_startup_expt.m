function install_startup_expt(rebuild)
%INSTALL_STARTUP_EXPT Install expt_rt onto the Speedgoat SSD and set it to auto-start at boot.
%   Run once in MATLAB from rig/speedgoat/ (keep plates EMPTY):
%     install_startup_expt           % builds if needed, installs to SSD, sets startup app, starts
%     install_startup_expt(true)     % forces a fresh rebuild first (bakes current expt_cal.m in)
%
%   Why setStartupApp alone is not enough: load(tg, 'expt_rt') only loads into target RAM for
%   the current session. install(tg, 'expt_rt.mldatx') copies the app onto the Speedgoat's
%   persistent storage so setStartupApp(tg, 'expt_rt') survives power cycles.
%
%   After running this, test with reboot(tg) (plates empty — it tares over the first 2 s on boot);
%   thereafter you no longer need MATLAB or --start-target on later sessions.

if nargin < 1, rebuild = false; end
here = fileparts(mfilename('fullpath'));
cd(here);
addpath(here);
mdl = 'expt_rt';
app = fullfile(here, [mdl '.mldatx']);

% Build if missing, stale, or forced (note: rebuild=true also bakes current expt_cal.m into the
% .mldatx defaults so standalone boot starts with the latest calibration without apply_expt_cal).
sources = [dir(fullfile(here, '*.m')); dir(fullfile(here, '..', '..', 'simulink', 'ReadForcePlates.slx'))];
sources = sources(~startsWith({sources.name}, 'test_') & ...
                  ~ismember({sources.name}, {'apply_expt_cal.m', 'retare_expt.m', 'install_startup_expt.m'}));
built = dir(app);
stale = isempty(built) || any([sources.datenum] > built.datenum);
if rebuild || stale
    fprintf('Building %s (baking current expt_cal.m defaults)...\n', mdl);
    build_expt_rt();
    [P, ~] = expt_params();
    assignin('base', 'P', P);
    expt_tunables();
    slbuild(mdl);
end

tg = slrealtime;
connect(tg);
if isRunning(tg)
    fprintf('Stopping the running app first.\n');
    stop(tg);
end

fprintf('Installing %s onto Speedgoat persistent storage...\n', app);
install(tg, app);
setStartupApp(tg, mdl);

cur = getStartupApp(tg);
fprintf('Verified Speedgoat startup app: %s\n', cur);
if ~strcmp(cur, mdl)
    error('Startup app verification failed: expected %s, got %s', mdl, cur);
end

load(tg, mdl);
apply_expt_cal(tg);
start(tg);
fprintf('\n%s is installed as the startup app and running on %s.\n', mdl, tg.TargetSettings.address);
fprintf('Optional check (plates EMPTY): run reboot(tg) — after ~30 s, uv run hexapod-expt-run should\n');
fprintf('receive 1 kHz packets with NO --start-target and NO MATLAB needed.\n');
end
