function [figs, traj] = flight_plot(logFile)
%FLIGHT_PLOT  Plot a TVC flight computer log.
%   FLIGHT_PLOT opens a file picker.
%   FLIGHT_PLOT(FILE) plots FILE.
%   FIGS = FLIGHT_PLOT(...) also returns the four figure handles.
%   [FIGS, TRAJ] = FLIGHT_PLOT(...) also returns the trajectory:
%     TRAJ.t, .E, .N, .U       time [s] and position [m] per log record
%     TRAJ.vE, .vN, .vU        velocity [m/s] per record
%     TRAJ.at(t)               position [E N U] at any time(s) t, interpolated
%                              between records - e.g. TRAJ.at(2.5), or
%                              TRAJ.at(linspace(0, 10, 200)') for an n x 3
%
%   Figures:
%     1. Flight path - estimated 3D trajectory, coloured by flight state,
%        with liftoff, burnout, apogee and parachute events marked.
%     2. Position vs time - east, north and altitude against time.
%     3. Flight data - altitude, vertical velocity, acceleration, pressure
%        and temperature against time from liftoff.
%     4. Control - what each PID gain acted on: the tilt input to each
%        axis, the P, I and D terms rebuilt from the logged tilt with the
%        gains in include/pid.h, the logged PID output, and the servo
%        commands.
%
%   Reads the FLIGHT_XXX.CSV the flight computer writes to the SD card
%   (comma- or tab-separated, so a copy re-saved from Excel works too),
%   and the recordings tools/flight_live.py makes from telemetry.
%
%   About the 3D path: the board has no GPS, so position is dead reckoned.
%   Horizontal position comes from the accelerometer: each sample is
%   rotated into north/east/down with the logged attitude quaternion,
%   gravity is removed, and the result is integrated twice (see ins_path).
%   The sensor bias is measured while the rocket sits still on the rail,
%   and the velocity left over at touchdown - where the rocket is known to
%   be still - is taken out as linear drift. Altitude is the flight
%   computer's own baro+accel estimate, which is better than the double
%   integral; the integral's apogee is printed next to it as a check on
%   how far the horizontal path can be trusted. The old tilt-based
%   estimate (vertical speed x tan(tilt), ascent only) is drawn dashed for
%   comparison. "North" is magnetic north if the magnetometer set the
%   heading at boot, otherwise the direction the board faced at power-up.
%
%   The flash log holds the ~2 s before liftoff through touchdown. The
%   rocket sits still on the rail from the arming switch to ignition, so
%   its position over that time is the pad.

if nargin < 1 || isempty(logFile)
    [name, folder] = uigetfile({'*.csv;*.CSV;*.txt', 'Flight logs (*.csv, *.txt)'}, ...
                               'Pick a flight log');
    if isequal(name, 0)
        figs = gobjects(0);
        traj = struct([]);
        return
    end
    logFile = fullfile(folder, name);
end

T   = read_log(logFile);
cfg = read_firmware_config();
d   = derive(T, cfg);

[~, base, ext] = fileparts(logFile);
label = [base ext];

print_summary(d, cfg, label);
figs = [plot_path(d, label), plot_position(d, label), plot_data(d, label), plot_control(d, cfg, label)];
traj = make_traj(d);
if nargout == 0
    clear figs
end
end

function traj = make_traj(d)
traj.t  = d.t;
traj.E  = d.E;      traj.N  = d.N;      traj.U  = d.U;
traj.vE = d.ins.vE; traj.vN = d.ins.vN; traj.vU = d.ins.vU;
[tu, iu] = unique(d.t);                  % interp1 needs strictly increasing time
P = [d.E(iu) d.N(iu) d.U(iu)];
traj.at = @(tq) interp1(tu, P, tq(:), 'linear', NaN);
end

% =====================================================================
%  Loading
% =====================================================================

function T = read_log(file)
if ~isfile(file)
    error('flight_plot:noFile', 'Log not found: %s', file);
end
opts = detectImportOptions(file, 'FileType', 'text');
opts = setvartype(opts, 'double');       % "nan" cells import as NaN
T = readtable(file, opts);

need = {'timestamp_ms', 'roll', 'pitch', 'yaw', 'q0', 'q1', 'q2', 'q3', ...
        'gx', 'gy', 'gz', 'ax', 'ay', 'az', 'temperature_c', 'pressure_hpa', ...
        'altitude_m', 'velocity_ms', 'servo_pitch_us', 'servo_yaw_us', ...
        'pid_pitch_out', 'pid_yaw_out', 'flight_state'};
missing = setdiff(need, T.Properties.VariableNames);
if ~isempty(missing)
    error('flight_plot:columns', '%s is missing columns: %s', file, strjoin(missing, ', '));
end

T = T(~isnan(T.timestamp_ms), :);        % blank or garbled lines
if height(T) < 2
    error('flight_plot:empty', '%s has fewer than 2 records', file);
end
% Arduino prints "inf" / "ovf" for out-of-range floats - treat as missing
for v = T.Properties.VariableNames
    x = T.(v{1});
    x(isinf(x)) = NaN;
    T.(v{1}) = x;
end
end

function cfg = read_firmware_config()
% Gains and limits as the firmware defines them, so the P/I/D rebuild uses
% the same numbers. Falls back to these values if the script isn't in the
% repo's tools/ folder.
cfg = struct('kp', 0.8, 'ki', 0.215, 'kd', 0.10, 'dalpha', 0.5, 'ilim', 8.5, ...
             'lim_p', 7, 'lim_y', 10, 'src', 'built-in defaults');
inc = fullfile(fileparts(mfilename('fullpath')), '..', 'include');
pidFile   = fullfile(inc, 'pid.h');
servoFile = fullfile(inc, 'servo_driver.h');
if isfile(pidFile)
    txt = fileread(pidFile);
    cfg.kp   = define_value(txt, 'PID_DEFAULT_KP', cfg.kp);
    cfg.ki   = define_value(txt, 'PID_DEFAULT_KI', cfg.ki);
    cfg.kd   = define_value(txt, 'PID_DEFAULT_KD', cfg.kd);
    cfg.dalpha = define_value(txt, 'PID_D_FILTER_ALPHA', cfg.dalpha);
    cfg.ilim = define_value(txt, 'PID_INTEGRAL_LIMIT', cfg.ilim);
    cfg.src  = 'include/pid.h';
end
if isfile(servoFile)
    txt = fileread(servoFile);
    cfg.lim_p = define_value(txt, 'SERVO_PITCH_MAX_ANGLE_DEG', cfg.lim_p);
    cfg.lim_y = define_value(txt, 'SERVO_YAW_MAX_ANGLE_DEG', cfg.lim_y);
end
end

function v = define_value(txt, name, fallback)
tok = regexp(txt, ['#define\s+' name '\s+([-+]?\d*\.?\d+(?:[eE][-+]?\d+)?)'], 'tokens', 'once');
if isempty(tok)
    v = fallback;
else
    v = str2double(tok{1});
end
end

% =====================================================================
%  Derived quantities
% =====================================================================

function d = derive(T, cfg)
n = height(T);
d.n = n;
st = T.flight_state;
st(isnan(st)) = 0;
d.state = round(st);

% A mid-flight watchdog reset restarts the flight computer's clock, and the
% flash log carries on after it: keep time running forward across the jump.
% (The ~1 s the reboot took isn't in the log, so it's left out.)
ts = T.timestamp_ms;
jumps = find(diff(ts) < -1000);
for j = jumps'
    ts(j + 1:end) = ts(j + 1:end) + (ts(j) - ts(j + 1)) + 8;
end
d.resets = numel(jumps);

% Time from liftoff confirmation (first POWERED record), or from the first
% record if the log has no flight in it.
iLaunch = find(d.state == 2, 1);
d.has_launch = ~isempty(iLaunch);
if d.has_launch
    t0 = ts(iLaunch);
    d.tlabel = 'Time from liftoff [s]';
else
    t0 = ts(1);
    d.tlabel = 'Time [s]';
end
d.t = (ts - t0) / 1000;

dt = [0; diff(d.t)];
ok = dt > 0 & dt < 1;
if any(ok), nominal = median(dt(ok)); else, nominal = 0.008; end
dt(~ok) = nominal;                       % first record, gaps
d.dt = dt;

d.alt   = T.altitude_m;
d.vel   = T.velocity_ms;
d.press = T.pressure_hpa;
d.temp  = T.temperature_c;
d.ax = T.ax;  d.ay = T.ay;  d.az = T.az;
d.amag = sqrt(d.ax.^2 + d.ay.^2 + d.az.^2);

% Attitude. The filter frame has X/Y horizontal and Z along the airframe
% toward the nozzle; R(q) turns it into NED (see mahrs_integration.cpp).
q  = [T.q0 T.q1 T.q2 T.q3];
qn = sqrt(sum(q.^2, 2));
bad = ~(qn > 0.5);                       % zeros / NaN -> upright
q(bad, :) = repmat([1 0 0 0], nnz(bad), 1);
qn(bad) = 1;
q = q ./ qn;
q0 = q(:, 1); q1 = q(:, 2); q2 = q(:, 3); q3 = q(:, 4);

% Nose direction in NED = -R(:,3)
nN = -2 * (q1 .* q3 + q0 .* q2);
nE = -2 * (q2 .* q3 - q0 .* q1);
nU =  1 - 2 * (q1.^2 + q2.^2);           % = cos(tilt)
d.tilt = acosd(max(-1, min(1, nU)));

% Upward specific force in the earth frame [g] - what the FSM's launch and
% burnout checks use: 1 g at rest whichever way the board lies.
fx = T.az;  fy = -T.ay;  fz = T.ax;
d.a_up = -(2 * (q1 .* q3 - q0 .* q2) .* fx + 2 * (q2 .* q3 + q0 .* q1) .* fy + nU .* fz);

% Tilt-based horizontal estimate (kept for comparison): during powered
% flight and coast, assume the rocket flies along its own axis (zero angle
% of attack). Tilts past 75 deg are skipped - tan() blows up there.
asc = (d.state == 2 | d.state == 3) & nU > cosd(75);
vup = max(d.vel, 0);
vup(isnan(vup)) = 0;
vN = zeros(n, 1);
vE = zeros(n, 1);
vN(asc) = vup(asc) .* nN(asc) ./ nU(asc);
vE(asc) = vup(asc) .* nE(asc) ./ nU(asc);
d.Ntilt = cumsum(vN .* dt);
d.Etilt = cumsum(vE .* dt);

% Inertial path: every accelerometer sample rotated into north/east/down
% with the logged attitude, gravity removed, integrated twice. Rows of
% R(q), the filter frame -> NED rotation (same R as a_up above).
d.gyro = sqrt(T.gx.^2 + T.gy.^2 + T.gz.^2);
fN = (1 - 2 * (q2.^2 + q3.^2)) .* fx + 2 * (q1 .* q2 - q0 .* q3) .* fy + 2 * (q1 .* q3 + q0 .* q2) .* fz;
fE = 2 * (q1 .* q2 + q0 .* q3) .* fx + (1 - 2 * (q1.^2 + q3.^2)) .* fy + 2 * (q2 .* q3 - q0 .* q1) .* fz;
fD = -d.a_up;
d.ins = ins_path(d, [fN fE fD]);
d.N = d.ins.N;
d.E = d.ins.E;
if d.has_launch
    d.U = d.alt;                         % baro+accel estimate: better than double-integrated accel
else
    d.U = d.ins.Uins;                    % bench: hand moves are far below baro resolution
end

% Control. The CSV's "pitch" column is tip_a (the pitch PID's input) and
% "roll" is tip_b (the yaw PID's input) - see main_control_loop.cpp.
d.tip_a   = T.pitch;
d.tip_b   = T.roll;
d.pid_p   = T.pid_pitch_out;
d.pid_y   = T.pid_yaw_out;
d.servo_p = T.servo_pitch_us;
d.servo_y = T.servo_yaw_us;
nonzero = @(x) ~isnan(x) & x ~= 0;
d.tvc = d.state == 2 | nonzero(d.pid_p) | nonzero(d.pid_y);
d.pitch = pid_replay(d.tip_a, d.tvc, dt, cfg.kp, cfg.ki, cfg.kd, cfg.dalpha, cfg.lim_p, min(cfg.ilim, cfg.lim_p));
d.yaw   = pid_replay(d.tip_b, d.tvc, dt, cfg.kp, cfg.ki, cfg.kd, cfg.dalpha, cfg.lim_y, min(cfg.ilim, cfg.lim_y));

d.events = find_events(d);
end

function p = ins_path(d, f)
% Strapdown dead reckoning. f is the specific force in NED [g], n x 3.
%   a(t) = g0 * (f(t) - bias + [0 0 1])      earth-frame acceleration
%   v(t) = integral of a from rest on the rail
%   r(t) = integral of v
% There's no closed-form equation for r(t) - the log is samples, so both
% integrals are cumulative trapezoid sums. Errors grow fast (a constant
% 0.01 g error is ~50 m after 30 s), so two facts pin it down:
%   - Before liftoff the rocket is still: the mean reading over the last
%     second on the rail is gravity plus the sensor bias, which is removed.
%   - After touchdown it is still again (the FSM holds 5 s of stillness
%     before LANDED, and the log stops at LANDED): whatever velocity is
%     left there is error. A constant acceleration error grows velocity
%     linearly, so a linear ramp is taken off to end at zero.
n  = d.n;
g0 = 9.80665;
z  = zeros(n, 1);
p = struct('E', z, 'N', z, 'Uins', z, 'vE', z, 'vN', z, 'vU', z, ...
           'i0', NaN, 'iTD', NaN, 'bias', [0 0 0], 'drift', [NaN NaN NaN], 'note', '');
f = fillmissing(f, 'previous');
f(isnan(f)) = 0;
if ~d.has_launch
    p = ins_bench(d, f, p);
    return
end

iL = find(d.state == 2, 1);

% Start: the last still sample on the pad before liftoff.
still = abs(d.amag - 1) < 0.05 & d.gyro < 5;
pre = find(still(1:iL) & d.state(1:iL) <= 1);
if isempty(pre)
    i0 = 1;
    p.note = 'no still samples before liftoff - sensor bias not removed';
else
    i0 = pre(end);
    win = pre(d.t(pre) >= d.t(i0) - 1.0);
    if numel(win) >= 10
        p.bias = mean(f(win, :), 1) - [0 0 -1];
    else
        p.note = 'under 10 still samples before liftoff - sensor bias not removed';
    end
end
a = (f - p.bias + [0 0 1]) * g0;

% End: touchdown = start of the still run the log ends on.
landStill = abs(d.amag - 1) < 0.35 & d.gyro < 10;     % the FSM's landed thresholds
iTD = NaN;
if any(d.state(end) == [5 6 7]) && landStill(end)
    k = n;
    while k > iL && landStill(k - 1)
        k = k - 1;
    end
    if d.t(n) - d.t(k) >= 1
        iTD = k;
    end
end
if isnan(iTD)
    iEnd = n;
    p.note = strtrim([p.note ' no still touchdown at the end of the log - drift not corrected']);
else
    iEnd = iTD;
end

idx = (i0:iEnd)';
h   = d.dt(idx(2:end));                  % dt(k) = t(k) - t(k-1)
trap = @(y) [zeros(1, size(y, 2)); cumsum(0.5 * (y(2:end, :) + y(1:end - 1, :)) .* h, 1)];
v = trap(a(idx, :));
if ~isnan(iTD)
    p.drift = v(end, :);
    ramp = (d.t(idx) - d.t(i0)) / (d.t(iEnd) - d.t(i0));
    v = v - ramp .* v(end, :);
end
r = trap(v);

% Rest on the pad before i0, hold the touchdown point after iEnd.
R = zeros(n, 3);  V = zeros(n, 3);
R(idx, :) = r;    V(idx, :) = v;
R(iEnd + 1:end, :) = repmat(r(end, :), n - iEnd, 1);

p.N = R(:, 1);  p.E = R(:, 2);  p.Uins = -R(:, 3);
p.vN = V(:, 1); p.vE = V(:, 2); p.vU = -V(:, 3);
p.i0 = i0;
p.iTD = iTD;
end

function p = ins_bench(d, f, p)
% Dead reckoning for a log with no liftoff - the board moved by hand on the
% bench. The board keeps coming to rest, so every rest period is used
% (zero-velocity updates): velocity is held at zero while still, and each
% move between two rests is integrated on its own, with the sensor bias
% measured in the rest just before it and the leftover velocity at the
% next rest taken off as linear drift. Position carries over from move to
% move. Not used for flights: under a parachute the board can read still
% while drifting with the wind.
n  = d.n;
g0 = 9.80665;
minRest = 0.5;                               % [s] stillness that counts as a rest (long
                                             % enough that a move's mid-point coast isn't one)
rest = abs(d.amag - 1) < 0.03 & d.gyro < 3;
edges = diff([false; rest; false]);
rs = find(edges == 1);
re = find(edges == -1) - 1;
keep = d.t(re) - d.t(rs) >= minRest;
rs = rs(keep);  re = re(keep);

R = zeros(n, 3);  V = zeros(n, 3);
if isempty(rs)
    p.note = 'bench log with no rest periods - position not computed';
    return
end
pos  = [0 0 0];
segs = 0;
for k = 1:numel(rs)
    R(rs(k):re(k), :) = repmat(pos, re(k) - rs(k) + 1, 1);   % still: hold position
    last = k == numel(rs);
    if last && re(k) == n
        break
    end
    i0 = re(k);                                              % last still sample
    if last, i1 = n; else, i1 = rs(k + 1); end               % first still sample of the next rest
    win  = max(rs(k), re(k) - 125):re(k);                    % up to the last 1 s of the rest
    bias = mean(f(win, :), 1) - [0 0 -1];
    a    = (f(i0:i1, :) - bias + [0 0 1]) * g0;
    idx  = (i0:i1)';
    h    = d.dt(idx(2:end));
    trap = @(y) [zeros(1, size(y, 2)); cumsum(0.5 * (y(2:end, :) + y(1:end - 1, :)) .* h, 1)];
    v = trap(a);
    if ~last                                                 % at rest again: leftover velocity is drift
        ramp = (d.t(idx) - d.t(i0)) / (d.t(i1) - d.t(i0));
        v = v - ramp .* v(end, :);
    end
    r = pos + trap(v);
    R(idx, :) = r;  V(idx, :) = v;
    pos  = r(end, :);
    segs = segs + 1;
end
if re(end) < n
    p.note = 'log ends while moving - the last move is not drift-corrected';
end
p.N = R(:, 1);  p.E = R(:, 2);  p.Uins = -R(:, 3);
p.vN = V(:, 1); p.vE = V(:, 2); p.vU = -V(:, 3);
p.i0 = rs(1);
p.bench = true;
p.moves = segs;
end

function r = pid_replay(meas, active, dt, kp, ki, kd, dalpha, lim, ilim)
% Re-runs pid_update() from src/pid.cpp on the logged tilt. The firmware
% resets both controllers when TVC switches on and outputs exactly 0 while
% it's off, so "active" is: POWERED, or a non-zero logged output.
n = numel(meas);
r.P = nan(n, 1);  r.I = r.P;  r.D = r.P;  r.out = r.P;
integ = 0;  prevErr = 0;  dfilt = 0;  first = true;  was = false;
for k = 1:n
    if ~active(k) || isnan(meas(k))
        was = false;
        continue
    end
    if ~was                               % rising edge: pid_reset()
        integ = 0;  prevErr = 0;  dfilt = 0;  first = true;
    end
    was = true;
    e = -meas(k);                         % setpoint is 0
    r.P(k) = kp * e;
    integ  = min(max(integ + ki * e * dt(k), -ilim), ilim);
    r.I(k) = integ;
    if ~first
        dfilt = dalpha * (e - prevErr) / dt(k) + (1 - dalpha) * dfilt;
    end
    r.D(k) = kd * dfilt;
    first = false;
    prevErr = e;
    r.out(k) = min(max(r.P(k) + r.I(k) + r.D(k), -lim), lim);
end
end

function ev = find_events(d)
defs = {2, 'Liftoff'; 3, 'Burnout'; 4, 'Apogee detected'; 6, 'Main chute'; 8, 'ABORT'};
ev = struct('name', {}, 'i', {});
for k = 1:size(defs, 1)
    i = find(d.state == defs{k, 1}, 1);
    if ~isempty(i)
        ev(end + 1) = struct('name', defs{k, 2}, 'i', i); %#ok<AGROW>
    end
end
if d.has_launch
    [~, iMax] = max(d.alt);
    iApo = find(d.state == 4, 1);
    if isempty(iApo) || abs(d.t(iMax) - d.t(iApo)) > 0.5     % else the labels would collide
        ev(end + 1) = struct('name', 'Max altitude', 'i', iMax);
    end
    if any(d.state(end) == [5 6 7])
        ev(end + 1) = struct('name', 'Landing (log ends)', 'i', d.n);
    end
end
[~, order] = sort([ev.i]);
ev = ev(order);
end

% =====================================================================
%  Summary
% =====================================================================

function print_summary(d, cfg, label)
fprintf('\n=== %s ===\n', label);
fprintf('  %d records over %.1f s (%.0f Hz)\n', d.n, d.t(end) - d.t(1), 1 / median(d.dt));
if ~d.has_launch
    fprintf('  No liftoff in this log (flight_state never reached POWERED) - times are from the first record.\n');
end
if d.resets > 0
    fprintf('  The flight computer restarted %d time(s) during this log (watchdog reset) - time is\n', d.resets);
    fprintf('  joined across it; the ~1 s each reboot took is missing.\n');
end
[v, i] = max(d.alt);   fprintf('  Max altitude        %8.1f m     at T%+.2f s\n', v, d.t(i));
[v, i] = max(d.vel);   fprintf('  Max vertical speed  %8.1f m/s   at T%+.2f s\n', v, d.t(i));
[v, i] = max(d.amag);  fprintf('  Max |acceleration|  %8.1f g     at T%+.2f s\n', v, d.t(i));
iP = find(d.state == 2, 1);
iC = find(d.state == 3, 1);
if ~isempty(iP) && ~isempty(iC)
    fprintf('  Burn time           %8.2f s\n', d.t(iC) - d.t(iP));
end
asc = d.state == 2 | d.state == 3;
if any(asc)
    fprintf('  Max tilt, ascent    %8.1f deg\n', max(d.tilt(asc)));
    [~, ia] = max(d.alt);
    fprintf('  Est. drift at apogee %7.1f m     (no GPS - see help flight_plot)\n', hypot(d.E(ia), d.N(ia)));
end
p = d.ins;
if d.has_launch
    fprintf('  Inertial path:\n');
    fprintf('    accel bias removed  N %+.3f  E %+.3f  D %+.3f g\n', p.bias);
    if ~isnan(p.iTD)
        fprintf('    touchdown           T%+.2f s, %.1f m from the pad (%.0f deg from north)\n', ...
                d.t(p.iTD), hypot(d.E(end), d.N(end)), mod(atan2d(d.E(end), d.N(end)), 360));
        fprintf('    velocity error at touchdown, removed as drift: N %+.1f  E %+.1f  U %+.1f m/s\n', ...
                p.drift(1), p.drift(2), -p.drift(3));
    end
    fprintf('    apogee from the integral %.1f m vs estimator %.1f m', max(p.Uins), max(d.alt));
    fprintf('  (far apart -> trust the horizontal path less)\n');
    if ~isempty(p.note)
        fprintf('    NOTE: %s\n', p.note);
    end
    if d.resets > 0
        fprintf('    NOTE: the attitude filter restarts upright after a watchdog reset - the path after it is rough.\n');
    end
else
    fprintf('  Bench mode (no liftoff): path integrated move by move, zeroed at each rest.\n');
    if isfield(p, 'moves')
        fprintf('    %d move(s); ends %.2f m from the start (E %+.2f  N %+.2f  U %+.2f m)\n', ...
                p.moves, norm([d.E(end) d.N(end) d.U(end)]), d.E(end), d.N(end), d.U(end));
        fprintf('    furthest from the start: %.2f m\n', max(sqrt(d.E.^2 + d.N.^2 + d.U.^2)));
    end
    if ~isempty(p.note)
        fprintf('    NOTE: %s\n', p.note);
    end
end
m = d.state == 6;
if nnz(m) > 10
    fprintf('  Descent rate, main  %8.1f m/s\n', -median(d.vel(m), 'omitnan'));
end
fprintf('  PID gains (%s): Kp %g  Ki %g  Kd %g\n', cfg.src, cfg.kp, cfg.ki, cfg.kd);
if any(d.tvc)
    ep = max(abs(d.pitch.out(d.tvc) - d.pid_p(d.tvc)), [], 'omitnan');
    ey = max(abs(d.yaw.out(d.tvc)   - d.pid_y(d.tvc)), [], 'omitnan');
    fprintf('  PID rebuild vs logged output: max diff %.3f deg pitch, %.3f deg yaw\n', ep, ey);
    if max(ep, ey) > 0.5
        fprintf('  -> More than 0.5 deg apart: the gains in %s may not be the ones that flew.\n', cfg.src);
    end
end
fprintf('\n');
end

% =====================================================================
%  Figures
% =====================================================================

function [names, colors] = state_style()
names  = {'IDLE', 'ARMED', 'POWERED', 'COAST', 'APOGEE', 'DESCENT', 'MAIN', 'LANDED', 'ABORT'};
colors = [0.60 0.60 0.60     % IDLE
          0.40 0.40 0.40     % ARMED
          0.85 0.33 0.10     % POWERED
          0.00 0.45 0.74     % COAST
          0.93 0.69 0.13     % APOGEE
          0.49 0.18 0.56     % DESCENT
          0.47 0.67 0.19     % MAIN
          0.25 0.25 0.25     % LANDED
          0.90 0.00 0.00];   % ABORT
end

function fig = plot_path(d, label)
[names, colors] = state_style();
fig = figure('Name', ['Flight path - ' label], 'NumberTitle', 'off', 'Color', 'w');
ax = axes(fig);
hold(ax, 'on'); grid(ax, 'on'); box(ax, 'on');

plot3(ax, d.E, d.N, zeros(d.n, 1), ':', 'Color', [0.7 0.7 0.7], 'DisplayName', 'Ground track');
if d.has_launch
    plot3(ax, d.Etilt, d.Ntilt, d.U, '--', 'Color', [0.6 0.6 0.6], 'LineWidth', 1, ...
          'DisplayName', 'Tilt-based estimate (ascent only)');
end
for s = unique(d.state)'
    m = d.state == s;
    m = m | [false; m(1:end - 1)];       % include the next point so runs join up
    x = d.E;  y = d.N;  z = d.U;
    x(~m) = NaN;  y(~m) = NaN;  z(~m) = NaN;
    if s >= 0 && s < numel(names)
        nm = names{s + 1};  c = colors(s + 1, :);
    else
        nm = sprintf('state %d', s);  c = [0.5 0.5 0.5];
    end
    plot3(ax, x, y, z, '-', 'Color', c, 'LineWidth', 2.2, 'DisplayName', nm);
end
plot3(ax, 0, 0, 0, 'k^', 'MarkerFaceColor', 'k', 'MarkerSize', 8, 'DisplayName', 'Pad');
for k = 1:numel(d.events)
    i = d.events(k).i;
    plot3(ax, d.E(i), d.N(i), d.U(i), 'ko', 'MarkerFaceColor', [1 0.9 0.2], ...
          'MarkerSize', 7, 'HandleVisibility', 'off');
    text(ax, d.E(i), d.N(i), d.U(i), ['   ' d.events(k).name], 'FontSize', 9);
end

% Same horizontal scale on both axes, never narrower than 15% of apogee,
% so a small drift isn't stretched into a dramatic curve.
if d.has_launch
    hs = max([abs(d.E); abs(d.N); abs(d.Etilt); abs(d.Ntilt); 0.15 * max(d.U); 5]);
    xlim(ax, [-hs hs]);
    ylim(ax, [-hs hs]);
    zlim(ax, [min(0, min(d.U)), max(1.05 * max(d.U), 1)]);
    sub = {'Horizontal: integrated accelerometer (no GPS)', 'Altitude: baro+accel estimate'};
else
    % Bench: hand moves are centimetres - same scale on all three axes,
    % sized to the data with a 5 cm floor.
    hs = 1.1 * max([abs(d.E); abs(d.N); abs(d.U); 0.05]);
    xlim(ax, [-hs hs]);  ylim(ax, [-hs hs]);  zlim(ax, [-hs hs]);
    sub = {'Bench mode: accelerometer integrated move by move,', 'velocity zeroed at each rest'};
end
xlabel(ax, 'East [m]');  ylabel(ax, 'North [m]');  zlabel(ax, 'Up [m]');
view(ax, 40, 22);
legend(ax, 'Location', 'northeastoutside');
title(ax, [{['Estimated path - ' label]}, sub], 'Interpreter', 'none');
end

function fig = plot_position(d, label)
fig = figure('Name', ['Position vs time - ' label], 'NumberTitle', 'off', 'Color', 'w');
tl = tiledlayout(fig, 4, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, ['Position vs time - ' label], 'Interpreter', 'none');
axs = gobjects(4, 1);

axs(1) = nexttile(tl);
plot(axs(1), d.t, d.E, 'LineWidth', 1.3, 'DisplayName', 'Inertial');
hold(axs(1), 'on');
plot(axs(1), d.t, d.Etilt, '--', 'Color', [0.6 0.6 0.6], 'DisplayName', 'Tilt-based');
ylabel(axs(1), 'East [m]');
legend(axs(1), 'Location', 'northwest', 'FontSize', 8);

axs(2) = nexttile(tl);
plot(axs(2), d.t, d.N, 'LineWidth', 1.3);
hold(axs(2), 'on');
plot(axs(2), d.t, d.Ntilt, '--', 'Color', [0.6 0.6 0.6]);
ylabel(axs(2), 'North [m]');

axs(3) = nexttile(tl);
plot(axs(3), d.t, d.U, 'LineWidth', 1.3, 'DisplayName', 'Estimator (baro+accel)');
hold(axs(3), 'on');
if d.has_launch
    plot(axs(3), d.t, d.ins.Uins, '--', 'Color', [0.85 0.33 0.10], 'DisplayName', 'Accel integral (check)');
else
    set(findobj(axs(3), 'Type', 'line'), 'DisplayName', 'Accel integral (bench)');
end
ylabel(axs(3), 'Altitude [m]');
legend(axs(3), 'Location', 'northwest', 'FontSize', 8);

axs(4) = nexttile(tl);
plot(axs(4), d.t, hypot(d.E, d.N), 'k', 'LineWidth', 1.3);
ylabel(axs(4), 'From pad [m]');
xlabel(axs(4), d.tlabel);

for a = axs'
    grid(a, 'on');
end
linkaxes(axs, 'x');
xlim(axs(1), [d.t(1) d.t(end)]);
add_event_lines(axs, d);
end

function fig = plot_data(d, label)
fig = figure('Name', ['Flight data - ' label], 'NumberTitle', 'off', 'Color', 'w');
tl = tiledlayout(fig, 5, 1, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, ['Flight data - ' label], 'Interpreter', 'none');
axs = gobjects(5, 1);

axs(1) = nexttile(tl);
plot(axs(1), d.t, d.alt, 'LineWidth', 1.3);
ylabel(axs(1), 'Altitude [m]');

axs(2) = nexttile(tl);
plot(axs(2), d.t, d.vel, 'LineWidth', 1.3);
yline(axs(2), 0, ':', 'HandleVisibility', 'off');
ylabel(axs(2), 'Vert. speed [m/s]');

axs(3) = nexttile(tl);
plot(axs(3), d.t, [d.ax d.ay d.az], 'LineWidth', 1);
hold(axs(3), 'on');
plot(axs(3), d.t, d.amag, 'k', 'LineWidth', 1.3);
plot(axs(3), d.t, d.a_up, '--', 'Color', [0.85 0.33 0.10], 'LineWidth', 1.1);
ylabel(axs(3), 'Accel [g]');
lgd = legend(axs(3), {'a_x (body, + toward nozzle)', 'a_y', 'a_z', '|a|', 'up, earth frame'}, ...
             'FontSize', 8);
lgd.Layout.Tile = 'east';               % beside the layout, so it never covers data

axs(4) = nexttile(tl);
m = ~isnan(d.press);
plot(axs(4), d.t(m), d.press(m), 'LineWidth', 1.3);
ylabel(axs(4), 'Pressure [hPa]');

axs(5) = nexttile(tl);
m = ~isnan(d.temp);
plot(axs(5), d.t(m), d.temp(m), 'LineWidth', 1.3);
ylabel(axs(5), 'Temp [°C]');
xlabel(axs(5), d.tlabel);

for a = axs'
    grid(a, 'on');
end
linkaxes(axs, 'x');
xlim(axs(1), [d.t(1) d.t(end)]);
add_event_lines(axs, d);
end

function fig = plot_control(d, cfg, label)
fig = figure('Name', ['Control - ' label], 'NumberTitle', 'off', 'Color', 'w');
tl = tiledlayout(fig, 3, 2, 'TileSpacing', 'compact', 'Padding', 'compact');
title(tl, {sprintf('PID gains: Kp = %g    Ki = %g    Kd = %g    (from %s)', cfg.kp, cfg.ki, cfg.kd, cfg.src), ...
           'P, I and D are rebuilt from the logged tilt with these gains; the logged output is what the flight computer commanded'}, ...
      'Interpreter', 'none', 'FontSize', 10);

axs = gobjects(5, 1);
axs(1) = nexttile(tl);
pid_axes(axs(1), d, d.tip_a, d.pitch, d.pid_p, cfg.lim_p, 'Pitch PID - input tip_a (CSV "pitch")');
axs(2) = nexttile(tl);
pid_axes(axs(2), d, d.tip_b, d.yaw, d.pid_y, cfg.lim_y, 'Yaw PID - input tip_b (CSV "roll")');
lgd = legend(axs(1), 'Orientation', 'horizontal', 'FontSize', 8);   % same entries on both axes
lgd.Layout.Tile = 'north';

axs(3) = nexttile(tl);
plot(axs(3), d.t, d.servo_p, 'LineWidth', 1.2);
ylabel(axs(3), 'Pitch servo [µs]');
axs(4) = nexttile(tl);
plot(axs(4), d.t, d.servo_y, 'LineWidth', 1.2);
ylabel(axs(4), 'Yaw servo [µs]');

axs(5) = nexttile(tl, [1 2]);
hold(axs(5), 'on');
yl = [0, max(5, 1.1 * max(d.tilt))];
shade_runs(axs(5), d.t, d.tvc, yl, [0.85 0.33 0.10]);
plot(axs(5), d.t, d.tilt, 'k', 'LineWidth', 1.3, 'DisplayName', 'Total tilt from vertical');
ylim(axs(5), yl);
ylabel(axs(5), 'Tilt [deg]');
xlabel(axs(5), d.tlabel);
legend(axs(5), 'Location', 'northwest', 'FontSize', 8);

for a = axs'
    grid(a, 'on');
end
linkaxes(axs, 'x');
% Zoom to the steering window when there is one
if any(d.tvc)
    xlim(axs(1), [d.t(find(d.tvc, 1)) - 1, d.t(find(d.tvc, 1, 'last')) + 2]);
else
    xlim(axs(1), [d.t(1) d.t(end)]);
end
add_event_lines(axs, d);
end

function pid_axes(ax, d, input, r, logged, lim, ttl)
hold(ax, 'on');
plot(ax, d.t, input,  'Color', 'k',                 'LineWidth', 1.4, 'DisplayName', 'Input: tilt (error = -tilt)');
plot(ax, d.t, r.P,    'Color', [0.00 0.45 0.74],    'LineWidth', 1.0, 'DisplayName', 'P = Kp·e');
plot(ax, d.t, r.I,    'Color', [0.93 0.55 0.10],    'LineWidth', 1.2, 'DisplayName', 'I = Ki·∫e dt');
plot(ax, d.t, r.D,    'Color', [0.49 0.18 0.56 0.6], 'LineWidth', 0.8, 'DisplayName', 'D = Kd·de/dt');
plot(ax, d.t, logged, 'Color', [0.90 0.00 0.00],    'LineWidth', 1.6, 'DisplayName', 'Logged output (nozzle deg)');
yline(ax, [-lim lim], ':', 'Color', [0.5 0.5 0.5], 'HandleVisibility', 'off');
title(ax, ttl, 'Interpreter', 'none', 'FontWeight', 'normal');
ylabel(ax, 'deg');
end

function shade_runs(ax, t, mask, yl, color)
% One translucent band per run of true values in mask.
edges = diff([false; mask(:); false]);
starts = find(edges == 1);
stops  = find(edges == -1) - 1;
for k = 1:numel(starts)
    x0 = t(starts(k));  x1 = t(stops(k));
    h = patch(ax, [x0 x1 x1 x0], [yl(1) yl(1) yl(2) yl(2)], color, ...
              'FaceAlpha', 0.15, 'EdgeColor', 'none', 'DisplayName', 'TVC steering');
    if k > 1
        h.HandleVisibility = 'off';
    end
end
end

function add_event_lines(axs, d)
for k = 1:numel(d.events)
    x = d.t(d.events(k).i);
    for j = 1:numel(axs)
        if j == 1
            xline(axs(j), x, ':', d.events(k).name, 'Color', [0.35 0.35 0.35], ...
                  'FontSize', 8, 'LabelVerticalAlignment', 'bottom', 'HandleVisibility', 'off');
        else
            xline(axs(j), x, ':', 'Color', [0.35 0.35 0.35], 'HandleVisibility', 'off');
        end
    end
end
end
