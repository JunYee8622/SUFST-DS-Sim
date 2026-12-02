function test_pandar40p()
% TEST_PANDAR40P  Checks the Pandar40P model against the manual and simple geometry.
% Run in MATLAB from Environment_v1:   test_pandar40p
% It needs no Simulink, Unreal or Python. It does not compare with a real sensor.

fails = 0;
quiet = {'sigmaRange', 0, 'sigmaRangeNear', 0, 'sigmaRefl', 0};
cfg = pandar40p_config(quiet{:});
h = cfg.sensorPos(3);
none = struct('xy', zeros(0, 2), 'geom', zeros(0, 3), 'type', strings(0, 1));
still = [0 0 0];

%% sizes, firing times, azimuth
[p, refl, t] = pandar40p_scan(cfg, none, [0 0 0], still, 0.1);
check(isequal(size(p), [40 1800 3]), '40 x 1800 firings at 10 Hz');
check(min(t(:)) > 0 && max(t(:)) <= 0.1, 'every firing time lies inside the sweep');
check(abs((t(1, 5) - t(8, 5)) - (-42.22 + 54.67) * 1e-6) < 1e-7, 'channel firing offsets (ch 1 vs ch 8)');
az = atan2d(p(:, :, 2), p(:, :, 1));
k = find(all(isfinite(az([30 32], :)), 1), 1);
d78 = wrap(atan2d(p(26, k, 2), p(26, k, 1)) - atan2d(p(27, k, 2), p(27, k, 1)));
want = -((-5.208) - (-1.042)) + (-(-25.19) + (-48.76)) * 1e-6 * 3600;   % ISO sense is minus Hesai
check(abs(d78 - (-want)) < 0.01 || abs(d78 - want) < 0.01, 'azimuth offsets between channels 26 and 27');
a1 = atan2d(p(40, 1, 2), p(40, 1, 1));  a2 = atan2d(p(40, 451, 2), p(40, 451, 1));
check(abs(wrap(a2 - a1) + 90) < 0.01, 'spins clockwise: 450 blocks later = 90 deg to the right');

%% ground
r = vecnorm(p, 2, 3);
check(abs(median(r(40, :)) - h / sind(25)) < 0.01, 'bottom beam meets the ground at h / sin 25');
check(abs(median(r(27, :)) - h / sind(5)) < 0.02, '-5 deg beam meets the ground at h / sin 5');
check(all(isnan(r(1:12, :)), 'all'), 'level and upward beams see nothing over bare ground');
check(abs(median(refl(40, :)) - round(100 * cfg.refl.ground * sind(25))) <= 1, ...
    'ground reflectivity reading = reflectivity x cos(incidence), field in %');
check(all(mod(double(r(isfinite(r))) + 1e-4, 0.004) < 3e-4), 'distances come in 4 mm steps');

f = pandar40p_scan(pandar40p_config(quiet{:}, 'azFov', [-90 90]), none, [0 0 0], still, 0.1);
x = f(:, :, 1);
check(all(x(isfinite(x)) > -0.05) && nnz(isfinite(x)) > 0, 'azFov keeps only the chosen directions');

%% one blue cone 10 m ahead of the sensor
cone = struct('xy', [10 + cfg.sensorPos(1), 0], 'geom', [0.105 0.020 0.325], 'type', "blue");
[p, refl] = pandar40p_scan(cfg, cone, [0 0 0], still, 0.1);
[q, I] = onObject(p, refl, [10 0], 0.25, -h + 0.02);
rad = 0.105 - (0.085 / 0.325) * (q(:, 3) + h);
res = hypot(q(:, 1) - 10, q(:, 2)) - rad;
check(size(q, 1) >= 5 && size(q, 1) <= 40, sprintf('a cone at 10 m gets a few returns (%d)', size(q, 1)));
check(median(abs(res)) < 0.01, sprintf('returns lie on the cone surface (median %.1f mm)', 1000 * median(abs(res))));
zc = q(:, 3) + h;
onStripe = zc > 0.13 & zc < 0.19;  onBody = zc < 0.10 | zc > 0.22;
if any(onStripe) && any(onBody)
    check(median(I(onStripe)) > 2 * median(I(onBody)), sprintf( ...
        'white stripe reads brighter than the blue body (%g vs %g)', median(I(onStripe)), median(I(onBody))));
end
n = zeros(1, 4);  ds = [5 10 20 30];
for j = 1:4
    cone.xy = [ds(j) + cfg.sensorPos(1), 0];
    [p, refl] = pandar40p_scan(cfg, cone, [0 0 0], still, 0.1);
    n(j) = size(onObject(p, refl, [ds(j) 0], 0.25, -h + 0.02), 1);
end
fprintf('       returns on one small blue cone at 5 / 10 / 20 / 30 m: %d / %d / %d / %d\n', n);
check(all(diff(n) < 0), 'point count on a cone falls with distance');

%% detection limit: the manual's ranging capability
far = pandar40p_config(quiet{:}, 'maxRange', 200);
for rho = [0.20 0.005]
    far.refl.timing = rho;
    wall = struct('xy', [100 + far.sensorPos(1), 0], 'geom', [3 3 12], 'type', "timekeeping");
    p = pandar40p_scan(far, wall, [0 0 0], still, 0.1);
    q = p(12, :, 1);  got = nnz(q > 90 & q < 105);     % channel 12, level, 10 % class
    if rho == 0.20
        check(got >= 15, sprintf('level channel sees a 20 %% target at 97 m (%d returns)', got));
    else
        check(got <= 2, sprintf('level channel loses a 0.5 %% target at 97 m, past its limit of about 58 m (%d returns)', got));
    end
end

%% beam clipping an edge: mixed points and dual return
two = struct('xy', [[10; 10.4] + cfg.sensorPos(1), [0; 0]], 'geom', [0.105 0.020 0.325; 0.8 0.8 1.5], ...
             'type', ["blue"; "timekeeping"]);
two.xy(2, 1) = 11.25 + cfg.sensorPos(1);                 % wall surface 0.45 m behind the cone axis
mix = pandar40p_config(quiet{:}, 'divH', 0.012, 'divV', 0.006);
dense = 0;
for seed = 1:3
    p = pandar40p_scan(mix, two, [0 0 0], still, 0.1, RandStream('mt19937ar', 'Seed', seed));
    x = p(:, :, 1);  y = p(:, :, 2);  z = p(:, :, 3);
    between = abs(y) < 0.15 & z > -h + 0.03 & z < -h + 0.30 & x > 10.12 & x < 10.40;
    dense = dense + nnz(between);
end
check(dense > 0, sprintf('a beam clipping an edge gives a point between the two surfaces (%d)', dense));

dual = pandar40p_config(quiet{:}, 'returnMode', 'dual');
cone.xy = [8 + cfg.sensorPos(1), 0];
p = pandar40p_scan(dual, cone, [0 0 0], still, 0.1);
check(size(p, 2) == 3600, 'dual return doubles the blocks');
r = vecnorm(p, 2, 3);
last = r(:, 1:2:end);  even = r(:, 2:2:end);
both = isfinite(last) & isfinite(even);
check(nnz(both) > 0 && all(abs(last(both) - even(both)) > 0.3), ...
    sprintf('dual return: two different echoes on cone edges (%d firings)', nnz(both)));

%% motion: the cloud smears, the reference cloud does not
cone.xy = [10 + cfg.sensorPos(1), 3];
p0 = pandar40p_scan(cfg, cone, [0 0 0], still, 0.1);
[p1, ~, t1, ref] = pandar40p_scan(cfg, cone, [0 0 0], [15 0 0], 0.1);
a = onObject(p0, zeros(40, 1800), [10 3], 0.3, -h + 0.02);
b = onObject(ref, zeros(40, 1800), [10 3], 0.3, -h + 0.02);
m = p1(:, :, 3) > -h + 0.02 & abs(p1(:, :, 2) - 3) < 0.3 & p1(:, :, 1) > 7 & p1(:, :, 1) < 11;
shift = 10 - median(p1(find(m) + 0));
want = 15 * median(t1(m));
check(abs(mean(b(:, 1)) - mean(a(:, 1))) < 0.05, 'reference cloud keeps the cone where it was at the sweep start');
check(abs(shift - want) < 0.15, sprintf('at 15 m/s the measured cone is %.2f m closer (speed x firing time %.2f m)', shift, want));

%% nothing is skipped: compare with a plain ray cast of every firing against every object
% (zero beam width, every hit detected, cylinders, car driving and turning)
thin = pandar40p_config(quiet{:}, 'divH', 0, 'divV', 0, 'detectAt', 1e-9, 'maxRange', 60);
rs = RandStream('mt19937ar', 'Seed', 3);
n = 60;
ang = 2 * pi * rand(rs, n, 1);  rad = 1.5 + 30 * rand(rs, n, 1);
cyl = struct('xy', [rad .* cos(ang) + thin.sensorPos(1), rad .* sin(ang)], ...
             'geom', repmat([0.12 0.12 0.6], n, 1), 'type', repmat("distractor_stack", n, 1));
tw = [12 0.5 0.6];
[~, ~, t, ref] = pandar40p_scan(thin, cyl, [0 0 0], tw, 0.1);
got = double(vecnorm(ref - cat(3, originX(double(t), tw, thin), originY(double(t), tw, thin), zeros(size(t))), 2, 3));
step = 360 / size(t, 2);
alpha = -thin.scanStartAz + (0:size(t, 2) - 1) * step + thin.azOffset(:) + thin.fireOffset(:) * 1e-6 * 3600;
head = -alpha * pi / 180 + tw(3) * double(t);
el = repmat(thin.elev(:) * pi / 180, 1, size(t, 2));
ux = cos(el) .* cos(head);  uy = cos(el) .* sin(head);  uz = sin(el);
px = originX(double(t), tw, thin);  py = originY(double(t), tw, thin);
want = inf(size(t));
g = uz < 0;  want(g) = h ./ -uz(g);
for j = 1:n
    qx = px - (cyl.xy(j, 1) - thin.sensorPos(1));  qy = py - cyl.xy(j, 2);
    qa = ux.^2 + uy.^2;  qb = 2 * (qx .* ux + qy .* uy);  qc = qx.^2 + qy.^2 - 0.12^2;
    D = qb.^2 - 4 * qa .* qc;
    tc = (-qb - sqrt(max(D, 0))) ./ (2 * qa);
    zc = h + tc .* uz;
    m = D >= 0 & tc > 0 & zc >= 0 & zc <= 0.6;
    want(m) = min(want(m), tc(m));
    tt = (0.6 - h) ./ uz;                                       % top face (above the sensor: from below never)
    m = uz < 0 & h > 0.6 & hypot(qx + tt .* ux, qy + tt .* uy) <= 0.12;
    want(m) = min(want(m), tt(m));
end
want(want > 60 | want < thin.minRange) = NaN;
agree = (isnan(want) & isnan(got)) | abs(want - got) < 0.01;
check(mean(agree(:)) > 0.9999, sprintf('matches a ray cast of every firing against every object (%d of %d differ)', ...
    nnz(~agree), numel(agree)));

%% repeatable, and fast enough
c2 = pandar40p_config;
x1 = pandar40p_scan(c2, cone, [0 0 0], still, 0.1);
x2 = pandar40p_scan(c2, cone, [0 0 0], still, 0.1);
check(isequaln(x1, x2), 'the same seed gives the same scan');
n = 100;  rs = RandStream('mt19937ar', 'Seed', 5);
many = struct('xy', [40 * rand(rs, n, 1), 20 * rand(rs, n, 1) - 10], ...
              'geom', repmat([0.105 0.020 0.325], n, 1), 'type', repmat("yellow", n, 1));
pandar40p_scan(c2, many, [0 0 0], [10 0 0.3], 0.1);
tic;  for j = 1:5, pandar40p_scan(c2, many, [0 0 0], [10 0 0.3], 0.1); end
fprintf('       one scan with 100 cones: %.0f ms\n', 200 * toc);

if fails
    error('test_pandar40p: %d check(s) failed', fails);
end
fprintf('test_pandar40p: all checks passed\n');

    function check(ok, what)
        if ok, fprintf('  ok   %s\n', what); else, fprintf('  FAIL %s\n', what); fails = fails + 1; end
    end
end

function [q, I] = onObject(p, refl, xy, radius, zMin)
x = p(:, :, 1);  y = p(:, :, 2);  z = p(:, :, 3);
m = hypot(x - xy(1), y - xy(2)) < radius & z > zMin;
q = double([x(m) y(m) z(m)]);
I = double(refl(m));
end

function x = originX(t, tw, cfg)
% sensor position at time t in the sweep-start sensor frame (car driving at tw = [vx vy yawRate])
w = tw(3);  s = cfg.sensorPos;
x = (tw(1) * sin(w * t) - tw(2) * (1 - cos(w * t))) / w + (cos(w * t) - 1) * s(1) - sin(w * t) * s(2);
end

function y = originY(t, tw, cfg)
w = tw(3);  s = cfg.sensorPos;
y = (tw(1) * (1 - cos(w * t)) + tw(2) * sin(w * t)) / w + sin(w * t) * s(1) + (cos(w * t) - 1) * s(2);
end

function a = wrap(a)
a = mod(a + 180, 360) - 180;
end
