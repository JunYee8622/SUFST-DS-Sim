function [pts, refl, tFire, ptRef, nEcho] = pandar40p_scan(cfg, scene, pose0, twist, Ts, stream)
% PANDAR40P_SCAN  One sweep of a Hesai Pandar40P over a flat track with cones.
%
% Inputs
%   cfg     from pandar40p_config
%   scene   struct: xy [n x 2] object positions (world), geom [n x 3] [rBottom rTop height],
%           type [n x 1] string (blue, yellow, orange_small, orange_big, distractor_stack, timekeeping)
%   pose0   [x y yaw] car pose point at the START of the sweep (world, rad)
%   twist   [vx vy yawRate] of the car during the sweep, body frame [m/s m/s rad/s]
%   Ts      sweep period [s] (0.1 = 10 Hz)
%   stream  RandStream (optional)
%
% Outputs ([40 x nCol]; nCol = 1800 at 10 Hz, 3600 in dual return: odd = last, even = strongest)
%   pts     [40 x nCol x 3] points as the driver reports them: each in the sensor frame at
%           the moment it was fired (NOT motion-corrected), x fwd, y left, z up. NaN = none
%   refl    reflectivity field 0..255, as in the UDP packet
%   tFire   firing time of each point, from the start of the sweep [s]
%   ptRef   the same returns moved into the sensor frame at the start of the sweep (true motion)
%   nEcho   [40 x nBlocks] number of detectable echoes of each firing
%
% How one measurement is made
%   1. Firing time and direction of every channel from the manual's tables (App. A, B),
%      from where the (moving) sensor is at that instant.
%   2. The beam has a width: 3 x 3 weighted sub-rays are traced to the ground and the cones.
%   3. Each sub-ray returns power ~ weight x reflectivity x cos(incidence) / range^2.
%   4. Sub-returns that are close in range overlap into one echo at their power-weighted range
%      (so a beam clipping a cone edge in front of something near gives a point in between).
%   5. An echo is detected if its power passes the channel's limit, set by the manual's
%      ranging capability ("200 m at 10 % or 20 % reflectivity"), with a soft edge.
%   6. Strongest / last / dual return is chosen; range noise, 4 mm steps and the 1-byte
%      reflectivity reading are applied.
%
% Not modelled: sunlight noise points, rain / fog / dirt, retro-reflector ghosts, the car's
% own body, pitch / roll / vibration, non-flat ground, the sensor's optional filters.

if nargin < 6 || isempty(stream), stream = RandStream('mt19937ar', 'Seed', cfg.seed); end

nCh  = numel(cfg.elev);
nBlk = round(Ts / cfg.blockPeriod);
step = 360 / nBlk;                       % azimuth between blocks [deg]
spin = 360 / Ts;                         % [deg/s]
nB   = nCh * nBlk;                       % firings in one sweep
vx = twist(1);  vy = twist(2);  om = twist(3);
h  = cfg.sensorPos(3);

%% 1. when and where every firing happens
dtFire = cfg.fireOffset(:) * 1e-6;                              % [nCh x 1]
tF     = (1:nBlk) * (Ts / nBlk) + dtFire;                       % [nCh x nBlk]
alpha0 = -cfg.scanStartAz;                                      % Hesai azimuth (clockwise) of block 1
alpha  = alpha0 + (0:nBlk - 1) * step + cfg.azOffset(:) + dtFire * spin;
psi    = -alpha * pi / 180;                                     % ISO azimuth of each firing [rad]
theta  = repmat(cfg.elev(:) * pi / 180, 1, nBlk);

[ox, oy] = sensorMotion(tF(:)', vx, vy, om, cfg.sensorPos);     % sensor position, sweep-start sensor frame
phi = psi(:)' + om * tF(:)';                                    % beam heading in that frame
th  = theta(:)';

%% 2. sub-rays across the beam (3-point Gauss rule in each direction)
u  = [-sqrt(3) 0 sqrt(3)];  wu = [1 4 1] / 6;
[dh, dv] = meshgrid(u * cfg.divH / 4, u * cfg.divV / 4);
[wh, wv] = meshgrid(wu, wu);
dh = dh(:);  dv = dv(:);  w = wh(:) .* wv(:);
nS = numel(w);

%% cones and other objects
yaw = pose0(3);  c = cos(yaw);  s = sin(yaw);
s0  = [pose0(1) + c * cfg.sensorPos(1) - s * cfg.sensorPos(2), ...
       pose0(2) + s * cfg.sensorPos(1) + c * cfg.sensorPos(2)];
rel = double(scene.xy) - s0;
obj = [c * rel(:, 1) + s * rel(:, 2), -s * rel(:, 1) + c * rel(:, 2)];   % sweep-start sensor frame
travel = hypot(vx, vy) * Ts + abs(om) * Ts * hypot(cfg.sensorPos(1), cfg.sensorPos(2));
elevDeg = cfg.elev(:);
types = string(scene.type);

reach = cell(size(obj, 1), 1);          % firings that can reach each object
for k = 1:size(obj, 1)
    rb = scene.geom(k, 1);  rt = scene.geom(k, 2);  H = scene.geom(k, 3);
    d0 = hypot(obj(k, 1), obj(k, 2));
    if d0 > cfg.maxRange + travel + rb, continue; end

    % which firings can reach it: solve for the block in which each channel faces the object,
    % using where the sensor is at that moment (two passes)
    t = Ts / 2 * ones(nCh, 1);
    for pass = 1:2
        [sx, sy] = sensorMotion(t, vx, vy, om, cfg.sensorPos);
        bx = obj(k, 1) - sx;  by = obj(k, 2) - sy;
        beta = (atan2(by, bx) - om * t) * 180 / pi;             % bearing in the turning sensor frame
        col  = mod(-beta - alpha0 - cfg.azOffset(:), 360) / step;
        t    = col * (Ts / nBlk);
    end
    dist = hypot(bx, by);

    near = max(dist - rb - 0.05, 0.05);
    far  = dist + rb + 0.05;
    top  = atan2d(H - h, near);  if H < h, top = atan2d(H - h, far); end
    bot  = atan2d(-h, near);
    ch   = find(elevDeg >= bot - 0.5 & elevDeg <= top + 0.5);
    if isempty(ch), continue; end

    half = asind(min(1, (rb + 0.05) / max(min(dist(ch)), 0.05)));
    W    = min(ceil(half / step) + 4, floor((nBlk - 1) / 2));
    cols = mod(round(col(ch)) + (-W:W), nBlk) + 1;              % [numel(ch) x 2W+1]
    reach{k} = reshape(ch + (cols - 1) * nCh, 1, []);
end

%% 3. bare ground: the same for every firing of a channel, so work it out once per channel
dzG = sin(cfg.elev(:)' * pi / 180 + dv);                        % [nS x nCh]
tG  = inf(nS, nCh);
tG(dzG < 0) = h ./ -dzG(dzG < 0);
tG(tG > cfg.maxRange + cfg.mergeGap) = inf;
pG  = w .* (cfg.refl.ground * max(-dzG, 0)) ./ tG.^2;
pG(~isfinite(tG)) = 0;
twG = pG .* tG;
twG(~isfinite(tG)) = 0;
S = zeros(nS, nB);                       % returned power of each echo
R = nan(nS, nB);                         % and its range
S(1, :) = repmat(sum(pG, 1), 1, nBlk);
R(1, :) = repmat(sum(twG, 1) ./ sum(pG, 1), 1, nBlk);

%% 4. firings that can reach an object: trace every sub-ray
U  = unique([reach{:}, zeros(1, 0)]);
nU = numel(U);
if nU > 0
    pos = zeros(1, nB);
    pos(U) = 1:nU;                       % firing number -> column in the arrays below
    el  = th(U) + dv;                    % [nS x nU]
    az  = phi(U) + dh ./ cos(th(U));
    dzU = sin(el);
    dxU = cos(el) .* cos(az);
    dyU = cos(el) .* sin(az);

    chU  = mod(U - 1, nCh) + 1;
    tHit = tG(:, chU);                   % nearest surface along each sub-ray (so far the ground)
    rc   = cfg.refl.ground * max(-dzU, 0);   % reflectivity x cos(incidence) there
    id   = zeros(nS, nU);                % which surface (-1 ground, k object)
    id(isfinite(tHit)) = -1;

    for k = find(~cellfun(@isempty, reach))'
        ix = reach{k};
        rb = scene.geom(k, 1);  rt = scene.geom(k, 2);  H = scene.geom(k, 3);
        px = ox(ix) - obj(k, 1);  py = oy(ix) - obj(k, 2);          % ray origin relative to the cone axis
        j  = pos(ix);
        ux = dxU(:, j);  uy = dyU(:, j);  uz = dzU(:, j);
        kk = (rb - rt) / H;                                          % radius lost per metre of height
        A0 = rb - kk * h;
        B0 = -kk * uz;
        qa = ux.^2 + uy.^2 - B0.^2;
        qb = 2 * (px .* ux + py .* uy - A0 * B0);
        qc = px.^2 + py.^2 - A0^2;
        disc = qb.^2 - 4 * qa .* qc;
        sq = sqrt(max(disc, 0));
        t1 = (-qb - sq) ./ (2 * qa);
        z1 = h + t1 .* uz;
        side = disc >= 0 & t1 > 0 & z1 >= 0 & z1 <= H;
        tS = inf(size(uz));
        tS(side) = t1(side);
        % top face (only visible from above)
        tT = (H - h) ./ uz;
        onTop = uz < 0 & H < h & hypot(px + tT .* ux, py + tT .* uy) <= rt;
        useTop = onTop & tT < tS;
        tS(useTop) = tT(useTop);

        hit = tS < tHit(:, j);
        if ~any(hit(:)), continue; end
        z  = h + tS .* uz;
        nx = px + tS .* ux;  ny = py + tS .* uy;
        nz = (rb - kk * z) * kk;
        cosI = abs(ux .* nx + uy .* ny + uz .* nz) ./ sqrt(nx.^2 + ny.^2 + nz.^2);
        cosI(useTop) = abs(uz(useTop));
        rho = reflectivityAt(cfg, types(k), z);

        cur = tHit(:, j);  cur(hit) = tS(hit);        tHit(:, j) = cur;
        cur = rc(:, j);    cur(hit) = rho(hit) .* cosI(hit);  rc(:, j) = cur;
        cur = id(:, j);    cur(hit) = k;              id(:, j) = cur;
    end

    % returned power, and sub-returns grouped into echoes
    tHit(tHit > cfg.maxRange + cfg.mergeGap) = inf;
    pw = w .* rc ./ tHit.^2;                  % 0 where nothing was hit
    pw(~isfinite(tHit)) = 0;

    fin = isfinite(tHit);
    tw  = pw .* tHit;
    tw(~fin) = 0;

    % a firing whose sub-rays all met the same surface (nearly all of them) is simply one echo
    SU = zeros(nS, nU);
    RU = nan(nS, nU);
    SU(1, :) = sum(pw, 1);
    RU(1, :) = sum(tw, 1) ./ SU(1, :);

    % the rest (edges: two or more surfaces in one beam) are split into echoes by range
    lo = id;  lo(~fin) = inf;
    hi = id;  hi(~fin) = -inf;
    mixed = find(min(lo, [], 1) < max(hi, [], 1));
    nM = numel(mixed);
    if nM > 0
        [ts, ord] = sort(tHit(:, mixed), 1);
        ord = ord + (0:nM - 1) * nS;
        pm  = pw(:, mixed);  pm = pm(ord);
        im  = id(:, mixed);  im = im(ord);
        newEcho = [false(1, nM); diff(ts, 1, 1) > cfg.mergeGap & im(2:end, :) ~= im(1:end - 1, :)];
        slot = cumsum(newEcho, 1) + 1 + (0:nM - 1) * nS;
        f    = isfinite(ts);
        Sm   = reshape(accumarray(slot(f), pm(f), [nS * nM, 1]), nS, nM);
        St   = reshape(accumarray(slot(f), pm(f) .* ts(f), [nS * nM, 1]), nS, nM);
        SU(:, mixed) = Sm;
        RU(:, mixed) = St ./ Sm;
    end
    S(:, U) = SU;
    R(:, U) = RU;
end

%% 5. detection
limit = cfg.detectAt * cfg.capRefl(:) / cfg.capRange^2;
maxR  = min(cfg.instRange(:), cfg.maxRange);
e     = find(S > 0);                                    % echoes that exist
chE   = mod(floor((e - 1) / nS), nCh) + 1;
pDet  = 1 ./ (1 + (S(e) ./ limit(chE)).^(-1 / cfg.detectWidth));
det   = false(nS, nB);
det(e) = rand(stream, numel(e), 1) < pDet & R(e) >= cfg.minRange & R(e) <= maxR(chE);
azIso  = mod(psi(:)' * 180 / pi + 180, 360) - 180;      % direction of each firing, 0 = front
det(:, azIso < cfg.azFov(1) - 1e-9 | azIso > cfg.azFov(2) + 1e-9) = false;
nEcho = reshape(sum(det, 1), nCh, nBlk);

%% 6. return mode
sS = S;  sS(~det) = 0;
[~, jStrong] = max(sS, [], 1);
sR = R;  sR(~det) = -inf;
[~, jLast] = max(sR, [], 1);
any1 = any(det, 1);
switch cfg.returnMode
    case 'strongest'
        pick = jStrong;  ok = any1;
    case 'last'
        pick = jLast;    ok = any1;
    case 'dual'
        same = jStrong == jLast;
        sS(jLast + (0:nB - 1) * nS) = 0;                  % second strongest where last = strongest
        [s2, j2] = max(sS, [], 1);
        jEven = jStrong;  jEven(same) = j2(same);
        okEven = any1 & (~same | s2 > 0);
        pick = [jLast; jEven];  ok = [any1; okEven];
end
nRet = size(pick, 1);

lin = pick + (0:nB - 1) * nS;                             % [nRet x nB]
Rm  = R(lin);  Sm = S(lin);
Rm(~ok) = NaN;  Sm(~ok) = NaN;

sigma = cfg.sigmaRange * ones(size(Rm));
sigma(Rm < 1) = cfg.sigmaRangeNear;
Rmeas = round((Rm + sigma .* randn(stream, size(Rm))) / cfg.rangeStep) * cfg.rangeStep;

pct = 100 * Sm .* Rm.^2 .* (1 + cfg.sigmaRefl * randn(stream, size(Rm)));   % reflectivity reading [%]
if strcmp(cfg.reflMapping, 'linear')
    field = min(max(round(pct), 0), 255);
else
    field = round(interp1(cfg.nonlinearTable, 0:254, min(max(pct, 0), cfg.nonlinearTable(end))));
end
field(~ok) = 0;

%% organised output: one column per block (two in dual return: last, strongest)
nCol  = nBlk * nRet;
pts   = nan(nCh, nCol, 3, 'single');
ptRef = nan(nCh, nCol, 3, 'single');
refl  = zeros(nCh, nCol, 'single');
tFire = zeros(nCh, nCol, 'single');
cth = cos(th);  sth = sin(th);
cp  = cos(psi(:)');  sp = sin(psi(:)');
cf  = cos(phi);      sf = sin(phi);
for m = 1:nRet
    cc = m:nRet:nCol;
    r  = Rmeas(m, :);
    pts(:, cc, 1)   = reshape(r .* cth .* cp, nCh, nBlk);
    pts(:, cc, 2)   = reshape(r .* cth .* sp, nCh, nBlk);
    pts(:, cc, 3)   = reshape(r .* sth, nCh, nBlk);
    ptRef(:, cc, 1) = reshape(ox + r .* cth .* cf, nCh, nBlk);
    ptRef(:, cc, 2) = reshape(oy + r .* cth .* sf, nCh, nBlk);
    ptRef(:, cc, 3) = reshape(r .* sth, nCh, nBlk);
    refl(:, cc)     = reshape(field(m, :), nCh, nBlk);
    tFire(:, cc)    = tF;
end
end

%% ------------------------------------------------------------------------
function [dx, dy] = sensorMotion(t, vx, vy, om, sensorPos)
% sensor position at time t, in the sensor frame at t = 0 (constant speed and yaw rate);
% the lever arm makes the sensor swing when the car yaws
wt = om * t;
c = cos(wt);  s = sin(wt);
if abs(om) > 1e-6
    dx = (vx * s - vy * (1 - c)) / om;
    dy = (vx * (1 - c) + vy * s) / om;
else
    dx = vx * t;
    dy = vy * t;
end
dx = dx + (c - 1) * sensorPos(1) - s * sensorPos(2);
dy = dy + s * sensorPos(1) + (c - 1) * sensorPos(2);
end

function rho = reflectivityAt(cfg, type, z)
% surface reflectivity of an object at height z (matrix)
f = cfg.refl;
switch type
    case "blue",          body = f.blueBody;    stripe = f.white;  bands = cfg.stripeSmall;
    case "yellow",        body = f.yellowBody;  stripe = f.black;  bands = cfg.stripeSmall;
    case "orange_small",  body = f.orangeBody;  stripe = f.white;  bands = cfg.stripeSmall;
    case "orange_big",    body = f.orangeBody;  stripe = f.white;  bands = cfg.stripeBig;
    case "distractor_stack", body = f.distractor; stripe = f.distractor; bands = zeros(0, 2);
    otherwise,            body = f.timing;      stripe = f.timing; bands = zeros(0, 2);
end
rho = body * ones(size(z));
for b = 1:size(bands, 1)
    rho(z >= bands(b, 1) & z <= bands(b, 2)) = stripe;
end
end
