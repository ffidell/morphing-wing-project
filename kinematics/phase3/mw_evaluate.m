function M = mw_evaluate(p, o, mode)
% MW_EVALUATE  Scores one design. mode = 'fast' (few poses, for the search) or 'full' (whole sweep).
% Hard rules -> M.viol (0 = all pass). Goals -> M.peakFact, M.peakPin and the other fields.
M = struct('feasible', false, 'viol', 10, 'v_asm', 1, 'v_fwd', 0, 'v_aft', 0, 'v_fit', 0, ...
    'reason', '', 'peakFact', NaN, 'peakPin', NaN, 'peakFactTyp', NaN, 'uneven', NaN, ...
    'stroke', NaN, 'minGap', NaN, 'front', NaN, 'mass', NaN, 'defl', NaN, 'freeplay', NaN, ...
    'score', NaN, 'reach', NaN, 'peakPinName', '', 'peakFactCase', 0, 'skinStrainMax', NaN, ...
    'v_shape', 0, 'shapeDev', NaN, 'v_trans', 0, 'railAng', NaN, 'transMin', NaN, 'peakRailN', NaN, ...
    'peakLock', NaN, 'sumPin', NaN, 'pinPeaks', nan(1,6), 'back', NaN, 'hw', [], 'tailFit', [], 'nStall', 0, 'v_belt', 0, 'beltPeak', NaN, 'beltDk', NaN, ...
    'v_roller', 0, 'rollLenUp', NaN, 'rollDk', NaN, 'rollTravel', NaN, 'rollTension', NaN, ...
    'v_rubber', 0, 'rubNeedRatio', NaN, 'rubDk', NaN, 'rubLen', [NaN NaN], 'rubTravel', [NaN NaN]);
fast = strcmp(mode, 'fast');
% roller slot: a design that cannot be assembled or toggles gets 20 more, so it always ranks below one that
% assembles but stretches the upper skin (that violation is compressed with log1p below)
rpen = 20 * strcmp(p.skin.type, 'roller_slot');
M.viol = M.viol + rpen;
if fast, p.fit.n_link_samples = o.fast_link_samples; end
try
    G = mw_setup(p);
catch
    M.reason = 'cannot be assembled at neutral';  return
end
dmin = p.sweep.delta_min_deg;  dmax = p.sweep.delta_max_deg;
if fast, dOp = o.fast_deltas; else, dOp = linspace(dmin, dmax, p.sweep.n_points); end
dExtra = linspace(dmax, o.reach_deg, 6);  dExtra = dExtra(2:end);
dAll = [dOp, dExtra];
n = numel(dAll);  S = cell(1, n);  st = zeros(1, n);  Ax = zeros(1, n);
for i = 1:n
    S{i} = mw_pose(G, dAll(i));
    if ~S{i}.ok
        if i > 1, M.reach = dAll(i-1); else, M.reach = dmin; end
        M.v_asm = 1 + (o.reach_deg - M.reach) / (o.reach_deg - dmin);
        M.viol = 5 * M.v_asm + rpen;  M.reason = sprintf('cannot reach %.0f deg', dAll(i));  return
    end
    st(i) = S{i}.stroke;  Ax(i) = S{i}.A(1);
end
M.reach = o.reach_deg;  M.v_asm = 0;
if strcmp(p.skin.type, 'belt') && (~isfield(G, 'belt') || isempty(G.belt) || ~G.belt.ok)
    M.v_asm = 1;  M.viol = 5;  M.reason = 'does not assemble at every belt angle (0.5 deg steps)';  return
end
roller = strcmp(p.skin.type, 'roller_slot');
if roller && (~isfield(G, 'roller') || isempty(G.roller) || ~G.roller.ok)
    M.v_asm = 1;  M.viol = 5 + rpen;  M.reason = 'does not assemble at every roller-slot angle (0.5 deg steps)';  return
end
rubber = strcmp(p.skin.type, 'rubber_slot');
if rubber && (~isfield(G, 'rubber') || isempty(G.rubber) || ~G.rubber.ok)
    M.v_asm = 1;  M.viol = 5;  M.reason = 'does not assemble at every hidden-rubber angle (0.5 deg steps)';  return
end
if any(diff(st) <= 0)
    M.v_asm = 1;  M.viol = 5 + rpen;  M.reason = 'toggle point inside the required range';  return
end
nOp = numel(dOp);
M.stroke = st(nOp) - st(1);
% rule: rear spar. Every point fixed to the structure (pivot C and the slider's travel, plus any screw
% body ahead of it) must sit aft of the rear spar, and the slider must stay ahead of the flexible section.
sa = 0;  if isfield(o, 'screw_ahead_mm'), sa = o.screw_ahead_mm; end
M.front = min(min(Ax) - sa, S{1}.C(1)) / G.c;           % most forward fixed point [fraction of chord]
M.back  = max(Ax) / G.c;                               % most aft slider position
if isfield(o, 'use_spar_rule') && o.use_spar_rule
    M.v_fwd = max(0, o.spar_frac - M.front) * 10;
    M.v_aft = max(0, (max(Ax) - G.xs) / G.c) * 10;
end
% rule: fit over the operating range. In 'sized' mode this first pass checks centrelines only; the real
% hardware sizes are checked after the forces are known (below).
pr = zeros(nOp, 6);  lr = zeros(nOp, 9);
for i = 1:nOp
    F = mw_fit(G, p, S{i});  pr(i,:) = F.pinRatio;  lr(i,:) = F.linkRatio;
end
M.minGap = min([pr(:); lr(:)]);
M.v_fit = max(0, 1 - M.minGap);
% rule: the tail must follow the reference path the air loads were computed for
dev = 0;
for i = 1:nOp
    dev = max(dev, norm(0.5*(S{i}.T + S{i}.E) - mw_ref_path(G, dOp(i))));
end
M.shapeDev = dev;
M.v_shape = max(0, dev / (o.shape_tol_frac * (G.xe - G.xs)) - 1);
if roller && isfield(o, 'roller_shape_rule') && ~o.roller_shape_rule, M.v_shape = 0; end   % roller slot: path rule off
% rule: transmission angles (how squarely each link pushes the next one)
railA = 0;  tmin = 180;
for i = 1:nOp
    s = S{i};
    railA = max(railA, local_angle(s.B - s.A, G.u));                    % link AB against the slider rail
    tB = local_angle(s.A - s.B, s.O - s.B);  tD = local_angle(s.C - s.D, s.P - s.D);
    tmin = min([tmin, tB, 180 - tB, tD, 180 - tD]);                     % at B (AB on OB) and at D (CD on PD)
end
railA = min(railA, 180 - railA);
M.railAng = railA;  M.transMin = tmin;
M.v_trans = max(0, railA - o.max_rail_angle_deg) / 45 + max(0, o.trans_angle_min_deg - tmin) / 45;
% rule: roller belt (p.skin.type = 'belt'). Rubber peak strain and carbon curvature change under their limits.
if strcmp(p.skin.type, 'belt') && isfield(G, 'belt') && ~isempty(G.belt) && G.belt.ok
    M.beltPeak = G.belt.peak_strain;  M.beltDk = G.belt.dk_max_per_m;
    if isfield(o, 'use_belt_rules') && o.use_belt_rules
        M.v_belt = max(0, M.beltPeak / p.skin.belt.peak_strain_max - 1) + max(0, M.beltDk / p.skin.belt.dk_max_per_m - 1);
    end
end
% rule: roller slot (p.skin.type = 'roller_slot'). Upper skin keeps its cruise length; carbon curvature change
% of both strips under the limit.
if roller
    Rt = G.roller;
    M.rollLenUp = Rt.epsU_max;  M.rollDk = Rt.dk_max_per_m;  M.rollTravel = Rt.travel_in;  M.rollTension = max(Rt.Tu);
    M.v_roller = log1p(max(0, M.rollLenUp / o.roller_len_tol - 1)) + max(0, M.rollDk / p.skin.roller.dk_max_per_m - 1);
end
% rule: hidden rubber (p.skin.type = 'rubber_slot'). Strip kept in the slot + stretched rubber + anchor must fit
% between each 70 % slot and the anchor limit; carbon curvature change of both strips under the limit.
if rubber
    Rb = G.rubber;
    M.rubNeedRatio = max(Rb.need ./ Rb.room);  M.rubDk = Rb.dk_max_per_m;  M.rubLen = Rb.Lr;  M.rubTravel = Rb.travel;
    M.v_rubber = sum(max(0, Rb.need ./ Rb.room - 1)) + max(0, M.rubDk / p.skin.rubber.dk_max_per_m - 1);
end
M.viol = M.v_fwd + M.v_aft + M.v_fit + M.v_shape + M.v_trans + M.v_belt + M.v_roller + M.v_rubber;
if fast && M.viol > 1.5, M.reason = 'far from fitting';  return; end   % not worth the force solve

% loads and forces for every active case
pkF = 0;  pkP = 0;  pkFt = 0;  pkN = 0;  pkL = 0;  rows = {};
pkEach = zeros(1, 6);                                  % peak force of each pin A B O P D C (limit cases)
for k = 1:numel(p.cases)
    lc = p.cases(k);
    if ~mw_case_active(p, lc), continue; end
    [dd, lockd] = mw_case_deltas(p, lc, []);
    if isempty(dd), Sk = S(1:nOp);                        % whole sweep
    else
        Sk = cell(1, numel(dd));
        for i = 1:numel(dd), Sk{i} = mw_pose(G, dd(i)); end
    end
    m = numel(Sk);  Fa = zeros(1, m);  Pn = zeros(m, 6);  Lk = zeros(1, m);
    for i = 1:m
        W = mw_aero(G, p, lc, Sk{i});
        if lc.is_limit && W.stall ~= 0, M.nStall = M.nStall + 1; end
        R = mw_statics(G, Sk{i}, W.F4, W.M4, lockd);
        Fa(i) = R.Fscrew;  Pn(i,:) = R.pinMag;  Lk(i) = R.Flock;   % screw force includes guide friction
        if lc.is_limit, pkN = max(pkN, abs(R.N)); end
        if lc.is_limit
            Q = mw_stress(G, p, Sk{i}, R, W);
            R1 = mw_statics(G, Sk{i}, [0 0], 1, lockd);       % unit moment on the tail
            n1 = [local_axial(Sk{i}.A, Sk{i}.B, -R1.FB), local_axial(Sk{i}.C, Sk{i}.D, -R1.FD)];
            Nb = [mw_link3_truss(Sk{i}, R), mw_link4_truss(Sk{i}, R, W)];   % triangle bars of links 3 and 4
            s_ = Sk{i};  Lb = [norm(s_.B-s_.O), norm(s_.P-s_.O), norm(s_.P-s_.B), norm(s_.D-s_.P), ...
                  norm(s_.T-s_.D), norm(s_.T-s_.P), norm(s_.E-s_.P), norm(s_.E-s_.T)];
            rows{end+1} = struct('Q', Q, 'n1', n1, 'play', sum(R1.pinMag), 'strain', max(W.skinStrain), 'Nb', Nb, 'Lb', Lb); %#ok<AGROW>
        end
    end
    if lc.is_limit
        pkL = max([pkL, Lk]);
        pkEach = max(pkEach, max(Pn, [], 1));
        if max(abs(Fa)) > pkF, pkF = max(abs(Fa));  M.peakFactCase = k; end
        [v, ii] = max(Pn(:));
        if v > pkP, pkP = v;  [~, jj] = ind2sub(size(Pn), ii);  nm = 'ABOPDC';  M.peakPinName = nm(jj); end
        if isempty(dd)
            M.uneven = max(abs(Fa)) / mean(abs(Fa));
        end
    else
        pkFt = max(pkFt, max(abs(Fa)));
    end
    if ~fast, M.curves{k} = struct('name', lc.name, 'delta', cellfun(@(s) s.delta, Sk), 'Fact', Fa, 'pin', Pn, 'lock', Lk, 'locked', lockd); end
end
M.peakFact = pkF;  M.peakPin = pkP;  M.peakFactTyp = pkFt;  M.peakRailN = pkN;  M.peakLock = pkL;
M.pinPeaks = pkEach;  M.sumPin = sum(pkEach);          % each pin's own peak, summed: every lug is sized by its own peak
% sizing envelope -> mass estimate, elastic tail rotation, free play
if ~isempty(rows)
    A_req = zeros(1,7);  Z_req = zeros(1,7);  I_req = zeros(1,7);
    for i = 1:numel(rows)
        A_req = max(A_req, rows{i}.Q.A_req);  Z_req = max(Z_req, rows{i}.Q.Z_req);  I_req = max(I_req, rows{i}.Q.I_req);
    end
    L = rows{1}.Q.L;
    A = zeros(1,7);
    A(1:2) = max(A_req(1:2), sqrt(4*pi*I_req(1:2)));             % solid round bar meeting stress and buckling
    w = (6 * p.sec.arm_aspect * Z_req(3:7)).^(1/3);              % rectangular arm, width = aspect x thickness
    A(3:7) = w.^2 / p.sec.arm_aspect + A_req(3:7);
    M.mass = p.mat.density_kg_m3 * sum(A .* L) * 1e-9;
    rot = 0;  play = 0;  sm = 0;
    for i = 1:numel(rows)
        N = rows{i}.Q.N(1:2);
        rot = max(rot, abs(sum(N .* rows{i}.n1 .* L(1:2) ./ (p.mat.E_MPa * max(A(1:2), eps)))));
        play = max(play, rows{i}.play * p.pin.clearance_mm);
        sm = max(sm, rows{i}.strain);
    end
    M.defl = rot * 180/pi;  M.freeplay = play * 180/pi;  M.skinStrainMax = sm;
    M.A_sec = A;  M.A_req = A_req;  M.Z_req = Z_req;  M.I_req = I_req;  M.L = L;
    % rule: fit with the real hardware sizes ('sized' mode)
    if isfield(p.fit, 'mode') && strcmp(p.fit.mode, 'sized')
        d_req = zeros(1, 8);  Nt = zeros(1, 8);  Nc = zeros(1, 8);  Fpin = zeros(1, 8);
        for i = 1:numel(rows)
            d_req = max(d_req, rows{i}.Q.d_req);  Fpin = max(Fpin, rows{i}.Q.pinF);
            Nt = max(Nt, max(rows{i}.Nb, 0));  Nc = max(Nc, max(-rows{i}.Nb, 0));
        end
        M.hw = mw_hardware(p, A_req, I_req, d_req, Nt, Nc, rows{1}.Lb, Fpin);
        pr = zeros(nOp, 6);  lr = zeros(nOp, 9);
        for i = 1:nOp
            F = mw_fit(G, p, S{i}, M.hw);  pr(i,:) = F.pinRatio;  lr(i,:) = F.linkRatio;
        end
        M.minGap = min([pr(:); lr(:)]);
        if isfield(p.fit, 'rigid_tail') && p.fit.rigid_tail      % tail fitting (end zone of D-T, P-T, P-E)
            M.tailFit = mw_tail_fitting(G, p, S(1:nOp), M.hw);
            M.minGap = min(M.minGap, M.tailFit.ratio);
        end
        M.v_fit = max(0, 1 - M.minGap);
        M.viol = M.v_fwd + M.v_aft + M.v_fit + M.v_shape + M.v_trans + M.v_belt + M.v_roller + M.v_rubber;
    end
end
M.score = o.w_force * M.peakFact / o.ref_force_N + o.w_pin * M.peakPin / o.ref_pin_N;
if isfield(o, 'w_pinsum') && o.w_pinsum > 0          % sum of all six pin peaks (added 30 Nov 2026)
    M.score = M.score + o.w_pinsum * M.sumPin / o.ref_pinsum_N;
end
if isfield(o, 'w_stroke') && o.w_stroke > 0 && M.stroke > 0   % a longer stroke is better (added 2 Dec 2026)
    M.score = M.score + o.w_stroke * o.ref_stroke_mm / M.stroke;
end
M.feasible = M.viol == 0;
if ~M.feasible && isempty(M.reason)
    if M.v_fit > 0
        M.reason = 'too close to the skin';
    elseif M.v_shape > 0
        M.reason = 'tail leaves the intended path';
    elseif M.v_trans > 0
        M.reason = 'poor transmission angle';
    elseif M.v_belt > 0
        M.reason = 'belt rubber or carbon over its strain limit';
    elseif M.v_rubber > 0
        M.reason = 'rubber straps do not fit ahead of the slots, or carbon bent too far';
    elseif M.v_roller > 0
        M.reason = 'upper skin length changes too much, or carbon bent too far';
    elseif M.v_fwd > 0
        M.reason = 'fixed point ahead of the rear spar';
    else
        M.reason = 'slider enters the flexible section';
    end
end
end

function N = local_axial(a, b, f_on_b)
e = (b - a) / norm(b - a);  N = dot(f_on_b, e);
end

function a = local_angle(u, v)
a = acos(max(-1, min(1, dot(u, v) / (norm(u) * norm(v))))) * 180/pi;
end
