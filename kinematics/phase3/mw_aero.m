function W = mw_aero(G, p, lc, S)
% MW_AERO  External loads on link 4 (the tail carrier) for one load case and pose.
% Sources: air pressure on the solid tail, share of the free skins' air load that lands on the tail's
% front edge, skin action (p.skin.type: roller belt, roller slot, hidden rubber, stretching skin, or sliding skin),
% tail weight (optional).
% Nothing external acts on link 3.
% Output forces in N, moments in N.mm, airfoil axes.
persistent aeroMemo                               % tail-path phase only (p.aero.cache), see the load-factor branch
b = p.station.span_per_mech_m;   c_m = p.station.chord_m;
qcb = lc.q_Pa * c_m * b;                          % N per unit force coefficient
reg = 1 + strcmp(lc.regime, 'cruise');   mdl = 1 + strcmp(p.aero.model, 'viscous');
W.alpha = NaN;  W.cl_need = NaN;  W.stall = 0;
if isfield(p.aero, 'loads') && strcmp(p.aero.loads, 'load_factor')
    % Load-factor model (24 Nov 2026): the case's load factor and aircraft mass give the wing lift coefficient,
    % k_section turns it into this section's lift coefficient, and the angle of attack giving that lift is
    % found from the tables at this flap angle. Above p.aero.alpha_max_deg the section is taken as stalled.
    TA = G.aeroA.tab{reg, mdl};
    d = min(max(S.delta, TA.D(1)), TA.D(end));
    W.cl_need = G.kSec * lc.n_g * lc.mass_kg * 9.80665 / (lc.q_Pa * p.wing.S_m2);
    % tail-path phase (p.aero.cache, 1 Dec 2026): the coefficients depend only on the flap angle and the case, so
    % they are kept and reused. Never used with design-specific XFOIL loads. Phase 3 does not set p.aero.cache.
    useMemo = isfield(p.aero, 'cache') && p.aero.cache && ~(isfield(G, 'aeroOwn') && ~isempty(G.aeroOwn));
    if useMemo
        if isempty(aeroMemo), aeroMemo = containers.Map('KeyType', 'char', 'ValueType', 'any'); end
        mk = sprintf('%d|%d|%.10g|%.10g|%.10g|%.10g|%.10g|%.10g', reg, mdl, d, W.cl_need, p.aero.alpha_max_deg(reg), ...
            G.aero.xs, G.aero.xe, numel(TA.Al));
        if isKey(aeroMemo, mk)
            v = aeroMemo(mk);  W.alpha = v(1);  W.stall = v(2);  cf = v(3:end);
        end
    end
    if ~useMemo || ~isKey(aeroMemo, mk)
    nA = numel(TA.Al);  Call = zeros(nA, 8);
    for k = 1:8
        Call(:, k) = interpn(G.aeroA.XS, G.aeroA.XE, TA.D, TA.Al, TA.V(:,:,:,:,k), ...
            G.aero.xs*ones(nA,1), G.aero.xe*ones(nA,1), d*ones(nA,1), TA.Al(:), 'linear');
    end
    if isfield(G, 'aeroOwn') && ~isempty(G.aeroOwn) && isfield(G.aeroOwn, 'tabA')   % own XFOIL loads
        to = G.aeroOwn.tabA{reg, mdl};
        if ~isempty(to) && numel(to.D) >= 2 && d >= min(to.D) - 1e-9 && d <= max(to.D) + 1e-9
            Co = reshape(interp1(to.D(:), to.C, d, 'linear'), nA, 8);
            ok = all(isfinite(Co), 2);  Call(ok, :) = Co(ok, :);     % failed runs keep the table values
        end
    end
    use = TA.Al(:) <= p.aero.alpha_max_deg(reg) + 1e-9;
    Al = TA.Al(use);  Al = Al(:);
    [W.alpha, W.stall] = local_alpha(Al, Call(use, 8), W.cl_need);
    cf = interp1(Al, Call(use, :), W.alpha, 'linear');
    if useMemo, aeroMemo(mk) = [W.alpha, W.stall, cf(:)']; end
    end
else
    % Fixed model (before 24 Nov 2026): alpha 5 deg landing, CL 0.68 cruise, whatever the load factor
    tab = G.aero.tab{reg, mdl};
    d = min(max(S.delta, tab.D(1)), tab.D(end));      % cruise table only spans -2 to 0 deg
    cf = zeros(1, 8);
    for k = 1:8
        cf(k) = interpn(G.aero.XS, G.aero.XE, tab.D, tab.V(:,:,:,k), G.aero.xs, G.aero.xe, d, 'linear');
    end
    % design-specific loads from XFOIL on this design's own shape (run_xfoil_check), where available
    if isfield(G, 'aeroOwn') && ~isempty(G.aeroOwn) && isfield(G.aeroOwn, 'tab')
        to = G.aeroOwn.tab{reg, mdl};
        if ~isempty(to) && numel(to.D) >= 2 && d >= min(to.D) - 1e-9 && d <= max(to.D) + 1e-9
            cfo = interp1(to.D(:), to.C, d, 'linear');
            if all(isfinite(cfo)), cf = cfo(:)'; end        % a failed XFOIL run keeps the table value
        end
    end
end
dl = S.delta * pi/180;
e = [cos(dl), -sin(dl)];   n = [sin(dl), cos(dl)];   % tail chord direction and its normal ("up")

% 1) Air load on the solid tail, reduced to R = midpoint of T-E
W.R      = 0.5 * (S.T + S.E);
W.F_tail = (cf(2)*e + cf(1)*n) * qcb;
W.M_tail = cf(3) * qcb * c_m * 1000;              % N.mm about R, + = pushes the trailing edge up
% 2) Free skins: the part of their air load carried at the tail end (rest goes to the fixed structure)
W.F_E_air = [cf(4), cf(5)] * qcb;                 % upper skin, applied at E
W.F_T_air = [cf(6), cf(7)] * qcb;                 % lower skin, applied at T
W.cl = cf(8);
% 3) Skin action on the tail
W.F_E_skin = [0, 0];  W.F_T_skin = [0, 0];  W.skinStrain = [0, 0];  W.friction = [0, 0];  W.M_bend = 0;
if strcmp(p.skin.type, 'stretch')
    if p.skin.E_MPa > 0
        K = mw_skin(G, S);
        [W.F_E_skin, W.skinStrain(1)] = local_skin(K.flexUp, G.skinL0(1), p, b);
        [W.F_T_skin, W.skinStrain(2)] = local_skin(K.flexLo, G.skinL0(2), p, b);
    end
elseif strcmp(p.skin.type, 'sliding')
    % A sliding end passes only the force normal to the skin; the part along the skin is replaced by friction.
    K = mw_skin(G, S);
    [W.F_E_air, W.F_E_skin, W.friction(1)] = local_slide(K.flexUp, W.F_E_air, G, S.delta, 1, p);
    [W.F_T_air, W.F_T_skin, W.friction(2)] = local_slide(K.flexLo, W.F_T_air, G, S.delta, 2, p);
    % Bending resistance, entered as the extra actuator force it causes. Applied as a moment on link 4
    % whose virtual work equals that force times the slider travel, so equilibrium stays exact.
    Fb = p.skin.bend_force_N * b * S.delta / p.skin.bend_ref_deg;
    if Fb ~= 0
        h = 0.01;  S1 = mw_pose(G, S.delta - h);  S2 = mw_pose(G, S.delta + h);
        if S1.ok && S2.ok
            dxdphi = (S2.xA - S1.xA) / (S2.phi - S1.phi);
            W.M_bend = -Fb * dxdphi;
        end
    end
elseif strcmp(p.skin.type, 'belt')
    % Roller belt (mw_belt): one tension along the whole belt. Cut the belt where it leaves the tail: with no
    % friction the belt acts on the tail only through that tension, at E toward the upper anchor and at T
    % toward the lower anchor, along the skin. The roller load (2 x tension) stays inside the tail.
    % The belt slides over the tail, so only the part of the skins' air load normal to the skin reaches it.
    % Carbon bending enters as a moment on link 4 equal to dU/d(delta), so its virtual work is exact.
    Bt = G.belt;
    if isempty(Bt) || ~Bt.ok, error('Belt table missing: the linkage does not assemble over the sweep.'); end
    K = mw_skin(G, S);
    pz = p;  pz.skin.mu = 0;                       % pure roller: friction neglected (team rule)
    W.F_E_air = local_slide(K.flexUp, W.F_E_air, G, S.delta, 1, pz);
    W.F_T_air = local_slide(K.flexLo, W.F_T_air, G, S.delta, 2, pz);
    kc = 1;  if isfield(lc, 'cold') && lc.cold, kc = p.skin.belt.cold_factor; end
    ep = interp1(Bt.d, Bt.epsM, S.delta, 'linear');
    Tb = kc * interp1(Bt.d, Bt.T_RT, S.delta, 'linear');
    vU = K.flexUp(end-1, :) - K.flexUp(end, :);   vL = K.flexLo(end-1, :) - K.flexLo(end, :);
    W.F_E_skin = Tb * vU / norm(vU);
    W.F_T_skin = Tb * vL / norm(vL);
    W.skinStrain = [ep, ep];
    W.M_bend = interp1(Bt.d, Bt.dUdd, S.delta, 'linear');
    W.belt = struct('strain', ep, 'tension', Tb, 'roller', 2*Tb, 'cold', kc > 1, ...
        'U', interp1(Bt.d, Bt.U, S.delta, 'linear'), 'F_bend_screw', interp1(Bt.d, Bt.dUdx, S.delta, 'linear'));
elseif strcmp(p.skin.type, 'roller_slot')
    % Roller slot (mw_roller): both strips are fixed to the tail (E upper, T lower), so their air-load share at
    % the tail end is carried in full. The upper strip is also fixed at the front: any stretch left in it pulls
    % on E along the skin (tension only). The lower strip slides through frictionless rollers at the front, so
    % it carries no force along itself there; the rollers take only forces across the strip (assumed: the
    % along-skin part of the strip's front-end air-load reaction is neglected, as the air load acts across it).
    % Carbon bending of both strips (with the lower one moving through the slot) enters as a moment on link 4
    % equal to dU/d(delta), so its virtual work is exact.
    Rt = G.roller;
    if isempty(Rt) || ~Rt.ok, error('Roller-slot table missing: the linkage does not assemble over the sweep.'); end
    K = mw_skin(G, S);
    ep = interp1(Rt.d, Rt.epsU, S.delta, 'linear');
    Tu = interp1(Rt.d, Rt.Tu, S.delta, 'linear');
    vU = K.flexUp(end-1, :) - K.flexUp(end, :);
    W.F_E_skin = Tu * vU / norm(vU);
    W.skinStrain = [ep, 0];
    W.M_bend = interp1(Rt.d, Rt.dUdd, S.delta, 'linear');
    W.roller = struct('strainUp', ep, 'tensionUp', Tu, 'inside', interp1(Rt.d, Rt.inside, S.delta, 'linear'), ...
        'M_mouth', interp1(Rt.d, Rt.M_mouth, S.delta, 'linear'), 'U', interp1(Rt.d, Rt.U, S.delta, 'linear'), ...
        'F_bend_screw', interp1(Rt.d, Rt.dUdx, S.delta, 'linear'));
elseif strcmp(p.skin.type, 'rubber_slot')
    % Hidden rubber (mw_rubber): both strips are fixed to the tail (E upper, T lower), so their air-load share at
    % the tail end is carried in full. Each strip pulls on the tail along itself with its rubber tension (x the
    % cold factor in cold cases), plus or minus the slot friction: friction resists the sliding, so it adds to
    % the pull while the strip is being drawn out of its slot and takes from it while the strip slides in
    % (p.skin.motion sets deploy or retract). Pull is tension only. Carbon bending enters as a moment on link 4
    % equal to dU/d(delta), so its virtual work is exact.
    Rb = G.rubber;  rp = p.skin.rubber;
    if isempty(Rb) || ~Rb.ok, error('Hidden-rubber table missing: the linkage does not assemble over the sweep.'); end
    K = mw_skin(G, S);
    kc = 1;  if isfield(lc, 'cold') && lc.cold, kc = rp.cold_factor; end
    Tr = kc * [interp1(Rb.d, Rb.T_RT(:,1), S.delta, 'linear'), interp1(Rb.d, Rb.T_RT(:,2), S.delta, 'linear')];
    Mm = [interp1(Rb.d, Rb.M_mouth(:,1), S.delta, 'linear'), interp1(Rb.d, Rb.M_mouth(:,2), S.delta, 'linear')];
    sl = [interp1(Rb.d, Rb.dLdd(:,1), S.delta, 'linear'), interp1(Rb.d, Rb.dLdd(:,2), S.delta, 'linear')];
    if isfield(p.skin, 'motion') && strcmp(p.skin.motion, 'retract'), sl = -sl; end
    Fn = 2 * Mm / rp.guide_mm + [norm(W.F_E_air), norm(W.F_T_air)];   % normal force on the slot liner
    Ff = rp.mu * Fn .* sign(sl);                   % + while the strip is drawn out of its slot
    Tt = max(Tr + Ff, 0);
    vU = K.flexUp(end-1, :) - K.flexUp(end, :);   vL = K.flexLo(end-1, :) - K.flexLo(end, :);
    W.F_E_skin = Tt(1) * vU / norm(vU);
    W.F_T_skin = Tt(2) * vL / norm(vL);
    W.skinStrain = [interp1(Rb.d, Rb.strain(:,1), S.delta, 'linear'), interp1(Rb.d, Rb.strain(:,2), S.delta, 'linear')];
    W.friction = abs(Ff);
    W.M_bend = interp1(Rb.d, Rb.dUdd, S.delta, 'linear');
    W.rubber = struct('tension', Tr, 'pull', Tt, 'friction', Ff, 'cold', kc > 1, 'M_mouth', Mm, ...
        'U', interp1(Rb.d, Rb.U, S.delta, 'linear'), 'F_bend_screw', interp1(Rb.d, Rb.dUdx, S.delta, 'linear'));
else
    error('p.skin.type must be ''belt'', ''roller_slot'', ''rubber_slot'', ''sliding'' or ''stretch''.');
end
% 4) Tail weight at its centroid
W.F_weight = [0, -p.mass.tail_kg_per_m * b * 9.80665 * lc.n_g];

% Attachment forces the tail puts on link 4 at T and E (tail force split evenly, moment as a couple)
Mr = W.M_tail + local_cross(S.CG - W.R, W.F_weight);
Fr = W.F_tail + W.F_weight;
TE = S.E - S.T;  Lte = norm(TE);
perp = [-TE(2), TE(1)] / Lte;                     % (E-T) x perp = +Lte
fc = (Mr / Lte) * perp;
W.F_E = 0.5*Fr + fc + W.F_E_air + W.F_E_skin;
W.F_T = 0.5*Fr - fc + W.F_T_air + W.F_T_skin;
% Resultant on link 4 about P
W.F4 = W.F_E + W.F_T;
W.M4 = local_cross(S.E - S.P, W.F_E) + local_cross(S.T - S.P, W.F_T) + W.M_bend;
end

function [Fn, Ff, fr] = local_slide(curve, Fair, G, delta, k, p)
% Sliding end of a stiff skin. curve runs from the fixed structure to the tail attachment; k = 1 upper, 2 lower.
% Fn = air load kept (normal to the skin), Ff = friction force on the tail, fr = its size [N].
t = curve(end, :) - curve(end-1, :);  t = t / norm(t);      % skin direction at the tail, pointing aft
Fn = Fair - dot(Fair, t) * t;
fr = p.skin.mu * norm(Fn);
Ff = [0, 0];
if fr == 0, return; end
% Is the gap this skin spans growing or shrinking as the flap goes down? (Growing = the tail end
% slides aft along the skin.) Retracting reverses it. Friction on the tail opposes that sliding.
h = 0.05;  S1 = mw_pose(G, delta - h);  S2 = mw_pose(G, delta + h);
if ~(S1.ok && S2.ok), return; end
K1 = mw_skin(G, S1);  K2 = mw_skin(G, S2);
if k == 1, c1 = K1.flexUp;  c2 = K2.flexUp; else, c1 = K1.flexLo;  c2 = K2.flexLo; end
dL = sum(sqrt(sum(diff(c2).^2, 2))) - sum(sqrt(sum(diff(c1).^2, 2)));
s = sign(dL);  if strcmp(p.skin.motion, 'retract'), s = -s; end
Ff = -s * fr * t;
end

function [F, strain] = local_skin(curve, L0, p, b)
% curve runs from the fixed structure to the tail attachment point.
% Unstretched length = neutral length / (1 + pre-stretch). Force = E * t * span * strain, along the skin.
L  = sum(sqrt(sum(diff(curve).^2, 2)));
Ln = L0 / (1 + p.skin.prestretch);
strain = L/Ln - 1;
F = [0, 0];
if strain < 0 && ~p.skin.carries_compression, return; end
v = curve(end-1, :) - curve(end, :);              % from the tail attachment back along the skin
F = p.skin.E_MPa * p.skin.t_mm * (b*1000) * strain * v / norm(v);
end

function z = local_cross(r, f)
z = r(1)*f(2) - r(2)*f(1);
end

function [a, st] = local_alpha(Al, cl, t)
% Angle of attack at which the section lift coefficient reaches t (first crossing from the lowest angle).
% st = 0 found; st = 1 not reached below the stall angle (loads taken at the highest lift); st = -1 below
% the lowest tabulated angle (loads taken there).
st = 0;
for i = 1:numel(Al) - 1
    if (cl(i) - t) * (cl(i+1) - t) <= 0 && cl(i+1) ~= cl(i)
        a = Al(i) + (t - cl(i)) * (Al(i+1) - Al(i)) / (cl(i+1) - cl(i));
        return
    end
end
if t > max(cl), [~, j] = max(cl);  a = Al(j);  st = 1;
else, a = Al(1);  st = -1; end
end
