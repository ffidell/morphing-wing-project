function W = mw_aero(G, p, lc, S)
% MW_AERO  External loads on link 4 (the tail carrier) for one load case and pose.
% Sources: air pressure on the solid tail, share of the free skins' air load that lands on the tail's
% front edge, skin stretch (optional), tail weight (optional). Nothing external acts on link 3.
% Output forces in N, moments in N.mm, airfoil axes.
b = p.station.span_per_mech_m;   c_m = p.station.chord_m;
qcb = lc.q_Pa * c_m * b;                          % N per unit force coefficient
reg = 1 + strcmp(lc.regime, 'cruise');   mdl = 1 + strcmp(p.aero.model, 'viscous');
tab = G.aero.tab{reg, mdl};
d = min(max(S.delta, tab.D(1)), tab.D(end));      % cruise table only spans -2 to 0 deg
cf = zeros(1, 8);
for k = 1:8
    cf(k) = local_interp(G.aero.XS, G.aero.XE, tab.D, tab.V(:,:,:,k), G.aero.xs, G.aero.xe, d);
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
% 3) Skin stiffness: straight springs U0-E (upper) and L0-T (lower)
W.F_E_skin = local_spring(G.U0, G.E0, S.E, p, b);
W.F_T_skin = local_spring(G.L0, G.T0, S.T, p, b);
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
W.M4 = local_cross(S.E - S.P, W.F_E) + local_cross(S.T - S.P, W.F_T);
end

function F = local_spring(anchor, end0, endNow, p, b)
F = [0, 0];
if p.skin.E_MPa <= 0, return; end
L0 = norm(end0 - anchor);  v = endNow - anchor;  L = norm(v);
k = p.skin.E_MPa * p.skin.t_mm * (b*1000) / L0;   % N/mm
ext = L - L0;
if ext < 0 && ~p.skin.carries_compression, return; end
F = -k * ext * v / L;                             % pulls the tail back when stretched
end

function v = local_interp(XS, XE, D, V, xs, xe, d)
if numel(D) == 1
    v = interp2(XE, XS, V, xe, xs, 'linear');
else
    v = interpn(XS, XE, D, V, xs, xe, d, 'linear');
end
end

function z = local_cross(r, f)
z = r(1)*f(2) - r(2)*f(1);
end
