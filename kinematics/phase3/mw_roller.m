function Rl = mw_roller(G, p)
% MW_ROLLER  Roller-slot skin (p.skin.type = 'roller_slot', 29 Nov 2026), worked out once per design over the
% flap range.
%   Upper skin: carbon (IM7/8552 +-45), fixed at both ends (70 % chord upper U0 and tail front E). It only bends.
%     The search keeps its length nearly constant (o.roller_len_tol). Any stretch that is left loads it in
%     tension: T = E t span strain (tension only; a shorter skin bows out and carries nothing).
%   Lower skin: carbon, fixed to the tail at T. Its front end slides in and out of a straight slot in the fixed
%     structure at 70 % chord (L0), along the fixed lower skin's tangent, held by rollers with no friction. It
%     carries no force along itself at the slot.
%   Both strips are moulded in the cruise (0 deg) shape; the part inside the slot is moulded straight.
% Bending energy U = 1/2 D11 span integral (k - k_moulded)^2 ds over both strips, with the lower strip's
% material points tracked as it slides through the slot (pieces that leave or enter the slot change curvature).
% Output table over Rl.d (deg). Forces in N for ONE mechanism, energy in N.mm, lengths in mm.
%   Lu, Ll         upper skin length (U0 -> E) and lower free length (mouth -> T)
%   epsU, Tu       upper skin strain (L / L at 0 deg - 1) and its tension
%   inside         length of lower strip inside the slot;  travel_in, pull_out, pocket_len (slot sizing)
%   U, dUdd, dUdx  bending energy, its derivative per rad of flap and per mm of screw
%   dk_up, dk_lo   largest curvature change from the moulded shape [1/m] (operating range)
%   M_mouth, N_roller   bending moment in the lower strip at the slot mouth [N.mm] and the roller-pair force
%                  it causes with roller spacing p.skin.roller.spacing_mm [N] (for sizing the rollers only)
%   pocket         slot pocket outline in wing coordinates (kept clear by mw_fit)
rp = p.skin.roller;
b  = p.station.span_per_mech_m * 1000;
dS = p.sweep.delta_min_deg : rp.step_deg : p.sweep.delta_max_deg;
d  = [dS(1) - rp.step_deg, dS, dS(end) + rp.step_deg];     % one extra step each side for the derivatives
for j = [1, numel(d)]
    S = mw_pose(G, d(j));
    if ~S.ok, d(j) = d(j) + sign(dS(1) + dS(end) - 2*d(j)) * (rp.step_deg - 1e-4); end
end
n = numel(d);  in = 2:n-1;  i0 = find(abs(d) < 1e-9);
Rl.ok = false;  Rl.d = d;
Lu = nan(n,1);  Ll = Lu;  xA = Lu;  FU = cell(n,1);  FL = FU;
for i = 1:n
    S = mw_pose(G, d(i));
    if ~S.ok, return; end
    R = S.Rphi;
    tU = S.P + (R*(G.E0 - G.P0)')';   tL = S.P + (R*(G.T0 - G.P0)')';
    [FU{i}.s, FU{i}.k] = local_hermite(G.U0, tU, G.tanU0, (R*G.tanUe')');
    [FL{i}.s, FL{i}.k] = local_hermite(G.L0, tL, G.tanL0, (R*G.tanLe')');
    Lu(i) = FU{i}.s(end);  Ll(i) = FL{i}.s(end);  xA(i) = S.xA;
end
% upper strip: material fixed, so compare curvature at the same fraction of the length
u = linspace(0, 1, 1200)';  du = u(2) - u(1);
k0u = interp1(FU{i0}.s / Lu(i0), FU{i0}.k, u);
Iu = zeros(n,1);  dku = zeros(n,1);
for i = 1:n
    dK = interp1(FU{i}.s / Lu(i), FU{i}.k, u) - k0u;
    Iu(i) = sum(dK.^2) * du * Lu(i);  dku(i) = max(abs(dK));
end
% lower strip: material coordinate s measured from T; the slot (straight) starts at the free length
Rl.pre = max(Ll(in)) - Ll(i0) + rp.margin_mm;              % strip inside the slot at 0 deg
Ls = Ll(i0) + Rl.pre;
s = linspace(0, Ls, 2000)';  ds = s(2) - s(1);
km = local_kfree(s, FL{i0}, Ll(i0));                       % moulded: cruise free span, straight in the slot
Il = zeros(n,1);  dkl = zeros(n,1);  Rl.M_mouth = zeros(n,1);
for i = 1:n
    dK = local_kfree(s, FL{i}, Ll(i)) - km;
    Il(i) = sum(dK.^2) * ds;  dkl(i) = max(abs(dK));
    kmm = interp1(s, km, min(Ll(i), Ls));                  % moulded curvature of the piece at the mouth
    Rl.M_mouth(i) = rp.D11_Nmm * b * abs(FL{i}.k(1) - kmm);
end
Rl.U = 0.5 * rp.D11_Nmm * b * (Iu + Il);
Rl.dUdd = zeros(n,1);  Rl.dUdx = zeros(n,1);  dr = d(:) * pi/180;
for i = 2:n-1
    Rl.dUdd(i) = (Rl.U(i+1) - Rl.U(i-1)) / (dr(i+1) - dr(i-1));   % N.mm per rad of flap
    Rl.dUdx(i) = (Rl.U(i+1) - Rl.U(i-1)) / (xA(i+1) - xA(i-1));   % N: screw force equivalent
end
Rl.dUdd([1 n]) = Rl.dUdd([2 n-1]);  Rl.dUdx([1 n]) = Rl.dUdx([2 n-1]);
Rl.Lu = Lu;  Rl.Ll = Ll;  Rl.xA = xA;
Rl.epsU = Lu / Lu(i0) - 1;
Rl.Tu = rp.E_carbon_MPa * rp.t_carbon_mm * b * max(Rl.epsU, 0);
Rl.inside = Rl.pre + Ll(i0) - Ll;
Rl.travel_in = Ll(i0) - min(Ll(in));  Rl.pull_out = max(Ll(in)) - Ll(i0);
Rl.pocket_len = max(max(Rl.inside(in)) + rp.margin_mm, rp.spacing_mm + rp.roller_d_mm);
Rl.N_roller = Rl.M_mouth / rp.spacing_mm;
Rl.dk_up = 1000 * max(dku(in));  Rl.dk_lo = 1000 * max(dkl(in));  Rl.dk_max_per_m = max(Rl.dk_up, Rl.dk_lo);
Rl.epsU_max = max(abs(Rl.epsU(in)));
t = G.tanL0 / norm(G.tanL0);  nin = [-t(2), t(1)];         % slot runs forward along -t; inward normal
Rl.pocket = [G.L0; G.L0 - Rl.pocket_len*t; G.L0 - Rl.pocket_len*t + rp.pocket_h_mm*nin; G.L0 + rp.pocket_h_mm*nin];
Rl.ok = true;
end

function k = local_kfree(s, F, Lf)
% curvature at distance s from T: free span (F runs mouth -> T) for s <= Lf, straight slot beyond
k = zeros(size(s));  on = s <= Lf;
k(on) = interp1(flipud(Lf - F.s), flipud(F.k), s(on));
end

function [s, k] = local_hermite(p0, p1, t0, t1)
L = norm(p1 - p0);  m0 = t0*L;  m1 = t1*L;  t = linspace(0, 1, 800)';
P  = (2*t.^3-3*t.^2+1)*p0 + (t.^3-2*t.^2+t)*m0 + (-2*t.^3+3*t.^2)*p1 + (t.^3-t.^2)*m1;
d1 = (6*t.^2-6*t)*p0 + (3*t.^2-4*t+1)*m0 + (-6*t.^2+6*t)*p1 + (3*t.^2-2*t)*m1;
d2 = (12*t-6)*p0 + (6*t-4)*m0 + (-12*t+6)*p1 + (6*t-2)*m1;
k = (d1(:,1).*d2(:,2) - d1(:,2).*d2(:,1)) ./ (sum(d1.^2,2).^1.5);
s = [0; cumsum(sqrt(sum(diff(P).^2, 2)))];
end