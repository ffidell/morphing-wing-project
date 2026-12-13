function B = mw_belt(G, p)
% MW_BELT  Roller-belt skin (Attempt 3, Lucas, 26 Nov 2026), worked out once per design over the flap range.
% The belt: two carbon strips (IM7/8552 +-45, 14 plies) fixed at 70 % chord (U0 upper, L0 lower), running over
% the flexible zone and most of the tail, joined by a rubber section that wraps a roller in the trailing edge.
% The carbon only bends; the rubber takes the small change in total length (upper + lower).
% Same method as Lucas's a3_belt_kin01.m (Attempt 3 zip), so the two can be compared:
%   - flexible skins = the cubic Hermite curves of mw_skin (800 points), tail = the airfoil (spline);
%   - carbon lengths: shortest skin over the sweep + tail surface - margin (the joint never reaches the roller);
%   - rubber length = belt path - carbon; unstretched length set so the strain is p.skin.belt.prestretch on the
%     shortest path; membrane strain = length / unstretched length - 1; roller bending = (t/2) / (r + t/2);
%   - carbon bending energy U = 1/2 D11 span integral (k - k0)^2 ds over each strip, k0 = cruise (moulded)
%     shape, with the carbon material points moving along the path (belt travel over the tail included).
% Output table over B.d (deg): lengths, strain, tension at room temperature, U and dU/d(delta).
% Forces in N for ONE mechanism (span = p.station.span_per_mech_m), energy in N.mm.
bp = p.skin.belt;
b  = p.station.span_per_mech_m * 1000;                     % span per mechanism [mm]
dS = p.sweep.delta_min_deg : bp.step_deg : p.sweep.delta_max_deg;   % sizing range (as Lucas)
d  = [dS(1) - bp.step_deg, dS, dS(end) + bp.step_deg];     % one extra step each side for the derivatives
% If the linkage does not reach the extra step, put it a hair inside the range instead: the derivative at that
% end is then one-sided (as Lucas does). The search tries designs that only just assemble at -2 or +30 deg.
for j = [1, numel(d)]
    S = mw_pose(G, d(j));
    if ~S.ok, d(j) = d(j) + sign(dS(1) + dS(end) - 2*d(j)) * (bp.step_deg - 1e-4); end
end
n  = numel(d);  in = 2:n-1;  i0 = find(abs(d) < 1e-9);
B.ok = false;  B.d = d;
% tail surfaces, from the 85 % joint to the trailing edge (rigid)
xt = linspace(G.xe, G.c, 400)';
ppU = spline(G.up(:,1), G.up(:,2));  ppL = spline(G.lo(:,1), G.lo(:,2));
[sTu, kTu] = local_curve([xt, ppval(ppU, xt)]);
[sTl, kTl] = local_curve([xt, ppval(ppL, xt)]);  kTl = -kTl;   % lower: same sign convention as the belt
TEth = ppval(ppU, G.c) - ppval(ppL, G.c);
B.TE_mm = TEth;  B.roller_r_mm = TEth/2 - bp.t_rubber_mm;
% flexible skins at every angle
Lu = nan(n,1);  Ll = Lu;  xA = Lu;  FU = cell(n,1);  FL = FU;
for i = 1:n
    S = mw_pose(G, d(i));
    if ~S.ok, return; end
    R = S.Rphi;
    tU = S.P + (R*(G.E0 - G.P0)')';   tL = S.P + (R*(G.T0 - G.P0)')';
    [FU{i}.s, FU{i}.k] = local_hermite(G.U0, tU, G.tanU0, (R*G.tanUe')');
    [FL{i}.s, FL{i}.k] = local_hermite(G.L0, tL, G.tanL0, (R*G.tanLe')');
    FL{i}.k = -FL{i}.k;
    Lu(i) = FU{i}.s(end);  Ll(i) = FL{i}.s(end);  xA(i) = S.xA;
end
Tu = sTu(end);  Tl = sTl(end);  Wr = pi*TEth/2;            % tail surface lengths, wrap at the trailing edge
B.Cu = min(Lu(in)) + Tu - bp.margin_mm;                    % carbon strip lengths from the anchors
B.Cl = min(Ll(in)) + Tl - bp.margin_mm;
Lsil = (Lu + Tu) + Wr + (Ll + Tl) - B.Cu - B.Cl;           % rubber length in use
B.L0_rubber = min(Lsil(in)) / (1 + bp.prestretch);         % unstretched rubber length
B.epsM = Lsil / B.L0_rubber - 1;                           % membrane strain
B.epsB = (bp.t_rubber_mm/2) / (B.roller_r_mm + bp.t_rubber_mm/2);   % bending round the roller
B.T_RT = bp.E_rubber_MPa * bp.t_rubber_mm * b * B.epsM;    % belt tension, room temperature [N]
B.Lu = Lu;  B.Ll = Ll;  B.net = (Lu - Lu(i0)) + (Ll - Ll(i0));  B.xA = xA;
B.Lsil = Lsil;  B.wrap_mm = Wr;  B.tail_mm = [Tu, Tl];
% carbon bending with belt travel
s = linspace(0, max(B.Cu, B.Cl), 1500)';  ds = s(2) - s(1);
mU = s <= B.Cu;  mL = s <= B.Cl;
kU = zeros(numel(s), n);  kL = kU;
for i = 1:n
    kU(:,i) = local_kpath(s, FU{i}, sTu, kTu);
    kL(:,i) = local_kpath(s, FL{i}, sTl, kTl);
end
dKu = kU(mU,:) - kU(mU,i0);  dKl = kL(mL,:) - kL(mL,i0);   % 1/mm, against the moulded (cruise) shape
I = sum(dKu.^2, 1)*ds + sum(dKl.^2, 1)*ds;                 % 1/mm
B.U = 0.5 * bp.D11_Nmm * b * I(:);                         % N.mm
B.dUdd = zeros(n,1);  B.dUdx = zeros(n,1);
dr = d(:) * pi/180;
for i = 2:n-1
    B.dUdd(i) = (B.U(i+1) - B.U(i-1)) / (dr(i+1) - dr(i-1));   % N.mm per rad of flap
    B.dUdx(i) = (B.U(i+1) - B.U(i-1)) / (xA(i+1) - xA(i-1));   % N: screw force equivalent
end
B.dUdd([1 n]) = B.dUdd([2 n-1]);  B.dUdx([1 n]) = B.dUdx([2 n-1]);
au = abs(dKu(:, in));  al = abs(dKl(:, in));
B.dk_max_per_m = 1000 * max([au(:); al(:)]);
B.dk_range_per_m = 1000 * max([max(max(dKu(:,in),[],2) - min(dKu(:,in),[],2)); max(max(dKl(:,in),[],2) - min(dKl(:,in),[],2))]);
B.carbon_strain_peak = B.dk_max_per_m/1000 * bp.t_carbon_mm/2;
B.carbon_strain_range = B.dk_range_per_m/1000 * bp.t_carbon_mm/2;
B.peak_strain = max(B.epsM(in)) + B.epsB;                  % rubber, membrane + roller
B.ok = true;
end

function k = local_kpath(s, F, sT, kT)
k = zeros(size(s));  on = s <= F.s(end);
k(on) = interp1(F.s, F.k, s(on));
st = min(s(~on) - F.s(end), sT(end));
k(~on) = interp1(sT, kT, st);
end

function [s, k] = local_curve(P)
s = [0; cumsum(sqrt(sum(diff(P).^2, 2)))];
dx = gradient(P(:,1), s);  dy = gradient(P(:,2), s);  ddx = gradient(dx, s);  ddy = gradient(dy, s);
k = dx.*ddy - dy.*ddx;
end

function [s, k] = local_hermite(p0, p1, t0, t1)
L = norm(p1 - p0);  m0 = t0*L;  m1 = t1*L;  t = linspace(0, 1, 800)';
P  = (2*t.^3-3*t.^2+1)*p0 + (t.^3-2*t.^2+t)*m0 + (-2*t.^3+3*t.^2)*p1 + (t.^3-t.^2)*m1;
d1 = (6*t.^2-6*t)*p0 + (3*t.^2-4*t+1)*m0 + (-6*t.^2+6*t)*p1 + (3*t.^2-2*t)*m1;
d2 = (12*t-6)*p0 + (6*t-4)*m0 + (-12*t+6)*p1 + (6*t-2)*m1;
k = (d1(:,1).*d2(:,2) - d1(:,2).*d2(:,1)) ./ (sum(d1.^2,2).^1.5);
s = [0; cumsum(sqrt(sum(diff(P).^2, 2)))];
end
