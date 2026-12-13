function S = mw_pose(G, delta_deg)
% MW_POSE  Position of every joint for a flap deflection delta (down positive), in airfoil axes [mm].
% Solves F2(theta, phi) = 0 for theta, then F1(xA, theta) = 0 for the slider position xA.
S.delta = delta_deg;  S.ok = false;
ph = -delta_deg * pi/180;                         % link 4 angle, + = trailing edge up
w  = G.r*[cos(ph + G.b4), sin(ph + G.b4)] - G.Cm;
q  = (G.LCD^2 - G.d^2 - sum(w.^2)) / (2*G.d) / norm(w);
if abs(q) > 1, return; end
th = atan2(w(2), w(1)) - G.br*acos(q);
th = atan2(sin(th), cos(th));
Bm = G.a * [cos(th + G.b3), sin(th + G.b3)];
rad = G.ell^2 - (Bm(2) - G.h)^2;
if rad <= 0, return; end
xA = Bm(1) - sqrt(rad);                           % A is to the left of B

% Joints in the mechanism frame (origin O)
m.A = [xA, G.h];
m.B = Bm;
m.O = [0, 0];
m.C = G.Cm;
m.P = G.d * [cos(th), sin(th)];
m.D = m.P + G.r * [cos(ph + G.b4), sin(ph + G.b4)];
names = {'A','B','O','C','P','D'};
for k = 1:numel(names)
    S.(names{k}) = G.O + (G.Rt * m.(names{k})')';
end
% Tail attachment points ride on link 4: rigid rotation phi about P
R = [cos(ph) -sin(ph); sin(ph) cos(ph)];
S.Rphi = R;
S.T  = S.P + (R * (G.T0 - G.P0)')';
S.E  = S.P + (R * (G.E0 - G.P0)')';
S.CG = S.P + (R * (G.tailCG0 - G.P0)')';
S.theta = th;  S.phi = ph;  S.xA = xA;
S.stroke = xA - G.xA0;                            % + = slider moves aft = flap goes down
S.res = [G.F1(xA, th), G.F2(th, ph)];             % loop-closure residuals (should be ~0)
S.ok = true;
end
