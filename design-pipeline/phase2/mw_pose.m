function S = mw_pose(G, delta_deg)
% MW_POSE  Position of every joint for a flap deflection delta (down positive), in airfoil axes [mm].
% Solves F2(theta, phi) = 0 for theta, then F1(xA, theta) = 0 for the slider position xA.
S.delta = delta_deg;  S.ok = false;
ph = -delta_deg * pi/180;                         % link 4 angle, + = trailing edge up
uu = -G.r*sin(ph);  vv = G.r*cos(ph) + G.cC;
K  = (G.LCD^2 - G.d^2 - uu^2 - vv^2) / (2*G.d);
q  = K / hypot(uu, vv);
if abs(q) > 1, return; end
th = atan2(vv, uu) - acos(q);
rad = G.ell^2 - (G.a*cos(th) - G.h)^2;
if rad <= 0, return; end
xA = -G.a*sin(th) - sqrt(rad);                    % A is to the left of B

% Joints in the mechanism frame (origin O)
m.A = [xA, G.h];
m.B = G.a * [-sin(th), cos(th)];
m.O = [0, 0];
m.C = [0, -G.cC];
m.P = G.d * [cos(th), sin(th)];
m.D = m.P + G.r * [-sin(ph), cos(ph)];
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
