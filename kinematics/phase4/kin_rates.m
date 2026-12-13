function R = kin_rates(G, th, xA, ph)
% KIN_RATES  Positions, passive angles and their first and second derivatives with respect to the screw
% position xA (the input), for one solved pose (th, xA, ph), in the mechanism frame (origin O, x0 = slider rail).
%
% Differentiating F1(theta(xA), xA) = 0 and F2(theta(xA), phi(xA)) = 0 (the hand sheet's two equations):
%   theta'  = -F1_x / F1_th
%   theta'' = -(F1_thth theta'^2 + 2 F1_thx theta' + F1_xx) / F1_th
%   phi'    = -F2_th theta' / F2_ph
%   phi''   = -(F2_thth theta'^2 + 2 F2_thph theta' phi' + F2_phph phi'^2 + F2_th theta'') / F2_ph
% (' = d/dxA). For any screw speed v = dxA/dt and acceleration a = d2xA/dt2:
%   d(angle)/dt = angle' v,   d2(angle)/dt2 = angle' a + angle'' v^2.
% Passive angles beta (link AB) and gamma (link CD), from the fixed lengths AB and CD:
%   beta'  = (u_x u'_y - u_y u'_x) / L_AB^2,  beta''  = (u_x u''_y - u_y u''_x) / L_AB^2,  u = B - A
%   gamma' = (v_x v'_y - v_y v'_x) / L_CD^2,  gamma'' = (v_x v''_y - v_y v''_x) / L_CD^2,  v = D - C
a = G.a;  d = G.d;  r = G.r;
e1 = [cos(th + G.b3), sin(th + G.b3)];   n1 = [-e1(2), e1(1)];
e3 = [cos(th), sin(th)];                 n3 = [-e3(2), e3(1)];
e4 = [cos(ph + G.b4), sin(ph + G.b4)];   n4 = [-e4(2), e4(1)];

R.A = [xA, G.h];  R.B = a*e1;  R.O = [0 0];  R.P = d*e3;  R.D = R.P + r*e4;  R.C = G.Cm;
u = R.B - R.A;  v = R.D - R.C;

% partial derivatives of F1 = |u|^2 - L_AB^2 and F2 = |v|^2 - L_CD^2
Bt = a*n1;  Btt = -a*e1;
Dt = d*n3;  Dtt = -d*e3;  Dp = r*n4;  Dpp = -r*e4;
F1t = 2*u*Bt';   F1x = -2*u(1);   F1tt = 2*(Bt*Bt' + u*Btt');   F1tx = -2*Bt(1);   F1xx = 2;
F2t = 2*v*Dt';   F2p = 2*v*Dp';   F2tt = 2*(Dt*Dt' + v*Dtt');   F2pp = 2*(Dp*Dp' + v*Dpp');   F2tp = 2*(Dt*Dp');
R.F1t = F1t;  R.F2t = F2t;  R.F2p = F2p;

t1 = -F1x / F1t;
t2 = -(F1tt*t1^2 + 2*F1tx*t1 + F1xx) / F1t;
p1 = -F2t*t1 / F2p;
p2 = -(F2tt*t1^2 + 2*F2tp*t1*p1 + F2pp*p1^2 + F2t*t2) / F2p;

u1 = Bt*t1 - [1 0];   u2 = Btt*t1^2 + Bt*t2;
v1 = Dt*t1 + Dp*p1;   v2 = Dtt*t1^2 + Dt*t2 + Dpp*p1^2 + Dp*p2;
R.theta = th;  R.phi = ph;  R.xA = xA;
R.beta  = atan2(u(2), u(1));   R.gamma = atan2(v(2), v(1));
R.th1 = t1;  R.th2 = t2;  R.ph1 = p1;  R.ph2 = p2;
R.be1 = (u(1)*u1(2) - u(2)*u1(1)) / G.ell^2;   R.be2 = (u(1)*u2(2) - u(2)*u2(1)) / G.ell^2;
R.ga1 = (v(1)*v1(2) - v(2)*v1(1)) / G.LCD^2;   R.ga2 = (v(1)*v2(2) - v(2)*v2(1)) / G.LCD^2;
R.P1 = d*n3*t1;                                    % dP/dxA
R.res = [u*u' - G.ell^2, v*v' - G.LCD^2];

% transmission angles (0-180 deg): at B between AB and OB, at D between CD and PD; AB lean from the rail
R.muB  = acosd(max(-1, min(1, dot(-u, -R.B) / (norm(u)*norm(R.B)))));
R.muD  = acosd(max(-1, min(1, dot(-v, R.P - R.D) / (norm(v)*norm(R.P - R.D)))));
R.lean = abs(asind(u(2) / norm(u)));
end
