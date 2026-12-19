function [th, xA, ok, it, res] = kin_pose(G, ph, th0, xA0, k)
% KIN_POSE  Solves the two loop-closure equations of the hand sheet for one flap position, by Newton's method.
%   F1(theta, xA)  = (L_OB cos(theta+aB) - xA)^2 + (L_OB sin(theta+aB) - H_A)^2 - L_AB^2 = 0   (loop O-A-B)
%   F2(theta, phi) = (L_OP cos(theta) + L_PD cos(phi+aD) - xC)^2
%                  + (L_OP sin(theta) + L_PD sin(phi+aD) + OC)^2 - L_CD^2 = 0                 (loop O-P-D-C)
% Unknowns theta (link 3) and xA (slider), for a given phi (link 4, = -flap angle), starting from th0, xA0.
% This is a separate solution from Phase 3's mw_pose (closed form), so the two check each other.
ok = false;  th = th0;  xA = xA0;
for it = 1:k.newton_maxit
    [r, J] = local_res(G, th, xA, ph);
    if any(~isfinite(J(:))) || abs(det(J)) < 1e-12 * G.ell^2 * G.a * G.d, break; end
    dz = -J \ r;
    th = th + dz(1);  xA = xA + dz(2);
    if abs(dz(1)) < k.newton_tol && abs(dz(2)) < k.newton_tol * G.ell
        [r, ~] = local_res(G, th, xA, ph);
        ok = max(abs(r)) < 1e-8 * G.ell^2;
        break
    end
end
res = local_res(G, th, xA, ph);
th = atan2(sin(th), cos(th));
end

function [r, J] = local_res(G, th, xA, ph)
c1 = cos(th + G.b3);  s1 = sin(th + G.b3);
u = [G.a*c1 - xA, G.a*s1 - G.h];                 % B - A
D = G.d*[cos(th), sin(th)] + G.r*[cos(ph + G.b4), sin(ph + G.b4)];
v = D - G.Cm;                                    % D - C
r = [u*u' - G.ell^2;  v*v' - G.LCD^2];
J = [2*u*(G.a*[-s1; c1]),  -2*u(1);
     2*v*(G.d*[-sin(th); cos(th)]),  0];
end
