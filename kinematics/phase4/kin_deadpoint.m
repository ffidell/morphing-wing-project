function DP = kin_deadpoint(G, K, k)
% KIN_DEADPOINT  First dead point beyond the working range: the flap angle where the screw can no longer
% drive the flap further. Found by following the linkage past the last angle of K in steps of k.dead_step_deg:
%   'toggle at B'  - AB in line with OB (dF1/dtheta = 0): the slider stops and reverses
%   'toggle at D'  - CD in line with PD (dF2/dphi = 0): link 4 turns with no screw motion
%   'link 3 reverses' / 'loop cannot close' - no pose further on (dF2/dtheta = 0 or no real solution)
% Then refined to 0.01 deg by bisection. DP.delta = NaN if nothing happens before k.dead_max_deg.
j = find(K.ok, 1, 'last');
d0 = K.delta(j);  th = K.theta(j);  xA = K.xA(j);
R0 = kin_rates(G, th, xA, -d0*pi/180);
DP = struct('delta', NaN, 'type', 'none before the search limit', 'margin', NaN);
d = d0;
while d < k.dead_max_deg
    d1 = d + k.dead_step_deg;
    [th1, xA1, ok] = kin_pose(G, -d1*pi/180, th, xA, k);
    if ok
        R1 = kin_rates(G, th1, xA1, -d1*pi/180);
        ok = abs(th1 - th) < 0.2 && sign(R1.F2t) == sign(R0.F2t);   % a jump means the branch was lost
    end
    if ~ok
        [DP.delta, ~] = local_bisect(G, k, d, d1, th, xA, @(R) 1, true);
        DP.type = 'link 3 reverses (loop cannot go further)';
        break
    end
    if sign(R1.F1t) ~= sign(R0.F1t)
        DP.delta = local_bisect(G, k, d, d1, th, xA, @(R) R.F1t * sign(R0.F1t), false);
        DP.type = 'toggle at B (AB in line with OB)';  break
    end
    if sign(R1.F2p) ~= sign(R0.F2p)
        DP.delta = local_bisect(G, k, d, d1, th, xA, @(R) R.F2p * sign(R0.F2p), false);
        DP.type = 'toggle at D (CD in line with PD)';  break
    end
    d = d1;  th = th1;  xA = xA1;  R0 = R1;
end
DP.margin = DP.delta - K.delta(j);
end

function [dm, okm] = local_bisect(G, k, a, b, th, xA, g, failMode)
% largest angle in [a, b] where the pose solves (failMode) or where g(R) stays > 0
okm = true;
for it = 1:30
    dm = (a + b) / 2;
    [thm, xAm, okm] = kin_pose(G, -dm*pi/180, th, xA, k);
    if failMode
        good = okm && abs(thm - th) < 0.2;
    else
        good = okm && g(kin_rates(G, thm, xAm, -dm*pi/180)) > 0;
    end
    if good, a = dm;  th = thm;  xA = xAm; else, b = dm; end
    if b - a < 0.01, break; end
end
dm = (a + b) / 2;
end
