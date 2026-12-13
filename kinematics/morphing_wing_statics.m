function morphing_wing_statics()
% MORPHING_WING_STATICS  Pin forces in the morphing-wing mechanism (6 links, 1 DOF).
%
% How to run: save this file as morphing_wing_statics.m, open it in MATLAB,
% and press Run (or type  morphing_wing_statics  in the Command Window).
%
% Conventions (same as the hand notes and the SolidWorks model):
%   origin = pivot O, x0 to the right, y0 up, lengths in mm, forces in N.
%   The input force F_in pushes the slider (point A) along +x0, towards O.
%
% Method: quasi-static equilibrium, ideal pins, no friction/gravity/inertia.
%   Each of the 5 moving links gives 3 equations (sum Fx, sum Fy, sum M) -> 15 equations.
%   15 unknowns: 2 force components at each of the 6 pins A B O P D C (12),
%   the rail normal force N, the rail moment Ms, and the tip load Q at T
%   that holds F_in in equilibrium. Solved as  K * x = b  at every slider position.
%   Pin force convention (Newton's 3rd law built in):
%     A: on link 2 from slider 1    B: on link 3 from link 2
%     O: on link 3 from ground      P: on link 4 from link 3
%     D: on link 4 from link 5      C: on link 5 from ground

%% ---- Inputs you can change ----
L.AB = 80;  L.OB = 20;  L.OP = 50;  L.PD = 20;  L.PT = 50;
L.CD = sqrt(4100);  L.HA = 20;  L.OC = 20;
F_in = 100;            % N, push on the slider
loadMode = 'normal';   % 'normal' = tip load perpendicular to PT, 'vertical' = along y0
xA_detail = -80;       % pose printed in detail (moved to mid-travel if unreachable)
% Slider positions to try: everything A could reach; unreachable ones are skipped
xA_list = -(L.AB + L.OB) : 0.5 : 0;

%% ---- Sweep over the travel ----
pinNames = {'A','B','O','P','D','C'};
xs = [];  Fmag = [];  Qs = [];
for xA = xA_list
    r = solve_pose(xA, L, F_in, loadMode);
    if isempty(r), continue; end          % mechanism can't reach this xA
    xs(end+1) = xA;                       %#ok<AGROW>
    Fmag(end+1, :) = r.Fmag;              %#ok<AGROW>
    Qs(end+1) = r.Q;                      %#ok<AGROW>
end
if isempty(xs)
    error('These lengths cannot be assembled at any slider position - check the values.');
end
fprintf('Reachable range: xA = %.1f to %.1f mm (%d poses)\n', xs(1), xs(end), numel(xs));
if any(diff(xs) > 0.75)
    warning('The reachable range has gaps: the mechanism may lock up partway through.');
end

%% ---- Detailed results at one pose ----
r = solve_pose(xA_detail, L, F_in, loadMode);
if isempty(r)
    xA_detail = xs(round(end/2));
    r = solve_pose(xA_detail, L, F_in, loadMode);
end
fprintf('\nxA = %g mm: theta = %.2f deg, phi = %.2f deg, tip load Q = %.2f N\n', ...
        xA_detail, rad2deg(r.th), rad2deg(r.ph), r.Q);
fprintf('%-4s %10s %10s %10s\n', 'Pin', 'Fx (N)', 'Fy (N)', '|F| (N)');
for k = 1:6
    fprintf('%-4s %10.2f %10.2f %10.2f\n', pinNames{k}, r.F(k,1), r.F(k,2), r.Fmag(k));
end
fprintf('Rail normal N = %.2f N, rail moment = %.3f N.mm\n', r.N, r.Ms);

%% ---- Graph 1: pin forces vs slider position ----
figure('Name', 'Pin forces');
plot(xs, Fmag(:,3), 'LineWidth', 2); hold on        % O
plot(xs, Fmag(:,1), 'LineWidth', 2)                 % A (= B)
plot(xs, Fmag(:,4), 'LineWidth', 2)                 % P
plot(xs, Fmag(:,6), 'LineWidth', 2)                 % C (= D)
hold off; grid on
xlabel('Slider position x_A (mm)'); ylabel('Pin force (N)');
title(sprintf('Pin forces for a %g N slider push (tip load %s)', F_in, loadMode));
legend('Pin O', 'Pins A and B', 'Pin P', 'Pins C and D', 'Location', 'northwest');
ylim([0, 1.1*max(Fmag(:))]);

%% ---- Graph 2: tip load the mechanism can hold ----
figure('Name', 'Tip load');
plot(xs, Qs, 'LineWidth', 2); grid on
xlabel('Slider position x_A (mm)'); ylabel('Tip load Q at T (N)');
title(sprintf('Tip load balanced by a %g N slider push', F_in));

%% ---- Save all results to a CSV next to this file ----
fid = fopen('statics_sweep.csv', 'w');
fprintf(fid, 'xA_mm,Q_N,A_N,B_N,O_N,P_N,D_N,C_N\n');
fprintf(fid, '%.1f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f\n', [xs(:), Qs(:), Fmag]');
fclose(fid);
fprintf('Saved statics_sweep.csv\n');
end


%% ======================= Local functions =======================

function r = solve_pose(xA, L, F_in, loadMode)
% Geometry + 15x15 equilibrium solve at one slider position. Returns [] if unreachable.
r = [];
[th, ph, ok] = kinematics(xA, L);
if ~ok, return; end

% Joint positions
O = [0 0];  C = [0 -L.OC];  A = [xA L.HA];
B = L.OB * [-sin(th) cos(th)];
P = L.OP * [ cos(th) sin(th)];
D = P + L.PD * [-sin(ph) cos(ph)];
T = P + L.PT * [ cos(ph) sin(ph)];

% Tip load direction
if strcmp(loadMode, 'normal')
    u = [-sin(ph) cos(ph)];            % perpendicular to PT
else
    u = [0 1];                         % vertical
end

% Unknown columns: A=1:2 B=3:4 O=5:6 P=7:8 D=9:10 C=11:12, N=13, Ms=14, Q=15
% Equation rows:   link1 1:3, link2 4:6, link3 7:9, link4 10:12, link5 13:15
K = zeros(15);  b = zeros(15, 1);
% Moment reference point for each link: slider->A, link2->A, link3->O, link4->P, link5->C
K = add_pin(K, 4,  1, A - A, +1);  K = add_pin(K, 1,  1, A - A, -1);   % pin A
K = add_pin(K, 7,  3, B - O, +1);  K = add_pin(K, 4,  3, B - A, -1);   % pin B
K = add_pin(K, 7,  5, O - O, +1);                                      % pin O (ground)
K = add_pin(K, 10, 7, P - P, +1);  K = add_pin(K, 7,  7, P - O, -1);   % pin P
K = add_pin(K, 10, 9, D - P, +1);  K = add_pin(K, 13, 9, D - C, -1);   % pin D
K = add_pin(K, 13, 11, C - C, +1);                                     % pin C (ground)
% Slider: rail normal force (y), rail moment, known input force in x
K(2, 13) = 1;  K(3, 14) = 1;  b(1) = -F_in;
% Tip load Q*u at T on link 4
rT = T - P;
K(10, 15) = u(1);  K(11, 15) = u(2);  K(12, 15) = rT(1)*u(2) - rT(2)*u(1);

x = K \ b;

r.th = th;  r.ph = ph;
r.F = reshape(x(1:12), 2, 6)';        % rows = pins A B O P D C, cols = [Fx Fy]
r.Fmag = sqrt(sum(r.F.^2, 2))';
r.N = x(13);  r.Ms = x(14);  r.Q = x(15);
end


function K = add_pin(K, row, col, rvec, sgn)
% Adds a pin force (columns col, col+1) to one link's 3 equations starting at row.
% rvec = vector from the link's moment reference point to the pin.
K(row,   col)   = K(row,   col)   + sgn;              % sum Fx
K(row+1, col+1) = K(row+1, col+1) + sgn;              % sum Fy
K(row+2, col)   = K(row+2, col)   - sgn * rvec(2);    % moment of Fx
K(row+2, col+1) = K(row+2, col+1) + sgn * rvec(1);    % moment of Fy
end


function [th, ph, ok] = kinematics(xA, L)
% Closed-form solution of F1(theta, xA) = 0 and F2(theta, phi) = 0
% (same branch as the SolidWorks model: theta = phi = 0 at xA = -80).
th = 0;  ph = 0;  ok = false;
K1 = (L.AB^2 - L.OB^2 - xA^2 - L.HA^2) / (2*L.OB);
s = K1 / hypot(xA, L.HA);
if abs(s) > 1, return; end
th = atan(L.HA / xA) - asin(s);
uu = L.OP*cos(th);
vv = L.OP*sin(th) + L.OC;
K2 = (L.CD^2 - uu^2 - vv^2 - L.PD^2) / (2*L.PD);
c = K2 / hypot(uu, vv);
if abs(c) > 1, return; end
ph = acos(c) - atan2(uu, vv);
ok = true;
end
