function R = mw_statics(G, S, F4, M4, locked)
% MW_STATICS  Pin forces and actuator force for one pose, quasi-static, ideal pins.
% locked = true: the pose is held by the mechanical lock (G.lock.type, see mw_params):
%   'link3' - the 15th unknown is the lock-bolt force on link 3 at B (perpendicular to OB) instead
%             of the actuator force, so link AB, the slider and the screw carry nothing.
%   'screw' - same equations; the brake holds the slider, so R.Flock = |R.Fact| and R.Fscrew = 0.
% Outputs added for the lock and the screw:
%   R.Fscrew  force the screw must push = |Fact| + mu_guide*|N| (0 when the lock holds the pose)
%   R.Flock   lock force (0 when not locked)       R.FL  lock force on link 3 at B (vector)
% F4 [N] and M4 [N.mm, about P] are the external loads on link 4.
% 5 moving links x 3 equations = 15 equations. 15 unknowns: 6 pins x 2, rail normal N,
% rail moment Ms, actuator force Fact (along the rail, + = pushes the slider aft = flap down).
% Pin force convention (Newton's third law built in), force acting ON the first body named:
%   A: on link 2 from slider 1      B: on link 3 from link 2
%   O: on link 3 from ground        P: on link 4 from link 3
%   D: on link 4 from link 5        C: on link 5 from ground
if nargin < 5, locked = false; end
lockType = 'none';  if isfield(G, 'lock'), lockType = G.lock.type; end
if strcmp(lockType, 'none'), locked = false; end
boltLock = locked && strcmp(lockType, 'link3');
u = G.u;  n = [-u(2), u(1)];
K = zeros(15);  b = zeros(15, 1);
% rows: slider 1:3, link2 4:6, link3 7:9, link4 10:12, link5 13:15
% cols: A 1:2, B 3:4, O 5:6, P 7:8, D 9:10, C 11:12, N 13, Ms 14, Fact 15
K = add_pin(K, 4,  1,  [0 0],      +1);   K = add_pin(K, 1,  1, [0 0],      -1);   % A
K = add_pin(K, 7,  3,  S.B - S.O,  +1);   K = add_pin(K, 4,  3, S.B - S.A,  -1);   % B
K = add_pin(K, 7,  5,  [0 0],      +1);                                            % O
K = add_pin(K, 10, 7,  [0 0],      +1);   K = add_pin(K, 7,  7, S.P - S.O,  -1);   % P
K = add_pin(K, 10, 9,  S.D - S.P,  +1);   K = add_pin(K, 13, 9, S.D - S.C,  -1);   % D
K = add_pin(K, 13, 11, [0 0],      +1);                                            % C
K(1,13) = n(1);  K(2,13) = n(2);  K(3,14) = 1;                                     % slider
if boltLock
    rB = S.B - S.O;  t = [-rB(2), rB(1)] / norm(rB);                                % bolt direction
    K(7,15) = t(1);  K(8,15) = t(2);  K(9,15) = rB(1)*t(2) - rB(2)*t(1);            % bolt on link 3
else
    K(1,15) = u(1);  K(2,15) = u(2);                                                % actuator on slider
end
b(10) = -F4(1);  b(11) = -F4(2);  b(12) = -M4;                                     % load on link 4
x = K \ b;
R.FA = x(1:2)';  R.FB = x(3:4)';  R.FO = x(5:6)';  R.FP = x(7:8)';  R.FD = x(9:10)';  R.FC = x(11:12)';
R.N = x(13);  R.Ms = x(14);
mu = 0;  if isfield(G, 'screw'), mu = G.screw.mu_guide; end
if boltLock
    R.Fact = 0;  R.FL = x(15) * t;  R.Flock = abs(x(15));  R.Fscrew = 0;
else
    R.Fact = x(15);  R.FL = [0 0];
    if locked, R.Flock = abs(R.Fact);  R.Fscrew = 0;              % brake on the screw holds it
    else,      R.Flock = 0;  R.Fscrew = abs(R.Fact) + mu*abs(R.N); end
end
R.pinMag = [norm(R.FA), norm(R.FB + R.FL), norm(R.FO), norm(R.FP), norm(R.FD), norm(R.FC)];   % B includes the lock bolt
R.cond = cond(K);
end

function K = add_pin(K, row, col, rvec, sgn)
K(row,   col)   = K(row,   col)   + sgn;             % sum Fx
K(row+1, col+1) = K(row+1, col+1) + sgn;             % sum Fy
K(row+2, col)   = K(row+2, col)   - sgn * rvec(2);   % moment of Fx about the link's reference point
K(row+2, col+1) = K(row+2, col+1) + sgn * rvec(1);   % moment of Fy
end
