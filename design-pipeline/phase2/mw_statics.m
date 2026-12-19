function R = mw_statics(G, S, F4, M4)
% MW_STATICS  Pin forces and actuator force for one pose, quasi-static, ideal pins.
% F4 [N] and M4 [N.mm, about P] are the external loads on link 4.
% 5 moving links x 3 equations = 15 equations. 15 unknowns: 6 pins x 2, rail normal N,
% rail moment Ms, actuator force Fact (along the rail, + = pushes the slider aft = flap down).
% Pin force convention (Newton's third law built in), force acting ON the first body named:
%   A: on link 2 from slider 1      B: on link 3 from link 2
%   O: on link 3 from ground        P: on link 4 from link 3
%   D: on link 4 from link 5        C: on link 5 from ground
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
K(1,13) = n(1);  K(2,13) = n(2);  K(1,15) = u(1);  K(2,15) = u(2);  K(3,14) = 1;   % slider
b(10) = -F4(1);  b(11) = -F4(2);  b(12) = -M4;                                     % load on link 4
x = K \ b;
R.FA = x(1:2)';  R.FB = x(3:4)';  R.FO = x(5:6)';  R.FP = x(7:8)';  R.FD = x(9:10)';  R.FC = x(11:12)';
R.N = x(13);  R.Ms = x(14);  R.Fact = x(15);
R.pinMag = [norm(R.FA), norm(R.FB), norm(R.FO), norm(R.FP), norm(R.FD), norm(R.FC)];
R.cond = cond(K);
end

function K = add_pin(K, row, col, rvec, sgn)
K(row,   col)   = K(row,   col)   + sgn;             % sum Fx
K(row+1, col+1) = K(row+1, col+1) + sgn;             % sum Fy
K(row+2, col)   = K(row+2, col)   - sgn * rvec(2);   % moment of Fx about the link's reference point
K(row+2, col+1) = K(row+2, col+1) + sgn * rvec(1);   % moment of Fy
end
