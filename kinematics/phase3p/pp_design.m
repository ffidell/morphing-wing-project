function [p, D] = pp_design(p, x, Tg, s)
% PP_DESIGN  This phase's variables (s.vars: L_PD ang_PD_deg L_OB ang_BOP_deg H_A L_AB) -> Phase 3 parameters, laid
% out exactly as in Phase 3 (mw_apply_design, the usual 10 variables).
%   O, yO_frac, L_OP: KIN_v01's (fixed by the tail motion in Phase 3's layout)
%   D = P + L_PD at ang_PD_deg (link 4 at 0 deg, as in Phase 3)
%   C = centre of the least-squares circle through D's path under the required motion -> xC = C_x - O_x,
%       OC = O_y - C_y (Phase 3's definitions); L_CD = 'auto' closes the loop at 0 deg (= |D - C|)
% D.x10 is the design in Phase 3's 10 variables (the columns of every top_designs.csv).
if nargin < 4, s = pp_settings(); end
v = @(nm) x(strcmp(s.vars, nm));
D0 = Tg.P0 + v('L_PD') * [cosd(v('ang_PD_deg')), sind(v('ang_PD_deg'))];
[C, ~, D.resD] = local_circle(Tg.path(D0));
x10 = Tg.x10;  nm = Tg.names10;
set = @(name, val) find(strcmp(nm, name));
x10(set('L_PD')) = v('L_PD');   x10(set('ang_PD_deg')) = v('ang_PD_deg');
x10(set('L_OB')) = v('L_OB');   x10(set('ang_BOP_deg')) = v('ang_BOP_deg');
x10(set('H_A'))  = v('H_A');    x10(set('L_AB')) = v('L_AB');
x10(set('xC'))   = C(1) - Tg.O(1);   x10(set('OC')) = Tg.O(2) - C(2);
x10(set('L_OP')) = Tg.L_OP;     x10(set('yO_frac')) = Tg.yO_frac;
p = mw_apply_design(p, x10);
D.O = Tg.O;  D.C = C;  D.P0 = Tg.P0;  D.D0 = D0;  D.L_OP = Tg.L_OP;  D.L_CD = norm(D0 - C);  D.x10 = x10;
end

function [c, r, res] = local_circle(X)
% least-squares circle (algebraic fit, then a few Gauss-Newton steps on the geometric error); res = max |dist - r|
A = [2*X, ones(size(X,1),1)];  b = sum(X.^2, 2);  q = A \ b;
c = q(1:2)';  r = sqrt(max(q(3) + sum(c.^2), eps));
for k = 1:5
    dv = X - c;  di = sqrt(sum(dv.^2, 2));  e = di - r;
    J = [-dv ./ di, -ones(size(di))];
    st = -(J \ e);  c = c + st(1:2)';  r = r + st(3);
    if norm(st) < 1e-9, break; end
end
res = max(abs(sqrt(sum((X - c).^2, 2)) - r));
end
