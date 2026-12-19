function [err, ok, Pp] = pp_tail_error(D, Tg)
% PP_TAIL_ERROR  How far the tail of the four-bar O-P-D-C is from the required positions [mm], over the check angles.
% The tail turns by exactly the flap angle by construction (link 4 angle = -flap), so every tail point (E, T
% included) is off by exactly the same vector as P: error = |P(delta) - P_required(delta)|. P is found from the two
% circles (P round O at L_OP, and D = P + R(delta)(D0 - P0) round C at L_CD), on the branch followed from 0 deg.
n = numel(Tg.d);  Pp = nan(n, 2);  ok = true;
Pt = Tg.path(D.P0);
order = [Tg.i0:n, Tg.i0-1:-1:1];  prev = D.P0;
for i = order
    if i == Tg.i0 - 1, prev = D.P0; end
    v = (Tg.R(:,:,i) * (D.D0 - D.P0)')';
    q = local_meet(D.O, D.L_OP, D.C - v, D.L_CD);
    if isempty(q), ok = false;  break; end
    [~, j] = min(sum((q - prev).^2, 2));
    Pp(i,:) = q(j,:);  prev = Pp(i,:);
end
if ~ok, err = Inf; return; end
err = max(sqrt(sum((Pp - Pt).^2, 2)));
end

function q = local_meet(c1, r1, c2, r2)
d = norm(c2 - c1);
if d < 1e-9 || d > r1 + r2 || d < abs(r1 - r2), q = []; return; end
a = (r1^2 - r2^2 + d^2) / (2*d);  h = sqrt(max(r1^2 - a^2, 0));
e = (c2 - c1) / d;  m = c1 + a*e;  n = [-e(2), e(1)];
q = [m + h*n; m - h*n];
end
