function K = mw_skin(G, S)
% MW_SKIN  Outer profile for a pose: fixed front, free flexible skins, solid tail.
% The flexible skins are cubic curves tangent to the fixed skin and to the tail skin
% (the shape of a thin elastic strip clamped at both ends).
R = S.Rphi;
mv = @(Q) repmat(S.P, size(Q,1), 1) + (R * (Q - repmat(G.P0, size(Q,1), 1))')';
tailUp = mv(G.tailUp);   tailLo = mv(G.tailLo);
flexUp = local_hermite(G.U0, tailUp(1,:), G.tanU0, (R * G.tanUe')');
flexLo = local_hermite(G.L0, tailLo(1,:), G.tanL0, (R * G.tanLe')');
K.upper = [G.fixUp; flexUp; tailUp];
K.lower = [G.fixLo; flexLo; tailLo];
K.poly  = [K.upper; flipud(K.lower)];
K.flexUp = [G.U0; flexUp; tailUp(1,:)];
K.flexLo = [G.L0; flexLo; tailLo(1,:)];
K.tail  = [tailUp; flipud(tailLo)];
end

function H = local_hermite(p0, p1, t0, t1)
L = norm(p1 - p0);  m0 = t0 * L;  m1 = t1 * L;
t = linspace(0, 1, 22)';  t = t(2:end-1);
H = (2*t.^3 - 3*t.^2 + 1) * p0 + (t.^3 - 2*t.^2 + t) * m0 + (-2*t.^3 + 3*t.^2) * p1 + (t.^3 - t.^2) * m1;
end
