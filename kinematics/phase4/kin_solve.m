function K = kin_solve(G, deltas, k)
% KIN_SOLVE  Kinematics of one design over the flap angles deltas [deg] (down positive, delta = -phi).
% Starts at neutral (delta = 0) and follows the linkage up and down step by step (each Newton solve starts
% from the previous pose), so the same assembly branch is kept throughout.
% Returns K with one row per angle: angles, screw position, first and second derivatives, joint positions in
% the mechanism frame (origin O, x0 along the slider rail), trailing-edge path, transmission angles, residuals.
deltas = sort(deltas(:))';
[th0, xA0, ok0] = kin_pose(G, 0, 0, G.a*cos(G.b3) - G.ell, k);   % neutral, A to the left of B
if ~ok0, error('kin_solve: the neutral pose could not be solved.'); end
n = numel(deltas);
K.delta = deltas;  K.ok = false(1, n);  K.th0 = th0;  K.xA0 = xA0;
f = {'theta','phi','xA','beta','gamma','th1','th2','ph1','ph2','be1','be2','ga1','ga2','muB','muD','lean','F1t','F2t','F2p','it'};
for j = 1:numel(f), K.(f{j}) = nan(1, n); end
pts = {'A','B','P','D','T','E','TE'};
for j = 1:numel(pts), K.(pts{j}) = nan(n, 2); end
K.TE1 = nan(n, 2);  K.res = nan(n, 2);
K.O = [0 0];  K.C = G.Cm;

% tail points carried by link 4, in the mechanism frame at neutral
toM = @(X) (G.Rt' * (X - G.O)')';
P0 = G.d*[cos(th0), sin(th0)];
rel.T = toM(G.T0) - P0;  rel.E = toM(G.E0) - P0;  rel.TE = toM(G.tailUp(end,:)) - P0;

up = find(deltas >= 0);  dn = fliplr(find(deltas < 0));
for branch = {up, dn}
    idx = branch{1};  th = th0;  xA = xA0;  dprev = 0;
    for j = idx
        % sub-steps of at most 0.5 deg keep Newton on the same branch
        ns = max(1, ceil(abs(deltas(j) - dprev) / 0.5));
        okj = true;
        for s = 1:ns
            dd = dprev + (deltas(j) - dprev) * s / ns;
            [th, xA, okj, it] = kin_pose(G, -dd*pi/180, th, xA, k);
            if ~okj, break; end
        end
        if ~okj, break; end
        dprev = deltas(j);
        R = kin_rates(G, th, xA, -deltas(j)*pi/180);
        K.ok(j) = true;  K.it(j) = it;
        for q = 1:numel(f)-1, K.(f{q})(j) = R.(f{q}); end
        K.A(j,:) = R.A;  K.B(j,:) = R.B;  K.P(j,:) = R.P;  K.D(j,:) = R.D;  K.res(j,:) = R.res;
        Rp = [cos(R.phi) -sin(R.phi); sin(R.phi) cos(R.phi)];
        K.T(j,:) = R.P + (Rp*rel.T')';  K.E(j,:) = R.P + (Rp*rel.E')';
        K.TE(j,:) = R.P + (Rp*rel.TE')';
        K.TE1(j,:) = R.P1 + R.ph1 * ([0 -1; 1 0] * Rp * rel.TE')';   % trailing-edge travel per mm of screw
    end
end
K.stroke = K.xA - xA0;                       % + = slider moves aft
K.ddelta = -K.ph1 * 180/pi;                  % flap degrees per mm of screw
K.TEspeed = sqrt(sum(K.TE1.^2, 2))';         % mm of trailing-edge travel per mm of screw
end
