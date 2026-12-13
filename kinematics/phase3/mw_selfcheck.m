function ok = mw_selfcheck(G, p, deltas)
% MW_SELFCHECK  Independent checks of the model.
%  1) Loop closure: the user's F1 and F2 equations are satisfied at every pose.
%  2) Virtual work: actuator work + external work = 0, using numerically differentiated kinematics.
%     This shares no equations with the 15x15 force solve.
%  3) Whole-mechanism equilibrium: ground reactions + rail + actuator balance the external load.
lc = p.cases(p.primary_case);
worstRes = 0;  worstVW = 0;  worstEq = 0;
hh = 1e-3;
for d = deltas(:)'
    S = mw_pose(G, d);
    worstRes = max(worstRes, max(abs(S.res)) / G.ell^2);
    W = mw_aero(G, p, lc, S);
    R = mw_statics(G, S, W.F4, W.M4);
    S1 = mw_pose(G, d - hh);  S2 = mw_pose(G, d + hh);
    if S1.ok && S2.ok
        dx = S2.xA - S1.xA;  dP = S2.P - S1.P;  dph = S2.phi - S1.phi;
        vw = R.Fact*dx + dot(W.F4, dP) + W.M4*dph;
        worstVW = max(worstVW, abs(vw) / max(abs(R.Fact*dx), eps));
    end
    n = [-G.u(2), G.u(1)];
    tot = R.FO + R.FC + R.N*n + R.Fact*G.u + W.F4;
    worstEq = max(worstEq, norm(tot) / max(norm(W.F4), eps));
end
% 4) Locked pose (if a lock is set): whole-mechanism force and moment balance about O,
%    with the lock force in place of the actuator force.
worstLk = 0;  hasLock = false;
for k = 1:numel(p.cases)
    lk = p.cases(k);
    [dl, lockd] = mw_case_deltas(p, lk, []);
    if ~mw_case_active(p, lk) || ~lockd, continue; end
    hasLock = true;
    S = mw_pose(G, dl(1));  W = mw_aero(G, p, lk, S);  R = mw_statics(G, S, W.F4, W.M4, true);
    n = [-G.u(2), G.u(1)];  cr = @(r, f) r(1)*f(2) - r(2)*f(1);
    Fs = R.N*n + R.Fact*G.u;
    tot = R.FO + R.FC + Fs + R.FL + W.F4;
    mom = cr(S.C - S.O, R.FC) + cr(S.A - S.O, Fs) + R.Ms + cr(S.B - S.O, R.FL) + cr(S.P - S.O, W.F4) + W.M4;
    worstLk = max([worstLk, norm(tot) / max(norm(W.F4), eps), abs(mom) / max(abs(W.M4) + norm(W.F4)*norm(S.P - S.O), eps)]);
end
ok = worstRes < 1e-9 && worstVW < 1e-4 && worstEq < 1e-9 && worstLk < 1e-9;
fprintf('\nSelf-check\n');
fprintf('  Loop-closure residual (relative):        %.1e\n', worstRes);
fprintf('  Virtual work vs force solve (relative):  %.1e\n', worstVW);
fprintf('  Whole-mechanism force balance (relative): %.1e\n', worstEq);
if hasLock, fprintf('  Locked pose force and moment balance:     %.1e  (lock: %s)\n', worstLk, p.lock.type); end
if ok, fprintf('  Result: PASS\n'); else, fprintf('  Result: FAIL - do not trust the forces\n'); end
end
