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
ok = worstRes < 1e-9 && worstVW < 1e-4 && worstEq < 1e-9;
fprintf('\nSelf-check\n');
fprintf('  Loop-closure residual (relative):        %.1e\n', worstRes);
fprintf('  Virtual work vs force solve (relative):  %.1e\n', worstVW);
fprintf('  Whole-mechanism force balance (relative): %.1e\n', worstEq);
if ok, fprintf('  Result: PASS\n'); else, fprintf('  Result: FAIL - do not trust the forces\n'); end
end
