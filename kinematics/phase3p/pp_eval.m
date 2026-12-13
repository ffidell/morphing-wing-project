function M = pp_eval(x, p, o, s, Tg, mode)
% PP_EVAL  One design of the tail-path search: Phase 3's full evaluation (mw_evaluate: assembly to +40 deg, no dead
% point, fit with the real lug sizes and 2 mm clearance, rod angles, air loads + belt, forces) plus this phase's rules:
%   v_path   E and T within s.tol_mm of the required positions at every check angle
%   v_stroke screw stroke >= s.min_stroke_mm, and <= s.act_max_stroke_mm (the actuator's own stroke)
%   v_front  pivots O and C, and the actuator body (s.act_length_mm behind the slider's most forward position), aft
%            of the 50 % chord spar; slider aft-most position <= s.slider_aft_frac of chord
%   v_act    actuator body inside the wing (s.act_half_h_mm + skin + clearance from both skins), along its whole length
%   v_box    the derived xC and OC (C from the circle fit) inside Phase 3's own bounds (mw_opt_settings)
% M.mscore = the score in pp_settings; M.mfeasible = every rule passes. A design that makes the code fail fails all.
if nargin < 6, mode = 'fast'; end
M = struct('mfeasible', false, 'viol', 10, 'mscore', NaN, 'tailErr', NaN, 'stroke', NaN, 'peakFact', NaN, ...
    'peakPin', NaN, 'minGap', NaN, 'reason', '', 'v_path', 0, 'v_stroke', 0, 'v_front', 0, 'v_act', 0, 'D', [], ...
    'flapsDown', NaN, 'bend30', NaN, 'act', [], 'v_box', 0);
try
    [pk, D] = pp_design(p, x, Tg, s);  M.D = D;
    jx = strcmp(o.names, 'xC');  jo = strcmp(o.names, 'OC');
    M.v_box = 10 * (max(0, (o.lb(jx) - D.x10(jx)) / (o.ub(jx) - o.lb(jx))) + max(0, (D.x10(jx) - o.ub(jx)) / (o.ub(jx) - o.lb(jx))) + ...
                    max(0, (o.lb(jo) - D.x10(jo)) / (o.ub(jo) - o.lb(jo))) + max(0, (D.x10(jo) - o.ub(jo)) / (o.ub(jo) - o.lb(jo))));
    [err, ok] = pp_tail_error(D, Tg);  M.tailErr = err;
    if ~ok, M.viol = 10;  M.reason = 'four-bar does not assemble over the range';  return; end
    M.v_path = log1p(max(0, err / s.tol_mm - 1));
    if err > 20 * s.tol_mm                                 % far off: not worth the full evaluation
        M.viol = 5 + M.v_path;  M.reason = sprintf('tail off its required path by %.1f mm', err);  return
    end
    E = mw_evaluate(pk, o, mode);
    f = fieldnames(E);  for k = 1:numel(f), M.(f{k}) = E.(f{k}); end
    M.D = D;  M.tailErr = err;
    G = mw_setup(pk);
    Sa = mw_pose(G, -2);  Sb = mw_pose(G, 30);
    if Sa.ok && Sb.ok
        u = G.u;  c = G.c;
        A1 = Sa.A;  A2 = Sb.A;                              % slider at -2 (most forward) and +30 (most aft)
        mount = A1 - s.act_length_mm * u;                   % back end of the actuator body
        M.act = struct('mount', mount, 'A_fwd', A1, 'A_aft', A2, 'dir', u);
        xs = s.spar_frac * c;
        M.v_front = 10 * max(0, (xs - min([D.O(1), D.C(1), mount(1)])) / c) + 10 * max(0, (A2(1) - s.slider_aft_frac*c) / c);
        M.v_stroke = max(0, 1 - M.stroke / s.min_stroke_mm) + max(0, M.stroke / s.act_max_stroke_mm - 1);
        need = s.act_half_h_mm + mw_fit_skin(pk) + s.clearance_mm;  w = 0;
        for tt = linspace(0, 1, 15)
            q = mount + tt * (A1 - mount);
            w = max([w, need - (G.yu(q(1)) - q(2)), need - (q(2) - G.yl(q(1)))]);
        end
        M.v_act = max(0, w / need);
        if isfield(G, 'belt') && ~isempty(G.belt) && G.belt.ok      % this design's own screw travel per degree
            S1 = mw_pose(G, 29.5);  S2 = mw_pose(G, 30.5);
            if S1.ok && S2.ok
                M.bend30 = abs(interp1(G.belt.d, G.belt.dUdd, 30) / ((S2.xA - S1.xA) / (pi/180)));
            end
        end
    else
        M.v_front = 1;
    end
    if isfield(M, 'curves') && ~isempty(M.curves) && ~isempty(M.curves{1}), M.flapsDown = max(abs(M.curves{1}.Fact)); end
    M.viol = M.viol + M.v_path + M.v_stroke + M.v_front + M.v_act + M.v_box;
    if ~isnan(M.peakFact) && M.stroke > 0
        M.mscore = s.w_force * M.peakFact / s.ref_force_N + s.w_pin * M.peakPin / s.ref_pin_N + ...
                   s.w_stroke * s.ref_stroke_mm / M.stroke;
    end
    M.mfeasible = M.viol == 0 && M.minGap >= 1;
    if ~M.mfeasible
        if M.v_path > 0, M.reason = sprintf('tail off its required path by %.2f mm', err);
        elseif M.v_box > 0, M.reason = sprintf('ground pivot C outside Phase 3''s box (xC %.1f, OC %.1f)', D.x10(jx), D.x10(jo));
        elseif M.v_front > 0, M.reason = 'pivot, actuator or slider outside the 50-70 % chord fixed structure';
        elseif M.v_act > 0, M.reason = 'actuator body does not fit inside the wing';
        elseif M.v_stroke > 0, M.reason = sprintf('stroke %.1f mm outside %g-%g mm', M.stroke, s.min_stroke_mm, s.act_max_stroke_mm);
        elseif isempty(M.reason), M.reason = 'fails a Phase 3 rule'; end
    end
catch err
    M.viol = 10;  M.reason = ['evaluation error: ' err.message];
end
end
