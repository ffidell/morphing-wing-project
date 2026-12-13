function z = mw_polish(z0, p, o, solver)
% MW_POLISH  Polishes one design (scaled 0..1 between the variable limits) by minimising mw_objective.
% solver = 'patternsearch' (Global Optimization Toolbox) or 'fminsearch' (the original method); default
% o.polish_solver, checked by mw_solver. Up to o.refine_evals evaluations. Used by run_refine and
% run_xfoil_check(true).
if nargin < 4 || isempty(solver), solver = mw_solver(o.polish_solver, 'polish'); end
nv = numel(z0);
if strcmp(solver, 'patternsearch')
    % bounds handled by the solver (0..1 = the variable limits); first steps are 10 % of each range
    opt = optimoptions('patternsearch', 'MaxFunctionEvaluations', o.refine_evals, 'InitialMeshSize', 0.1, ...
        'MeshTolerance', 1e-3, 'FunctionTolerance', 1e-4, 'Display', 'off');
    z = patternsearch(@(zz) mw_objective(zz, p, o), z0, [], [], [], [], zeros(1, nv), ones(1, nv), [], opt);
else
    opt = optimset('MaxFunEvals', o.refine_evals, 'MaxIter', o.refine_evals, 'TolX', 1e-3, 'TolFun', 1e-4, 'Display', 'off');
    z = fminsearch(@(zz) mw_objective(zz, p, o), z0, opt);
end
z = min(max(z, 0), 1);
end
