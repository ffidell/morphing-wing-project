function [p, rd] = mw_load_design(p, k)
% MW_LOAD_DESIGN  Loads row k of top_designs.csv (written by run_refine) into the parameters.
% Uses the newest results/run_### folder that has a top_designs.csv (returned as rd).
rd = mw_find_result('top_designs.csv');
[M, names] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
[~, rn] = fileparts(rd);
fprintf('Design %d loaded from results\\%s\\top_designs.csv\n', k, rn);
if k > size(M, 1), error('top_designs.csv has only %d designs.', size(M, 1)); end
o = mw_opt_settings();
x = zeros(1, numel(o.names));
for i = 1:numel(o.names)
    x(i) = M(k, strcmp(names, o.names{i}));
end
p = mw_apply_design(p, x);
end
