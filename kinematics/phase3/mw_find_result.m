function rd = mw_find_result(pattern)
% MW_FIND_RESULT  Newest run folder (results/run_###) that contains a file matching `pattern`.
% Used to find the inputs of a step, e.g. the search results for run_refine.
[~, ~, runs] = mw_run_list();
for k = numel(runs):-1:1
    if ~isempty(dir(fullfile(runs{k}, pattern))), rd = runs{k};  return; end
end
error('No run folder in results contains %s yet. Run the step that makes it first.', pattern);
end
