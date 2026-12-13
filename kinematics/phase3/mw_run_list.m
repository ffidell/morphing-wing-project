function [newest, n, runs] = mw_run_list(base)
% MW_RUN_LIST  Run folders in results/, oldest first. newest = full path of the latest ('' if none),
% n = its number (0 if none), runs = full paths of every run folder.
% Run folders are run_### followed by the skin type and the lock (run_009_rubber_slot_nolock, since 1 Dec 2026), or
% plain run_###. Other names (run_006_repolish_belt) are not runs and are skipped.
if nargin < 1
    here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
    base = fullfile(here, 'results');
end
d = dir(fullfile(base, 'run_*'));
d = d([d.isdir]);
nums = nan(1, numel(d));
for k = 1:numel(d)
    t = regexp(d(k).name, '^run_(\d+)', 'tokens', 'once');
    if ~isempty(t) && ~strcmp(mw_run_short(d(k).name), ['run_' t{1}]), t = []; end   % e.g. run_006_repolish_...: a copy
    if ~isempty(t), nums(k) = str2double(t{1}); end
end
keep = ~isnan(nums);  d = d(keep);  nums = nums(keep);
[nums, is] = sort(nums);  d = d(is);
runs = cellfun(@(s) fullfile(base, s), {d.name}, 'UniformOutput', false);
if isempty(d), newest = '';  n = 0;  else, newest = runs{end};  n = nums(end); end
end
