function [T, names, rd] = mw_search_table(rd)
% MW_SEARCH_TABLE  All search_part_*.csv files of one run folder joined into one matrix (also saved
% there as search_all.csv). With no argument, uses the newest run folder that has search results.
if nargin < 1 || isempty(rd), rd = mw_find_result('search_part_*.csv'); end
d = dir(fullfile(rd, 'search_part_*.csv'));
if isempty(d), error('No search results yet. Run run_search first.'); end
T = [];
for k = 1:numel(d)
    [Mk, names] = mw_readcsv(fullfile(rd, d(k).name));
    T = [T; Mk]; %#ok<AGROW>
end
[~, iu] = unique(T(:,1));  T = T(iu, :);
fid = fopen(fullfile(rd, 'search_all.csv'), 'w');
fprintf(fid, '%s\n', strjoin(names, ','));
fprintf(fid, [repmat('%.5g,', 1, size(T,2)-1) '%.5g\n'], T');
fclose(fid);
end
