function run_all(startAt)
% RUN_ALL  The whole design study in one go, each step starting as soon as the previous one ends:
%   1. run_sensitivity   one variable at a time around the baseline
%   2. run_search        broad search (ga or random, o.search_solver)
%   3. run_refine        polish the best designs, full check, top designs
%   4. run_report        comparison table and figures
%   5. run_xfoil_check   air loads on each top design's own shape, and a re-check with them
%   6. run_scorecard     side-by-side comparison of the top 5 (design_scorecard.html / .pdf / .csv)
% Phase 4 (kinematics sheets) and Phase 5 (SolidWorks) are NOT run (30 Nov 2026): pick designs from the
% scorecard, then run them yourself for those designs (the commands are printed at the end).
% Then it asks whether to run the improvement step run_xfoil_check(true) (re-polish with the own loads).
%
% run_all                start at step 1
% run_all('refine')      start at that step ('sensitivity','search','refine','report','xfoil','scorecard'),
%                        using the newest results of the earlier steps (for example after a crash)
%
% Every step runs inside its own function, so variables left in the Command Window cannot interfere.
% If a step fails, run_all says which one and why and stops (if only the XFOIL check fails, the scorecard
% still runs, with the table loads, and says so). A summary with each step's time is printed at the end and
% saved as run_all_log.txt in the run folder. Keep the computer plugged in and awake.
steps = {'sensitivity', 'search', 'refine', 'report', 'xfoil', 'scorecard'};
if nargin < 1 || isempty(startAt), startAt = 'sensitivity'; end
s0 = find(strcmpi(steps, startAt));
if isempty(s0), error('run_all: unknown step ''%s''. Use one of: %s.', startAt, strjoin(steps, ', ')); end

here = fileparts(mfilename('fullpath'));
p4 = char(java.io.File(fullfile(here, '..', 'phase4')).getCanonicalPath());
p5 = char(java.io.File(fullfile(here, '..', 'phase5')).getCanonicalPath());
T0 = tic;  logl = {};  stopped = '';
logl{end+1} = sprintf('run_all started %s, from step %s', datestr(now, 'yyyy-mm-dd HH:MM'), steps{s0});
for s = s0:numel(steps)
    fprintf('\n==================== run_all: step %d of %d, %s (%s) ====================\n', s, numel(steps), ...
        steps{s}, datestr(now, 'HH:MM'));
    t = tic;  msg = '';
    try
        switch steps{s}
            case 'sensitivity', step_sensitivity();
            case 'search',      run_search();
            case 'refine',      run_refine();
            case 'report',      step_report();
            case 'xfoil',       run_xfoil_check(false);
            case 'scorecard',   run_scorecard();
        end
        logl{end+1} = sprintf('%-12s done in %5.1f min %s', steps{s}, toc(t)/60, msg); %#ok<AGROW>
    catch e
        logl{end+1} = sprintf('%-12s FAILED after %.1f min: %s', steps{s}, toc(t)/60, e.message); %#ok<AGROW>
        fprintf(2, '\nrun_all: step %s failed: %s\n', steps{s}, e.message);
        if strcmp(steps{s}, 'xfoil')
            fprintf(2, 'Carrying on: the scorecard uses the table loads and ranks every top design.\n');
        else
            stopped = steps{s};  break
        end
    end
end
logl{end+1} = sprintf('total %.1f min', toc(T0)/60);

% summary, also saved in the run folder of the top designs (or the newest run folder)
fprintf('\n==================== run_all summary ====================\n');
fprintf('%s\n', logl{:});
try rd = mw_find_result('top_designs.csv'); catch, rd = mw_run_folder('run_all', '', false); end
fid = fopen(fullfile(rd, 'run_all_log.txt'), 'a');  fprintf(fid, '%s\n', logl{:});  fprintf(fid, '\n');  fclose(fid);
if ~isempty(stopped)
    fprintf('Stopped at step %s. Fix the problem, then continue with run_all(''%s'').\n', stopped, stopped);
    return
end
[~, topRun] = fileparts(rd);
fprintf(['\nNext: open %s\\design_scorecard.html, pick the designs you want, then for example:\n' ...
    '  addpath(''%s'');  run_kinematics([1 3], ''%s'')      %% Phase 4 kinematics sheets of Designs 1 and 3\n' ...
    '  addpath(''%s'');  run_solidworks(1, ''%s'')          %% Phase 5 SolidWorks assembly of Design 1\n'], ...
    rd, p4, topRun, p5, topRun);

% offer the improvement step
fprintf(['\nOptional improvement: run_xfoil_check(true) re-polishes each top design with its own XFOIL loads,\n' ...
    'runs XFOIL again on the polished shape and re-checks it (results in xfoil_repolished.csv; top_designs.csv\n' ...
    'is not changed). It repeats the XFOIL check first; about 5-10 min.\n']);
try isBatch = batchStartupOptionUsed; catch, isBatch = ~usejava('desktop'); end
a = '';
if isBatch
    fprintf('Running in the background, so no question asked. To run it later: run_xfoil_check(true)\n');
else
    a = input('Run it now? [y/N]: ', 's');
end
if any(strcmpi(strtrim(a), {'y', 'yes'}))
    t = tic;
    run_xfoil_check(true);
    fprintf('Improvement step done in %.1f min. See xfoil_repolished.csv.\n', toc(t)/60);
    fid = fopen(fullfile(rd, 'run_all_log.txt'), 'a');
    fprintf(fid, 'run_xfoil_check(true) done in %.1f min\n\n', toc(t)/60);  fclose(fid);
elseif ~isBatch
    fprintf('Skipped. To run it later: run_xfoil_check(true)\n');
end
end

%% ---------------------------------------------------------------------------------------------
function step_sensitivity()
run_sensitivity;      % a script: runs in this function's own workspace
end

function step_report()
run_report;           % a script: runs in this function's own workspace
end
