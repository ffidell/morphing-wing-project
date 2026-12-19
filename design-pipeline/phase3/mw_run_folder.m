function rd = mw_run_folder(step, marker, splitOnSettings)
% MW_RUN_FOLDER  Numbered result folders: results/run_001_<skin>, results/run_002_<skin>, ... where <skin> is the skin
% attachment type in mw_params.m (p.skin.type: belt, roller_slot, rubber_slot, ...) and then the lock (nolock,
% lock-link3, lock-screw from p.lock.type); both added to the names 1 Dec 2026.
%   rd = mw_run_folder(step, marker)  returns the newest run folder, or creates the next one when
%     - there is no run folder yet, or
%     - the newest one already holds one of `marker` (a file name or a cell array of names, wildcards
%       allowed): the file this step writes and the files of the steps that come after it. So running
%       a step again never overwrites earlier results or mixes them with results built on older ones, or
%     - mw_params.m or mw_opt_settings.m changed since that run started (different inputs = new run).
%   rd = mw_run_folder(step, '', false)  newest run folder (new one only if none exists), no checks.
% Each run folder keeps a copy of both settings files and a run_log.txt of the steps run into it.
if nargin < 2, marker = ''; end
if nargin < 3, splitOnSettings = true; end
here = fileparts(mfilename('fullpath'));  if isempty(here), here = pwd; end
base = fullfile(here, 'results');  if ~exist(base, 'dir'), mkdir(base); end
[rd, n] = mw_run_list(base);
needNew = isempty(rd);
why = 'first run';
if ischar(marker), marker = {marker}; end
for k = 1:numel(marker)
    if ~needNew && ~isempty(marker{k}) && ~isempty(dir(fullfile(rd, marker{k})))
        needNew = true;  why = sprintf('%s already in run_%03d', marker{k}, n);
    end
end
if ~needNew && splitOnSettings && settings_changed(here, rd)
    needNew = true;  why = sprintf('settings changed since run_%03d started', n);
end
if needNew
    n = n + 1;
    pp = mw_params();
    rd = fullfile(base, sprintf('run_%03d_%s_%s', n, pp.skin.type, mw_lock_tag(pp)));   % e.g. run_011_belt_nolock
    mkdir(rd);
    copyfile(fullfile(here, 'mw_params.m'),       fullfile(rd, 'settings_mw_params.txt'));
    copyfile(fullfile(here, 'mw_opt_settings.m'), fullfile(rd, 'settings_mw_opt_settings.txt'));
    [~, nm] = fileparts(rd);
    log_line(rd, sprintf('%s  %s created (%s)', stamp(), nm, why));
    fprintf('Results go to a new folder: results\\%s (%s)\n', nm, why);
end
if ~isempty(step), log_line(rd, sprintf('%s  %s', stamp(), step)); end
end

function tf = settings_changed(here, rd)
tf = ~same_text(fullfile(here, 'mw_params.m'), fullfile(rd, 'settings_mw_params.txt')) || ...
     ~same_text(fullfile(here, 'mw_opt_settings.m'), fullfile(rd, 'settings_mw_opt_settings.txt'));
end

function tf = same_text(a, b)
% p.design.use is ignored: picking which design main_morphing_wing shows is not a new run.
tf = exist(b, 'file') && strcmp(clean(fileread(a)), clean(fileread(b)));
end

function s = clean(s)
s = regexprep(s, '\r', '');
s = regexprep(s, '^[ \t]*p\.design\.use[ \t]*=[^\n]*', '', 'lineanchors');
s = strtrim(s);
end

function log_line(rd, s)
fid = fopen(fullfile(rd, 'run_log.txt'), 'a');  fprintf(fid, '%s\r\n', s);  fclose(fid);
end

function s = stamp()
s = datestr(now, 'yyyy-mm-dd HH:MM'); %#ok<TNOW1,DATST>
end
