function rd = mw_run_path(base, name)
% MW_RUN_PATH  Full path of a run folder in `base`, from its full name or its short name (1 Dec 2026).
% Run folders carry the skin attachment type they were searched with (run_009_rubber_slot), and Phase 3m runs also
% the search mode (mrun_002_free_rubber_slot). The full name and the short name ('run_009', 'mrun_002') both work,
% so commands and settings written with the old short names still work (Phase 3, 3m, 4, 5 and 6).
rd = fullfile(base, name);
if exist(rd, 'dir'), return; end
d = dir(fullfile(base, [name '_*']));  d = d([d.isdir]);
ok = false(1, numel(d));
for k = 1:numel(d), ok(k) = strcmp(mw_run_short(d(k).name), name); end
d = d(ok);
if numel(d) == 1, rd = fullfile(base, d.name);  return; end
if isempty(d), error('No run folder %s in %s.', name, base); end
error('Several run folders match %s in %s: %s. Give the full name.', name, base, strjoin({d.name}, ', '));
end
