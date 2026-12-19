function s = mw_run_short(name)
% MW_RUN_SHORT  Run folder name without its mode, skin type and lock: run_009_rubber_slot_nolock -> run_009,
% mrun_002_free_rubber_slot_nolock -> mrun_002. Names without them are returned unchanged.
s = regexprep(name, ['(_(free|follow))?_(' strjoin(mw_skin_types(), '|') ')(_(' strjoin(mw_lock_tag(), '|') '))?$'], '');
end
