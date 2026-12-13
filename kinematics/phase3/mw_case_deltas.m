function [dd, locked] = mw_case_deltas(p, lc, sweep)
% MW_CASE_DELTAS  Flap angles at which a load case is evaluated, and whether the lock holds them.
% A case marked locked (p.cases(k).locked) is held by the mechanical lock when p.lock.type is not
% 'none': it is then evaluated at p.lock.angle_deg only. Otherwise the case's own angles are used
% ([] = the whole sweep, given in sweep).
locked = isfield(lc, 'locked') && ~isempty(lc.locked) && lc.locked ...
         && isfield(p, 'lock') && ~strcmp(p.lock.type, 'none');
if locked
    dd = p.lock.angle_deg;
elseif isempty(lc.deltas)
    dd = sweep;
else
    dd = lc.deltas;
end
end
