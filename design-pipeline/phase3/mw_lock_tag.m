function t = mw_lock_tag(p)
% MW_LOCK_TAG  Lock part of a run folder name (1 Dec 2026): 'nolock', 'lock-link3' or 'lock-screw' (p.lock.type).
% With no argument: every tag that can appear, for parsing names.
if nargin == 0, t = {'nolock', 'lock-link3', 'lock-screw'};  return; end
if ~isfield(p, 'lock') || strcmp(p.lock.type, 'none'), t = 'nolock'; else, t = ['lock-' p.lock.type]; end
end
