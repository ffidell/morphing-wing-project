function [C, info] = mw_xfoil_coeffs(G, p, S, regime, model, alpha)
% MW_XFOIL_COEFFS  Runs XFOIL on the outer shape of one pose and returns its air-load coefficients.
% regime = 'landing' or 'cruise' (sets Mach and Reynolds number), model = 'attached' or 'viscous'.
% alpha (optional) = angle of attack [deg], as in data/aero_tables_alpha.csv (viscous runs ramp up to it from
% 0 deg in 3 deg steps). Without alpha: 5 deg landing, CL 0.68 cruise, as in data/aero_tables.csv. Same pressure
% integration as the Phase 1/2 table generator (phase2\gen\aero2.py), but on this design's own shape
% (mw_skin) instead of the reference shape.
% C = [tail_Fn tail_Fa tail_M up_Rx up_Ry lo_Rx lo_Ry cl], forces per (q c), moments per (q c^2), per unit span.
% info.ok = XFOIL ran and its output was read; info.conv = viscous solution converged; info.alfa, info.msg.
C = nan(1, 8);  info = struct('ok', false, 'conv', false, 'alfa', NaN, 'msg', '');
exe = local_find_exe(p);
if isempty(exe), info.msg = 'xfoil not found (see p.xfoil.exe)';  return; end

% Outer shape in chord units, XFOIL order: trailing edge -> upper -> leading edge -> lower -> trailing edge
c = G.c;  K = mw_skin(G, S);
pts = [flipud(K.upper); K.lower(2:end, :)] / c;
wd = fullfile(tempdir, 'mw_xfoil');  if ~exist(wd, 'dir'), mkdir(wd); end
f = {'w.dat', 'w.xy', 'w.cp', 'w.txt', 'w.log', 'w.pol'};
for k = 1:numel(f), if exist(fullfile(wd, f{k}), 'file'), delete(fullfile(wd, f{k})); end, end
fid = fopen(fullfile(wd, 'w.dat'), 'w');  fprintf(fid, 'mw\n');  fprintf(fid, '%.6f %.6f\n', pts');  fclose(fid);

landing = strcmp(regime, 'landing');  visc = strcmp(model, 'viscous');
ir = 1 + ~landing;
cmd = {'PLOP', 'G', '', 'LOAD w.dat', 'PANE', 'PSAV w.xy', 'OPER', sprintf('MACH %g', p.xfoil.mach(ir))};
if visc, cmd = [cmd, {sprintf('VISC %g', p.xfoil.Re(ir)), 'ITER 300'}]; end
cmd = [cmd, {'PACC', 'w.pol', ''}];        % polar file: angle of attack and CL of each converged point
a5 = p.xfoil.alpha_landing_deg;
if nargin >= 6 && ~isempty(alpha)
    if visc && alpha ~= 0
        st = 3 * sign(alpha);  seq = [0:st:alpha - sign(alpha)*1e-9, alpha];   % ramp for convergence (as aero3.py)
    else
        seq = alpha;
    end
    cmd = [cmd, arrayfun(@(a) sprintf('ALFA %g', a), seq, 'UniformOutput', false)];
elseif landing
    if visc, cmd = [cmd, {sprintf('ALFA %g', a5-2), sprintf('ALFA %g', a5-1), sprintf('ALFA %g', a5)}];
    else,    cmd = [cmd, {sprintf('ALFA %g', a5)}]; end
else
    cmd = [cmd, {sprintf('CL %g', p.xfoil.cl_cruise)}];
end
cmd = [cmd, {'CPWR w.cp', '', 'QUIT'}];
fid = fopen(fullfile(wd, 'w.txt'), 'w');  fprintf(fid, '%s\n', cmd{:});  fclose(fid);

% Run XFOIL with a time limit
if ispc
    try
        psi = System.Diagnostics.ProcessStartInfo('cmd.exe', sprintf('/c ""%s" < w.txt > w.log 2>&1"', exe));
        psi.UseShellExecute = false;  psi.CreateNoWindow = true;  psi.WorkingDirectory = wd;
        pr = System.Diagnostics.Process.Start(psi);
        if ~pr.WaitForExit(round(1000*p.xfoil.timeout_s))
            system(sprintf('taskkill /F /T /PID %d >nul 2>&1', pr.Id));
            info.msg = 'timed out';  return
        end
    catch
        system(sprintf('cd /d "%s" && "%s" < w.txt > w.log 2>&1', wd, exe));   % no time limit available
    end
else
    system(sprintf('cd "%s" && timeout %d "%s" < w.txt > w.log 2>&1', wd, round(p.xfoil.timeout_s), exe));
end

% Read the results
xy = local_read(fullfile(wd, 'w.xy'), 2);  cpt = local_read(fullfile(wd, 'w.cp'), 2);
if isempty(xy) || isempty(cpt), info.msg = 'no XFOIL output';  return; end
cp = cpt(:, end);
if numel(cp) ~= size(xy, 1), info.msg = 'pressure and panel counts differ';  return; end
lg = '';  if exist(fullfile(wd, 'w.log'), 'file'), lg = fileread(fullfile(wd, 'w.log')); end
pol = local_read(fullfile(wd, 'w.pol'), 3);            % alpha, CL, CD, ... of each converged point
if ~isempty(pol), info.alfa = pol(end, 1); end
haveA = nargin >= 6 && ~isempty(alpha);
if haveA, target = alpha; elseif landing, target = a5; else, target = NaN; end
if visc   % converged if the last requested point made it into the polar file
    if isempty(pol)
        info.conv = false;
    elseif haveA || landing
        info.conv = abs(pol(end, 1) - target) < 1e-3;
    else
        info.conv = abs(pol(end, 2) - p.xfoil.cl_cruise) < 0.02;
    end
    if ~info.conv, info.msg = 'viscous run did not converge'; end
else
    info.conv = true;
end

% Integrate the pressures per segment (same as aero2.py)
dl = S.delta * pi/180;  e = [cos(dl), -sin(dl)];  nrm = [-e(2), e(1)];
mid = 0.5 * (xy(2:end, :) + xy(1:end-1, :));  dxy = diff(xy);  cpm = 0.5 * (cp(2:end) + cp(1:end-1));
dF = [-cpm .* dxy(:, 2), cpm .* dxy(:, 1)];
[~, iLE] = min(xy(:, 1));  upper = (1:size(mid, 1))' < iLE;
T1 = S.T / c;  E1 = S.E / c;  U0 = G.U0 / c;  L0 = G.L0 / c;
tail = (mid - repmat(T1, size(mid, 1), 1)) * e' > 1e-9;
flex = ~tail & mid(:, 1) > G.xs / c;
R = 0.5 * (T1 + E1);
F = sum(dF(tail, :), 1);  rr = mid(tail, :) - repmat(R, sum(tail), 1);
C(1) = F * nrm';  C(2) = F * e';
C(3) = sum(rr(:, 1) .* dF(tail, 2) - rr(:, 2) .* dF(tail, 1));
ends = {U0, E1, flex & upper; L0, T1, flex & ~upper};
for s = 1:2
    p0 = ends{s, 1};  p1 = ends{s, 2};  m = ends{s, 3};
    Fs = sum(dF(m, :), 1);  r0 = mid(m, :) - repmat(p0, sum(m), 1);
    Ms = sum(r0(:, 1) .* dF(m, 2) - r0(:, 2) .* dF(m, 1));
    Lv = p1 - p0;  Ln = norm(Lv);  Lh = Lv / Ln;  Ph = [-Lh(2), Lh(1)];
    Rt = (Ms / Ln) * Ph + 0.5 * (Fs * Lh') * Lh;
    C(2 + 2*s : 3 + 2*s) = Rt;
end
Ft = sum(dF, 1);
if haveA, a = alpha * pi/180; elseif landing && ~visc, a = a5 * pi/180; elseif isnan(info.alfa), a = 0; else, a = info.alfa * pi/180; end
C(8) = Ft(2) * cos(a) - Ft(1) * sin(a);
info.ok = true;
end

function exe = local_find_exe(p)
exe = '';
if isfield(p, 'xfoil') && ~isempty(p.xfoil.exe) && exist(p.xfoil.exe, 'file'), exe = p.xfoil.exe;  return; end
here = fileparts(mfilename('fullpath'));
for nm = {'xfoil.exe', 'xfoil'}
    f = fullfile(here, 'data', nm{1});
    if exist(f, 'file') == 2, exe = f;  return; end
end
if ispc, [s, r] = system('where xfoil'); else, [s, r] = system('which xfoil'); end
if s == 0
    r = strtrim(r);  lines = strsplit(r, char(10));  exe = strtrim(lines{1});
end
end

function A = local_read(fn, ncol)
% numeric lines with at least ncol numbers (skips titles and headers)
A = [];
if ~exist(fn, 'file'), return; end
L = strsplit(fileread(fn), char(10));
rows = cell(numel(L), 1);  k = 0;
for i = 1:numel(L)
    v = sscanf(L{i}, '%f')';
    if numel(v) >= ncol && isempty(regexp(L{i}, '[A-DF-Za-df-z#]', 'once'))
        k = k + 1;  rows{k} = v;
    end
end
if k == 0, return; end
n = min(cellfun(@numel, rows(1:k)));
A = cell2mat(cellfun(@(v) v(1:n), rows(1:k), 'UniformOutput', false));
end
