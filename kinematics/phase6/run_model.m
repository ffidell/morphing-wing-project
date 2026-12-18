function run_model(k, source_run, build)
% RUN_MODEL  Phase 6: build top design k of a Phase 3 run as a scaled, editable SolidWorks model, for the physical
% model. Unlike Phase 5 (fixed coordinates), every point of every sketch is a real SolidWorks dimension driven by an
% equation on the shared variables in model_parameters.txt, so changing "scale" (or a thickness, or the hardware
% toggle) there and pressing Ctrl+Q resizes the whole model.
%   run_model(1)               design 1 of the run in m6_settings (s.source_run, mrun_006 by default)
%   run_model(3, 'run_009')    design 3 of another run
%   run_model(1, '', false)    write the data and model_parameters.txt only (no SolidWorks)
%   run_model(1, 'mrun_001')   design 1 of a Phase 3m run (physical-model search, 1 Dec 2026). That design is already at
%                              model size, so m6_settings' s.scale is NOT applied again: scale, bolts, rim, skin and
%                              plate thickness come from the run's own mm_settings (saved in its model_setup.mat).
% Skin: p.skin.type 'rubber_slot' (hidden rubber: skins slide into slots) or 'belt' (roller belt, added 13 Dec 2026:
% one closed belt clamped inside the fixed skin at 70 % chord, over the tail, round a roller at the trailing edge).
% Phase 3 runs use Phase 3's mw_params.m, Phase 3m runs their own. SolidWorks open. About an hour: the
% build runs in the background and writes its progress to build_log.txt in the output folder.
% Output: phase6\results\from_<run>\design_<k>\ (see README.md).
if nargin < 1, error('Say which design: run_model(1) ... run_model(5).'); end
s = m6_settings();
if nargin < 2 || isempty(source_run), source_run = s.source_run; end
here = fileparts(mfilename('fullpath'));
p3 = char(java.io.File(s.phase3_dir).getCanonicalPath());
addpath(p3);
isModel = strncmpi(source_run, 'mrun_', 5);
if isModel                                   % Phase 3m: model-size design and the model's own inputs
    rd = mw_run_path(fullfile(char(java.io.File(s.phase3m_dir).getCanonicalPath()), 'results'), source_run);
    if ~isfile(fullfile(rd, 'model_setup.mat')), error('No Phase 3m run %s (looked in %s).', source_run, rd); end
    L = load(fullfile(rd, 'model_setup.mat'));  p = L.p;  o = L.o;
    if ~any(strcmp(p.skin.type, {'rubber_slot', 'belt'}))
        error(['%s was searched with the ''%s'' skin; Phase 6 builds the hidden-rubber (rubber_slot) and belt skins. ' ...
            'Use a Phase 3m run with one of those.'], source_run, p.skin.type);
    end
    s.scale = L.s.scale;  s.bolt_min = L.s.bolt_min;  s.pin_clear = L.s.pin_clear;  s.rim = L.s.rim;
    s.skin_t = L.s.skin_t_mm;  s.fit_clear = L.s.fit_clear_mm;  s.n_mech = L.s.n_mech;
    if isfield(L.s, 'span_mm') && isnumeric(L.s.span_mm), s.span_mm = L.s.span_mm; end   % 13 Dec 2026
else
    p = mw_params();  o = mw_opt_settings();
    if ~any(strcmp(p.skin.type, {'rubber_slot', 'belt'}))
        error('Phase 6 builds the hidden-rubber and belt skins: set p.skin.type = ''rubber_slot'' or ''belt'' in Phase 3''s mw_params.m.');
    end
    if isempty(source_run), rd = mw_find_result('top_designs.csv'); else, rd = mw_run_path(fullfile(p3, 'results'), source_run); end
end
[~, runName] = fileparts(rd);
[T, tn] = mw_readcsv(fullfile(rd, 'top_designs.csv'));
if k > size(T, 1), error('%s\\top_designs.csv has only %d designs.', runName, size(T, 1)); end
x = zeros(1, numel(o.names));
for i = 1:numel(o.names), x(i) = T(k, strcmp(tn, o.names{i})); end
p = mw_apply_design(p, x);
M = mw_evaluate(p, o, 'full');
if isempty(M.hw), error('Design %d: the hardware could not be sized (%s).', k, M.reason); end
Hw = M.hw;
if isModel
    % everything below (and the SolidWorks build) works in full-size numbers times "scale": hand it the model
    % geometry divided by the scale, so the build at "scale" is exactly the model, with exactly its bolts
    f = 1 / s.scale;  p = local_full_equiv(p, f);  Hw = local_scale_hw(Hw, f);
    fprintf('Phase 6: design %d of %s (Phase 3m, model size; scale %.4g from that run: %s)\n', k, runName, s.scale, local_verdict(M));
else
    fprintf('Phase 6: design %d of %s (Phase 3, %s skin: %s)\n', k, runName, p.skin.type, local_verdict(M));
end
isBelt = strcmp(p.skin.type, 'belt');
G = mw_setup(p);  Rb = G.rubber;  S0 = mw_pose(G, 0);

%% ---- pins and plates (full size) ---------------------------------------------------------
pn = {'A', 'B', 'O', 'P', 'D', 'C'};
D = struct();
for i = 1:6, D.pins.(pn{i}) = S0.(pn{i}); D.dfull.(pn{i}) = Hw.pin_d(i); end
D.pins.T = S0.T;  D.pins.E = S0.E;
linkPins = struct('S', {{'A'}}, 'AB', {{'A', 'B'}}, 'L3', {{'O', 'B', 'P'}}, 'L4', {{'P', 'D'}}, 'CD', {{'C', 'D'}});
ln = fieldnames(linkPins);
for i = 1:numel(ln)
    q = linkPins.(ln{i});  dm = 0;
    for j = 1:numel(q), dm = max(dm, D.dfull.(q{j})); end
    D.tfull.(ln{i}) = p.lug.t_over_d * dm;            % full-size lug thickness (= pin diameter)
    if isModel, D.tfull.(ln{i}) = L.s.plate_t * f; end   % Phase 3m: the model's plate, as a full-size equivalent
end

%% ---- fixed front section: outer outline U0 -> leading edge -> L0 (anticlockwise, inward = left) --------
up = flipud(G.fixUp);  lo = G.fixLo;
D.fix.up = local_pick(up, s.n_fix);  D.fix.lo = local_pick(lo, s.n_fix);
chain = [D.fix.up; D.fix.lo(2:end,:)];
D.fix.n = local_normals(chain, +1);
D.fix.nUp = size(D.fix.up, 1);

%% ---- tail outline: E -> trailing edge (upper), trailing edge -> T (lower); inward = right ------------------
tu = local_pick(G.tailUp, 12);  tl = local_pick(flipud(G.tailLo), 12);
D.tail.up = tu;  D.tail.lo = tl;
D.tail.nu = local_normals(tu, -1);  D.tail.nl = local_normals(tl, -1);
th = interp1(G.tailUp(:,1), G.tailUp(:,2), G.tailLo(:,1), 'linear', 'extrap') - G.tailLo(:,2);   % thickness at x
D.tail.thick_x = G.tailLo(:,1);  D.tail.thick = th;

%% ---- slots (along the fixed skin, from the mouth forward) and skins at each configuration ------------
nm = {'up', 'lo'};
D.skin_type = p.skin.type;
D.make_bolts = ~isfield(s, 'make_bolts') || s.make_bolts;   % bolt + nut parts on/off (m6_settings)
if isBelt
    D = local_belt(D, G, s, nm);
else
in = 2:numel(Rb.d)-1;
for j = 1:2
    SL = Rb.slot{j};
    Lw = max(Rb.inside(in, j));
    D.slot.(nm{j}).len = Lw;
    [D.slot.(nm{j}).P, D.slot.(nm{j}).n] = local_along(SL, linspace(0, Lw, s.n_slot));
    D.rubber.(nm{j}) = struct('Lr', Rb.Lr(j), 'need', Rb.need(j), 'room', Rb.room(j));
    [D.rubber.(nm{j}).P, ~] = local_along(SL, linspace(Rb.inside(Rb.d == 0, j), min(Rb.need(j), SL.d(end)), 6));
end
D.config = s.config_deltas;
for c = 1:numel(s.config_deltas)
    dl = s.config_deltas(c);
    Sd = mw_pose(G, dl);  K = mw_skin(G, Sd);
    fl = {K.flexUp, K.flexLo};  sg = [-1, +1];        % inward: right of travel (upper), left (lower)
    for j = 1:2
        F = local_pick(fl{j}, s.n_flex);
        ins = interp1(Rb.d, Rb.inside(:, j), dl);
        [Ps, ns] = local_along(Rb.slot{j}, linspace(ins, 0, s.n_slot));   % inner end -> mouth
        D.skin.(nm{j})(c) = struct('delta', dl, 'flex', F, 'nflex', local_normals(F, sg(j)), 'slot', Ps, 'nslot', ns, 'inside', ins);
    end
end
end

%% ---- link 4: bars stop in the tail fitting + rib (option B), plate envelope from mw_tail_fitting ----------------
Sop = arrayfun(@(dd) mw_pose(G, dd), linspace(p.sweep.delta_min_deg, p.sweep.delta_max_deg, p.sweep.n_points), 'UniformOutput', false);
TF = mw_tail_fitting(G, p, Sop, Hw);
extra = mw_fit_skin(p) + p.fit.clearance_mm;
xi = round(linspace(1, numel(TF.x), 6));
D.l4.fit_x = TF.x(xi);  D.l4.fit_up = TF.envUp(xi) + extra;  D.l4.fit_lo = TF.envLo(xi) - extra;   % skin lines (no allowance)
bars = {'DT', 'D', 'T'; 'PT', 'P', 'T'; 'PE', 'P', 'E'};
for i = 1:3
    a = S0.(bars{i,2});  b = S0.(bars{i,3});  u = (b - a) / norm(b - a);
    D.l4.trim.(bars{i,1}) = b - (p.fit.tail_trim_mm - 15) * u;      % 15 mm (full size) into the plate
end
xf = S0.E(1);  xr = xf + s.rib_frac * (G.c - xf);
tUp = G.tailUp(G.tailUp(:,1) <= xr, :);  tUp(end+1,:) = [xr, interp1(G.tailUp(:,1), G.tailUp(:,2), xr)];
tLo = G.tailLo(G.tailLo(:,1) <= xr, :);  tLo(end+1,:) = [xr, interp1(G.tailLo(:,1), G.tailLo(:,2), xr)];
D.l4.rib_up = local_pick(tUp, 5);  D.l4.rib_lo = local_pick(tLo, 5);
D.l4.rib_nu = local_normals(D.l4.rib_up, -1);  D.l4.rib_nl = local_normals(D.l4.rib_lo, +1);

%% ---- drive positions (slider travel at each configuration, full size) -------------------------------------------
D.drive = arrayfun(@(dd) local_xA(G, dd) - S0.xA, s.config_deltas);
D.check = s.config_deltas;
D.info = struct('run', runName, 'design', k, 'chord', G.c, 'scale', s.scale, 'n_mech', s.n_mech, ...
    'fit', M.minGap, 'reason', M.reason, 'skin', p.skin.type);
if isBelt
    Bt = G.belt;  ib = 2:numel(Bt.d)-1;          % full-size lengths; x scale for the model
    D.info.belt = struct('carbon_up', Bt.Cu, 'carbon_lo', Bt.Cl, 'rubber_free', Bt.L0_rubber, ...
        'rubber_min', min(Bt.Lsil(ib)), 'rubber_max', max(Bt.Lsil(ib)), 'TE', Bt.TE_mm, 'wrap', Bt.wrap_mm);
else
    D.info.rubber_need = Rb.need;  D.info.rubber_room = Rb.room;
end
D.prefix = sprintf('R%s_D%d', strrep(mw_run_short(runName), 'run_', ''), k);   % R009_D1, Rm002_D1

%% ---- write the data, the parameter file, then build ------------------------------------------------------------
od = fullfile(here, 'results', ['from_' runName], sprintf('design_%d', k));
if ~exist(od, 'dir'), mkdir(od); end
fid = fopen(fullfile(od, 'model_data.json'), 'w');  fprintf(fid, '%s', jsonencode(D));  fclose(fid);
pf = fullfile(od, 'model_parameters.txt');
if isfile(pf)
    fprintf('Keeping your existing model_parameters.txt (delete it to start from m6_settings).\n');
else
    local_params(pf, s, D);
end
if nargin >= 3 && ~build, fprintf('Data written to %s (no SolidWorks build).\n', od); return; end
[pyErr, ~] = system(sprintf('"%s" -c "import win32com.client"', s.python_exe));
if pyErr, error('Python with pywin32 not found (tried %s; set s.python_exe in m6_settings.m).', s.python_exe); end
lg = fullfile(od, 'build_log.txt');
cmd = sprintf('start "" /b cmd /c ""%s" -u "%s" "%s" > "%s" 2>&1"', s.python_exe, fullfile(here, 'sw_model.py'), od, lg);
system(cmd);
fprintf('Building in SolidWorks in the background (about an hour). Progress: type(''%s'')\n', lg);
fprintf('When it ends with "assembly saved", open %s_Model.SLDASM in %s.\n', D.prefix, od);
fprintf('If it stops part-way, fix the cause and rerun with --resume (see README.md): finished parts are kept.\n');
end

function D = local_belt(D, G, s, nm)
% Belt skin (13 Dec 2026), full size. One closed belt: clamped inside the fixed skin at U0 / L0 (70 % chord) over
% s.belt_clamp_mm (model mm), then its outer face on the flexible-skin curve (mw_skin), on the airfoil over the tail
% (it slides over the tail), and round a roller at the trailing edge: a half circle of diameter = trailing-edge
% thickness, centred mid-way across the trailing edge (as mw_belt: wrap = pi x TE / 2).
%   D.slot.up/lo  clamp path along the fixed skin, mouth (U0/L0) -> forward, with inward normals
%   D.belt(c)     per configuration: up (U0 -> TE upper), arc (TE upper -> round -> TE lower), lo (TE lower -> L0),
%                 outer-face points and inward normals
%   D.btail       tail outline under the belt, ending one belt thickness ahead of the roller (x_end = c - TE/2)
%   D.roller      roller centre (neutral) and the trailing-edge thickness
ck = s.belt_clamp_mm / s.scale;
fx = {flipud(G.fixUp), flipud(G.fixLo)};  sd = [+1, -1];      % U0 -> forward: inward = left (upper), right (lower)
for j = 1:2
    Pp = fx{j};  dd = [0; cumsum(vecnorm(diff(Pp), 2, 2))];
    SL = struct('d', dd, 'P', Pp, 'nin', local_normals(Pp, sd(j)));
    D.slot.(nm{j}).len = ck;
    [D.slot.(nm{j}).P, D.slot.(nm{j}).n] = local_along(SL, linspace(0, ck, s.n_slot));
end
c = G.c;  yU = G.yu(c);  yL = G.yl(c);  TE = yU - yL;  cen0 = [c, (yU + yL) / 2];
D.roller = struct('c', cen0, 'TE', TE);
% tail outline under the belt
xe = c - TE / 2;
tu = G.tailUp(G.tailUp(:,1) < xe, :);  tu(end+1,:) = [xe, G.yu(xe)];
tl = flipud(G.tailLo);  tl = tl(tl(:,1) < xe, :);  tl = [xe, G.yl(xe); tl];
tu = local_pick(tu, 8);  tl = local_pick(tl, 8);
D.btail = struct('up', tu, 'lo', tl, 'nu', local_normals(tu, -1), 'nl', local_normals(tl, -1), 'x_end', xe);
% belt at each configuration
% few points: every point is two SolidWorks dimensions, and the belt has one sketch per flap angle (the first
% build with 12 tail points and 9 arc points ran over an hour on this part alone)
Tu = local_pick(G.tailUp, 6);  Tl = local_pick(flipud(G.tailLo), 6);   % E -> TE, TE -> T (neutral)
ang = linspace(pi/2, -pi/2, 5)';
A0 = cen0 + (TE / 2) * [cos(ang), sin(ang)];                 % TE upper -> aft -> TE lower (neutral)
for k = 1:numel(s.config_deltas)
    dl = s.config_deltas(k);
    Sd = mw_pose(G, dl);  K = mw_skin(G, Sd);  R = Sd.Rphi;
    tf = @(Q) Sd.P + (R * (Q - G.P0)')';
    fu = local_pick(K.flexUp, s.n_flex);  fl = local_pick(K.flexLo, s.n_flex);
    tu = tf(Tu);  tl = tf(Tl);  ar = tf(A0);  cen = tf(cen0);
    up = [fu; tu(2:end,:)];                                   % U0 -> E -> TE upper
    lo = [tl; flipud(fl(1:end-1,:))];                         % TE lower -> T -> L0
    nar = (cen - ar) ./ vecnorm(cen - ar, 2, 2);
    nup = local_normals(up, -1);  nlo = local_normals(lo, -1);
    nup(end,:) = nar(1,:);  nlo(1,:) = nar(end,:);           % same thickness direction where the pieces meet
    D.belt(k) = struct('delta', dl, 'up', up, 'nup', nup, 'arc', ar, 'narc', nar, 'lo', lo, 'nlo', nlo);
end
end

function p = local_full_equiv(p, f)
% Phase 3m design (model size) -> the same geometry at full size (x f = 1/scale): chord, span, link lengths, and
% every length that does not scale by itself (skin thickness, slot and strap sizes, fit allowances)
p.station.chord_m = p.station.chord_m * f;  p.station.span_per_mech_m = p.station.span_per_mech_m * f;
nm = {'L_OB', 'H_A', 'L_OP', 'L_PD', 'xC', 'OC', 'L_AB'};
for i = 1:numel(nm), p.link.(nm{i}) = p.link.(nm{i}) * f; end
nm = {'t_carbon_mm', 'guide_mm', 'margin_mm', 'anchor_mm', 'pocket_h_mm'};
for i = 1:numel(nm), p.skin.rubber.(nm{i}) = p.skin.rubber.(nm{i}) * f; end
nm = {'t_carbon_mm', 't_rubber_mm', 'margin_mm', 'liner_mm'};     % belt skin (13 Dec 2026)
if isfield(p.skin, 'belt'), for i = 1:numel(nm), if isfield(p.skin.belt, nm{i}), p.skin.belt.(nm{i}) = p.skin.belt.(nm{i}) * f; end, end, end
if isnumeric(p.fit.skin_t_mm), p.fit.skin_t_mm = p.fit.skin_t_mm * f; end
p.fit.clearance_mm = p.fit.clearance_mm * f;
p.fit.tail_trim_mm = p.fit.tail_trim_mm * f;
end

function H = local_scale_hw(H, f)
nm = {'pin_d', 'hole_D', 'lugR', 'linkWidth', 'fitPin', 'fitLink', 'tailWidth', 'e_shear', 'e_net', 'plate_t'};
for i = 1:numel(nm), if isfield(H, nm{i}), H.(nm{i}) = H.(nm{i}) * f; end, end
end

function v = local_verdict(M)
if M.feasible, v = 'passes every rule'; else, v = sprintf('does NOT pass: %s', M.reason); end
end

function Q = local_pick(P, n)
% n points of polyline P (first and last kept), evenly spaced by index (the airfoil data is cosine-spaced)
i = unique(round(linspace(1, size(P, 1), min(n, size(P, 1)))));
Q = P(i, :);
end

function N = local_normals(P, side)
% unit normals of polyline P: side +1 = left of travel, -1 = right
t = gradient(P')';  t = t ./ vecnorm(t, 2, 2);
N = side * [-t(:,2), t(:,1)];
end

function [P, N] = local_along(SL, dist)
% points and inward normals at distances dist forward of the slot mouth, along the slot path
dist = min(max(dist(:), 0), SL.d(end));
P = [interp1(SL.d, SL.P(:,1), dist), interp1(SL.d, SL.P(:,2), dist)];
N = [interp1(SL.d, SL.nin(:,1), dist), interp1(SL.d, SL.nin(:,2), dist)];
N = N ./ vecnorm(N, 2, 2);
end

function local_params(pf, s, D)
% model_parameters.txt: the SolidWorks global variables shared by every part (linked external equation file)
f = fopen(pf, 'w');
w = @(varargin) fprintf(f, [varargin{1} '\r\n'], varargin{2:end});
w('"scale" = %.6g', s.scale);
w('"fix_hw" = %d', s.fix_hw);
w('"bolt_fixed" = %g', s.bolt_fixed);
w('"bolt_min" = %g', s.bolt_min);
w('"pin_clear" = %g', s.pin_clear);
w('"rim" = %g', s.rim);
w('"skin_t" = %g', s.skin_t);
w('"slot_gap" = %g', s.slot_gap);
w('"shell_t" = %g', s.shell_t);
w('"tail_t" = %g', s.tail_t);
w('"fit_clear" = %g', s.fit_clear);
w('"layer_gap" = %g', s.layer_gap);
w('"ground_t" = %g', s.ground_t);
if isfield(s, 'span_mm') && isnumeric(s.span_mm)   % 13 Dec 2026: model span from the Phase 3m run (s.span_mm)
    w('"span" = %g', s.span_mm);
else
    w('"span" = 1000 * %d * "scale"', s.n_mech);   % not "2000 * ...": SolidWorks rejects the literal 2000
end
pn = {'A', 'B', 'O', 'P', 'D', 'C'};
for i = 1:6
    q = pn{i};
    w('"dfull_%s" = %.4f', q, D.dfull.(q));
    % Snap the scaled pin to the nearest M size (M3 and M4 added 13 Dec 2026), then never below "bolt_min"
    w(['"dsnap_%s" = IIF ( "dfull_%s" * "scale" < 3.5 , 3 , IIF ( "dfull_%s" * "scale" < 4.5 , 4 , ' ...
       'IIF ( "dfull_%s" * "scale" < 5.5 , 5 , IIF ( "dfull_%s" * "scale" < 7 , 6 , ' ...
       'IIF ( "dfull_%s" * "scale" < 9 , 8 , IIF ( "dfull_%s" * "scale" < 11 , 10 , IIF ( "dfull_%s" * "scale" < 14 , 12 , ' ...
       'IIF ( "dfull_%s" * "scale" < 18 , 16 , IIF ( "dfull_%s" * "scale" < 22 , 20 , 24 ) ) ) ) ) ) ) ) )'], q, q, q, q, q, q, q, q, q, q);
    w('"d_%s" = IIF ( "fix_hw" > 0.5 , "bolt_fixed" , IIF ( "dsnap_%s" < "bolt_min" , "bolt_min" , "dsnap_%s" ) )', q, q, q);
    w('"hole_%s" = "d_%s" + "pin_clear"', q, q);
    w('"lug_%s" = "hole_%s" / 2 + "rim"', q, q);
end
ln = fieldnames(D.tfull);
for i = 1:numel(ln)
    q = ln{i};
    w('"tfull_%s" = %.4f', q, D.tfull.(q));
    w(['"t_%s" = IIF ( "tfull_%s" * "scale" < 2.5 , 2 , IIF ( "tfull_%s" * "scale" < 3.5 , 3 , IIF ( "tfull_%s" * "scale" < 4.5 , 4 , ' ...
       'IIF ( "tfull_%s" * "scale" < 5.5 , 5 , IIF ( "tfull_%s" * "scale" < 7 , 6 , IIF ( "tfull_%s" * "scale" < 9 , 8 , ' ...
       'IIF ( "tfull_%s" * "scale" < 11 , 10 , 12 ) ) ) ) ) ) )'], q, q, q, q, q, q, q, q);
end
w('"t1" = IIF ( "t_L3" > "t_S" , "t_L3" , "t_S" )');
w('"t2" = IIF ( "t_AB" > "t_L4" , "t_AB" , "t_L4" )');
w('"t3" = "t_CD"');
w('"H" = "t1" + "t2" + "t3" + 2 * "layer_gap"');
for m = 1:s.n_mech
    w('"zb%d" = %g * "span" - "H" / 2', m, (m - 0.5) / s.n_mech);
end
w('"grip_ABP" = "t1" + "layer_gap" + "t2"');
w('"grip_D" = "t2" + "layer_gap" + "t3"');
w('"grip_OC" = "H" + 2 * "layer_gap" + 2 * "ground_t"');
w('"len_A" = "grip_ABP" + 0.8 * "d_A" + 2');
w('"len_B" = "grip_ABP" + 0.8 * "d_B" + 2');
w('"len_P" = "grip_ABP" + 0.8 * "d_P" + 2');
w('"len_D" = "grip_D" + 0.8 * "d_D" + 2');
w('"len_O" = "grip_OC" + 0.8 * "d_O" + 2');
w('"len_C" = "grip_OC" + 0.8 * "d_C" + 2');
fclose(f);
end

function x = local_xA(G, d)
S = mw_pose(G, d);  x = S.xA;
end
