function G = mw_setup(p)
% MW_SETUP  Turns the parameters into geometry: airfoil in mm, scaled linkage, placement, air-load tables.
persistent cache
here = fileparts(mfilename('fullpath'));
if isempty(cache) || ~strcmp(cache.file, p.airfoil.file) || ~isfield(cache, 'aeroA') || ...
        (isempty(cache.aeroA) && exist(fullfile(here, 'data', 'aero_tables_alpha.csv'), 'file'))
    % Airfoil (Selig format: title line, then upper TE -> LE -> lower TE)
    fid = fopen(fullfile(here, 'data', p.airfoil.file), 'r');
    if fid < 0, error('Cannot open airfoil file %s in the data folder.', p.airfoil.file); end
    fgetl(fid);  C = textscan(fid, '%f %f');  fclose(fid);
    xy = [C{1}, C{2}];
    [~, iLE] = min(xy(:,1));
    cache.up = flipud(xy(1:iLE, :));   cache.lo = xy(iLE:end, :);     % both run LE -> TE
    % Air-load tables
    fid = fopen(fullfile(here, 'data', 'aero_tables.csv'), 'r');
    if fid < 0, error('Cannot open data/aero_tables.csv'); end
    C = textscan(fid, repmat('%f', 1, 14), 'Delimiter', ',', 'HeaderLines', 1);  fclose(fid);
    M = [C{:}];
    A.names = {'tail_Fn','tail_Fa','tail_M','up_Rx','up_Ry','lo_Rx','lo_Ry','cl'};
    A.XS = unique(M(:,1))';  A.XE = unique(M(:,2))';
    for reg = 0:1
        for mdl = 0:1
            sel = M(:,3) == reg & M(:,4) == mdl;
            D = unique(M(sel,5))';
            V = nan(numel(A.XS), numel(A.XE), numel(D), 8);
            rows = M(sel, :);
            for i = 1:size(rows, 1)
                a = find(A.XS == rows(i,1));  b = find(A.XE == rows(i,2));  k = find(D == rows(i,5));
                V(a, b, k, :) = rows(i, 6:13);
            end
            A.tab{reg+1, mdl+1}.D = D;  A.tab{reg+1, mdl+1}.V = V;
        end
    end
    cache.aero = A;  cache.file = p.airfoil.file;
    % Air-load tables over angle of attack, for the load-factor model (data/aero_tables_alpha.csv)
    cache.aeroA = [];
    fa = fullfile(here, 'data', 'aero_tables_alpha.csv');
    if exist(fa, 'file')
        fid = fopen(fa, 'r');
        C = textscan(fid, repmat('%f', 1, 15), 'Delimiter', ',', 'HeaderLines', 1);  fclose(fid);
        M = [C{:}];   % x_start x_end regime model delta alpha, 8 coefficients, filled
        B.XS = unique(M(:,1))';  B.XE = unique(M(:,2))';
        for reg = 0:1
            for mdl = 0:1
                R = M(M(:,3) == reg & M(:,4) == mdl, :);
                D = unique(R(:,5))';  Al = unique(R(:,6))';
                V = nan(numel(B.XS), numel(B.XE), numel(D), numel(Al), 8);
                for i = 1:size(R, 1)
                    V(B.XS == R(i,1), B.XE == R(i,2), D == R(i,5), Al == R(i,6), :) = reshape(R(i, 7:14), 1, 1, 1, 1, 8);
                end
                B.tab{reg+1, mdl+1} = struct('D', D, 'Al', Al, 'V', V);
            end
        end
        cache.aeroA = B;
    end
end
c  = p.station.chord_m * 1000;                        % chord in mm
G.c = c;  G.up = cache.up * c;  G.lo = cache.lo * c;
G.xs = p.layout.x_flex_start * c;  G.xe = p.layout.x_flex_end * c;
if p.layout.x_flex_end <= p.layout.x_flex_start, error('x_flex_end must be larger than x_flex_start.'); end
G.yu = @(x) interp1(G.up(:,1), G.up(:,2), x, 'linear', 'extrap');
G.yl = @(x) interp1(G.lo(:,1), G.lo(:,2), x, 'linear', 'extrap');
G.thick = @(x) G.yu(min(max(x, 0), c)) - G.yl(min(max(x, 0), c));

%% Linkage scale and scaled lengths
if ischar(p.mech.scale)
    s = (G.xe - G.xs) / (p.link.L_OP + p.link.L_PT);
else
    s = p.mech.scale;
end
G.scale = s;
G.a = s*p.link.L_OB;  G.h = s*p.link.H_A;  G.d = s*p.link.L_OP;  G.r = s*p.link.L_PD;
G.ell = s*p.link.L_AB;
G.b3 = p.link.ang_BOP_deg * pi/180;                   % angle from OP to OB on link 3
G.b4 = p.link.ang_PD_deg * pi/180;                    % angle from the tail chord to PD on link 4
G.Cm = s * [p.link.xC, -p.link.OC];                   % ground pivot C in the mechanism frame
G.cC = s*p.link.OC;
if ischar(p.link.L_CD)
    D0 = [G.d, 0] + G.r*[cos(G.b4), sin(G.b4)];
    G.LCD = norm(D0 - G.Cm);                          % closes the loop at theta = phi = 0
else
    G.LCD = s*p.link.L_CD;
end

%% Characteristic (loop-closure) equations, generalised from Moprhing_wing.m
% theta = rotation of link 3, phi = rotation of link 4, both + = trailing edge UP. Flap angle delta = -phi.
% With ang_BOP = ang_PD = 90 deg and xC = 0 these are exactly the original F1 and F2.
G.F1 = @(xA, th) (G.a*cos(th + G.b3) - xA).^2 + (G.a*sin(th + G.b3) - G.h).^2 - G.ell^2;
G.F2 = @(th, ph) (G.d*cos(th) + G.r*cos(ph + G.b4) - G.Cm(1)).^2 ...
               + (G.d*sin(th) + G.r*sin(ph + G.b4) - G.Cm(2)).^2 - G.LCD^2;

%% Placement in the airfoil
t = p.mech.tilt_deg * pi/180;
G.Rt = [cos(t) -sin(t); sin(t) cos(t)];               % mechanism frame -> airfoil frame
G.u  = (G.Rt * [1; 0])';                              % slider rail direction
if isfield(p, 'lock'),  G.lock = p.lock;   else, G.lock = struct('type', 'none', 'angle_deg', 0); end
if isfield(p, 'screw'), G.screw = p.screw; else, G.screw = struct('mu_guide', 0); end
G.O  = [G.xs, G.yl(G.xs) + p.mech.yO_frac * (G.yu(G.xs) - G.yl(G.xs))];
if isfield(p.mech, 'O') && ~isempty(p.mech.O), G.O = p.mech.O(:)'; end   % tail-path phase (1 Dec 2026): O anywhere [mm]
G.U0 = [G.xs, G.yu(G.xs)];   G.L0 = [G.xs, G.yl(G.xs)];   % skin anchor points on the fixed structure
G.E0 = [G.xe, G.yu(G.xe)];   G.T0 = [G.xe, G.yl(G.xe)];   % tail attachment points at neutral
G.tanU0 = local_tangent(G.up, G.xs);  G.tanL0 = local_tangent(G.lo, G.xs);
G.tanUe = local_tangent(G.up, G.xe);  G.tanLe = local_tangent(G.lo, G.xe);
G.tailUp = [G.E0; G.up(G.up(:,1) > G.xe + 1e-6, :)];  % tail skin points at neutral
G.tailLo = [G.T0; G.lo(G.lo(:,1) > G.xe + 1e-6, :)];
G.fixUp  = [G.up(G.up(:,1) < G.xs - 1e-6, :); G.U0];
G.fixLo  = [G.lo(G.lo(:,1) < G.xs - 1e-6, :); G.L0];
G.tailCG0 = local_centroid([G.tailUp; flipud(G.tailLo)]);

%% Neutral pose (delta = 0): pick the assembly branch closest to theta = 0
w = G.r*[cos(G.b4), sin(G.b4)] - G.Cm;
q = (G.LCD^2 - G.d^2 - sum(w.^2)) / (2*G.d) / norm(w);
if abs(q) > 1, error('The linkage cannot be assembled at neutral with these lengths.'); end
cand = atan2(w(2), w(1)) - [1, -1]*acos(q);
cand = atan2(sin(cand), cos(cand));
[~, j] = min(abs(cand));
if isfield(p.mech, 'th0_ref') && ~isempty(p.mech.th0_ref)   % tail-path phase: the assembly branch nearest this angle
    [~, j] = min(abs(atan2(sin(cand - p.mech.th0_ref), cos(cand - p.mech.th0_ref))));
end
br = [1, -1];  G.br = br(j);  G.th0 = cand(j);
By = G.a*sin(G.th0 + G.b3);
rad = G.ell^2 - (By - G.h)^2;
if rad <= 0, error('Link AB is too short to reach the slider rail at neutral.'); end
G.xA0 = G.a*cos(G.th0 + G.b3) - sqrt(rad);
G.P0  = G.O + (G.Rt * (G.d*[cos(G.th0); sin(G.th0)]))';
S0.P = G.P0;  S0.Rphi = eye(2);
K0 = mw_skin(G, S0);
G.skinL0 = [local_len(K0.flexUp), local_len(K0.flexLo)];   % neutral skin lengths (upper, lower)
G.belt = [];
if isfield(p, 'skin') && strcmp(p.skin.type, 'belt')
    if isfield(p.skin, 'belt_cache') && ~isempty(p.skin.belt_cache)
        G.belt = p.skin.belt_cache;                   % tail-path phase: same tail motion = same belt (its xA and
    else                                              % dUdx fields are the target design's; not used for forces)
        G.belt = mw_belt(G, p);                       % roller belt table over the flap range (mw_belt.m)
    end
end
G.roller = [];
if isfield(p, 'skin') && strcmp(p.skin.type, 'roller_slot')
    G.roller = mw_roller(G, p);                       % roller-slot table over the flap range (mw_roller.m)
end
G.rubber = [];
if isfield(p, 'skin') && strcmp(p.skin.type, 'rubber_slot')
    G.rubber = mw_rubber(G, p);                       % hidden-rubber table over the flap range (mw_rubber.m)
end

%% Air-load tables
G.aero = cache.aero;
G.aeroA = cache.aeroA;                                % tables over angle of attack (load-factor model)
G.aeroOwn = [];                                       % design-specific XFOIL loads (run_xfoil_check)
if isfield(p, 'aero') && isfield(p.aero, 'own') && ~isempty(p.aero.own), G.aeroOwn = p.aero.own; end
xs = p.layout.x_flex_start;  xe = p.layout.x_flex_end;
G.aero.xs = min(max(xs, G.aero.XS(1)), G.aero.XS(end));
G.aero.xe = min(max(xe, G.aero.XE(1)), G.aero.XE(end));
if abs(G.aero.xs - xs) > 1e-9 || abs(G.aero.xe - xe) > 1e-9
    warning('mw:layout', ['Layout is outside the air-load tables (start %.2f-%.2f, end %.2f-%.2f). ' ...
        'Using the nearest table values; regenerate the tables for accurate loads.'], ...
        G.aero.XS(1), G.aero.XS(end), G.aero.XE(1), G.aero.XE(end));
end
% Load-factor model: section lift coefficient = k_section x wing lift coefficient
G.kSec = 1;
if isfield(p, 'wing')
    if ischar(p.wing.k_section)      % Schrenk: average of the real chord and an elliptic chord of the same area
        c_ell = 4 * p.wing.S_m2 / (pi * p.wing.span_m) * sqrt(1 - p.wing.eta_station^2);
        G.kSec = 0.5 * (p.station.chord_m + c_ell) / p.station.chord_m;
    else
        G.kSec = p.wing.k_section;
    end
end
if isfield(p.aero, 'loads') && strcmp(p.aero.loads, 'load_factor') && isempty(G.aeroA)
    error('p.aero.loads = ''load_factor'' needs data/aero_tables_alpha.csv (or set p.aero.loads = ''fixed'').');
end
end

function L = local_len(P)
L = sum(sqrt(sum(diff(P).^2, 2)));
end

function tvec = local_tangent(surf, x)
hh = 1e-3 * (surf(end,1) - surf(1,1));
y1 = interp1(surf(:,1), surf(:,2), x - hh, 'linear', 'extrap');
y2 = interp1(surf(:,1), surf(:,2), x + hh, 'linear', 'extrap');
tvec = [2*hh, y2 - y1];  tvec = tvec / norm(tvec);
end

function cg = local_centroid(P)
x = P(:,1);  y = P(:,2);  x2 = x([2:end 1]);  y2 = y([2:end 1]);
cr = x.*y2 - x2.*y;  A = sum(cr)/2;
cg = [sum((x + x2).*cr), sum((y + y2).*cr)] / (6*A);
end
