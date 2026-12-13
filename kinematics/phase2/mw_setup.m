function G = mw_setup(p)
% MW_SETUP  Turns the parameters into geometry: airfoil in mm, scaled linkage, placement, air-load tables.
here = fileparts(mfilename('fullpath'));

%% Airfoil (Selig format: title line, then upper TE -> LE -> lower TE)
fid = fopen(fullfile(here, 'data', p.airfoil.file), 'r');
if fid < 0, error('Cannot open airfoil file %s in the data folder.', p.airfoil.file); end
fgetl(fid);  C = textscan(fid, '%f %f');  fclose(fid);
xy = [C{1}, C{2}];
[~, iLE] = min(xy(:,1));
up = flipud(xy(1:iLE, :));   lo = xy(iLE:end, :);     % both now run LE -> TE
c  = p.station.chord_m * 1000;                        % chord in mm
G.c = c;  G.up = up * c;  G.lo = lo * c;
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
G.cC = s*p.link.OC;   G.ell = s*p.link.L_AB;
if ischar(p.link.L_CD)
    G.LCD = sqrt(G.d^2 + (G.r + G.cC)^2);             % closes the loop at theta = phi = 0
else
    G.LCD = s*p.link.L_CD;
end

%% Characteristic (loop-closure) equations, same form as Moprhing_wing.m
% theta = rotation of link 3, phi = rotation of link 4, both + = trailing edge UP. Flap angle delta = -phi.
G.F1 = @(xA, th) (-G.a*sin(th) - xA).^2 + (G.a*cos(th) - G.h).^2 - G.ell^2;
G.F2 = @(th, ph) (G.d*cos(th) - G.r*sin(ph)).^2 + (G.d*sin(th) + G.r*cos(ph) + G.cC).^2 - G.LCD^2;

%% Placement in the airfoil
t = p.mech.tilt_deg * pi/180;
G.Rt = [cos(t) -sin(t); sin(t) cos(t)];               % mechanism frame -> airfoil frame
G.u  = (G.Rt * [1; 0])';                              % slider rail direction
G.O  = [G.xs, G.yl(G.xs) + p.mech.yO_frac * (G.yu(G.xs) - G.yl(G.xs))];
G.U0 = [G.xs, G.yu(G.xs)];   G.L0 = [G.xs, G.yl(G.xs)];   % skin anchor points on the fixed structure
G.E0 = [G.xe, G.yu(G.xe)];   G.T0 = [G.xe, G.yl(G.xe)];   % tail attachment points at neutral
G.tanU0 = local_tangent(G.up, G.xs);  G.tanL0 = local_tangent(G.lo, G.xs);
G.tanUe = local_tangent(G.up, G.xe);  G.tanLe = local_tangent(G.lo, G.xe);
G.tailUp = [G.E0; G.up(G.up(:,1) > G.xe + 1e-6, :)];  % tail skin points at neutral
G.tailLo = [G.T0; G.lo(G.lo(:,1) > G.xe + 1e-6, :)];
G.fixUp  = [G.up(G.up(:,1) < G.xs - 1e-6, :); G.U0];
G.fixLo  = [G.lo(G.lo(:,1) < G.xs - 1e-6, :); G.L0];
poly = [G.tailUp; flipud(G.tailLo)];                  % tail centroid (for weight)
G.tailCG0 = local_centroid(poly);

%% Neutral pose (delta = 0) fixes the reference positions
[th0, ok] = local_theta(G, 0);
if ~ok, error('The linkage cannot be assembled at neutral with these lengths.'); end
G.th0 = th0;
rad = G.ell^2 - (G.a*cos(th0) - G.h)^2;
if rad <= 0, error('Link AB is too short to reach the slider rail at neutral.'); end
G.xA0 = -G.a*sin(th0) - sqrt(rad);
G.P0  = G.O + (G.Rt * (G.d*[cos(th0); sin(th0)]))';

%% Air-load tables
fid = fopen(fullfile(here, 'data', 'aero_tables.csv'), 'r');
if fid < 0, error('Cannot open data/aero_tables.csv'); end
C = textscan(fid, repmat('%f', 1, 14), 'Delimiter', ',', 'HeaderLines', 1);  fclose(fid);
M = [C{:}];
G.aero.names = {'tail_Fn','tail_Fa','tail_M','up_Rx','up_Ry','lo_Rx','lo_Ry','cl'};
G.aero.XS = unique(M(:,1))';  G.aero.XE = unique(M(:,2))';
for reg = 0:1
    for mdl = 0:1
        sel = M(:,3) == reg & M(:,4) == mdl;
        D = unique(M(sel,5))';
        V = nan(numel(G.aero.XS), numel(G.aero.XE), numel(D), 8);
        rows = M(sel, :);
        for i = 1:size(rows, 1)
            a = find(G.aero.XS == rows(i,1));  b = find(G.aero.XE == rows(i,2));  k = find(D == rows(i,5));
            V(a, b, k, :) = rows(i, 6:13);
        end
        G.aero.tab{reg+1, mdl+1}.D = D;  G.aero.tab{reg+1, mdl+1}.V = V;
    end
end
xs = p.layout.x_flex_start;  xe = p.layout.x_flex_end;
G.aero.xs = min(max(xs, G.aero.XS(1)), G.aero.XS(end));
G.aero.xe = min(max(xe, G.aero.XE(1)), G.aero.XE(end));
if abs(G.aero.xs - xs) > 1e-9 || abs(G.aero.xe - xe) > 1e-9
    warning('mw:layout', ['Layout is outside the air-load tables (start %.2f-%.2f, end %.2f-%.2f). ' ...
        'Using the nearest table values; regenerate the tables for accurate loads.'], ...
        G.aero.XS(1), G.aero.XS(end), G.aero.XE(1), G.aero.XE(end));
end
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

function [th, ok] = local_theta(G, ph)
% Closed-form solution of F2(theta, phi) = 0 for theta (branch with theta = 0 at phi = 0).
uu = -G.r*sin(ph);  vv = G.r*cos(ph) + G.cC;
K = (G.LCD^2 - G.d^2 - uu^2 - vv^2) / (2*G.d);
q = K / hypot(uu, vv);
ok = abs(q) <= 1;  th = NaN;
if ok, th = atan2(vv, uu) - acos(q); end
end
