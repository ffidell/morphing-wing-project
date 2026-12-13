function H = mw_hardware(p, A_req, I_req, d_req, Nt, Nc, Lb, Fpin)
% MW_HARDWARE  Physical size of every pin lug and link, from the force envelope over all limit poses.
% Pins (8: A B O P D C T E): d_req from mw_stress (largest of shear, bearing and pin bending).
%   hole = pin + 2 x bushing wall, lug outer radius = e/D x hole, or more if the lug checks need it:
%   Fpin (8 pin forces, largest over the limit poses [N]) is checked on the lug (6061, thickness
%   t = p.lug.t_over_d x pin diameter, edge distance e = lug outer radius), with the safety factor on yield:
%     shear-out (tear-out):   F <= 2 t (e - D/2) x shear yield      -> e >= D/2 + F / (2 t Fsy/SF)
%     net-section tension:    F <= 2 t (e - D/2) x tensile yield    -> e >= D/2 + F / (2 t Fty/SF)
%   (simple conservative forms: shear-out planes from the hole edge, net section across the hole with
%   lug width 2e; the clevis plates on either side carry F/2 each and are taken to be half as thick).
% Bars AB and CD (two-force members): solid round, A_req and I_req from mw_stress (stress and buckling).
% Links 3 and 4 are triangles, sized as pin-jointed bars from their axial forces (mw_link3_truss,
% mw_link4_truss): Nt = largest tension, Nc = largest compression, Lb = length, for the 8 bars
%   O-B, O-P, B-P, P-D, D-T, P-T, P-E, T-E.
% Each bar is a rectangle, width = p.sec.strut_aspect x thickness: area for tension and compression,
% second moment for Euler buckling (pinned ends, about the thin direction).
% Outputs [mm]: H.pin_d, H.hole_D, H.lugR (8 pins); H.linkNames, H.linkWidth (9 links, mw_fit order);
%   H.fitPin (lug radius, mw_fit order A B O C P D); H.fitLink (half-width, mw_fit order).
% Physical model (phase3m, 1 Dec 2026): when p.hw_model is set, the sizes are those of the aluminium model
% instead (bolts snapped to M sizes, small lugs, stock plate). Phase 3 never sets it, so its results are unchanged.
if isfield(p, 'hw_model') && ~isempty(p.hw_model)
    H = local_model(p, A_req, I_req, d_req, Nt, Nc, Lb, Fpin);  return
end
wall = 0;  if isfield(p, 'bush'), wall = p.bush.wall_mm; end
eD = 2;    if isfield(p, 'lug'),  eD = p.lug.e_over_D; end
H.pin_d  = d_req;
H.hole_D = d_req + 2*wall;
H.lugR   = eD * H.hole_D;
H.lugGov = repmat({'e/D'}, 1, numel(d_req));
if nargin >= 8 && ~isempty(Fpin)
    tod = 1;  if isfield(p, 'lug') && isfield(p.lug, 't_over_d'), tod = p.lug.t_over_d; end
    t = max(tod * d_req, eps);  SF = p.mat.safety_factor;
    H.e_shear = H.hole_D/2 + Fpin ./ (2 * t * p.mat.Fsy_MPa / SF);
    H.e_net   = H.hole_D/2 + Fpin ./ (2 * t * p.mat.Fty_MPa / SF);
    for k = 1:numel(d_req)
        if H.e_shear(k) > H.lugR(k), H.lugR(k) = H.e_shear(k);  H.lugGov{k} = 'shear-out'; end
        if H.e_net(k)   > H.lugR(k), H.lugR(k) = H.e_net(k);    H.lugGov{k} = 'net section'; end
    end
end
sa = p.mat.Fty_MPa / p.mat.safety_factor;
asp = p.sec.arm_aspect;  if isfield(p.sec, 'strut_aspect'), asp = p.sec.strut_aspect; end
wA = sqrt(asp * max(Nt, Nc) / sa);                                         % area: w x w/asp
I  = Nc .* Lb.^2 * p.mat.safety_factor / (pi^2 * p.mat.E_MPa);             % Euler, pinned ends
wB = (12 * I * asp^3).^0.25;                                               % I = w (w/asp)^3 / 12
wt = max(wA, wB);                                                          % O-B O-P B-P P-D D-T P-T P-E T-E
dAB = max(sqrt(4*A_req(1)/pi), (64*I_req(1)/pi)^0.25);
dCD = max(sqrt(4*A_req(2)/pi), (64*I_req(2)/pi)^0.25);
H.linkNames = {'AB','OB','OP','BP','PD','CD','DT','PT','PE'};
H.linkWidth = [dAB, wt(1), wt(2), wt(3), wt(4), dCD, wt(5), wt(6), wt(7)];
if isfield(p, 'fit') && isfield(p.fit, 'rigid_tail') && p.fit.rigid_tail && numel(H.lugR) >= 8
    % option B: E and T are rigid points of the link 4 / tail-rib plate, so there is no pin or lug there
    H.pin_d(7:8) = 0;  H.hole_D(7:8) = 0;  H.lugR(7:8) = 0;  H.lugGov(7:8) = {'rigid (plate)'};
end
H.fitPin  = H.lugR([1 2 3 6 4 5]);                                         % A B O C P D
H.fitLink = H.linkWidth / 2;
end

function H = local_model(p, A_req, I_req, d_req, Nt, Nc, Lb, Fpin)
% Aluminium physical model (p.hw_model, from phase3m's mm_settings):
%   bolt  = smallest size in m.bolt_sizes that is >= both the strength need d_req and m.bolt_min
%   hole  = bolt + m.pin_clear,  lug outer radius = hole/2 + m.rim (as Phase 6), enlarged if shear-out or net
%           section of a single plate of thickness m.plate_t needs it
%   links = flat bars of the stock plate m.plate_t: width = largest of m.bar_w (default: one lug diameter of the
%           smallest bolt), tension/compression area, and Euler buckling about the thin direction
m = p.hw_model;  SF = p.mat.safety_factor;  t = m.plate_t;
d = zeros(size(d_req));
for k = 1:numel(d_req)
    need = max(d_req(k), m.bolt_min);
    j = find(m.bolt_sizes >= need - 1e-9, 1);
    if isempty(j), d(k) = need; else, d(k) = m.bolt_sizes(j); end
end
H.pin_d  = d;
H.hole_D = d + m.pin_clear;
H.lugR   = H.hole_D/2 + m.rim;
H.lugGov = repmat({'rim'}, 1, numel(d));
if ~isempty(Fpin)
    H.e_shear = H.hole_D/2 + Fpin ./ (2 * t * p.mat.Fsy_MPa / SF);
    H.e_net   = H.hole_D/2 + Fpin ./ (2 * t * p.mat.Fty_MPa / SF);
    for k = 1:numel(d)
        if H.e_shear(k) > H.lugR(k), H.lugR(k) = H.e_shear(k);  H.lugGov{k} = 'shear-out'; end
        if H.e_net(k)   > H.lugR(k), H.lugR(k) = H.e_net(k);    H.lugGov{k} = 'net section'; end
    end
end
sa = p.mat.Fty_MPa / SF;
wmin = m.bar_w;  if ischar(wmin), wmin = 2 * ((m.bolt_min + m.pin_clear)/2 + m.rim); end
wA = max(Nt, Nc) / (sa * t);                                      % area
wB = 12 * (Nc .* Lb.^2 * SF / (pi^2 * p.mat.E_MPa)) / t^3;        % Euler, pinned ends, thin direction
wt = max([wmin * ones(size(wA)); wA; wB], [], 1);                 % O-B O-P B-P P-D D-T P-T P-E T-E
wAB = max([wmin, A_req(1) / t, 12 * I_req(1) / t^3]);
wCD = max([wmin, A_req(2) / t, 12 * I_req(2) / t^3]);
H.linkNames = {'AB','OB','OP','BP','PD','CD','DT','PT','PE'};
H.linkWidth = [wAB, wt(1), wt(2), wt(3), wt(4), wCD, wt(5), wt(6), wt(7)];
H.plate_t = t;
% last p.fit.tail_trim_mm of D-T, P-T, P-E: merged into the link-4 / tail-rib plate, so only strength (and
% m.tail_web_w) sets their width in the tail-fitting check (mw_tail_fitting)
tw = 0;  if isfield(m, 'tail_web_w'), tw = m.tail_web_w; end
H.tailWidth = max([tw * ones(1, 3); wA(5:7); wB(5:7)], [], 1);
if isfield(p, 'fit') && isfield(p.fit, 'rigid_tail') && p.fit.rigid_tail && numel(H.lugR) >= 8
    H.pin_d(7:8) = 0;  H.hole_D(7:8) = 0;  H.lugR(7:8) = 0;  H.lugGov(7:8) = {'rigid (plate)'};
end
H.fitPin  = H.lugR([1 2 3 6 4 5]);
H.fitLink = H.linkWidth / 2;
end
