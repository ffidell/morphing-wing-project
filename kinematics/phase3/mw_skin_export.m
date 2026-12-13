function mw_skin_export(p, deltas, file)
% MW_SKIN_EXPORT  Writes what the flexible skins see over the flap travel, for the skin work.
% One row per flap angle and per skin (upper / lower). Positions in mm (airfoil axes, origin at the
% leading edge, x aft, y up). Forces per mechanism (span = p.station.span_per_mech_m), in N.
%   L_mm          current skin length (cubic curve tangent to fixed skin and tail skin)
%   L0_mm         length at 0 deg;  dL_pct = change from 0 deg
%   strain        strain including pre-stretch, as if the skin stretched ('stretch' model only;
%                 a sliding skin does not stretch, dL_pct is then the sliding travel as a % of length)
%   start_x/y     fixed end (on the fixed wing structure, does not move)
%   end_x/y       moving end (E for the upper skin, T for the lower skin)
%   ang_start/end_deg  skin tangent angle at each end (from +x, counter-clockwise)
%   air_end_Fx/Fy part of the skin's air load carried at the moving end, case 1 (limit, flaps down);
%                 for a sliding skin only the part normal to the skin
%   skin_type     p.skin.type ('sliding' or 'stretch')
%   skin_force_N  force the skin puts on the tail besides its air load: stretch tension ('stretch')
%                 or friction at the sliding end ('sliding'), case 1, N per mechanism
%   bend_moment_Nmm  bending-resistance moment on the tail carrier ('sliding' only), case 1
runDir = '';
if nargin < 1 || isempty(p), p = mw_params(); if p.design.use > 0, [p, runDir] = mw_load_design(p, p.design.use); end, end
if nargin < 2 || isempty(deltas), deltas = -2:2:30; end
if nargin < 3   % default: the newest run folder, sub-folder of the design being exported
    if isempty(runDir), runDir = mw_run_folder('mw_skin_export', '', false); end
    sd = fullfile(runDir, sprintf('model_design%d', p.design.use));
    if ~exist(sd, 'dir'), mkdir(sd); end
    file = fullfile(sd, 'skin_interface.csv');
end
G = mw_setup(p);  lc = p.cases(1);
fid = fopen(file, 'w');
fprintf(fid, 'delta_deg,skin,L_mm,L0_mm,dL_pct,strain,start_x,start_y,end_x,end_y,ang_start_deg,ang_end_deg,air_end_Fx_N,air_end_Fy_N,skin_type,skin_force_N,bend_moment_Nmm,q_case1_Pa\n');
nm = {'upper', 'lower'};
for d = deltas
    S = mw_pose(G, d);  K = mw_skin(G, S);  W = mw_aero(G, p, lc, S);
    cur = {K.flexUp, K.flexLo};  Fair = {W.F_E_air, W.F_T_air};  Fsk = {W.F_E_skin, W.F_T_skin};
    for k = 1:2
        c = cur{k};  L = sum(sqrt(sum(diff(c).^2, 2)));
        Ln = G.skinL0(k) / (1 + p.skin.prestretch);
        a0 = atan2(c(2,2)-c(1,2), c(2,1)-c(1,1))*180/pi;  a1 = atan2(c(end,2)-c(end-1,2), c(end,1)-c(end-1,1))*180/pi;
        fprintf(fid, '%g,%s,%.2f,%.2f,%.3f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.1f,%.1f,%s,%.1f,%.0f,%.0f\n', d, nm{k}, L, G.skinL0(k), ...
            100*(L/G.skinL0(k) - 1), L/Ln - 1, c(1,1), c(1,2), c(end,1), c(end,2), a0, a1, Fair{k}, p.skin.type, norm(Fsk{k}), W.M_bend, lc.q_Pa);
    end
end
fclose(fid);
end
