function p = mw_apply_design(p, x)
% MW_APPLY_DESIGN  Writes a design vector (see mw_opt_settings for the order) into the parameters.
p.mech.scale = 1;                 % lengths below are already in mm
p.link.L_OB = x(1);   p.link.ang_BOP_deg = x(2);   p.link.H_A = x(3);
p.link.L_OP = x(4);   p.link.L_PD = x(5);          p.link.ang_PD_deg = x(6);
p.link.xC = x(7);     p.link.OC = x(8);            p.link.L_AB = x(9);
p.mech.yO_frac = x(10);
p.link.L_CD = 'auto';
end
