function t = mw_fit_skin(p)
% MW_FIT_SKIN  Skin thickness the fit check keeps clear of [mm] (p.fit.skin_t_mm).
% 'auto': belt = carbon + liner (about 2.1 mm), roller slot and hidden rubber = carbon (1.83 mm),
% stretch or sliding = p.skin.t_mm.
t = p.fit.skin_t_mm;
if ischar(t)
    if strcmp(p.skin.type, 'belt'), t = p.skin.belt.t_carbon_mm + p.skin.belt.liner_mm;
    elseif strcmp(p.skin.type, 'roller_slot'), t = p.skin.roller.t_carbon_mm;
    elseif strcmp(p.skin.type, 'rubber_slot'), t = p.skin.rubber.t_carbon_mm;
    else, t = p.skin.t_mm; end
end
end
