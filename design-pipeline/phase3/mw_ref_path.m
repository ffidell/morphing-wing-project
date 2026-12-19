function R = mw_ref_path(G, delta_deg)
% MW_REF_PATH  Where the tail's front face (midpoint of T-E) should be at flap angle delta.
% This is the reference shape the air-load tables were computed for: the tail turns by delta about a
% hinge at mid flexible section, which itself turns by theta_ref about the start of the flexible section,
% with theta_ref(delta) taken from the original linkage proportions (OP 50, PD 20, OC 20).
ph = -delta_deg * pi/180;
w = 20*[-sin(ph), cos(ph)] + [0, 20];
th = atan2(w(2), w(1)) - acos((4100 - 2500 - sum(w.^2)) / 100 / norm(w));
xm = 0.5*(G.xs + G.xe);
Oref = [G.xs, 0.5*(G.yu(G.xs) + G.yl(G.xs))];
Pref = [xm, 0.5*(G.yu(xm) + G.yl(xm))];
R0 = 0.5*(G.T0 + G.E0);
R1 = Pref + local_rot(R0 - Pref, ph - th);       % tail turns relative to the mid section
R  = Oref + local_rot(R1 - Oref, th);            % mid section turns about the flexible start
end

function v = local_rot(v, a)
v = [cos(a)*v(1) - sin(a)*v(2), sin(a)*v(1) + cos(a)*v(2)];
end
