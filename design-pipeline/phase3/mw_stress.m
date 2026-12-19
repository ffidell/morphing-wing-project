function Q = mw_stress(G, p, S, R, W)
% MW_STRESS  Internal loads in every link and pin for one pose, and what section they need.
% Two-force bars (AB, CD) carry axial load only. Links 3 and 4 are checked arm by arm as cantilevers
% from their hub (O for link 3, P for link 4): this ignores any bracing between arm tips, so the
% bending values are conservative.
%   sigma = |N|/A + M*y/I  (y = w/2, I = t*w^3/12)      Euler buckling: Pcr = pi^2*E*I/(K*L)^2
Q.memNames = {'AB (link 2)','CD (link 5)','OB arm (link 3)','OP arm (link 3)', ...
              'PD arm (link 4)','PT arm (link 4)','PE arm (link 4)'};
hub = {S.A, S.C, S.O, S.O, S.P, S.P, S.P};
tip = {S.B, S.D, S.B, S.P, S.D, S.T, S.E};
FL = [0 0];  if isfield(R, 'FL'), FL = R.FL; end            % lock-bolt force on link 3 at B (locked poses)
Ftip = {-R.FB, -R.FD, R.FB + FL, -R.FP, R.FD, W.F_T, W.F_E};   % force acting on the member at its tip
Kbuck = [1 1 2 2 2 2 2];                                  % effective-length factor (pinned bar / cantilever)
isBar = [1 1 0 0 0 0 0];
nm = 7;
Q.N = zeros(1,nm);  Q.M = zeros(1,nm);  Q.L = zeros(1,nm);
for k = 1:nm
    v = tip{k} - hub{k};  L = norm(v);  ax = v / L;
    Q.L(k) = L;
    Q.N(k) = dot(Ftip{k}, ax);                            % + = tension
    if ~isBar(k)
        Q.M(k) = abs(Ftip{k}(1)*ax(2) - Ftip{k}(2)*ax(1)) * L;   % bending at the hub [N.mm]
    end
end
sa = p.mat.Fty_MPa / p.mat.safety_factor;
Q.A_req = abs(Q.N) / sa;                                  % mm^2
Q.Z_req = Q.M / sa;                                       % mm^3 (section modulus I/y)
comp = max(-Q.N, 0);
Q.I_req = comp .* (Kbuck .* Q.L).^2 * p.mat.safety_factor / (pi^2 * p.mat.E_MPa);   % mm^4
t = p.sec.plate_t_mm;  w = p.sec.link_w_mm;
Q.w_req = nan(1,nm);  Q.sigma = nan(1,nm);  Q.RF = nan(1,nm);  Q.RF_buck = nan(1,nm);
if ~isnan(t)
    % smallest width that keeps |N|/(t*w) + 6*M/(t*w^2) below the allowable
    Q.w_req = (abs(Q.N) + sqrt(Q.N.^2 + 24*Q.M*sa*t)) / (2*sa*t);
    if ~isnan(w)
        A = t*w;  Z = t*w^2/6;  Imin = min(t*w^3, w*t^3)/12;
        Q.sigma = abs(Q.N)/A + Q.M/Z;
        Q.RF = sa ./ max(Q.sigma, eps);
        Pcr = pi^2 * p.mat.E_MPa * Imin ./ (Kbuck .* Q.L).^2;
        Q.RF_buck = Pcr ./ max(comp, eps);  Q.RF_buck(comp == 0) = Inf;
    end
end

% Pins: the six joints plus the two tail attachments
Q.pinNames = {'A','B','O','P','D','C','T','E'};
Q.pinF = [R.pinMag, norm(W.F_T), norm(W.F_E)];
% Pin material and bearing (p.pin, p.bush, p.lug; see design-pipeline\phase1\pin_materials.md).
% The pin diameter is the largest of: shear, bearing on the lug or bushing, and pin bending in the joint.
if isfield(p.pin, 'Fty_MPa'), Fty_pin = p.pin.Fty_MPa; else, Fty_pin = p.mat.Fty_MPa; end
ta = 0.577 * Fty_pin / p.mat.safety_factor;                    % pin shear allowable
sp = Fty_pin / p.mat.safety_factor;                            % pin bending allowable
ba = mw_bearing_allowable(p);  if isfield(p, 'bush'), ba = min(ba, p.bush.Fty_MPa); end
ba = ba / p.mat.safety_factor;                                 % bearing allowable (lug or bushing)
tod = 1;  if isfield(p, 'lug'), tod = p.lug.t_over_d; end     % lug thickness = tod x pin diameter
n = p.pin.shear_planes;
if n >= 2, kb = 0.3125; else, kb = 0.5; end                    % pin bending moment = kb x F x lug thickness
d_s = sqrt(4*Q.pinF / (n * pi * ta));                          % shear
d_b = sqrt(Q.pinF / (ba * tod));                               % bearing, with t = tod x d
d_m = sqrt(32 * kb * tod * Q.pinF / (pi * sp));                % bending: 32 M / (pi d^3) <= allowable
dmin = 0;  if isfield(p.pin, 'd_min_mm'), dmin = p.pin.d_min_mm; end
Q.d_shear = d_s;  Q.d_bear = d_b;  Q.d_bend = d_m;
Q.d_req  = max(max(max(d_s, d_b), d_m), dmin);                 % mm
Q.dt_req = Q.pinF / ba;                                        % mm^2 (pin diameter x plate thickness)
Q.RF_shear = nan(1,8);  Q.RF_bear = nan(1,8);
d = p.pin.d_mm;
if ~isnan(d)
    Q.RF_shear = ta ./ max(Q.pinF / (p.pin.shear_planes * pi * d^2/4), eps);
    if ~isnan(t), Q.RF_bear = ba ./ max(Q.pinF / (d*t), eps); end
end
end
