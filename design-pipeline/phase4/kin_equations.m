function Q = kin_equations(G)
% KIN_EQUATIONS  The hand sheet's vector-loop equations, written with one design's numbers.
% Q.sheet  : cell of LaTeX lines for MATLAB's text interpreter (kinematics sheet)
% Q.tex    : cell of lines for a LaTeX document (align environment, amsmath)
% Lengths in mm, mechanism frame: origin O, x0 along the slider rail, y0 up.
nb = @(v) sprintf('%.2f', v);
sg = @(v) local_signed(v);                   % ' + 5.80' or ' - 5.80'
aB = G.b3*180/pi;  aD = G.b4*180/pi;
a = G.a;  h = G.h;  l = G.ell;  d = G.d;  r = G.r;  xC = G.Cm(1);  OC = -G.Cm(2);  L = G.LCD;
tB = ['\theta' sg(aB) '^{\circ}'];           % theta + angle at O
tD = ['\varphi' sg(aD) '^{\circ}'];          % phi + angle at P

s = {};
s{end+1} = '\textbf{Loop 1 (O-A-B):}\quad $\vec{OB} = \vec{OA} + \vec{AB}$';
s{end+1} = ['$\vec{OA} = x_A\,\vec{x}_0' sg(h) '\,\vec{y}_0,\qquad \vec{OB} = ' nb(a) ...
    '\,\big[\cos(' tB ')\,\vec{x}_0 + \sin(' tB ')\,\vec{y}_0\big],\qquad \vec{AB} = ' nb(l) '\,\vec{x}_2$'];
s{end+1} = ['$/\vec{x}_0:\ ' nb(a) '\cos(' tB ') = x_A + ' nb(l) '\cos\beta,\qquad /\vec{y}_0:\ ' ...
    nb(a) '\sin(' tB ') = ' nb(h) ' + ' nb(l) '\sin\beta,\qquad \cos^2\beta + \sin^2\beta = 1$'];
s{end+1} = '$F_1(\theta, x_A) = \big(L_{OB}\cos(\theta + \alpha_B) - x_A\big)^2 + \big(L_{OB}\sin(\theta + \alpha_B) - H_A\big)^2 - L_{AB}^2 = 0$';
s{end+1} = ['$\qquad\qquad\quad = \big(' nb(a) '\cos(' tB ') - x_A\big)^2 + \big(' nb(a) '\sin(' tB ')' sg(-h) ...
    '\big)^2 - ' nb(l) '^2 = 0$'];
s{end+1} = '\textbf{Loop 2 (O-P-D-C):}\quad $\vec{OP} + \vec{PD} = \vec{OC} + \vec{CD}$';
s{end+1} = ['$\vec{OP} = ' nb(d) '\,\vec{x}_3,\qquad \vec{PD} = ' nb(r) '\,\big[\cos(' tD ')\,\vec{x}_0 + \sin(' tD ...
    ')\,\vec{y}_0\big],\qquad \vec{OC} = ' nb(xC) '\,\vec{x}_0' sg(-OC) '\,\vec{y}_0,\qquad \vec{CD} = ' nb(L) '\,\vec{x}_5$'];
s{end+1} = ['$/\vec{x}_0:\ ' nb(d) '\cos\theta + ' nb(r) '\cos(' tD ') = ' nb(xC) ' + ' nb(L) '\cos\gamma,\qquad /\vec{y}_0:\ ' ...
    nb(d) '\sin\theta + ' nb(r) '\sin(' tD ') = ' nb(-OC) ' + ' nb(L) '\sin\gamma$'];
s{end+1} = '$F_2(\theta, \varphi) = \big(L_{OP}\cos\theta + L_{PD}\cos(\varphi + \alpha_D) - x_C\big)^2 + \big(L_{OP}\sin\theta + L_{PD}\sin(\varphi + \alpha_D) + OC\big)^2 - L_{CD}^2 = 0$';
s{end+1} = ['$\qquad\qquad\quad = \big(' nb(d) '\cos\theta + ' nb(r) '\cos(' tD ')' sg(-xC) '\big)^2 + \big(' ...
    nb(d) '\sin\theta + ' nb(r) '\sin(' tD ')' sg(OC) '\big)^2 - ' nb(L) '^2 = 0$'];
s{end+1} = '\textbf{Rates}\ (input: screw position $x_A$; $\,^{\prime} = d/dx_A$; $F_{1,\theta} = \partial F_1/\partial\theta$, ...):';
s{end+1} = ['$\theta^{\prime} = -\frac{F_{1,x}}{F_{1,\theta}},\qquad \varphi^{\prime} = -\frac{F_{2,\theta}}{F_{2,\varphi}}\,\theta^{\prime},\qquad ' ...
    '\theta^{\prime\prime} = -\frac{F_{1,\theta\theta}\,\theta^{\prime 2} + 2F_{1,\theta x}\,\theta^{\prime} + F_{1,xx}}{F_{1,\theta}},\qquad ' ...
    '\varphi^{\prime\prime} = -\frac{F_{2,\theta\theta}\,\theta^{\prime 2} + 2F_{2,\theta\varphi}\,\theta^{\prime}\varphi^{\prime} + F_{2,\varphi\varphi}\,\varphi^{\prime 2} + F_{2,\theta}\,\theta^{\prime\prime}}{F_{2,\varphi}}$'];
s{end+1} = ['$\dot{\theta} = \theta^{\prime}\,v,\qquad \ddot{\theta} = \theta^{\prime}\,a + \theta^{\prime\prime}\,v^2$\quad ' ...
    '(same for $\varphi, \beta, \gamma$; $v$, $a$ = screw speed and acceleration; flap angle $\delta = -\varphi$; ' ...
    '$\alpha_B$ = angle BOP, $\alpha_D$ = angle from the tail chord to PD)'];
Q.sheet = s;

t = {};
t{end+1} = '\begin{align}';
t{end+1} = ['\vec{OA} &= x_A\,\vec{x}_0' sg(h) '\,\vec{y}_0, \qquad \vec{AB} = ' nb(l) '\,\vec{x}_2 \nonumber\\'];
t{end+1} = ['\vec{OB} &= ' nb(a) '\left[\cos(' tB ')\,\vec{x}_0 + \sin(' tB ')\,\vec{y}_0\right] \nonumber\\'];
t{end+1} = '\vec{OB} &= \vec{OA} + \vec{AB} \nonumber\\';
t{end+1} = ['F_1(\theta, x_A) &= \left(' nb(a) '\cos(' tB ') - x_A\right)^2 \nonumber\\'];
t{end+1} = ['&\quad + \left(' nb(a) '\sin(' tB ')' sg(-h) '\right)^2 - ' nb(l) '^2 = 0 \\'];
t{end+1} = ['\vec{OP} &= ' nb(d) '\,\vec{x}_3, \qquad \vec{PD} = ' nb(r) '\left[\cos(' tD ')\,\vec{x}_0 + \sin(' tD ...
    ')\,\vec{y}_0\right] \nonumber\\'];
t{end+1} = ['\vec{OC} &= ' nb(xC) '\,\vec{x}_0' sg(-OC) '\,\vec{y}_0, \qquad \vec{CD} = ' nb(L) '\,\vec{x}_5 \nonumber\\'];
t{end+1} = '\vec{OP} + \vec{PD} &= \vec{OC} + \vec{CD} \nonumber\\';
t{end+1} = ['F_2(\theta, \varphi) &= \left(' nb(d) '\cos\theta + ' nb(r) '\cos(' tD ')' sg(-xC) '\right)^2 \nonumber\\'];
t{end+1} = ['&\quad + \left(' nb(d) '\sin\theta + ' nb(r) '\sin(' tD ')' sg(OC) '\right)^2 - ' nb(L) '^2 = 0 \\'];
t{end+1} = ['\theta'' &= -\frac{\partial F_1/\partial x_A}{\partial F_1/\partial \theta}, \qquad ' ...
    '\varphi'' = -\frac{\partial F_2/\partial \theta}{\partial F_2/\partial \varphi}\,\theta'', \qquad ' ...
    '\ddot{\theta} = \theta''\,a + \theta''''\,v^2'];
t{end+1} = '\end{align}';
Q.tex = t;
end

function s = local_signed(v)
if v < 0, s = sprintf(' - %.2f', -v); else, s = sprintf(' + %.2f', v); end
end
