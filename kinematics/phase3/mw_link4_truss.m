function N = mw_link4_truss(S, R, W)
% MW_LINK4_TRUSS  Axial force in each bar of link 4 when it is built as pin-jointed bars
% P-D, D-T, P-T, P-E, T-E (two triangles). N in newtons, + = tension, same order as the bars.
nodes = {'P','D','T','E'};
bars  = {'P','D'; 'D','T'; 'P','T'; 'P','E'; 'T','E'};
Fext  = {R.FP, R.FD, W.F_T, W.F_E};      % force acting on link 4 at each node
A = zeros(8, 5);  b = zeros(8, 1);
for j = 1:5
    i1 = find(strcmp(nodes, bars{j,1}));  i2 = find(strcmp(nodes, bars{j,2}));
    e = S.(bars{j,2}) - S.(bars{j,1});  e = e / norm(e);
    A(2*i1-1:2*i1, j) =  e';             % a bar in tension pulls each end towards the other
    A(2*i2-1:2*i2, j) = -e';
end
for i = 1:4, b(2*i-1:2*i) = -Fext{i}'; end
N = (A \ b)';
end
