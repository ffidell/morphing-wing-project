function N = mw_link3_truss(S, R)
% MW_LINK3_TRUSS  Axial force in the three sides of link 3 (triangle O-B-P) when it is treated as
% pin-jointed bars O-B, O-P, B-P. N in newtons, + = tension, same order as the bars.
% Link 3 is a triangular plate, so in-plane it behaves like this truss: much stiffer and lighter than
% the separate cantilever arms mw_stress uses for its (conservative) bending table.
nodes = {'O','B','P'};
bars  = {'O','B'; 'O','P'; 'B','P'};
FL = [0 0];  if isfield(R, 'FL'), FL = R.FL; end
Fext  = {R.FO, R.FB + FL, -R.FP};       % force acting on link 3 at each node
A = zeros(6, 3);  b = zeros(6, 1);
for j = 1:3
    i1 = find(strcmp(nodes, bars{j,1}));  i2 = find(strcmp(nodes, bars{j,2}));
    e = S.(bars{j,2}) - S.(bars{j,1});  e = e / norm(e);
    A(2*i1-1:2*i1, j) =  e';
    A(2*i2-1:2*i2, j) = -e';
end
for i = 1:3, b(2*i-1:2*i) = -Fext{i}'; end
N = (A \ b)';
end
