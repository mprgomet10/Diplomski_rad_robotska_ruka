%   Jacobijeva matrica izvršnog člana, izraz (2.44)
%   J = jakobijan(q, rob)
%   J - 6x6, xi = [v; omega] = J * dq   (prvo linearna, zatim kutna brzina)

function J = jakobijan(q, rob)
[~, T] = fk(q, rob);
d6 = T(1:3,4,7);                       % položaj izvršnog člana d_6^0
J  = zeros(6,6);
for i = 1:6
    z = T(1:3,3,i);                    % z_{i-1}
    o = T(1:3,4,i);                    % o_{i-1}^0
    J(1:3,i) = cross(z, d6 - o);       % (2.38)
    J(4:6,i) = z;                      % (2.41)
end
end
