%   Direktna kinematika
%   [T06, T] = fk(q, rob)
%   q   - kutovi zglobova [rad], 1x6
%   T06 - homogena matrica izvršnog člana u odnosu na bazu (2.9)
%   T   - 4x4x7 polje, T(:,:,i+1) = T_i^0  (T(:,:,1) = T_0^0 = I)

function [T06, T] = fk(q, rob)

T = zeros(4,4,7);
T(:,:,1) = eye(4);
for i = 1:6
    a  = rob.DH(i,1);  al = rob.DH(i,2);
    d  = rob.DH(i,3);  th = q(i) + rob.DH(i,4);
    T(:,:,i+1) = T(:,:,i) * dh_matrica(a, al, d, th);
end
T06 = T(:,:,7);
end

function A = dh_matrica(a, al, d, th)   % izraz (2.2)
ct = cos(th); st = sin(th); ca = cos(al); sa = sin(al);
A = [ ct  -st*ca   st*sa   a*ct
      st   ct*ca  -ct*sa   a*st
      0    sa      ca      d
      0    0       0       1 ];
end
