%   Članovi jednadžbe gibanja (4.7):  D*ddq + C*dq + g = tau
%   [D, Cdq, g] = dinamika(q, dq, rob)
%   D   - matrica tromosti, izraz (4.5)
%   Cdq - centrifugalni i Coriolisovi članovi C(q,dq)*dq, izraz (4.8)
%   g   - gravitacijski član, g_k = dP/dq_k, izraz (4.8)
%   Teret mt uzima se kao točkasta masa u središtu hvata

function [D, Cdq, g] = dinamika(q, dq, rob)
[D, g] = matrica_D(q, rob);

% Derivacije matrice D po kutovima (središnje diferencije)
h = 1e-6;  dD = zeros(6,6,6);
for i = 1:6
    e = zeros(1,6); e(i) = h;
    dD(:,:,i) = (matrica_D(q + e, rob) - matrica_D(q - e, rob)) / (2*h);
end

% Christoffelovi simboli, izraz (4.8)
C = zeros(6,6);
for k = 1:6
    for j = 1:6
        for i = 1:6
            C(k,j) = C(k,j) + 0.5*(dD(k,j,i) + dD(k,i,j) - dD(i,j,k))*dq(i);
        end
    end
end
Cdq = C*dq(:);
end

function [D, g] = matrica_D(q, rob)
[T06, T] = fk(q, rob);
g0 = [0; 0; -rob.g];                       % vektor ubrzanja sile teže
D = zeros(6);  g = zeros(6,1);
for i = 1:7                                % članci 1..6 i teret (7)
    if i <= 6
        m = rob.m(i);  Ti = T(:,:,i+1);
        p = Ti(1:3,1:3)*rob.rc(i,:)' + Ti(1:3,4);   % težište p_ci
        R = Ti(1:3,1:3);  I = rob.I(:,:,i);  n = i;
    else
        m = rob.mt;  p = T06(1:3,4);  R = eye(3);  I = zeros(3);  n = 6;
    end
    Jv = zeros(3,6);  Jw = zeros(3,6);
    for j = 1:n                            % samo zglobovi do članka i
        z = T(1:3,3,j);  o = T(1:3,4,j);
        Jv(:,j) = cross(z, p - o);
        Jw(:,j) = z;
    end
    D = D + m*(Jv'*Jv) + Jw'*(R*I*R')*Jw;  % izraz (4.5)
    g = g - Jv'*(m*g0);                    % g_k = dP/dq_k
end
end
