%  Pravocrtno gibanje izvršnog člana, izrazi (3.8)-(3.9)
%   [t, Q, Qd, P] = pravocrtno_gibanje(q0, dB, v, a, rob, dt)
%   q0 - početni kutovi (određuju početnu točku dA i orijentaciju R)
%   dB - krajnja točka [m], v - najveća brzina [m/s], a - ubrzanje [m/s^2]
%   Qd - brzine zglobova iz inverzne Jacobijeve matrice, izraz (2.56)

function [t, Q, Qd, P] = pravocrtno_gibanje(q0, dB, v, a, rob, dt)
T0 = fk(q0, rob);  R = T0(1:3,1:3);  dA = T0(1:3,4);  dB = dB(:);
duljina = norm(dB - dA);
tf = trapez_vrijeme(1, v/duljina, a/duljina);     % lambda ide od 0 do 1
t  = (0:dt:tf)';  if t(end) < tf, t = [t; tf]; end
[lam, dlam] = trapez_profil(t, 0, 1, tf, a/duljina);

n = numel(t);  Q = zeros(n,6);  Qd = Q;  P = zeros(n,3);
q = q0;
for k = 1:n
    d  = dA + lam(k)*(dB - dA);                  % (3.8)
    q  = odabir_rjesenja(ik([R d; 0 0 0 1], rob), q, rob);
    if isempty(q), error('Točka na pravcu nije dohvatljiva (k = %d).', k); end
    xi = [dlam(k)*(dB - dA); 0; 0; 0];           % (3.9)
    Q(k,:)  = q;
    Qd(k,:) = (jakobijan(q, rob) \ xi)';         % (2.56)
    P(k,:)  = d';
end
end
