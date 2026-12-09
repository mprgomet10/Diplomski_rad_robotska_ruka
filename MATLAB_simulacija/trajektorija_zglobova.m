%   Usklađeno gibanje svih zglobova od q0 do qf
%   [t, Q, Qd, Qdd, tf] = trajektorija_zglobova(q0, qf, rob, dt)
%   Svaki zglob giba se trapeznim profilom; zajedničko vrijeme tf jednako je
%   najduljem od najkraćih vremena pojedinih zglobova

function [t, Q, Qd, Qdd, tf] = trajektorija_zglobova(q0, qf, rob, dt)
tfi = zeros(1,6);
for i = 1:6
    tfi(i) = trapez_vrijeme(qf(i) - q0(i), rob.Vmax(i), rob.amax(i));
end
tf = max(tfi);                                   % zajedničko vrijeme
t  = (0:dt:tf)';  if t(end) < tf, t = [t; tf]; end
Q = zeros(numel(t),6); Qd = Q; Qdd = Q;
for i = 1:6
    [Q(:,i), Qd(:,i), Qdd(:,i)] = trapez_profil(t, q0(i), qf(i), tf, rob.amax(i));
end
% Provjera podloge duž cijele putanje (i kad su krajnje točke iznad stola,
% gibanje između njih može proći kroz stol)
ok = iznad_podloge(Q, rob);
if ~all(ok)
    warning('Putanja prolazi ispod dopuštene visine u %d točaka (prva pri t = %.2f s).', ...
            sum(~ok), t(find(~ok, 1)));
end
end
