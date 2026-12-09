%   Provjera motora prema momentima iz dinamičkog modela
%   Moment potreban na vratilu motora: M = |tau| / (i*eta)
%   Faktor sigurnosti:                 S = Mm*i*eta / max|tau|   (izraz 6.14)
%   Brzina vrtnje motora:              n = |dtheta| * i / 6      [min^-1, dtheta u °/s]

clear; clc; close all
rob = parametri();  d2r = pi/180;  dt = 0.01;

% --- Zahtjevno gibanje: iz početnog položaja u najnepovoljniji dohvatljivi
%     položaj zgloba 2 (theta2 = 79°, theta3 = -40°), uz zakret baze za 90°
%     i zakrete zapešća -> sve najveće brzine i ubrzanja istodobno
q0 = zeros(1,6);
q1 = [90 79 -40 90 90 120] * d2r;
[t, Q, Qd, Qdd] = trajektorija_zglobova(q0, q1, rob, dt);
fprintf('Trajanje gibanja: %.2f s\n', t(end))

n = numel(t);  TAU = zeros(n,6);
for k = 1:n
    [D, Cdq, g] = dinamika(Q(k,:), Qd(k,:), rob);
    TAU(k,:) = (D*Qdd(k,:)' + Cdq + g)';
end
% Zadržavanje tereta u krajnjem položaju (mirovanje)
[~, ~, g_kraj] = dinamika(q1, zeros(1,6), rob);

tau_max = max([abs(TAU); abs(g_kraj')]);
w_max   = max(abs(Qd));                         % najveća brzina zgloba
M_potr  = tau_max ./ (rob.i .* rob.eta);        % potrebni moment motora
n_max   = w_max/d2r .* rob.i / 6;               % najveća brzina vrtnje motora
S       = rob.Mm .* rob.i .* rob.eta ./ tau_max;

fprintf('\nZglob  max|tau|  M_potr   M_m    n_max   n_rad    S\n')
fprintf('       [N·m]    [N·m]   [N·m]  [1/min] [1/min]\n')
for i = 1:6
    fprintf('  %d    %6.2f   %5.3f   %4.2f   %5.0f   %5.0f   %5.1f\n', i, ...
        tau_max(i), M_potr(i), rob.Mm(i), n_max(i), rob.wr(i)/d2r*rob.i(i)/6, S(i))
end
if any(w_max > rob.wr + 1e-9)
    disp('Upozorenje: neki zglob prelazi radnu brzinu iz tablice 13.')
end

figure('Name', 'Provjera motora')
tiledlayout(2,1);
nexttile; plot(t, 100*abs(TAU)./(rob.i.*rob.eta.*rob.Mm), 'LineWidth', 1.3); grid on
yline(100, 'r--', 'moment motora', 'LineWidth', 1.2);
ylabel('M_{potr} / M_m [%]'); ylim([0 110])
title('Iskorištenost momenta motora')
nexttile; plot(t, abs(Qd)/d2r .* rob.i / 6, 'LineWidth', 1.3); grid on
ylabel('n [min^{-1}]'); xlabel('t [s]')
title('Brzina vrtnje motora s teretom od 0,5 kg')
lg = legend('zglob 1','zglob 2','zglob 3','zglob 4','zglob 5','zglob 6');
lg.Layout.Tile = 'east';
