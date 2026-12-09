% Planiranje trajektorije

clear; clc; close all
rob = parametri();  d2r = pi/180;  dt = 0.01;

% --- 1) Gibanje od točke do točke: početni položaj -> iznad predmeta ----
q0 = zeros(1,6);
R_dolje = [1 0 0; 0 -1 0; 0 0 -1];               % prihvatnica prema dolje
d_iznad = [0.35; 0.10; 0.15];                    % 100 mm iznad predmeta
q1 = odabir_rjesenja(ik([R_dolje d_iznad; 0 0 0 1], rob), q0, rob);

[t, Q, Qd, Qdd, tf] = trajektorija_zglobova(q0, q1, rob, dt);
fprintf('Zajedničko vrijeme gibanja: %.2f s\n', tf)
fprintf('Kutovi na kraju [°]:      '); fprintf('%7.1f', Q(end,:)/d2r); fprintf('\n')
fprintf('Zadani krajnji kutovi [°]: '); fprintf('%7.1f', q1/d2r);       fprintf('\n')

figure('Name', 'Od točke do točke')
tl = tiledlayout(3,1);
nazivi = {'\theta [°]', 'd\theta/dt [°/s]', 'd^2\theta/dt^2 [°/s^2]'};
podaci = {Q, Qd, Qdd};
for j = 1:3
    nexttile; plot(t, podaci{j}/d2r, 'LineWidth', 1.3); grid on
    ylabel(nazivi{j});
    if j == 1, title('Usklađeno gibanje zglobova (trapezni profil)'), end
end
xlabel('t [s]')
lg = legend('zglob 1','zglob 2','zglob 3','zglob 4','zglob 5','zglob 6');
lg.Layout.Tile = 'east';

% --- 2) Pravocrtni spust prema predmetu: 100 mm prema dolje ------------
d_predmet = d_iznad - [0; 0; 0.10];
[t2, Q2, Qd2, P2] = pravocrtno_gibanje(q1, d_predmet, 0.05, 0.10, rob, dt);

% Provjera: brzine iz J^-1 prema numeričkoj derivaciji kutova
Qd_num = gradient(Q2', dt)';
fprintf('Trajanje spusta: %.2f s\n', t2(end))
fprintf('Najveća razlika brzina J^-1 i numeričke derivacije: %.2e rad/s\n', ...
        max(abs(Qd2(2:end-1,:) - Qd_num(2:end-1,:)), [], 'all'))
odstupanje = 0;
for k = 1:numel(t2)
    T = fk(Q2(k,:), rob);
    odstupanje = max(odstupanje, norm(T(1:3,4) - P2(k,:)'));
end
fprintf('Najveće odstupanje od pravca: %.2e m\n', odstupanje)

figure('Name', 'Pravocrtni spust')
tl2 = tiledlayout(2,1);
nexttile; plot(t2, Q2/d2r, 'LineWidth', 1.3); grid on; ylabel('\theta [°]')
title('Pravocrtni spust prihvatnice (100 mm)')
nexttile; plot(t2, Qd2/d2r, 'LineWidth', 1.3); grid on
ylabel('d\theta/dt [°/s]'); xlabel('t [s]')
lg2 = legend('zglob 1','zglob 2','zglob 3','zglob 4','zglob 5','zglob 6');
lg2.Layout.Tile = 'east';
