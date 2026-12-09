%   Ciklus prihvata i odlaganja predmeta s animacijom
%   Robot uzima kocku na mjestu A, odlaže je na mjesto B i vraća se
%   u početni položaj.

clear; clc; close all
rob = parametri();  d2r = pi/180;  dt = 0.02;

% --- Zadatak -----------------------------------------------------------------
a_kocka = 0.030;                    % brid kocke [m]
m_kocka = 0.035;                    % masa kocke [kg]
A = [0.35;  0.10];                  % mjesto uzimanja (x, y) [m]
B = [0.30; -0.20];                  % mjesto odlaganja (x, y) [m]
h_prilaz = 0.10;                    % visina prilaza iznad predmeta [m]

rob.Vmax = 20*d2r*ones(1,6);        % brzina zglobova [rad/s]
rob.amax = 30*d2r*ones(1,6);        % ubrzanje zglobova [rad/s^2]
v_ptp = 0.08;                       % najveća brzina prihvatnice, od točke do točke [m/s]
v_lin = 0.05;  a_lin = 0.10;        % brzina i ubrzanje pravocrtnog gibanja
t_hvat = 0.5;                       % vrijeme zatvaranja/otvaranja prihvatnice [s]

R = [1 0 0; 0 -1 0; 0 0 -1];        % prihvatnica usmjerena prema dolje
z = visina_hvata(a_kocka, rob);     % visina središta hvata [m]

% --- Koraci ciklusa: vrsta, cilj, drži li predmet, naziv -----------------------
koraci = {
    'ptp',   [A; z + h_prilaz], 0, 'do iznad A'
    'lin',   [A; z],            0, 'spust na A'
    'cekaj', t_hvat,            1, 'hvatanje'
    'lin',   [A; z + h_prilaz], 1, 'podizanje'
    'ptp',   [B; z + h_prilaz], 1, 'do iznad B'
    'lin',   [B; z],            1, 'spust na B'
    'cekaj', t_hvat,            0, 'otpuštanje'
    'lin',   [B; z + h_prilaz], 0, 'odmicanje'
    'ptp',   [],                0, 'povratak'   };

% --- Izračun gibanja ----------------------------------------------------------
q = zeros(1,6);                                   % početni položaj
t = 0;  Q = q;  Qd = zeros(1,6);  Qdd = zeros(1,6);  drzi = 0;

for s = 1:size(koraci, 1)
    [vrsta, cilj, d, naziv] = koraci{s,:};
    switch vrsta
        case 'ptp'                                % od točke do točke
            if isempty(cilj)
                q_cilj = zeros(1,6);              % povratak u početni položaj
            else
                q_cilj = odabir_rjesenja(ik([R cilj; 0 0 0 1], rob), q, rob);
            end
            [ts, Qs, Qds, Qdds] = ptp_ograniceno(q, q_cilj, v_ptp, rob, dt);
        case 'lin'                                % pravocrtno gibanje
            [ts, Qs, Qds] = pravocrtno_gibanje(q, cilj, v_lin, a_lin, rob, dt);
            Qdds = gradient(Qds', dt)';
        case 'cekaj'                              % mirovanje
            ts = (0:dt:cilj)';
            Qs = repmat(q, numel(ts), 1);  Qds = zeros(size(Qs));  Qdds = Qds;
    end
    fprintf('%-12s %6.2f s\n', naziv, ts(end))

    % dodavanje na kraj (prvi uzorak koraka jednak je zadnjem prethodnog)
    t    = [t;    t(end) + ts(2:end)];
    Q    = [Q;    Qs(2:end,:)];
    Qd   = [Qd;   Qds(2:end,:)];
    Qdd  = [Qdd;  Qdds(2:end,:)];
    drzi = [drzi; d*ones(numel(ts)-1, 1)];
    q = Qs(end,:);
end
fprintf('Ukupno trajanje ciklusa: %.2f s\n', t(end))

% --- Momenti i snage ------------------------------------------------------------
n = numel(t);  TAU = zeros(n,6);  P_tcp = zeros(n,3);
for k = 1:n
    rob.mt = m_kocka * drzi(k);                   % teret samo dok je uhvaćen
    [D, Cdq, g] = dinamika(Q(k,:), Qd(k,:), rob);
    TAU(k,:) = (D*Qdd(k,:)' + Cdq + g)';
    T06 = fk(Q(k,:), rob);  P_tcp(k,:) = T06(1:3,4)';
end
P = TAU .* Qd;
fprintf('\nZglob   max|tau| [N·m]   max|P| [W]\n')
for i = 1:6
    fprintf('  %d        %6.2f         %6.2f\n', i, max(abs(TAU(:,i))), max(abs(P(:,i))))
end
fprintf('Robot je cijelo vrijeme iznad podloge: %d\n', all(iznad_podloge(Q, rob)))

% --- Grafovi ----------------------------------------------------------------------
figure('Name', 'Ciklus prihvata i odlaganja')
tiledlayout(3,1);
nexttile; plot(t, Q/d2r, 'LineWidth', 1.2); grid on; ylabel('\theta [°]')
title('Ciklus prihvata i odlaganja')
nexttile; plot(t, Qd/d2r, 'LineWidth', 1.2); grid on; ylabel('d\theta/dt [°/s]')
nexttile; plot(t, TAU, 'LineWidth', 1.2); grid on; ylabel('\tau [N·m]'); xlabel('t [s]')
lg = legend('zglob 1','zglob 2','zglob 3','zglob 4','zglob 5','zglob 6');
lg.Layout.Tile = 'east';

% --- Animacija ------------------------------------------------------------------
fig = figure('Name', 'Animacija', 'Color', 'w');
hold on; grid on; axis equal
axis([-0.25 0.65 -0.45 0.45 0 0.75]); view(135, 22)
xlabel('x_0 [m]'); ylabel('y_0 [m]'); zlabel('z_0 [m]')
plot3(P_tcp(:,1), P_tcp(:,2), P_tcp(:,3), 'r:')                % putanja središta hvata
ruka  = plot3(nan, nan, nan, '-o', 'LineWidth', 6, 'Color', [0.3 0.3 0.3], ...
              'MarkerFaceColor', [1 0.6 0.1]);
prsti = plot3(nan, nan, nan, 'k-', 'LineWidth', 3);
kocka = patch('Vertices', kocka_vrhovi([A; a_kocka/2], eye(3), a_kocka), ...
              'Faces', [1 2 3 4; 5 6 7 8; 1 2 6 5; 2 3 7 6; 3 4 8 7; 4 1 5 8], ...
              'FaceColor', [0.2 0.5 0.9]);

odlozena = false;
tic
for k = 1:n
    if ~isvalid(fig), break, end                               % prozor zatvoren
    [T06, T] = fk(Q(k,:), rob);
    O = squeeze(T(1:3,4,:));                                   % ishodišta o_0 ... o_6
    set(ruka, 'XData', O(1,1:5), 'YData', O(2,1:5), 'ZData', O(3,1:5))

    % prihvatnica: dlan i dva prsta, razmak ovisi o tome drži li predmet
    p = T06(1:3,4);  y6 = T06(1:3,2);  a6 = T06(1:3,3);
    if drzi(k), w = a_kocka/2; else, w = 0.025; end
    dlan = p - 0.035*a6;  vrh = p + rob.l_prst*a6;
    L = [O(:,5) dlan, nan(3,1), vrh + w*y6, dlan + w*y6, dlan - w*y6, vrh - w*y6];
    set(prsti, 'XData', L(1,:), 'YData', L(2,:), 'ZData', L(3,:))

    % kocka: u prihvatnici dok je uhvaćena, a nakon otpuštanja na mjestu B
    if drzi(k)
        set(kocka, 'Vertices', kocka_vrhovi(p, T06(1:3,1:3)*R', a_kocka));
        odlozena = true;
    elseif odlozena
        set(kocka, 'Vertices', kocka_vrhovi([B; a_kocka/2], eye(3), a_kocka));
    end

    title(sprintf('t = %.1f s', t(k)))
    drawnow
    pause(max(0, t(k) - toc))                                  % stvarno vrijeme
end

% =============================================================================
% Gibanje od točke do točke; ako bi prihvatnica išla brže od v_max,
% gibanje se jednoliko produlji (brzine se dijele s k, a ubrzanja s k^2).
function [t, Q, Qd, Qdd] = ptp_ograniceno(q0, qf, v_max, rob, dt)
[t, Q, Qd, Qdd] = trajektorija_zglobova(q0, qf, rob, dt);
v = 0;
for j = 1:numel(t)
    J = jakobijan(Q(j,:), rob);
    v = max(v, norm(J(1:3,:)*Qd(j,:)'));              % brzina prihvatnice
end
k = v / v_max;
if k > 1
    rob.Vmax = rob.Vmax / k;  rob.amax = rob.amax / k^2;
    [t, Q, Qd, Qdd] = trajektorija_zglobova(q0, qf, rob, dt);
end
end

% Vrhovi kocke sa središtem c, orijentacijom R i bridom a
function V = kocka_vrhovi(c, R, a)
V0 = a/2 * [-1 -1 -1; 1 -1 -1; 1 1 -1; -1 1 -1; -1 -1 1; 1 -1 1; 1 1 1; -1 1 1];
V  = (R*V0')' + c(:)';
end