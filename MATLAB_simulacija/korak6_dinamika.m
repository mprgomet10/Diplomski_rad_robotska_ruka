% Dinamika: momenti i snage u zglobovima tijekom gibanja

clear; clc; close all
rob = parametri();  d2r = pi/180;  dt = 0.01;

% --- 1) Provjera gravitacijskog člana sa statičkim proračunom (tablica 12)
[~, ~, g1] = dinamika([0 90 -90 0 0 0]*d2r, zeros(1,6), rob);
[~, ~, g2] = dinamika(zeros(1,6),           zeros(1,6), rob);
fprintf('Ispružena ruka, |tau_2| = %.2f N·m   (tablica 12: 19,74)\n', abs(g1(2)))
fprintf('Početni položaj, |tau_3| = %.2f N·m  (tablica 12: 6,06)\n',  abs(g2(3)))
fprintf('Početni položaj, |tau_5| = %.2f N·m  (tablica 12: 1,06)\n',  abs(g2(5)))

% --- 2) Usporedba s Robotics System Toolboxom -------------------------------
robot = robot_rbt(rob);
razD = 0; razT = 0;
for k = 1:100
    q   = rob.qmin + rand(1,6).*(rob.qmax - rob.qmin);
    dq  = (rand(1,6) - 0.5) * 90*d2r;
    ddq = (rand(1,6) - 0.5) * 240*d2r;
    [D, Cdq, g] = dinamika(q, dq, rob);
    tau = D*ddq' + Cdq + g;                                   % izraz (4.7)
    qt  = q_toolbox(q, rob);
    razD = max(razD, max(abs(D - massMatrix(robot, qt)), [], 'all'));
    razT = max(razT, max(abs(tau' - inverseDynamics(robot, qt, dq, ddq))));
end
fprintf('Najveća razlika matrice D prema toolboxu:   %.2e kg·m^2\n', razD)
fprintf('Najveća razlika momenata prema toolboxu:    %.2e N·m\n', razT)

% --- 3) Momenti i snage tijekom gibanja iz koraka 5 -------------------------
q0 = zeros(1,6);
R_dolje = [1 0 0; 0 -1 0; 0 0 -1];  d_iznad = [0.35; 0.10; 0.15];
q1 = odabir_rjesenja(ik([R_dolje d_iznad; 0 0 0 1], rob), q0, rob);
[t, Q, Qd, Qdd] = trajektorija_zglobova(q0, q1, rob, dt);

n = numel(t);  TAU = zeros(n,6);  TAUg = zeros(n,6);
for k = 1:n
    [D, Cdq, g] = dinamika(Q(k,:), Qd(k,:), rob);
    TAU(k,:)  = (D*Qdd(k,:)' + Cdq + g)';     % ukupni moment
    TAUg(k,:) = g';                            % samo gravitacija
end
P = TAU .* Qd;                                 % snaga u zglobu [W]

fprintf('\nZglob   max|tau| [N·m]   od toga gravitacija   max|P| [W]\n')
for i = 1:6
    fprintf('  %d        %6.2f             %6.2f            %6.2f\n', ...
        i, max(abs(TAU(:,i))), max(abs(TAUg(:,i))), max(abs(P(:,i))))
end

figure('Name', 'Dinamika')
tiledlayout(2,1);
nexttile; plot(t, TAU, 'LineWidth', 1.3); grid on; ylabel('\tau [N·m]')
title('Momenti u zglobovima (od točke do točke, teret 0,5 kg)')
nexttile; plot(t, P, 'LineWidth', 1.3); grid on; ylabel('P [W]'); xlabel('t [s]')
title('Snage u zglobovima (od točke do točke, teret 0,5 kg)')
lg = legend('zglob 1','zglob 2','zglob 3','zglob 4','zglob 5','zglob 6');
lg.Layout.Tile = 'east';
