% Usporedba vlastite direktne kinematike s Robotics System Toolboxom

clear
clc
close all

% Podaci o robotu i model u toolboxu
rob   = parametri();
robot = robot_rbt(rob);

% 1) Početni položaj
q0 = zeros(1,6);

T_vlastito = fk(q0, rob);
T_toolbox  = getTransform(robot, q_toolbox(q0, rob), 'clanak6');

razlika_0 = max(abs(T_vlastito(:) - T_toolbox(:)));
fprintf('Razlika u početnom položaju: %.2e\n', razlika_0)

% 2) 1000 slučajnih položaja unutar granica zglobova
N    = 1000;
maks = 0;

for k = 1:N
    % slučajni kutovi između qmin i qmax
    q = rob.qmin + rand(1,6) .* (rob.qmax - rob.qmin);

    T1 = fk(q, rob);
    T2 = getTransform(robot, q_toolbox(q, rob), 'clanak6');

    razlika = max(abs(T1(:) - T2(:)));
    maks    = max(maks, razlika);
end

fprintf('Najveća razlika za %d slučajnih položaja: %.2e\n', N, maks)

% 3) Prikaz modela iz toolboxa
figure
show(robot, q_toolbox(q0, rob), 'Frames', 'on');
title('Model robota u Robotics System Toolboxu, \theta = 0')
axis([-0.15 0.6 -0.3 0.3 0 0.75])