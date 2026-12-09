% Provjera direktne kinematike u početnom položaju

clear
clc
close all

% Podaci o robotu
rob = parametri();

% Početni položaj: svi kutovi jednaki nuli
q0 = zeros(1,6);

% Direktna kinematika
[T06, T] = fk(q0, rob);

% Ispis matrice T_6^0 (položaj pretvoren u mm)
T06mm = T06;
T06mm(1:3,4) = T06(1:3,4) * 1000;

disp('T_6^0 u početnom položaju (položaj u mm):')
disp(round(T06mm*100) / 100)

% Očekivani položaj iz DH parametara: x = d4 + d6, z = d1 + a2 + a3
d1 = rob.DH(1,3);
a2 = rob.DH(2,1);
a3 = rob.DH(3,1);
d4 = rob.DH(4,3);
d6 = rob.DH(6,3);

x_ocek = (d4 + d6) * 1000; %pretvaranje u mm
z_ocek = (d1 + a2 + a3) * 1000;

fprintf('Očekivani položaj: x = %.1f mm, z = %.1f mm\n', x_ocek, z_ocek)

% Crtež robota
figure
prikaz_robota(q0, rob)
title('Početni položaj (\theta = 0)')