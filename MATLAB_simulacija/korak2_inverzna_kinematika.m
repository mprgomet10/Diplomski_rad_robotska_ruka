% Provjera inverzne kinematike

clear; clc; close all
rob = parametri();
d2r = pi/180;

% 1) Primjer: zadani položaj, prihvatnica okrenuta prema dolje
d = [0.35; 0.10; 0.15];                       % [m]
R = [1 0 0; 0 -1 0; 0 0 -1];                  % z6 prema dolje (a = -z0)
H = [R d; 0 0 0 1];

Q = ik(H, rob);
fprintf('Broj rješenja: %d\n', size(Q,1))
disp('Rješenja [°] (po retcima):'); disp(round(Q/d2r*10)/10) %pretvaranje u stupnjeve i zaokruzivanje na jednu decimalu

q = odabir_rjesenja(Q, zeros(1,6), rob);
if isempty(q)
    disp('Nijedno rješenje nije unutar granica zglobova.')
else
    disp('Odabrano rješenje [°]:'); disp(round(q/d2r,10)/10)
    T = fk(q, rob);
    fprintf('Greška položaja: %.2e m\n', norm(T(1:3,4) - d))
end
q_primjer = q;

% 2) Provjera povratom: slučajni q -> fk -> ik -> fk
maks = 0; nadeno = 0; N = 2000;
for k = 1:N
    q  = rob.qmin + rand(1,6).*(rob.qmax - rob.qmin);
    T  = fk(q, rob);
    Qk = ik(T, rob);
    for j = 1:size(Qk,1)
        T2 = fk(Qk(j,:), rob);
        maks = max(maks, max(abs(T2(:) - T(:))));
    end
    % je li izvorni q među rješenjima?
    if any(all(abs(atan2(sin(Qk - q), cos(Qk - q))) < 1e-6, 2)), nadeno = nadeno + 1; end
end
fprintf('Najveća greška fk(ik(T)) za %d položaja: %.2e\n', N, maks)
fprintf('Izvorni kutovi pronađeni među rješenjima: %d od %d\n', nadeno, N)

% 3) Prikaz odabranog rješenja u toolboxu
if ~isempty(q_primjer)
    robot = robot_rbt(rob);
    figure; show(robot, q_toolbox(q_primjer, rob), 'Frames', 'on'); hold on
    axis([-0.15 0.6 -0.3 0.3 0 0.75])
    plot3(d(1), d(2), d(3), 'r*', 'MarkerSize', 16, 'LineWidth',2)
    title('Rješenje inverzne kinematike za zadani položaj')
end
