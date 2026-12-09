% Jacobijeva matrica i singulariteti

clear; clc; close all
rob = parametri();
d2r = pi/180;
a2 = rob.DH(2,1); a3 = rob.DH(3,1); d4 = rob.DH(4,3);
L = sqrt(a3^2 + d4^2);  beta = atan2(d4, a3);

% 1) Provjera determinante: numerički det(J) prema izrazu iz rada
%    det J = det J11 * det J22 = a2*L*r*sin(theta3+beta) *
%    (-sin(theta5))(2.49)(2.50)(2.54)
maks = 0;
for k = 1:1000
    q = rob.qmin + rand(1,6).*(rob.qmax - rob.qmin);
    [~, T] = fk(q, rob);
    W = T(1:3,4,5);                          % središte sfernog zgloba (o_4)
    % r je vodoravna udaljenost W od osi z0 mjerena u smjeru ruke (kut theta1),
    % pa je negativna kad je W iza osi baze
    r = [cos(q(1)) sin(q(1))] * W(1:2);
    det_izraz = a2*L*r*sin(q(3)+beta) * (-sin(q(5)));
    maks = max(maks, abs(det(jakobijan(q, rob)) - det_izraz));
end
fprintf('Najveća razlika det(J) i izraza iz rada: %.2e\n', maks)

% 2) Usporedba s toolboxom (geometricJacobian vraća [omega; v])
robot = robot_rbt(rob);
maks = 0;
for k = 1:200
    q  = rob.qmin + rand(1,6).*(rob.qmax - rob.qmin);
    Jt = geometricJacobian(robot, q_toolbox(q, rob), 'clanak6');
    Jt = [Jt(4:6,:); Jt(1:3,:)];             % preslaži u [v; omega]
    maks = max(maks, max(abs(jakobijan(q, rob) - Jt), [], 'all'));
end
fprintf('Najveća razlika prema toolboxu: %.2e\n', maks)

% 3) Determinanta u ovisnosti o theta3 i theta5 (ostali kutovi = 0)
t3 = linspace(-180, 180, 361);  t5 = linspace(-180, 180, 361);
det3 = arrayfun(@(x) det(jakobijan([0 0 x 0 30 0]*d2r, rob)), t3);
det5 = arrayfun(@(x) det(jakobijan([0 0 0 0 x 0]*d2r, rob)), t5);

figure
subplot(2,1,1); plot(t3, det3, 'LineWidth', 1.5); grid on; hold on
xline(-beta/d2r, 'r--', '\theta_3 = -\beta');
xline(180 - beta/d2r, 'r--', '\theta_3 = 180° - \beta');
xregion(rob.qmin(3)/d2r, rob.qmax(3)/d2r, 'FaceColor', [0.2 0.7 0.2]);
xlabel('\theta_3 [°]'); ylabel('det J'); title('Singularitet lakta (\theta_5 = 30°)')
subplot(2,1,2); plot(t5, det5, 'LineWidth', 1.5); grid on; hold on
xline(0, 'r--', '\theta_5 = 0');
xregion(rob.qmin(5)/d2r, rob.qmax(5)/d2r, 'FaceColor', [0.2 0.7 0.2]);
xlabel('\theta_5 [°]'); ylabel('det J'); title('Singularitet zapešća (\theta_3 = 0)')
% zeleno područje = radno područje zgloba
