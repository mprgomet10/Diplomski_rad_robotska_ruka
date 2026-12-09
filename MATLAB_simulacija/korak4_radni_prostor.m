%   Radni prostor robota (Monte Carlo)
%   Slučajno se odabiru kutovi unutar granica zglobova (tablica 22)
%   i računa položaj središta hvata d_6^0 i središta sfernog zgloba W.

clear; clc; close all
rob = parametri();
N = 100000;                                   % broj slučajnih položaja

P = zeros(N,3);   W = zeros(N,3);   ok = true(N,1);
for k = 1:N
    q = rob.qmin + rand(1,6).*(rob.qmax - rob.qmin);
    [T06, T] = fk(q, rob);
    P(k,:) = T06(1:3,4)';                     % središte hvata
    W(k,:) = T(1:3,4,5)';                     % središte sfernog zgloba
    ok(k)  = iznad_podloge(q, rob);           % ne udara u podlogu
end
P = P*1000;  W = W*1000;                      % u mm

% Osnovni podaci o radnom prostoru
rP = hypot(P(:,1), P(:,2));
fprintf('Najveći doseg središta hvata od osi z0:  %.0f mm\n', max(rP))
fprintf('Najveća visina središta hvata:            %.0f mm\n', max(P(:,3)))
fprintf('Najniža točka središta hvata:             %.0f mm\n', min(P(:,3)))
fprintf('Udio točaka ispod ravnine baze (z < 0):    %.1f %%\n', 100*mean(P(:,3) < 0))
fprintf('Udio konfiguracija koje udaraju u podlogu: %.1f %%\n', 100*mean(~ok))
P = P(ok,:);  W = W(ok,:);                    % dalje samo dopuštene točke

% 1) 3D prikaz
figure
scatter3(P(:,1), P(:,2), P(:,3), 1, P(:,3), '.'); axis equal; grid on
xlabel('x_0 [mm]'); ylabel('y_0 [mm]'); zlabel('z_0 [mm]');
title('Dohvatljivi radni prostor (središte hvata)'); colormap(parula); view(135, 25)

% 2) Presjek u ravnini ruke (theta1 = 0) i pogled odozgo
q1 = rob.qmin + rand(N,6).*(rob.qmax - rob.qmin);  q1(:,1) = 0;
Ps = zeros(N,3);  Ws = zeros(N,3);  oks = true(N,1);
for k = 1:N
    [T06, T] = fk(q1(k,:), rob);
    Ps(k,:) = T06(1:3,4)'*1000;  Ws(k,:) = T(1:3,4,5)'*1000;
    oks(k)  = iznad_podloge(q1(k,:), rob);
end
Ps = Ps(oks,:);  Ws = Ws(oks,:);
figure
subplot(1,2,1)
plot(Ps(:,1), Ps(:,3), '.', 'Color', [0.6 0.75 0.95], 'MarkerSize', 1); hold on
plot(Ws(:,1), Ws(:,3), '.', 'Color', [0.1 0.3 0.7], 'MarkerSize', 1);
yline(0, 'k-', 'ravnina baze'); axis equal; grid on
xlabel('x_0 [mm]'); ylabel('z_0 [mm]');
title('Presjek u ravnini ruke (\theta_1 = 0)')
h1 = plot(nan, nan, 's', 'MarkerFaceColor', [0.6 0.75 0.95], ...
          'MarkerEdgeColor', 'none', 'MarkerSize', 12);
h2 = plot(nan, nan, 's', 'MarkerFaceColor', [0.1 0.3 0.7], ...
          'MarkerEdgeColor', 'none', 'MarkerSize', 12);
legend([h1 h2], 'središte hvata', 'središte sfernog zgloba W', 'Location', 'southoutside')
subplot(1,2,2)
plot(P(:,1), P(:,2), '.', 'Color', [0.6 0.75 0.95], 'MarkerSize', 1); axis equal; grid on
xlabel('x_0 [mm]'); ylabel('y_0 [mm]'); title('Pogled odozgo')
