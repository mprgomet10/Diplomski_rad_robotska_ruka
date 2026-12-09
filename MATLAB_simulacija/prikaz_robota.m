%   Crta robot kao niz članaka i koordinatne sustave
%   prikaz_robota(q, rob)
%   Osi: x crvena, y zelena, z plava; brojevi označavaju koordinatne sustave

function prikaz_robota(q, rob)
[~, T] = fk(q, rob);
P = squeeze(T(1:3,4,:));                       % ishodišta o_0 ... o_6

% Članci i zglobovi
plot3(P(1,:), P(2,:), P(3,:), '-', 'LineWidth', 5, 'Color', [0.45 0.45 0.45]);
hold on
plot3(P(1,:), P(2,:), P(3,:), 'o', 'MarkerSize', 8, ...
      'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k');

% Koordinatni sustavi
L = 0.06;                                      % duljina osi na crtežu [m]
boje = {[0.85 0.1 0.1], [0.1 0.6 0.1], [0.1 0.3 0.85]};
for i = 1:7
    o = T(1:3,4,i);
    for k = 1:3
        e = T(1:3,k,i) * L;
        quiver3(o(1), o(2), o(3), e(1), e(2), e(3), 0, ...
                'Color', boje{k}, 'LineWidth', 1.8, 'MaxHeadSize', 0.6);
    end
    % oznaka sustava; sustavi s istim ishodištem (4 i 5) dobiju zajedničku oznaku
    if i > 1 && norm(o - T(1:3,4,i-1)) < 1e-9
        set(h_txt, 'String', sprintf('%s, %d', get(h_txt, 'String'), i-1));
    else
        h_txt = text(o(1), o(2) - 0.03, o(3) + 0.02, sprintf('%d', i-1), ...
                     'FontSize', 11, 'FontWeight', 'bold');
    end
end

% Izgled
axis equal; grid on; box on
xlim([-0.15 0.60]); ylim([-0.30 0.30]); zlim([0 0.75])
xlabel('x_0 [m]'); ylabel('y_0 [m]'); zlabel('z_0 [m]')
view(120, 18)
set(gcf, 'Color', 'w', 'Position', [100 100 720 680])
hold off
end
