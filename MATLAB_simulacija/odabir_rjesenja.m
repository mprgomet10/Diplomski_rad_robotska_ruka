% Odabire rješenje IK unutar granica, najbliže zadanom
%   q = odabir_rjesenja(Q, q_trenutno, rob)
%   Odbacuju se rješenja izvan granica zglobova i ona u kojima bi robot
%   udario u podlogu. Vraća prazno ako nijedno rješenje ne zadovoljava

function q = odabir_rjesenja(Q, q_trenutno, rob)
q = [];
if isempty(Q), return, end
unutar = all(Q >= rob.qmin & Q <= rob.qmax, 2) & iznad_podloge(Q, rob);
Q = Q(unutar, :);
if isempty(Q), return, end
[~, k] = min(sum((Q - q_trenutno).^2, 2));
q = Q(k, :);
end
