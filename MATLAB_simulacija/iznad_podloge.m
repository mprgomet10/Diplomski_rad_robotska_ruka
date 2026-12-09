% Provjerava je li robot u konfiguraciji q iznad podloge
%   ok = iznad_podloge(q, rob)
%   Provjeravaju se ishodišta o_1 ... o_6 i vrhovi prstiju prihvatnice.
%   q može biti i matrica (svaki redak jedna konfiguracija).

function ok = iznad_podloge(q, rob)
ok = true(size(q,1), 1);
for k = 1:size(q,1)
    [T06, T] = fk(q(k,:), rob);
    z_tocke = squeeze(T(3,4,2:7));                 % visine o_1 ... o_6
    vrh = T06(1:3,4) + rob.l_prst*T06(1:3,3);      % vrh prstiju (duž a = z6)
    ok(k) = all(z_tocke >= rob.z_min) && vrh(3) >= rob.z_min;
end
end
