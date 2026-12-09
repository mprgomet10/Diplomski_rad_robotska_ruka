%   Kut, brzina i ubrzanje zgloba, izrazi (3.4) i (3.5)
%   [th, dth, ddth] = trapez_profil(t, th0, thf, tf, a)
%   Za zadano zajedničko vrijeme tf i ubrzanje a brzina V računa se tako da
%   zglob stigne točno u trenutku tf (usklađivanje zglobova)

function [th, dth, ddth] = trapez_profil(t, th0, thf, tf, a)
D  = thf - th0;  sg = sign(D);  D = abs(D);
th = th0*ones(size(t)); dth = zeros(size(t)); ddth = zeros(size(t));
if D < 1e-9, return, end                 % zglob miruje (i zanemarivo mali pomaci)
V  = (a*tf - sqrt(max(a^2*tf^2 - 4*a*D, 0)))/2;   % brzina za zadani tf
tb = V/a;                                        % trajanje ubrzavanja
for k = 1:numel(t)
    tk = min(max(t(k), 0), tf);
    if tk <= tb                                  % ubrzavanje
        s = a/2*tk^2;          v = a*tk;        ac = a;
    elseif tk <= tf - tb                         % stalna brzina
        s = V*(tk - tb/2);     v = V;           ac = 0;
    else                                         % usporavanje
        s = D - a/2*(tf - tk)^2; v = a*(tf - tk); ac = -a;
    end
    if t(k) > tf, v = 0; ac = 0; end
    th(k) = th0 + sg*s;  dth(k) = sg*v;  ddth(k) = sg*ac;
end
end
