%   Najkraće vrijeme gibanja zgloba, izrazi (3.2), (3.3), (3.7)
%   tf = trapez_vrijeme(dth, V, a)
%   dth - prijeđeni kut, V - najveća brzina, a - najveće ubrzanje

function tf = trapez_vrijeme(dth, V, a)
dth = abs(dth);
if dth >= V^2/a
    tf = dth/V + V/a;           % trapezni profil
else
    tf = 2*sqrt(dth/a);         % trokutni profil
end
end
