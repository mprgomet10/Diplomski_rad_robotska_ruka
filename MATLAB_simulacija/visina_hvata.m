%   Visina središta hvata za predmet koji stoji na podlozi
%   z = visina_hvata(h, rob)
%   h - visina predmeta [m]
%   Predmet se hvata po sredini visine; ako bi vrhovi prstiju tada udarili
%   u podlogu, hvata se više, tako da vrhovi ostanu z_min iznad podloge.
%   Ako ni to nije moguće (predmet prenizak), javlja se greška

function z = visina_hvata(h, rob)
z_najniza = rob.l_prst + rob.z_min;          % najniže dopušteno središte hvata
z = max(h/2, z_najniza);
if z > h
    error('Predmet visine %.0f mm prenizak je za prihvatnicu (najmanje %.0f mm).', ...
          h*1000, z_najniza*1000);
end
end
