%   Analitička inverzna kinematika (kinematičko razdvajanje, pogl. 2)
%   Q = ik(T, rob)
%   T - zadana homogena matrica izvršnog člana (H), 4x4, položaj u m
%   Q - sva rješenja, po jedno u retku (najviše 8), kutovi u rad
%       redoslijed: rame (naprijed/natrag) x lakat (gore/dolje) x zapešće (+/-)
%   Ako je točka izvan dosega, Q je prazna matrica.

function Q = ik(T, rob)
a2 = rob.DH(2,1); a3 = rob.DH(3,1);
d1 = rob.DH(1,3); d4 = rob.DH(4,3); d6 = rob.DH(6,3);
R  = T(1:3,1:3);  d = T(1:3,4);

% Središte sfernog zgloba W, izraz (2.14)
dc = d - d6*R(:,3);
xc = dc(1); yc = dc(2); zc = dc(3);

% Konstante L i beta, izraz (2.19)
L    = sqrt(a3^2 + d4^2);
beta = atan2(d4, a3);

Q = [];
for rame = [1 -1]                         % (2.16) i (2.17)
    t1 = atan2(yc, xc) + (rame < 0)*pi;
    r  = rame*sqrt(xc^2 + yc^2);          % (2.18), za rame unatrag r < 0
    s  = zc - d1;
    D  = (r^2 + s^2 - a2^2 - L^2) / (2*a2*L);   % (2.20)
    if abs(D) > 1, continue, end          % izvan dosega
    for lakat = [1 -1]                    % +: lakat gore, -: lakat dolje
        g  = atan2(lakat*sqrt(1 - D^2), D);     % g = theta3 + beta
        t3 = g - beta;                           % (2.21)
        t2 = atan2(r, s) - atan2(L*sin(g), a2 + L*cos(g));   % (2.25)

        % Orijentacija: M = (R_3^0)' R, izrazi (2.28) i (2.32)
        [~, Tq] = fk([t1 t2 t3 0 0 0], rob);
        M = Tq(1:3,1:3,4)' * R;
        for zap = [1 -1]                  % predznak sin(theta5), (2.34)
            t5 = atan2(zap*sqrt(1 - min(M(3,3)^2,1)), M(3,3));
            if abs(sin(t5)) < 1e-9        % singularitet zapešća, theta4 = 0
                t4 = 0;
                if M(3,3) > 0             % theta5 = 0: ovisi o theta4 + theta6
                    t6 = atan2(M(2,1),  M(1,1));
                else                      % theta5 = pi: ovisi o theta6 - theta4
                    t6 = atan2(M(2,1), -M(1,1));
                end
            else
                t4 = atan2(-zap*M(2,3), -zap*M(1,3));
                t6 = atan2(-zap*M(3,2),  zap*M(3,1));
            end
            Q = [Q; omotaj([t1 t2 t3 t4 t5 t6])]; %#ok<AGROW>
        end
    end
end
end

function q = omotaj(q)                    % kutovi u raspon [-pi, pi]
q = atan2(sin(q), cos(q));
q(abs(q) < 1e-12) = 0;                    % ostaci zaokruživanja (-0) -> 0
end