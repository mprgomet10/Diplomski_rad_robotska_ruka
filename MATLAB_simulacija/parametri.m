% Parametri robota za simulaciju (SI jedinice: m, kg, rad)
% Pokretanje prije ostalih skripti:  rob = parametri();

function rob = parametri()
d2r = pi/180; %pretvorba u radijane

% --- DH parametri (tablica 1) ---------------------------------------
%          a [m]     alpha [rad]   d [m]     pomak kuta [rad]
rob.DH = [ 0         -90*d2r       0.2885    0
           0.2800      0           0         -90*d2r
           0.0563    -90*d2r       0         0
           0           90*d2r      0.2608    0
           0         -90*d2r       0         0
           0           0           0.1915    0 ];

% --- Mase članaka [kg] (tablica 7) ------------------------------------------------
rob.m = [1.231 5.239 1.264 1.169 0.540 0.169]; 

% --- Težišta članaka u koordinatnom sustavu članka i [m] (tablica 8) -------------
rob.rc = [  0.0     86.4   -3.2
         -208.5    -0.1     0.6
          -43.0     3.6     7.6
           -2.2  -102.8     4.1
           -0.6     1.3    -3.4
           -9.6    -2.3  -105.7 ] / 1000;

% --- Tenzori tromosti oko težišta, u sustavu članka i [kg m^2] ------
% Tablica 8 
%          Ixx       Iyy       Izz       Ixy        Ixz        Iyz
Itab = [ 1.14e-2   9.19e-3   6.97e-3   0          0          2.40e-4
         1.63e-2   5.41e-2   4.48e-2   0         -6.87e-4    0
         2.82e-3   3.42e-3   3.05e-3  -8.27e-5    3.10e-4   -5.13e-5
         5.31e-3   1.72e-3   4.45e-3  -3.69e-5    8.70e-5   -8.49e-5
         5.26e-4   3.92e-4   3.20e-4   0          0          0
         2.03e-4   2.08e-4   1.00e-4   5.41e-6    1.01e-5    2.65e-6 ];

% Devijacijski momenti definirani su kao Ixy = integral(x*y dm) pa u
% tenzoru tromosti stoje s predznakom minus.
rob.I = zeros(3,3,6);
for i = 1:6
    Ixx = Itab(i,1); Iyy = Itab(i,2); Izz = Itab(i,3);
    Ixy = Itab(i,4); Ixz = Itab(i,5); Iyz = Itab(i,6);
    rob.I(:,:,i) = [ Ixx  -Ixy  -Ixz
                    -Ixy   Iyy  -Iyz
                    -Ixz  -Iyz   Izz ];
end

% --- Teret ---------------------------------------------------------------
rob.mt = 0.5;            % masa tereta [kg]
rob.g  = 9.81;           % ubrzanje sile teže [m/s^2]

% --- Granice zglobova [rad] (tablica 22) -------------------
rob.qmin = [-165  -90  -40 -165  -90 -180] * d2r;
rob.qmax = [ 165   90   90  165   90  180] * d2r;

% --- Najveće brzine i ubrzanja zglobova (poglavlja 3 i 6) ---------------
% 45 °/s:   radna brzina zglobova 2 i 3 iz provjere motora (tablica 13)
% 120 °/s^2: ubrzanje iz proračuna zgloba 1, ε1 = 60 °/s / 0,5 s = 2,09 rad/s^2
rob.Vmax = [45 45 45 45 45 45] * d2r;      % [rad/s] % najveca brzina u simulaciji
rob.amax = [120 120 120 120 120 120] * d2r; % [rad/s^2]

% --- Pogon zglobova (tablica 13) -----------------------------------------
% Za zglobove 4 i 6 karakteristika je za motor s reduktorom (izlaz
% reduktora) pa je i samo omjer remena, a eta (korisnost) je već uključen (eta = 1).
rob.i   = [23.3  19  22.5  4.5  16.5  1];   % prijenosni omjer (zglob 1: remen 56/36 x reduktor 15)
rob.eta = [0.75  0.75  0.75  1     0.75  1  ];   % stupanj djelovanja
rob.Mm  = [0.82  1.80  0.84  1.51  0.41  2.07];  % moment motora pri radnoj brzini [N·m]
rob.wr  = [60    45    45    90    90    120 ] * d2r;  % radna brzina zgloba [rad/s]

% --- Podloga (stol) ------------------------------------------------------
rob.z_min = 0.005;   % najmanja dopuštena visina točaka robota iznad podloge [m]
rob.l_prst = 0.0053; % vrhovi prstiju ispred središta hvata = pola silikonske gume [m]
end
