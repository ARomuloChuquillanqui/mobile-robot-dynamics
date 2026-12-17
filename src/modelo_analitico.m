function R = modelo_analitico(P, metodo)
% MODELO_ANALITICO  Robot diferencial + 2 motores DC (TT 1:48) en lazo abierto.
%   R = modelo_analitico(P, 'lagrange')  ->  Mbar*dw + Vbar*w = tau - tau_rr
%   R = modelo_analitico(P, 'clasica')   ->  Newton-Euler con fuerzas de tracción
% Estados: s = [x; y; psi; wR; wL; iR; iL]   (x,y del punto medio del eje)
% Usa el mismo perfil de duty por fases que el modelo Simscape (P.t_tab, P.dR_tab, P.dL_tab).

tb   = [P.t_tab, P.t_fin];
s0   = [0; 0; deg2rad(P.psi0); 0; 0; 0; 0];
opts = odeset('RelTol',1e-7,'AbsTol',1e-9,'MaxStep',1e-3);
T = [];  S = [];

for k = 1:numel(tb)-1
    if tb(k+1) <= tb(k), continue; end
    u     = P.Vs*[P.dR_tab(k); P.dL_tab(k)];          % tensión aplicada [VR; VL]
    tspan = unique([tb(k):P.dt_out:tb(k+1), tb(k+1)]);
    if numel(tspan) < 3, tspan = linspace(tb(k), tb(k+1), 3); end
    [t, s] = ode15s(@(t,s) dinamica(s, u, P, metodo), tspan, s0, opts);
    if ~isempty(T), t = t(2:end); s = s(2:end,:); end % evita duplicar el punto de unión
    T = [T; t];  S = [S; s];                           %#ok<AGROW>
    s0 = S(end,:).';
end

% ---------------- Variables de salida ----------------
R.metodo = metodo;
R.t   = T;
R.x   = S(:,1);  R.y = S(:,2);  R.psi = S(:,3);
R.wR  = S(:,4);  R.wL = S(:,5);
R.iR  = S(:,6);  R.iL = S(:,7);
R.v    = P.r*(R.wR + R.wL)/2;
R.psid = P.r*(R.wR - R.wL)/P.b;
R.tauR = P.eta*P.N*(P.Kt_vec(1)*R.iR - P.bm*P.N*R.wR);
R.tauL = P.eta*P.N*(P.Kt_vec(2)*R.iL - P.bm*P.N*R.wL);
idx    = discretize(R.t, tb);  idx(isnan(idx)) = numel(tb)-1;
R.VR   = P.Vs*P.dR_tab(idx).';
R.VL   = P.Vs*P.dL_tab(idx).';

% Fuerzas de tracción (solo la forma clásica las da explícitamente)
if strcmp(metodo,'clasica')
    R.FR = zeros(size(T));  R.FL = R.FR;
    for n = 1:numel(T)
        [~, F] = newton_euler([R.tauR(n); R.tauL(n)], R.v(n), R.psid(n), P);
        R.FR(n) = F(1);  R.FL(n) = F(2);
    end
end
end

%% ======================================================================
function ds = dinamica(s, u, P, metodo)
psi = s(3);  w = s(4:5);  i = s(6:7);
v    = P.r*(w(1) + w(2))/2;
psid = P.r*(w(1) - w(2))/P.b;
tau  = P.eta*P.N*(P.Kt_vec.*i - P.bm*P.N*w);          % par en cada rueda [R; L]

switch metodo
    case 'lagrange'
        Frr = P.Crr*P.m*P.g*tanh(v/1e-3);
        Ms  = P.Ms*tanh(psid/1e-2);
        Q   = tau - (Frr*P.r/2)*[1;1] - (Ms*P.r/P.b)*[1;-1] ...
                  - P.c*psid*[w(2); -w(1)];             % Vbar(psid)*w
        wd  = P.Mbar\Q;
    case 'clasica'
        wd  = newton_euler(tau, v, psid, P);
    otherwise
        error('metodo debe ser ''lagrange'' o ''clasica''');
end

di = (u - (P.Ra + P.Rdrv)*i - P.Ke_vec.*P.N.*w)/P.La;   % circuito de armadura
ds = [v*cos(psi); v*sin(psi); psid; wd; di];
end

%% ======================================================================
function [wd, F] = newton_euler(tau, v, psid, P)
% Incógnitas z = [dwR; dwL; FR; FL]  (FR, FL: fuerza de tracción del piso)
%  rueda R :  Iw*dwR + r*FR = tauR
%  rueda L :  Iw*dwL + r*FL = tauL
%  chasis x:  m*(dv - d*psid^2) = FR + FL - Frr
%  guiñada :  I*ddpsi + m*d*v*psid = (FR - FL)*b/2 - Ms
Frr = P.Crr*P.m*P.g*tanh(v/1e-3);
Ms  = P.Ms*tanh(psid/1e-2);
r = P.r;  b = P.b;  m = P.m;  I = P.I;
A = [ P.Iw      0         r     0 ;
      0         P.Iw      0     r ;
      m*r/2     m*r/2    -1    -1 ;
      I*r/b    -I*r/b    -b/2   b/2 ];
rhs = [ tau(1); tau(2); m*P.d*psid^2 - Frr; -m*P.d*v*psid - Ms ];
z  = A\rhs;
wd = z(1:2);
F  = z(3:4);
end
