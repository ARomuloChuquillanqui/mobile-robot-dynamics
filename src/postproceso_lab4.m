%% postproceso_lab4.m
% MT2001 - Lab 4, Parte 3: compara Simscape vs Lagrange vs forma clásica vs prototipo.
% Requisitos: haber corrido init_robot_diferencial.m (estructura P en el workspace).
%
% En el modelo Simscape, cada señal va a un bloque To Workspace
% (Save format: Timeseries) con estos nombres:
%   iR iL     corriente de motores [A]          (Current Sensor)
%   tauR tauL torque en la rueda [N m]          (Ideal Torque Sensor * eta)
%   wR wL     velocidad angular de rueda [rad/s] (Revolute Joint > Sensing > w)
%   px py     posición del punto medio del eje [m] (Transform Sensor, World)
%   vx vy     velocidad del chasis [m/s]          (Transform Sensor, World)
%   q         cuaternión [q0 q1 q2 q3]            (Transform Sensor > Quaternion)
%
% Datos experimentales (opcional): CSV con encabezado y columnas t[s], x[m], y[m]
% medidos en el punto medio del eje, origen en el punto de partida.

modelo          = 'robot_diferencial_simscape';     % nombre de tu .slx
correr_simscape = false;
archivo_exp     = sprintf('exp_tray%d.csv', P.trayectoria);

%% ===================== Simulaciones =====================
L = modelo_analitico(P, 'lagrange');
C = modelo_analitico(P, 'clasica');

S = [];
if correr_simscape
    out = sim(modelo, 'StopTime', num2str(P.t_fin));
    S = leer_simscape(out);
end

E = [];
if isfile(archivo_exp)
    M = readmatrix(archivo_exp);
    E.t = M(:,1) - M(1,1);  E.x = M(:,2);  E.y = M(:,3);
    E.x = smoothdata(E.x,'gaussian',7);  E.y = smoothdata(E.y,'gaussian',7);
    E.v = hypot(gradient(E.x,E.t), gradient(E.y,E.t));
end

%% ===================== Gráficas =====================
col = struct('S',[0 0.45 0.74], 'L',[0.85 0.33 0.10], 'C',[0.47 0.67 0.19], 'E',[0 0 0]);

figure('Name','Trayectoria XY','Color','w'); hold on; grid on; axis equal
plot(P.ruta_ideal(:,1), P.ruta_ideal(:,2), ':', 'Color',[.5 .5 .5], 'LineWidth',2, 'DisplayName','Ideal');
if ~isempty(S), plot(S.x, S.y, '-',  'Color',col.S, 'LineWidth',1.6, 'DisplayName','Simscape'); end
plot(L.x, L.y, '--', 'Color',col.L, 'LineWidth',1.4, 'DisplayName','Lagrange');
plot(C.x, C.y, '-.', 'Color',col.C, 'LineWidth',1.2, 'DisplayName','Clásica');
if ~isempty(E), plot(E.x, E.y, 'o', 'Color',col.E, 'MarkerSize',3, 'DisplayName','Prototipo'); end
xlabel('X [m]'); ylabel('Y [m]'); legend('Location','best');
title(sprintf('Trayectoria %d en el plano XY', P.trayectoria));
saveas(gcf, sprintf('tray%d_XY.png', P.trayectoria));

figure('Name','Variables','Color','w');
tl = tiledlayout(2,2,'TileSpacing','compact');
title(tl, sprintf('Trayectoria %d - variables del sistema', P.trayectoria));

nexttile; hold on; grid on
if ~isempty(S), plot(S.t,S.iR,'Color',col.S); plot(S.t,S.iL,'Color',col.S,'LineStyle','--'); end
plot(L.t,L.iR,'Color',col.L); plot(L.t,L.iL,'Color',col.L,'LineStyle','--');
yline(P.Imax_drv,'r:','1.2 A TB6612');
ylabel('i [A]'); xlabel('t [s]'); title('Corriente (— der, -- izq)');

nexttile; hold on; grid on
if ~isempty(S), plot(S.t,S.tauR,'Color',col.S); plot(S.t,S.tauL,'Color',col.S,'LineStyle','--'); end
plot(L.t,L.tauR,'Color',col.L); plot(L.t,L.tauL,'Color',col.L,'LineStyle','--');
ylabel('\tau [N m]'); xlabel('t [s]'); title('Torque en la rueda');

nexttile; hold on; grid on
if ~isempty(S), plot(S.t,S.wR,'Color',col.S); plot(S.t,S.wL,'Color',col.S,'LineStyle','--'); end
plot(L.t,L.wR,'Color',col.L); plot(L.t,L.wL,'Color',col.L,'LineStyle','--');
ylabel('\omega [rad/s]'); xlabel('t [s]'); title('Velocidad angular de ruedas');

nexttile; hold on; grid on
if ~isempty(S), plot(S.t,S.v,'Color',col.S,'DisplayName','Simscape'); end
plot(L.t,L.v,'Color',col.L,'DisplayName','Lagrange');
plot(C.t,C.v,'-.','Color',col.C,'DisplayName','Clásica');
if ~isempty(E), plot(E.t,E.v,'Color',col.E,'DisplayName','Prototipo'); end
yline(P.v_lim,'r--','1 m/s','HandleVisibility','off');
ylabel('v [m/s]'); xlabel('t [s]'); title('Velocidad lineal del chasis'); legend('Location','best');
saveas(gcf, sprintf('tray%d_variables.png', P.trayectoria));

%% ===================== Métricas y comparación =====================
mods = {};  nom = {};
if ~isempty(E), mods{end+1} = E; nom{end+1} = 'Prototipo'; end
if ~isempty(S), mods{end+1} = S; nom{end+1} = 'Simscape';  end
mods{end+1} = L;  nom{end+1} = 'Lagrange';
mods{end+1} = C;  nom{end+1} = 'Clasica';
ref = mods{1};                         % referencia: prototipo si existe; si no, Simscape
mref = metricas(ref);

n = numel(mods);
Tm = zeros(n,1); Sm = Tm; Vm = Tm; Vx = Tm; Ef = Tm; EfP = Tm; Emed = Tm; Emax = Tm;
dT = Tm; dV = Tm; dS = Tm;
for k = 1:n
    mk = metricas(mods{k});
    Tm(k) = mk.T;  Sm(k) = mk.s;  Vm(k) = mk.vmed;  Vx(k) = mk.vmax;
    Ef(k)  = norm(mk.pf - mref.pf);
    EfP(k) = 100*Ef(k)/mref.s;
    [Emed(k), Emax(k)] = error_espacial(mods{k}, ref);
    dT(k) = 100*(mk.T    - mref.T   )/mref.T;
    dV(k) = 100*(mk.vmed - mref.vmed)/mref.vmed;
    dS(k) = 100*(mk.s    - mref.s   )/mref.s;
end
Tab = table(Tm, dT, Sm, dS, Vm, dV, Vx, Ef*100, EfP, Emed*100, Emax*100, ...
    'RowNames', nom, 'VariableNames', {'t_mov_s','dt_pct','dist_m','ddist_pct', ...
    'vmed_mps','dvmed_pct','vmax_mps','e_final_cm','e_final_pct','e_medio_cm','e_max_cm'});
fprintf('\nReferencia de comparación: %s\n', nom{1});
disp(Tab)
writetable(Tab, sprintf('comparacion_tray%d.csv', P.trayectoria), 'WriteRowNames', true);

if ~isempty(S)
    fprintf('Velocidad máx. del chasis (Simscape): %.3f m/s -> %s\n', max(S.v), ...
        string(ifelse(max(S.v) < P.v_lim, 'CUMPLE (< 1 m/s)', 'NO CUMPLE')));
    fprintf('Corriente máx. (Simscape): %.3f A\n', max(abs([S.iR; S.iL])));
    % Diferencia Simscape vs Lagrange en velocidades de rueda (RMS)
    wRL = interp1(L.t, L.wR, S.t, 'linear', 'extrap');
    fprintf('RMS(wR_Simscape - wR_Lagrange) = %.3f rad/s\n', sqrt(mean((S.wR - wRL).^2)));
end

%% ===================== Funciones locales =====================
function S = leer_simscape(out)
[t, S.iR] = getsig(out,'iR');
S.t = t;
nombres = {'iL','tauR','tauL','wR','wL','px','py','vx','vy','q'};
for k = 1:numel(nombres)
    [tk, yk] = getsig(out, nombres{k});
    if numel(tk) ~= numel(t) || any(tk ~= t)
        yk = interp1(tk, yk, t, 'linear', 'extrap');
    end
    S.(nombres{k}) = yk;
end
S.x = S.px;  S.y = S.py;
S.v = hypot(S.vx, S.vy);
q = S.q;                                   % [q0 q1 q2 q3], escalar primero
S.psi = unwrap(atan2(2*(q(:,1).*q(:,4) + q(:,2).*q(:,3)), 1 - 2*(q(:,3).^2 + q(:,4).^2)));
end

function [t, y] = getsig(out, nombre)
d = out.get(nombre);
if isa(d,'timeseries')
    t = d.Time;  y = squeeze(d.Data);
elseif isstruct(d)
    t = d.time;  y = squeeze(d.signals.values);
else
    error('Señal %s no encontrada o en formato no soportado.', nombre);
end
if size(y,1) ~= numel(t), y = y.'; end
end

function m = metricas(D)
v = hypot(gradient(D.x, D.t), gradient(D.y, D.t));
mov = v > 0.05;
i1 = find(mov,1,'first');  i2 = find(mov,1,'last');
m.T    = D.t(i2) - D.t(i1);
m.s    = sum(hypot(diff(D.x), diff(D.y)));
m.vmed = m.s/m.T;
m.vmax = max(v);
m.pf   = [D.x(end), D.y(end)];
end

function [emed, emax] = error_espacial(A, B)
% Distancia de cada punto de A a la curva B (independiente del tiempo).
pa = remuestrear(A, 600);  pb = remuestrear(B, 2000);
dmin = zeros(size(pa,1),1);
for k = 1:size(pa,1)
    dmin(k) = min(hypot(pb(:,1)-pa(k,1), pb(:,2)-pa(k,2)));
end
emed = mean(dmin);  emax = max(dmin);
end

function p = remuestrear(D, n)
s = [0; cumsum(hypot(diff(D.x), diff(D.y)))];
[s, iu] = unique(s);
p = [interp1(s, D.x(iu), linspace(0,s(end),n)'), interp1(s, D.y(iu), linspace(0,s(end),n)')];
end

function r = ifelse(c, a, b)
if c, r = a; else, r = b; end
end
