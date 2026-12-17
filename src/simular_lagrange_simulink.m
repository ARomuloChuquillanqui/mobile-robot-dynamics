%% simular_lagrange_simulink.m
% MT2001 - Lab 4.3: simula robot_diferencial_lagrange.slx para las trayectorias
% 1 y 2, valida contra modelo_analitico.m y genera:
%   lag_trayN_carcasa.png    trayectoria XY con la carcasa esquematizada
%   lag_trayN_variables.png  corriente, torque, velocidades de rueda y del chasis
%   rangos_lagrange_trayN.csv  mínimos y máximos (requisito 3)

mdl = 'robot_diferencial_lagrange';
if ~isfile([mdl '.slx']), crear_modelo_lagrange; end
load_system(mdl);

for ntr = 1:2
    TRAY_SEL = ntr;  init_robot_diferencial;  PL = parametros_lagrange(P);
    out = sim(mdl, 'StopTime', num2str(P.t_fin));
    G   = leer_salidas(out);

    % ---------- Validación: Simulink vs script (mismas ecuaciones) ----------
    A = modelo_analitico(P, 'lagrange');
    rms_w = sqrt(mean((G.wR - interp1(A.t, A.wR, G.t, 'linear','extrap')).^2));
    e_fin = hypot(G.x(end) - A.x(end), G.y(end) - A.y(end));
    fprintf('\nTray %d | RMS(wR Simulink - script) = %.4f rad/s | error final = %.2f mm\n', ...
            ntr, rms_w, 1e3*e_fin);

    % ---------- Rangos (requisito 3) ----------
    nomv = {'iR [A]','iL [A]','tauR [N m]','tauL [N m]','wR [rad/s]','wL [rad/s]', ...
           'v [m/s]','psid [rad/s]'};
    dat = {G.iR, G.iL, G.tauR, G.tauL, G.wR, G.wL, G.v, G.psid};
    Minimo = cellfun(@min, dat).';  Maximo = cellfun(@max, dat).';
    Tr = table(Minimo, Maximo, 'RowNames', nomv);
    disp(Tr)
    fprintf('v max = %.3f m/s -> %s\n', max(G.v), ...
            string(ifelse(max(G.v) < P.v_lim, 'CUMPLE (< 1 m/s)', 'NO CUMPLE')));
    if any(G.stop), fprintf('El supervisor de 1 m/s se activó.\n'); end
    writetable(Tr, sprintf('rangos_lagrange_tray%d.csv', ntr), 'WriteRowNames', true);

    % ---------- Trayectoria con carcasa (requisito 2) ----------
    figura_carcasa(G.t, G.x, G.y, G.psi, P, ...
        sprintf('Trayectoria %d - Lagrange en Simulink', ntr), ...
        sprintf('lag_tray%d_carcasa.png', ntr));

    % ---------- Variables ----------
    f = figure('Color','w');
    tl = tiledlayout(f, 2, 2, 'TileSpacing','compact');
    title(tl, sprintf('Trayectoria %d - Lagrange en Simulink (— der, -- izq; gris: script)', ntr));
    graf(G.t, G.iR, G.iL, A.t, A.iR, A.iL, 'i [A]', 'Corriente');
    yline(P.Imax_drv, 'r:', '1.2 A TB6612');
    graf(G.t, G.tauR, G.tauL, A.t, A.tauR, A.tauL, '\tau [N m]', 'Torque en la rueda');
    graf(G.t, G.wR, G.wL, A.t, A.wR, A.wL, '\omega [rad/s]', 'Velocidad angular de ruedas');
    nexttile; hold on; grid on
    plot(A.t, A.v, 'Color',[.6 .6 .6], 'LineWidth',2);
    plot(G.t, G.v, 'Color',[0.85 0.33 0.10]);
    yline(P.v_lim, 'r--', '1 m/s');
    ylabel('v [m/s]'); xlabel('t [s]'); title('Velocidad lineal del chasis');
    exportgraphics(f, sprintf('lag_tray%d_variables.png', ntr), 'Resolution', 200);
end

%% ===================== Funciones locales =====================
function G = leer_salidas(out)
[G.t, G.x] = sig(out, 'x');
nom = {'y','psi','v','psid','stop'};
for k = 1:numel(nom), G.(nom{k}) = al_t(out, nom{k}, G.t); end
w = al_t(out,'w',G.t);    G.wR = w(:,1);    G.wL = w(:,2);
i = al_t(out,'i_m',G.t);  G.iR = i(:,1);    G.iL = i(:,2);
T = al_t(out,'tau',G.t);  G.tauR = T(:,1);  G.tauL = T(:,2);
end

function y = al_t(out, nombre, t)
[tk, y] = sig(out, nombre);
y = double(y);
if numel(tk) ~= numel(t) || any(tk ~= t), y = interp1(tk, y, t, 'previous', 'extrap'); end
end

function [t, y] = sig(out, nombre)
d = out.get(nombre);
t = d.Time;  y = squeeze(d.Data);
if size(y,1) ~= numel(t), y = y.'; end
end

function graf(t, a, b, ta, aa, ba, yl, tit)
nexttile; hold on; grid on
plot(ta, aa, 'Color',[.6 .6 .6], 'LineWidth',2);
plot(ta, ba, '--', 'Color',[.6 .6 .6], 'LineWidth',2);
plot(t, a, 'Color',[0 0.45 0.74]);
plot(t, b, '--', 'Color',[0.85 0.33 0.10]);
ylabel(yl); xlabel('t [s]'); title(tit);
end

function r = ifelse(c, a, b)
if c, r = a; else, r = b; end
end
