%% graficas_experimentales.m
% MT2001 - Lab 4.2: variables del PROTOTIPO a partir de los datos de Tracker.
%
% Tracker solo mide la posición (t, x, y) del sticker en el centro del eje.
% A partir de ella se obtienen:
%   v(t)          velocidad lineal del chasis       -> derivada de la posición (MEDIDA)
%   wR(t), wL(t)  velocidad angular de las ruedas   -> cinemática diferencial (MEDIDA indirecta)
%   tauR, tauL    torque en cada rueda              -> dinámica inversa Newton-Euler (ESTIMADO)
%   iR, iL        corriente de cada motor           -> modelo del motor TT (ESTIMADO)
% El prototipo no tiene sensor de corriente ni de torque: esas dos se reconstruyen
% con el mismo modelo de las secciones 2 y 3 del informe.
%
% Uso: deja este archivo en la misma carpeta que los .txt de Tracker,
% init_robot_diferencial.m y modelo_analitico.m, y ejecútalo.

clear; clc; close all

%% ===================== Configuración =====================
carpeta  = fileparts(mfilename('fullpath'));          % carpeta de este script
archivos = {'rectoluegocurvo.txt', ...                % trayectoria 1
            'parecetrayetoria2.txt'};                 % trayectoria 2 (revisa el nombre exacto)
espejo_y = [false false];   % true si en Tracker el eje y quedó invertido (giros al revés)
comparar_modelo = true;     % superpone el modelo de Lagrange (necesita modelo_analitico.m)
v_umbral = 0.05;            % [m/s] por debajo de esto el carrito se considera detenido
ventana   = 9;              % [muestras] suavizado Savitzky-Golay de x, y, v (~0.3 s a 30 fps)
ventana_d = 15;             % [muestras] suavizado del giro (dpsi/dt), más ruidoso (~0.5 s)

for ntr = 1:2                                    % (no usar k: init_robot_diferencial la usa)
    %% ---------- Parámetros del robot y modelo de referencia ----------
    TRAY_SEL = ntr;                                     %#ok<NASGU> lo lee init_robot_diferencial
    init_robot_diferencial
    M = [];
    if comparar_modelo, M = modelo_analitico(P, 'lagrange'); end

    %% ---------- 1. Leer y limpiar los datos de Tracker ----------
    f = fullfile(carpeta, archivos{ntr});
    if ~isfile(f), warning('No se encontró %s', f); continue; end
    D = readmatrix(f, 'FileType','text', 'NumHeaderLines',2, 'Delimiter','\t');
    D = D(:,1:3);
    D = D(all(~isnan(D),2), :);                       % quita cuadros sin marcar
    t = D(:,1);  x = D(:,2);  y = D(:,3);
    if espejo_y(ntr), y = -y; end

    % Si hay huecos de seguimiento, se conserva el tramo continuo más largo
    dt0  = median(diff(t));
    cort = [0; find(diff(t) > 3*dt0); numel(t)];
    [~, j] = max(diff(cort));
    sel = cort(j)+1 : cort(j+1);
    t = t(sel);  x = x(sel);  y = y(sel);

    x = filloutliers(x, 'linear', 'movmedian', 7);    % saltos de marcado aislados
    y = filloutliers(y, 'linear', 'movmedian', 7);
    xs = smoothdata(x, 'sgolay', ventana);
    ys = smoothdata(y, 'sgolay', ventana);

    %% ---------- 2. Velocidad lineal y rumbo ----------
    vx = smoothdata(gradient(xs, t), 'sgolay', ventana);
    vy = smoothdata(gradient(ys, t), 'sgolay', ventana);
    v  = hypot(vx, vy);

    % Movimiento sostenido: al menos 6 cuadros seguidos sobre el umbral
    % (evita que un salto de marcado cuente como arranque)
    raw = v > v_umbral;
    sos = movmin(double(raw), [0 5]) > 0;            % 6 cuadros hacia adelante
    sob = movmin(double(raw), [5 0]) > 0;            % 6 cuadros hacia atrás
    i0 = find(sos, 1, 'first');  i1 = find(sob, 1, 'last');
    h = floor(ventana/2);
    if i0 == 1
        i0 = 1 + h;
        warning('Tray. %d: el video/Tracker empieza con el carrito ya en movimiento (falta el arranque).', ntr);
    end
    if i1 == numel(v)
        i1 = numel(v) - h;
        warning('Tray. %d: los datos terminan con el carrito en movimiento (falta el final).', ntr);
    end
    mov = false(size(v));  mov(i0:i1) = true;

    psi = atan2(vy, vx);                              % rumbo = dirección de la velocidad
    psi(1:i0) = psi(min(i0+3, numel(psi)));
    for n = i0+1:numel(psi)                           % detenido: se mantiene el último rumbo
        if v(n) < v_umbral, psi(n) = psi(n-1); end
    end
    psi  = unwrap(psi);
    psid = smoothdata(gradient(psi, t), 'sgolay', ventana_d);
    psid(~mov) = 0;

    % Tiempo alineado con la simulación: el movimiento empieza en t = P.t_espera
    te = t - t(i0) + P.t_espera;

    %% ---------- 3. Velocidad angular de las ruedas (cinemática) ----------
    %   wR = (v + psid*b/2)/r ,  wL = (v - psid*b/2)/r
    wR = (v + psid*P.b/2) / P.r;
    wL = (v - psid*P.b/2) / P.r;

    %% ---------- 4. Torque en las ruedas (dinámica inversa, Newton-Euler) ----------
    vd   = smoothdata(gradient(v,    t), 'sgolay', ventana);
    psdd = smoothdata(gradient(psid, t), 'sgolay', ventana_d);
    wdR  = (vd + psdd*P.b/2) / P.r;
    wdL  = (vd - psdd*P.b/2) / P.r;

    Frr = P.Crr*P.m*P.g*tanh(v/1e-3);
    Ms  = P.Ms*tanh(psid/1e-2);
    Ssum = P.m*vd - P.m*P.d*psid.^2 + Frr;                    % FR + FL
    Sdif = (2/P.b)*(P.I*psdd + P.m*P.d.*v.*psid + Ms);        % FR - FL
    FR = (Ssum + Sdif)/2;   FL = (Ssum - Sdif)/2;
    tauR = P.Iw*wdR + P.r*FR;                                 % Iw*dw + r*F = tau
    tauL = P.Iw*wdL + P.r*FL;

    %% ---------- 5. Corriente de los motores (modelo del motor TT) ----------
    %   tau = eta*N*(Kt*i - bm*N*w)   ->   i = (tau/(eta*N) + bm*N*w)/Kt
    iR = (tauR/(P.eta*P.N) + P.bm*P.N*wR) / P.Kt_vec(1);
    iL = (tauL/(P.eta*P.N) + P.bm*P.N*wL) / P.Kt_vec(2);
    quieto = ~mov;  tauR(quieto) = 0;  tauL(quieto) = 0;  iR(quieto) = 0;  iL(quieto) = 0;

    %% ---------- 6. Trayectoria XY alineada (origen en el arranque, rumbo inicial 45°) ----------
    psi0 = median(psi(i0:min(i0+5, numel(psi))));
    a  = deg2rad(P.psi0) - psi0;
    X  = xs - xs(i0);   Y = ys - ys(i0);
    xr = cos(a)*X - sin(a)*Y;   yr = sin(a)*X + cos(a)*Y;

    %% ---------- 7. Gráficas ----------
    cE = [0 0 0];  cR = [0.85 0.33 0.10];  cL = [0 0.45 0.74];
    fig = figure('Name', sprintf('Prototipo - trayectoria %d', ntr), 'Color','w', ...
                 'Position',[80 80 1100 720]);
    tl = tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
    title(tl, sprintf('Trayectoria %d - prototipo (Tracker) vs modelo de Lagrange', ntr));

    nexttile; hold on; grid on
    plot(te, iR, '-', 'Color',cR, 'LineWidth',1.4, 'DisplayName','Exp. der.');
    plot(te, iL, '-', 'Color',cL, 'LineWidth',1.4, 'DisplayName','Exp. izq.');
    if ~isempty(M)
        plot(M.t, M.iR, '--', 'Color',cR, 'DisplayName','Modelo der.');
        plot(M.t, M.iL, '--', 'Color',cL, 'DisplayName','Modelo izq.');
    end
    yline(P.Imax_drv, 'r:', '1.2 A TB6612', 'HandleVisibility','off');
    ylabel('i [A]'); xlabel('t [s]'); title('Corriente de los motores (estimada)');
    legend('Location','northeast');

    nexttile; hold on; grid on
    plot(te, wR, '-', 'Color',cR, 'LineWidth',1.4, 'DisplayName','Exp. der.');
    plot(te, wL, '-', 'Color',cL, 'LineWidth',1.4, 'DisplayName','Exp. izq.');
    if ~isempty(M)
        plot(M.t, M.wR, '--', 'Color',cR, 'DisplayName','Modelo der.');
        plot(M.t, M.wL, '--', 'Color',cL, 'DisplayName','Modelo izq.');
    end
    ylabel('\omega [rad/s]'); xlabel('t [s]'); title('Velocidad angular de las ruedas');
    legend('Location','southeast');

    nexttile; hold on; grid on
    plot(te, tauR, '-', 'Color',cR, 'LineWidth',1.4, 'DisplayName','Exp. der.');
    plot(te, tauL, '-', 'Color',cL, 'LineWidth',1.4, 'DisplayName','Exp. izq.');
    if ~isempty(M)
        plot(M.t, M.tauR, '--', 'Color',cR, 'DisplayName','Modelo der.');
        plot(M.t, M.tauL, '--', 'Color',cL, 'DisplayName','Modelo izq.');
    end
    ylabel('\tau [N m]'); xlabel('t [s]'); title('Torque en las ruedas (estimado)');
    legend('Location','northeast');

    nexttile; hold on; grid on
    plot(te, v, '-', 'Color',cE, 'LineWidth',1.6, 'DisplayName','Prototipo');
    if ~isempty(M), plot(M.t, M.v, '--', 'Color',cR, 'DisplayName','Modelo'); end
    yline(P.v_lim, 'r--', '1 m/s', 'HandleVisibility','off');
    ylim([0 1.1]); ylabel('v [m/s]'); xlabel('t [s]'); title('Velocidad lineal del chasis');
    legend('Location','northeast');
    exportgraphics(fig, fullfile(carpeta, sprintf('exp_tray%d_variables.png', ntr)), 'Resolution',200);

    fig2 = figure('Name', sprintf('XY - trayectoria %d', ntr), 'Color','w');
    hold on; grid on; axis equal
    plot(P.ruta_ideal(:,1), P.ruta_ideal(:,2), ':', 'Color',[.5 .5 .5], 'LineWidth',2, 'DisplayName','Ideal');
    if ~isempty(M), plot(M.x, M.y, '--', 'Color',cR, 'LineWidth',1.3, 'DisplayName','Modelo'); end
    plot(xr(i0:end), yr(i0:end), 'k-', 'LineWidth',1.6, 'DisplayName','Prototipo');
    xlabel('X [m]'); ylabel('Y [m]'); legend('Location','best');
    title(sprintf('Trayectoria %d en el plano XY', ntr));
    exportgraphics(fig2, fullfile(carpeta, sprintf('exp_tray%d_XY.png', ntr)), 'Resolution',200);

    %% ---------- 8. Resumen numérico y exportación ----------
    s_rec = sum(hypot(diff(xs(i0:i1)), diff(ys(i0:i1))));
    T_mov = t(i1) - t(i0);
    fprintf('\n===== Trayectoria %d (%s) =====\n', ntr, archivos{ntr});
    fprintf('Tiempo de movimiento : %.2f s   (modelo %.2f s)\n', T_mov, P.t_fin - P.t_espera - P.t_parada);
    fprintf('Distancia recorrida  : %.3f m   (ideal 2.057 m)\n', s_rec);
    fprintf('Velocidad media      : %.3f m/s (modelo %.3f m/s)\n', s_rec/T_mov, P.v_ref);
    if max(v) < P.v_lim, txt = 'cumple < 1 m/s'; else, txt = 'NO cumple'; end
    fprintf('Velocidad máxima     : %.3f m/s -> %s\n', max(v), txt);
    fprintf('Giro total del rumbo : %.0f°       (ideal 0°: arcos de -90° y +90°)\n', rad2deg(psi(i1)-psi(i0)));
    fprintf('w ruedas en régimen  : der %.1f / izq %.1f rad/s (mediana)\n', median(wR(mov)), median(wL(mov)));
    fprintf('Corriente estimada   : máx %.3f A | mediana %.3f A\n', max([iR; iL]), median([iR(mov); iL(mov)]));

    ok = te >= 0;                                        % desde 0.2 s antes del arranque
    writematrix([te(ok), xr(ok), yr(ok)], fullfile(carpeta, sprintf('exp_tray%d.csv', ntr)));   % para postproceso_lab4
    Texp = table(te, xr, yr, v, psid, wR, wL, tauR, tauL, iR, iL, ...
        'VariableNames', {'t_s','x_m','y_m','v_mps','psid_radps','wR_radps','wL_radps', ...
                          'tauR_Nm','tauL_Nm','iR_A','iL_A'});
    writetable(Texp, fullfile(carpeta, sprintf('exp_tray%d_variables.csv', ntr)));
end
clear TRAY_SEL
