%% init_robot_diferencial.m
% MT2001 - PC4 Parte 1 / Lab 4 - Parte 3: Representación con Simscape
% Robot diferencial: 2 motores TT 1:48 + TB6612FNG + ESP32 + rueda loca (bola)
%
% Crea la estructura P (todos los bloques del .slx leen P.xxx) y el perfil
% de duty (PWM) por fases para la trayectoria elegida.
% Ejecutar ANTES de simular el modelo Simscape y antes de postproceso_lab4.m
%
% Convención: marco del cuerpo con origen en el punto medio del eje de las
% ruedas, x hacia adelante, y hacia la izquierda, z hacia arriba.

clear P

%% ===================== Selección de trayectoria =====================
% Si otro script define TRAY_SEL antes de llamar a este, se usa ese valor.
if exist('TRAY_SEL','var'), P.trayectoria = TRAY_SEL;
else,                       P.trayectoria = 1;   % 1: recta -> arco horario -> arco antihorario
end                                              % 2: arco horario -> arco antihorario -> recta

%% ===================== Alimentación y driver =========================
P.Vs        = 8;             % [V]   una sola LiPo 2S (MIDE y pon el valor real)
P.Rdrv      = 0.5;           % [Ohm] Ron total del puente H (TB6612, típico)
P.Vmot_max  = 6;             % [V]   tensión máxima recomendada del motor TT
P.duty_max  = P.Vmot_max/P.Vs;  % límite de duty (el mismo que en el firmware)
P.Imax_drv  = 1.2;           % [A]   corriente continua máx. por canal
P.v_lim     = 1.0;           % [m/s] velocidad máxima permitida del chasis

%% ===================== Motor TT 1:48 (lado motor) ====================
% Valores típicos; REEMPLAZA Ra, Inl y rpm_nl por los que midas.
P.Ra     = 5.0;              % [Ohm] armadura (medir con rotor bloqueado)
P.La     = 1.5e-3;           % [H]   inductancia de armadura
P.N      = 48;               % [-]   reducción
P.eta    = 0.65;             % [-]   eficiencia caja de engranajes plástica
P.Jm     = 5e-8;             % [kg m^2] inercia del rotor
P.Vnl    = 6.0;              % [V]   tensión del ensayo en vacío
P.Inl    = 0.15;             % [A]   corriente en vacío a Vnl (medir)
P.rpm_nl = 200;              % [rpm] velocidad en vacío en el EJE DE SALIDA (medir)

wm_nl  = P.rpm_nl*2*pi/60*P.N;            % [rad/s] velocidad en vacío lado motor
P.Ke   = (P.Vnl - P.Inl*P.Ra)/wm_nl;      % [V s/rad] = Kt [N m/A]
P.Kt   = P.Ke;
P.bm   = P.Kt*P.Inl/wm_nl;                % [N m s/rad] fricción viscosa equivalente

% Asimetría entre motores (para estudiar la deriva en recta). 1 = idénticos.
P.fac_R = 1.00;  P.fac_L = 1.00;
P.Ke_R  = P.Ke*P.fac_R;  P.Ke_L = P.Ke*P.fac_L;
P.Ke_vec = [P.Ke_R; P.Ke_L];   P.Kt_vec = P.Ke_vec;

%% ===================== Geometría y masas =============================
P.m   = 0.60;     % [kg] masa total (pesa tu robot con batería)
P.mw  = 0.030;    % [kg] masa de cada rueda
P.r   = 0.0325;   % [m]  radio de rueda (rueda TT de 65 mm)
P.ww  = 0.026;    % [m]  ancho de rueda
P.b   = 0.140;    % [m]  trocha (distancia entre centros de ruedas)
P.Lh  = P.b/2;    % [m]  media trocha
P.d   = -0.03;    % [m]  posición x del CG respecto al eje (negativo = hacia la rueda loca)
P.Ic  = 3.0e-3;   % [kg m^2] inercia de guiñada total respecto al CG
P.x_caster = -0.10;  % [m] posición x de la rueda loca
P.rb  = 0.010;    % [m]  radio de la bola de la rueda loca
P.g   = 9.81;

% Dimensiones visuales del chasis (Brick Solid)
P.Lc = 0.20;  P.Wc = 0.13;  P.Hc = 0.05;  P.h_ch = 0.02;   % P.h_ch: altura del CG sobre el eje

% Inercias derivadas
P.Iw   = 0.5*P.mw*P.r^2 + P.N^2*P.Jm;          % giro de rueda + rotor reflejado
P.Iwd  = P.mw*(3*P.r^2 + P.ww^2)/12;           % rueda respecto a un diámetro
P.I    = P.Ic + P.m*P.d^2;                     % guiñada respecto al punto medio del eje

% Chasis "sin ruedas" para Simscape (para que el total coincida con P.m y P.Ic)
P.m_ch   = P.m - 2*P.mw;
P.d_ch   = P.m*P.d/P.m_ch;
P.Izz_ch = P.Ic - P.m_ch*(P.d_ch - P.d)^2 - 2*(P.Iwd + P.mw*(P.Lh^2 + P.d^2));
P.Ixx_ch = P.m_ch*(P.Wc^2 + P.Hc^2)/12;
P.Iyy_ch = P.m_ch*(P.Lc^2 + P.Hc^2)/12;

%% ===================== Pérdidas de rodadura ==========================
P.Crr = 0.03;     % [-]   coef. de resistencia a la rodadura (ruedas + rueda loca)
P.Ms  = 0.0;      % [N m] par de arrastre en giro (0 para bola loca)

%% ===================== Contacto (Spatial Contact Force) ==============
P.k_c    = 1e4;   % [N/m]   rigidez normal
P.c_c    = 30;    % [N s/m] amortiguamiento normal
P.w_tr   = 1e-4;  % [m]     ancho de la región de transición
P.mus_w  = 0.9;  P.muk_w = 0.8;    % rueda de goma - piso
P.mus_c  = 0.05; P.muk_c = 0.03;   % bola loca - piso
P.v_crit = 1e-3;  % [m/s]   velocidad crítica (stick-slip suave)

%% ===================== Modelo reducido (Lagrange) ====================
M11 = P.Iw + P.r^2*(P.m/4 + P.I/P.b^2);
M12 = P.r^2*(P.m/4 - P.I/P.b^2);
P.Mbar = [M11 M12; M12 M11];
P.c    = P.m*P.d*P.r^2/P.b;          % coeficiente del término de Coriolis

%% ===================== Diseño de la trayectoria ======================
P.v_ref    = 0.40;   % [m/s] velocidad de crucero (< 1 m/s)
P.R_arco   = 0.40;   % [m]   radio de los arcos (90° cada uno)
P.L_recta  = 0.80;   % [m]   longitud del tramo recto
P.psi0     = 45;     % [deg] orientación inicial (ambas figuras arrancan a 45°)
P.t_espera = 0.2;    % [s]   asentamiento del contacto antes de arrancar
P.t_parada = 1.0;    % [s]   tiempo con motores apagados al final
P.dt_out   = 1e-3;   % [s]   muestreo de salida de los modelos analíticos

fac  = P.b/(2*P.R_arco);
t_r  = P.L_recta/P.v_ref;               % duración recta
t_a  = (pi/2*P.R_arco)/P.v_ref;         % duración de cada arco de 90°

[dS ,iS ] = duty_ss(P.v_ref,          P.v_ref,          P);   % recta
[dCW,iCW] = duty_ss(P.v_ref*(1-fac),  P.v_ref*(1+fac),  P);   % giro horario (derecha)
[dCC,iCC] = duty_ss(P.v_ref*(1+fac),  P.v_ref*(1-fac),  P);   % giro antihorario (izq.)

switch P.trayectoria
    case 1, dur = [t_r t_a t_a];  D = [dS dCW dCC];  nombres = {'recta','arco CW','arco CCW'};
    case 2, dur = [t_a t_a t_r];  D = [dCW dCC dS];  nombres = {'arco CW','arco CCW','recta'};
    otherwise, error('P.trayectoria debe ser 1 o 2');
end

% Tablas para el 1-D Lookup Table (interpolación "Flat", extrapolación "Clip")
P.t_tab  = cumsum([0, P.t_espera, dur]);      % [0 t_espera t1 t2 t3]
P.dR_tab = [0, D(1,:), 0];
P.dL_tab = [0, D(2,:), 0];
P.t_fin  = P.t_tab(end) + P.t_parada;         % StopTime del modelo

% Alternativa con From Workspace (desactivar "Interpolate data")
tt = P.t_tab(:);
P.dR_ts = timeseries(P.dR_tab(:), tt);
P.dL_ts = timeseries(P.dL_tab(:), tt);

% Trayectoria ideal (geometría exacta) para las gráficas
P.ruta_ideal = ruta_ideal(P);

%% ===================== Verificaciones ================================
fprintf('\n=== Robot diferencial | Trayectoria %d ===\n', P.trayectoria);
fprintf('Ke = Kt = %.5f V s/rad (lado motor),  bm = %.3e N m s/rad\n', P.Ke, P.bm);
fprintf('%-10s %8s %8s %9s %9s\n','tramo','dR [%]','dL [%]','iR [A]','iL [A]');
I_ss = {iS, iCW, iCC};  D_all = {dS, dCW, dCC};  nom_all = {'recta','arco CW','arco CCW'};
for k = 1:3
    fprintf('%-10s %8.1f %8.1f %9.3f %9.3f\n', nom_all{k}, 100*D_all{k}(1), ...
        100*D_all{k}(2), I_ss{k}(1), I_ss{k}(2));
end
if any(abs(D(:)) > P.duty_max)
    warning('Algún duty supera duty_max = %.1f %% (motor TT > %.0f V).', 100*P.duty_max, P.Vmot_max);
end
I_arr = (P.duty_max*P.Vs)/(P.Ra + P.Rdrv);
fprintf('Corriente de arranque peor caso (duty_max): %.2f A (límite TB6612: %.1f A)\n', I_arr, P.Imax_drv);
fprintf('Duración del movimiento: %.2f s | StopTime = %.2f s\n', sum(dur), P.t_fin);
if P.Vs > 15
    warning('VM = %.1f V supera el máximo absoluto del TB6612FNG (15 V).', P.Vs);
end

%% ===================== Funciones locales =============================
function [d, i_ss] = duty_ss(vR, vL, P)
% Duty en régimen permanente para velocidades lineales de rueda vR, vL.
w     = [vR; vL]/P.r;
psid  = (vR - vL)/P.b;
tau   = (P.Crr*P.m*P.g*P.r/2)*[1;1] + (P.Ms*P.r/P.b)*sign(psid)*[1;-1] ...
        + P.c*psid*[w(2); -w(1)];                       % par requerido en la rueda
i_ss  = (tau/(P.eta*P.N) + P.bm*P.N*w)./P.Kt_vec;       % tau = eta*N*(Kt*i - bm*N*w)
V     = (P.Ra + P.Rdrv)*i_ss + P.Ke_vec.*P.N.*w;
d     = V/P.Vs;                                         % [dR; dL]
end

function xy = ruta_ideal(P)
% Recta y arcos de 90° exactos a partir de (0,0) con rumbo psi0.
ds = 2e-3;  p = [0 0];  psi = deg2rad(P.psi0);  xy = p;
switch P.trayectoria
    case 1, tramos = {'L','CW','CCW'};
    case 2, tramos = {'CW','CCW','L'};
end
for k = 1:numel(tramos)
    switch tramos{k}
        case 'L'
            s = (ds:ds:P.L_recta)';
            seg = p + s*[cos(psi) sin(psi)];
        case {'CW','CCW'}
            sg = 1; if strcmp(tramos{k},'CW'), sg = -1; end
            ctr = p + P.R_arco*[-sg*sin(psi), sg*cos(psi)];
            th0 = atan2(p(2)-ctr(2), p(1)-ctr(1));
            th  = th0 + sg*(ds/P.R_arco:ds/P.R_arco:pi/2)';
            seg = ctr + P.R_arco*[cos(th) sin(th)];
            psi = psi + sg*pi/2;
    end
    xy = [xy; seg]; %#ok<AGROW>
    p  = seg(end,:);
end
end
