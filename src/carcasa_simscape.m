%% carcasa_simscape.m
% MT2001 - Lab 4.3: trayectoria XY del modelo Simscape existente
% (robot_diferencial_simscape.slx) con la carcasa esquematizada.
% No modifica el .slx: usa las señales px, py y q que ya salen por To Workspace.
% Genera sim_tray1_carcasa.png y sim_tray2_carcasa.png

mdl_s = 'robot_diferencial_simscape';

for ntr = 1:2
    TRAY_SEL = ntr;  init_robot_diferencial;
    out = sim(mdl_s, 'StopTime', num2str(P.t_fin));

    [t, x] = sig(out, 'px');
    y = al_t(out, 'py', t);
    q = al_t(out, 'q',  t);                        % [q0 q1 q2 q3], escalar primero
    psi = unwrap(atan2(2*(q(:,1).*q(:,4) + q(:,2).*q(:,3)), ...
                       1 - 2*(q(:,3).^2 + q(:,4).^2)));

    figura_carcasa(t, x, y, psi, P, ...
        sprintf('Trayectoria %d - Simscape', ntr), sprintf('sim_tray%d_carcasa.png', ntr));
end

%% ===================== Funciones locales =====================
function y = al_t(out, nombre, t)
[tk, y] = sig(out, nombre);
if numel(tk) ~= numel(t) || any(tk ~= t), y = interp1(tk, y, t, 'linear', 'extrap'); end
end

function [t, y] = sig(out, nombre)
d = out.get(nombre);
if isa(d,'timeseries'), t = d.Time;  y = squeeze(d.Data);
else,                   t = d.time;  y = squeeze(d.signals.values);
end
if size(y,1) ~= numel(t), y = y.'; end
end
