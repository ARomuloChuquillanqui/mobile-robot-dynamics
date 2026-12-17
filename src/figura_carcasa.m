function figura_carcasa(t, x, y, psi, P, titulo, archivo, dt_snap)
% FIGURA_CARCASA  Trayectoria XY con la carcasa esquematizada del robot.
%   figura_carcasa(t, x, y, psi, P, titulo, archivo)          -> carcasa cada 0.5 s
%   figura_carcasa(t, x, y, psi, P, titulo, archivo, dt_snap)
% (x, y) = punto medio del eje de las ruedas; psi en rad.
% Geometría tomada de P: chasis Lc x Wc centrado en x = d_ch (igual que el
% Brick Solid de Simscape), ruedas de diámetro 2r y ancho ww en y = ±b/2,
% rueda loca en x = x_caster.

if nargin < 8, dt_snap = 0.5; end
t = t(:); x = x(:); y = y(:); psi = psi(:);

f = figure('Color','w', 'Name', titulo);
ax = axes(f); hold(ax,'on'); grid(ax,'on'); axis(ax,'equal');
plot(ax, P.ruta_ideal(:,1), P.ruta_ideal(:,2), ':', 'Color',[.55 .55 .55], ...
     'LineWidth',2, 'DisplayName','Ruta ideal');
plot(ax, x, y, '-', 'Color',[0.85 0.33 0.10], 'LineWidth',1.6, 'DisplayName','Trayectoria');

% Instantes para dibujar la carcasa: desde el arranque hasta el final
t_snap = unique([P.t_tab(2):dt_snap:t(end), t(end)]);
for k = 1:numel(t_snap)
    [~, n] = min(abs(t - t_snap(k)));
    a = 0.15 + 0.55*(k-1)/max(numel(t_snap)-1,1);       % se oscurece con el tiempo
    dibujar(ax, x(n), y(n), psi(n), P, a);
end
plot(ax, x(1),   y(1),   'go', 'MarkerFaceColor','g', 'DisplayName','Inicio');
plot(ax, x(end), y(end), 'rs', 'MarkerFaceColor','r', 'DisplayName','Fin');

xlabel(ax,'X [m]'); ylabel(ax,'Y [m]'); title(ax, titulo);
legend(ax, 'Location','best');
if nargin >= 7 && ~isempty(archivo)
    exportgraphics(f, archivo, 'Resolution', 200);
end
end

%% ----------------------------------------------------------------------
function dibujar(ax, x0, y0, psi, P, alfa)
Rm = [cos(psi) -sin(psi); sin(psi) cos(psi)];
mover = @(pts) (Rm*pts.').' + [x0 y0];
rect  = @(cx, cy, L, W) [cx-L/2 cy-W/2; cx+L/2 cy-W/2; cx+L/2 cy+W/2; cx-L/2 cy+W/2];

if isfield(P,'d_ch'), xc = P.d_ch; else, xc = P.d; end
col = [0 0.45 0.74];

% Chasis
c = mover(rect(xc, 0, P.Lc, P.Wc));
patch(ax, c(:,1), c(:,2), col, 'FaceAlpha',0.12*alfa/0.7, 'EdgeColor',col, ...
      'EdgeAlpha',alfa, 'LineWidth',0.8, 'HandleVisibility','off');
% Flecha de la dirección de avance
fr = mover([xc+P.Lc/2-0.035 -0.025; xc+P.Lc/2-0.005 0; xc+P.Lc/2-0.035 0.025]);
patch(ax, fr(:,1), fr(:,2), col, 'FaceAlpha',alfa, 'EdgeColor','none', 'HandleVisibility','off');
% Ruedas motrices
for s = [-1 1]
    w = mover(rect(0, s*P.b/2, 2*P.r, P.ww));
    patch(ax, w(:,1), w(:,2), [0.15 0.15 0.15], 'FaceAlpha',alfa, 'EdgeColor','none', ...
          'HandleVisibility','off');
end
% Rueda loca
th = linspace(0, 2*pi, 20).';
rl = max(P.rb, 0.008);
b  = mover([P.x_caster + rl*cos(th), rl*sin(th)]);
patch(ax, b(:,1), b(:,2), [0.5 0.5 0.5], 'FaceAlpha',alfa, 'EdgeColor','none', ...
      'HandleVisibility','off');
end
