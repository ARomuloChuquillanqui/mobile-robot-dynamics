%% crear_modelo_lagrange.m
% MT2001 - Lab 4.3: construye AUTOMÁTICAMENTE el modelo de Euler-Lagrange del
% robot diferencial en Simulink -> robot_diferencial_lagrange.slx
%
% Uso: poner este archivo en la MISMA carpeta que init_robot_diferencial.m,
% modelo_analitico.m y parametros_lagrange.m, y ejecutar:
%       >> crear_modelo_lagrange
% Solo se corre una vez (o cada vez que quieras regenerar el .slx).
% El modelo NO usa Simscape: es solo Simulink (bloques + 2 MATLAB Function).
%
% Estados: x, y, psi (cinemática) | wR, wL, iR, iL (cinética + motores)

mdl = 'robot_diferencial_lagrange';

if ~exist('P','var'), TRAY_SEL = 1; init_robot_diferencial; end
PL = parametros_lagrange(P);

if bdIsLoaded(mdl), close_system(mdl, 0); end
if isfile([mdl '.slx']), delete([mdl '.slx']); end
new_system(mdl);  open_system(mdl);

set_param(mdl, 'Solver','ode15s', 'StopTime','P.t_fin', ...
    'RelTol','1e-6', 'AbsTol','1e-8', 'MaxStep','1e-3');
% Cada vez que se simula, se asegura P y se recalcula PL en el workspace
set_param(mdl, 'InitFcn', ...
    'if ~exist(''P'',''var''), init_robot_diferencial; end; PL = parametros_lagrange(P);');

ab = @(lib, nom, pos, varargin) add_block(lib, [mdl '/' nom], 'Position', pos, varargin{:});
al = @(a, b) add_line(mdl, a, b, 'autorouting', 'smart');

%% ===================== 1) Entradas manuales (duty por fases) =====================
ab('simulink/Sources/Clock', 'Clock', [30 120 60 150]);
ab('simulink/Lookup Tables/1-D Lookup Table', 'Duty_R', [110 70 190 120], ...
   'Table','P.dR_tab', 'BreakpointsForDimension1','P.t_tab', ...
   'InterpMethod','Flat', 'ExtrapMethod','Clip');
ab('simulink/Lookup Tables/1-D Lookup Table', 'Duty_L', [110 150 190 200], ...
   'Table','P.dL_tab', 'BreakpointsForDimension1','P.t_tab', ...
   'InterpMethod','Flat', 'ExtrapMethod','Clip');
ab('simulink/Signal Routing/Mux', 'Mux_duty', [230 95 235 175], 'Inputs','2');
ab('simulink/Discontinuities/Saturation', 'Sat_duty', [270 115 320 155], ...
   'UpperLimit','P.duty_max', 'LowerLimit','-P.duty_max');
ab('simulink/Math Operations/Gain', 'Vs', [350 115 400 155], 'Gain','P.Vs');

%% ===================== Supervisor de 1 m/s (enclavado) =====================
ab('simulink/Sources/Constant', 'V_cero', [350 30 400 60], 'Value','[0;0]');
ab('simulink/Signal Routing/Switch', 'Switch_supervisor', [450 60 500 180], ...
   'Criteria','u2 ~= 0');
ab('simulink/Sources/Constant', 'v_lim', [880 330 930 360], 'Value','P.v_lim');
ab('simulink/Logic and Bit Operations/Relational Operator', 'v_mayor_vlim', ...
   [960 290 1000 360], 'Operator','>=');
ab('simulink/Logic and Bit Operations/Logical Operator', 'OR_enclavar', ...
   [1040 290 1080 360], 'Operator','OR');
ab('simulink/Discrete/Memory', 'Memory', [1040 390 1080 420], 'InitialCondition','0');

%% ===================== 2) Cinética (Lagrange + motores) =====================
ab('simulink/User-Defined Functions/MATLAB Function', 'Cinetica_Lagrange', [560 60 700 200]);
ab('simulink/Continuous/Integrator', 'Int_w', [760 60 800 100], 'InitialCondition','[0;0]');
ab('simulink/Continuous/Integrator', 'Int_i', [760 130 800 170], 'InitialCondition','[0;0]');

%% ===================== 3) Cinemática =====================
ab('simulink/User-Defined Functions/MATLAB Function', 'Cinematica', [880 60 1000 220]);
ab('simulink/Continuous/Integrator', 'Int_psi', [1060 100 1100 140], 'InitialCondition','deg2rad(P.psi0)');
ab('simulink/Continuous/Integrator', 'Int_x',   [1060 160 1100 200], 'InitialCondition','0');
ab('simulink/Continuous/Integrator', 'Int_y',   [1060 220 1100 260], 'InitialCondition','0');

%% ===================== Código de los MATLAB Function =====================
cod_cin = sprintf([ ...
 'function [dw, di, tau] = Cinetica_Lagrange(u, w, i, PL)\n' ...
 '%% Euler-Lagrange reducido: Mbar*dw + Vbar(psid)*w = tau - tau_rr\n' ...
 'u = u(:);  w = w(:);  i = i(:);\n' ...
 'v    = PL.r*(w(1) + w(2))/2;\n' ...
 'psid = PL.r*(w(1) - w(2))/PL.b;\n' ...
 'tau  = PL.eta*PL.N*(PL.Kt.*i - PL.bm*PL.N*w);          %% par en cada rueda [R; L]\n' ...
 'Frr  = PL.Crr*PL.m*PL.g*tanh(v/1e-3);                  %% resistencia a la rodadura\n' ...
 'Ms   = PL.Ms*tanh(psid/1e-2);                          %% arrastre de la rueda loca\n' ...
 'Q    = tau - (Frr*PL.r/2)*[1;1] - (Ms*PL.r/PL.b)*[1;-1] ...\n' ...
 '           - PL.c*psid*[w(2); -w(1)];                  %% Vbar(psid)*w\n' ...
 'dw   = PL.Mbar\\Q;\n' ...
 'di   = (u - (PL.Ra + PL.Rdrv)*i - PL.Ke.*PL.N.*w)/PL.La; %% armadura\n']);

cod_kin = sprintf([ ...
 'function [v, psid, xd, yd] = Cinematica(w, psi, PL)\n' ...
 '%% Cinemática del robot diferencial (punto medio del eje)\n' ...
 'v    = PL.r*(w(1) + w(2))/2;\n' ...
 'psid = PL.r*(w(1) - w(2))/PL.b;\n' ...
 'xd   = v*cos(psi);\n' ...
 'yd   = v*sin(psi);\n']);

rt = sfroot;
% Tamaños fijos de las salidas (evita ambigüedad en los lazos con integradores)
fijar_codigo(rt, [mdl '/Cinetica_Lagrange'], cod_cin, {'dw','[2 1]'; 'di','[2 1]'; 'tau','[2 1]'});
fijar_codigo(rt, [mdl '/Cinematica'],        cod_kin, {'v','1'; 'psid','1'; 'xd','1'; 'yd','1'});

%% ===================== Conexiones =====================
al('Clock/1','Duty_R/1');            al('Clock/1','Duty_L/1');
al('Duty_R/1','Mux_duty/1');         al('Duty_L/1','Mux_duty/2');
al('Mux_duty/1','Sat_duty/1');       al('Sat_duty/1','Vs/1');
al('V_cero/1','Switch_supervisor/1');
al('Vs/1','Switch_supervisor/3');
al('OR_enclavar/1','Switch_supervisor/2');

al('Switch_supervisor/1','Cinetica_Lagrange/1');     % u = [VR; VL]
al('Int_w/1','Cinetica_Lagrange/2');                 % w
al('Int_i/1','Cinetica_Lagrange/3');                 % i
al('Cinetica_Lagrange/1','Int_w/1');                 % dw
al('Cinetica_Lagrange/2','Int_i/1');                 % di

al('Int_w/1','Cinematica/1');        al('Int_psi/1','Cinematica/2');
al('Cinematica/2','Int_psi/1');      % psid
al('Cinematica/3','Int_x/1');        % xd
al('Cinematica/4','Int_y/1');        % yd

al('Cinematica/1','v_mayor_vlim/1'); al('v_lim/1','v_mayor_vlim/2');
al('v_mayor_vlim/1','OR_enclavar/1');
al('Memory/1','OR_enclavar/2');      al('OR_enclavar/1','Memory/1');

%% ===================== Salidas a workspace =====================
sal = { 'Switch_supervisor/1','u_V';  'Int_w/1','w';   'Int_i/1','i_m'; ...
        'Cinetica_Lagrange/3','tau';  'Cinematica/1','v'; 'Cinematica/2','psid'; ...
        'Int_x/1','x';  'Int_y/1','y';  'Int_psi/1','psi';  'OR_enclavar/1','stop' };
for n = 1:size(sal,1)
    nom = ['TW_' sal{n,2}];
    ab('simulink/Sinks/To Workspace', nom, [1200 40+55*n 1270 70+55*n], ...
       'VariableName', sal{n,2}, 'SaveFormat','Timeseries');
    al(sal{n,1}, [nom '/1']);
end

try, Simulink.BlockDiagram.arrangeSystem(mdl); catch, end
save_system(mdl);
fprintf('Modelo %s.slx creado.\n', mdl);

% Captura del diagrama para el informe (figuras/lagrange_simulink.png)
try
    print(['-s' mdl], '-dpng', '-r200', 'lagrange_simulink.png');
    fprintf('Captura guardada: lagrange_simulink.png\n');
catch
    disp('No se pudo exportar la captura; usa File > Export Model to > Image.');
end

%% ===================== Funciones locales =====================
function fijar_codigo(rt, ruta, codigo, tam)
ch = rt.find('-isa','Stateflow.EMChart', 'Path', ruta);
ch.Script = codigo;
d = ch.find('-isa','Stateflow.Data', 'Name','PL');
d.Scope = 'Parameter';          % PL se lee del workspace (no es puerto)
for k = 1:size(tam,1)
    o = ch.find('-isa','Stateflow.Data', 'Name', tam{k,1});
    o.Props.Array.Size = tam{k,2};
end
end
