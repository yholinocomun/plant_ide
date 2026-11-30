%% ================================================================
%  Control PD Difuso -- Planta G(s) = 1/(s(s+5))
%  MT5307 - Control Inteligente
%  Version: particiones por distribucion uniforme + solapamiento
%           controlado (SIN FCM)
% ================================================================
%  Flujo del script:
%    1) Sintoniza un PD clasico con pidtune (especificaciones de
%       sobreimpulso y tiempo de asentamiento) y lo simula en un
%       modelo Simulink llamado 'control_data', que debe exponer
%       (via Signal Logging, mismo nombre de senal):
%           t   -> tiempo
%           e   -> error = r - y
%           de  -> derivada del error (bloque Derivative sobre e)
%           u   -> salida del controlador: u = Kp*e + Kd*sN/(s+N)*e
%           y   -> salida de la planta G
%       El controlador puede implementarse con un bloque
%       "PID Controller" en modo P,D (leyendo Kp, Kd, N desde el
%       workspace base, ya definidos por este script antes de
%       llamar a sim), o con ganancias Kp y Kd conectadas a e y de
%       respectivamente y sumadas antes de la planta.
%
%    2) Con el RANGO de esa data (e, de, u) construye los conjuntos
%       difusos de entrada/salida mediante:
%         Estrategia 1 (Distribucion uniforme): l=5 centros
%           equiespaciados sobre el universo [xmin,xmax] de cada
%           senal:  c_i = xmin + (i-1)*(xmax-xmin)/(l-1), i=1..l
%           (c_1=xmin, c_l=xmax) -> etiquetas LN, N, ZE, P, LP.
%         Estrategia 2 (Solapamiento controlado): el semiancho w
%           se fija igual al paso entre centros, (xmax-xmin)/(l-1),
%           de modo que los conjuntos vecinos crucen en mu=0.5 (a
%           lo mas 2 FMs activas por punto, particion de la unidad
%           sum_i mu_i(x)=1). Con MFs trapmf/trimf construidas
%           sobre centros consecutivos esto se cumple
%           automaticamente -- no se usa FCM en esta version.
%       El universo de cada senal se toma simetrico [-max|x|,max|x|]
%       para que el centro medio (ZE) caiga exactamente en 0 (ver
%       "Verificaciones antes de simular": equilibrio (e=0,de=0)
%       => u=0; G tiene un polo en el origen, asi que cualquier
%       sesgo en el equilibrio se integra sin limite).
%
%    3) Arma el FIS Mamdani con la tabla de reglas 5x5 verificada
%       en clase (diagonal principal agresiva, anti-diagonal ZE,
%       antisimetrica) y lo exporta a 'fuzzy.fis'.
%
%    4) Simula el PD difuso en un segundo modelo Simulink llamado
%       'fuzzy_controlPD' (mismo tipo de senales: t, e, de, u, y;
%       controlador reemplazado por un bloque "Fuzzy Logic
%       Controller" que carga fuzzy.fis con readfis) y compara
%       contra el PD clasico.
% ================================================================

clear all; close all; clc;

% Todos los ejes/leyendas/textos de las figuras en LaTeX
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter',        'latex');
set(groot, 'defaultTextInterpreter',          'latex');

dt    = 0.01;                     % paso de tiempo fijo [s]
tEnd  = 20;                       % tiempo final [s]
N_pts = round(tEnd / dt) + 1;     % numero exacto de puntos

%% Planta: G(s) = 1/(s(s+5))  (posicion de un motor DC normalizado)
G = tf(1, [1 5 0]);
display(G);

%% Sintonizacion automatica del PD (especificaciones de OS y Ts)
OS_des = 20;    % sobreimpulso deseado [%]
Ts_des = 6;     % tiempo de asentamiento deseado [s]

zeta = abs(log(OS_des/100)) / sqrt(pi^2 + log(OS_des/100)^2);
wn   = 4 / (zeta * Ts_des);

opts  = pidtuneOptions('CrossoverFrequency', wn, 'PhaseMargin', 90 - acosd(zeta));
C_PD  = pidtune(G, 'PD', opts);

Kp    = C_PD.Kp;
Kd    = C_PD.Kd;
% El objeto pid no expone una propiedad literal 'N': el filtro derivativo
% se guarda como Tf (constante de tiempo). N = 1/Tf (derivador filtrado);
% si Tf=0, Nfilt = Inf (derivador ideal, sin filtro).
Nfilt = 1 / C_PD.Tf;
fprintf('  Especificaciones: OS=%.1f%%, Ts=%.2f s -> zeta=%.4f, wn=%.4f rad/s\n', ...
        OS_des, Ts_des, zeta, wn);
fprintf('  PD sintonizado: Kp=%.4f, Kd=%.4f, N=%.4f\n', Kp, Kd, Nfilt);

sys_CL = feedback(C_PD * G, 1);

figure('Name','Validacion PD clasico','NumberTitle','off','Color','w');
step(sys_CL, tEnd);
grid on;
title('Respuesta al escalon -- PD sintonizado con pidtune');
%set(gca, 'TickLabelInterpreter', 'latex');

%% Generacion de datos: simulacion del PD clasico en Simulink
model_PD = 'control_data';
load_system(model_PD);
set_param(model_PD, 'StopTime',   num2str(tEnd));
set_param(model_PD, 'SolverType', 'Fixed-step');
set_param(model_PD, 'Solver',     'ode4');
set_param(model_PD, 'FixedStep',  num2str(dt));

tic;
out_PD = sim(model_PD);
fprintf('  Simulacion PD clasico completada en %.3f s\n', toc);

% Extraer senales -- forzar vectores columna
t     = out_PD.t(:);
e     = out_PD.e(:);
de    = out_PD.de(:);
u     = out_PD.u(:);
y_sim = out_PD.y(:);

save('control_data.mat', 't', 'e', 'de', 'u', 'y_sim', ...
     'dt', 'tEnd', 'Kp', 'Kd', 'Nfilt');

%% Particiones uniformes con solapamiento controlado (sin FCM)
%  Estrategia 1: l=5 centros equiespaciados sobre [xmin,xmax]:
%     c_i = xmin + (i-1)*(xmax-xmin)/(l-1),  i=1..l  (c_1=xmin, c_l=xmax)
%  Estrategia 2: semiancho w = paso entre centros = (xmax-xmin)/(l-1)
%     -> conjuntos vecinos cruzan en mu=0.5, particion de la unidad,
%        a lo mas 2 FMs activas por punto.
%  Universo simetrico [-max|x|, max|x|] -> el centro medio (ZE) cae
%  exactamente en 0 (garantiza equilibrio (e=0,de=0) => u=0, necesario
%  porque G tiene un polo en el origen).
l = 5;

re  = [-max(abs(e)),  max(abs(e))];
rde = [-max(abs(de)), max(abs(de))];
ru  = [-max(abs(u)),  max(abs(u))];

ce  = linspace(re(1),  re(2),  l);
cde = linspace(rde(1), rde(2), l);
cu  = linspace(ru(1),  ru(2),  l);

fprintf('  Chequeo de equilibrio (debe ser ~0 antes de simular Fuzzy PD):\n');
fprintf('    ce(3)=%.3g  cde(3)=%.3g  cu(3)=%.3g\n', ce(3), cde(3), cu(3));

%%
%  Construccion del FIS Mamdani
%  Entradas : e (error),  de (derivada del error)
%  Salida   : u (senal de control)
fis = mamfis('Name', 'fuzzy_PD');
fis.AndMethod             = 'min';
fis.OrMethod              = 'max';
fis.ImplicationMethod     = 'min';
fis.AggregationMethod     = 'max';
fis.DefuzzificationMethod = 'centroid';

% --- Input 1: e ---
fis = addInput(fis, [re(1), re(2)], 'Name', 'e');
fis = addMF(fis, 'e', 'trapmf', [re(1), re(1), ce(1), ce(2)], 'Name', 'LN');
fis = addMF(fis, 'e', 'trimf',  [ce(1), ce(2), ce(3)],        'Name', 'N');
fis = addMF(fis, 'e', 'trimf',  [ce(2), ce(3), ce(4)],        'Name', 'ZE');
fis = addMF(fis, 'e', 'trimf',  [ce(3), ce(4), ce(5)],        'Name', 'P');
fis = addMF(fis, 'e', 'trapmf', [ce(4), ce(5), re(2), re(2)], 'Name', 'LP');

% --- Input 2: de ---
fis = addInput(fis, [rde(1), rde(2)], 'Name', 'de');
fis = addMF(fis, 'de', 'trapmf', [rde(1), rde(1), cde(1), cde(2)], 'Name', 'LN');
fis = addMF(fis, 'de', 'trimf',  [cde(1), cde(2), cde(3)],         'Name', 'N');
fis = addMF(fis, 'de', 'trimf',  [cde(2), cde(3), cde(4)],         'Name', 'ZE');
fis = addMF(fis, 'de', 'trimf',  [cde(3), cde(4), cde(5)],         'Name', 'P');
fis = addMF(fis, 'de', 'trapmf', [cde(4), cde(5), rde(2), rde(2)], 'Name', 'LP');

% --- Output: u ---
fis = addOutput(fis, [ru(1), ru(2)], 'Name', 'u');
fis = addMF(fis, 'u', 'trapmf', [ru(1), ru(1), cu(1), cu(2)], 'Name', 'LN');
fis = addMF(fis, 'u', 'trimf',  [cu(1), cu(2), cu(3)],        'Name', 'N');
fis = addMF(fis, 'u', 'trimf',  [cu(2), cu(3), cu(4)],        'Name', 'ZE');
fis = addMF(fis, 'u', 'trimf',  [cu(3), cu(4), cu(5)],        'Name', 'P');
fis = addMF(fis, 'u', 'trapmf', [cu(4), cu(5), ru(2), ru(2)], 'Name', 'LP');

fprintf('  FIS creado: %d inputs, %d output, metodo=%s\n', ...
        numel(fis.Inputs), numel(fis.Outputs), fis.DefuzzificationMethod);

% --- Figura: MFs ---
figure('Name','Funciones de Membresia', ...
       'NumberTitle','off','Color','w','Position',[50 400 900 280]);
subplot(1,3,1); plotmf(fis,'input',1);  title('MFs -- $e$');
set(gca, 'TickLabelInterpreter', 'latex');
subplot(1,3,2); plotmf(fis,'input',2);  title('MFs -- $\dot{e}$');
set(gca, 'TickLabelInterpreter', 'latex');
subplot(1,3,3); plotmf(fis,'output',1); title('MFs -- $u$');
set(gca, 'TickLabelInterpreter', 'latex');
sgtitle('Funciones de membresia (distribucion uniforme, solapamiento en $\mu=0.5$)');

%%
%  Tabla de reglas 5x5 del curso (verificada):
%    filas    e  = LN, N, ZE, P, LP  (i = 1..5)
%    columnas de = LN, N, ZE, P, LP  (j = 1..5)
%    diagonal principal -> accion agresiva (mismo signo)
%    anti-diagonal      -> ZE (el error ya se esta corrigiendo)
%    antisimetrica respecto al origen
ruleTable = [ ...
    1 1 1 2 3 ; ...   % e = LN
    1 1 2 3 4 ; ...   % e = N
    2 2 3 4 4 ; ...   % e = ZE
    2 3 4 5 5 ; ...   % e = P
    3 4 5 5 5 ];      % e = LP

ruleList = zeros(l*l, 5);
r = 1;
for i = 1:l
    for j = 1:l
        ruleList(r, :) = [i, j, ruleTable(i, j), 1, 1];   % [e, de, u, peso, AND]
        r = r + 1;
    end
end
fis = addRule(fis, ruleList);
fprintf('  %d reglas agregadas.\n', numel(fis.Rules));

% --- Chequeo de equilibrio: (e=0, de=0) debe dar u=0 exacto ---
u_eq = evalfis(fis, [0, 0]);
fprintf('  evalfis(fis,[0,0]) = %.4g  (debe ser ~0; si no, u se integra sin limite)\n', u_eq);
if abs(u_eq) > 1e-6
    warning('El FIS no da u=0 en el equilibrio (u_eq=%.4g). Con G con polo en el origen, esto produce una rampa no acotada en y(t).', u_eq);
end

figure('Name','Superficie FIS','NumberTitle','off','Color','w');
gensurf(fis);
title('Superficie de control $u^*(e,\dot{e})$');
xlabel('Error $e$'); ylabel('Derivada del error $\dot{e}$'); zlabel('Control $u$');
set(gca, 'TickLabelInterpreter', 'latex');
colormap parula; grid on;

%%
% Exportacion del FIS
writeFIS(fis, 'fuzzy.fis');

% Diagrama FIS
figure('Name','Estructura FIS','NumberTitle','off','Color','w');
plotfis(fis);
title('Estructura del FIS fuzzy\_PD');
set(gca, 'TickLabelInterpreter', 'latex');

fis_loaded = readfis('fuzzy.fis');

% --- Cargar modelo Simulink del PD difuso ---
model_fuzzy = 'fuzzy_controlPD';
load_system(model_fuzzy);

% --- Solver identico al PD clasico (paso fijo, mismos dt y tEnd) ---
set_param(model_fuzzy, 'StopTime',   num2str(tEnd));
set_param(model_fuzzy, 'SolverType', 'Fixed-step');
set_param(model_fuzzy, 'Solver',     'ode4');
set_param(model_fuzzy, 'FixedStep',  num2str(dt));

% --- Ejecutar simulacion ---
tic;
out_fuzzy = sim(model_fuzzy);
fprintf('  Simulacion Fuzzy PD completada en %.3f s\n', toc);

% --- Extraer senales ---
t_f  = out_fuzzy.t(:);
e_f  = out_fuzzy.e(:);
de_f = out_fuzzy.de(:);
u_f  = out_fuzzy.u(:);
y_f  = out_fuzzy.y(:);

% --- Guardar datos Fuzzy PD ---
save('fuzzy_control_data.mat', 't_f', 'e_f', 'de_f', 'u_f', 'y_f', 'dt', 'tEnd');
fprintf('  Guardado: fuzzy_control_data.mat\n');

%%
r_vec = ones(N_pts, 1);

figure('Name','PD clasico vs Fuzzy PD', ...
       'NumberTitle','off','Color','w','Position',[50 350 950 520]);

subplot(3,1,1);
plot(t_f, y_f,   'b',  'LineWidth', 2.0); hold on;
plot(t,   y_sim, 'r--','LineWidth', 1.5);
plot(t_f, r_vec, 'k--','LineWidth', 1.0); hold off;
ylabel('$y(t)$'); title('Salida $y(t)$');
legend('Fuzzy PD','PD clasico','Referencia','Location','best'); grid on;
set(gca, 'TickLabelInterpreter', 'latex');

subplot(3,1,2);
plot(t_f, e_f, 'b',  'LineWidth', 1.5); hold on;
plot(t,   e,   'r--','LineWidth', 1.5);
yline(0, 'k--', 'LineWidth', 0.8); hold off;
ylabel('$e(t)$'); title('Error $e(t)$');
legend('Fuzzy PD','PD clasico','Location','best'); grid on;
set(gca, 'TickLabelInterpreter', 'latex');

subplot(3,1,3);
plot(t_f, u_f, 'b',  'LineWidth', 1.5); hold on;
plot(t,   u,   'r--','LineWidth', 1.5); hold off;
ylabel('$u(t)$'); xlabel('Tiempo (s)'); title('Control $u(t)$');
legend('Fuzzy PD','PD clasico','Location','best'); grid on;
set(gca, 'TickLabelInterpreter', 'latex');

sgtitle(sprintf('PD clasico vs Fuzzy PD -- dt=%.3f s,  %d puntos', dt, N_pts));

% --- Retrato de fase e vs de ---
figure('Name','Retrato de fase', ...
       'NumberTitle','off','Color','w','Position',[600 350 500 420]);
plot(e_f, de_f, 'b', 'LineWidth', 1.5); hold on;
plot(e,   de,   'r--','LineWidth', 1.2);
plot(e_f(1),   de_f(1),   'go','MarkerSize',10,'MarkerFaceColor','g');
plot(e_f(end), de_f(end), 'rs','MarkerSize',10,'MarkerFaceColor','r');
hold off;
xlabel('$e(t)$'); ylabel('$\dot{e}(t)$');
title('Retrato de fase $e$ vs $\dot{e}$');
legend('Fuzzy PD','PD clasico','Inicio','Final','Location','best');
grid on;
set(gca, 'TickLabelInterpreter', 'latex');

% --- Superficie FIS + trayectoria de la simulacion ---
figure('Name','Superficie FIS + trayectoria', ...
       'NumberTitle','off','Color','w','Position',[600 50 560 440]);
gensurf(fis_loaded); hold on;
plot3(e_f, de_f, u_f, 'r.', 'MarkerSize', 3);
hold off;
legend('Superficie FIS','Trayectoria','Location','best');
title('$u^*(e,\dot{e})$ -- trayectoria de simulacion');
set(gca, 'TickLabelInterpreter', 'latex');