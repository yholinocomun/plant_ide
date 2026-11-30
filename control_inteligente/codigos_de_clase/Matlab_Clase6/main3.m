%% ================================================================
%  Control PD Difuso Sugeno (consecuente singleton) -- Planta G(s) = 1/(s(s+5))
%  MT5307 - Control Inteligente
%  Version: mismo ejemplo que fuzzy_PD_control_design_uniforme.m,
%           pero la salida ya no se defuzzifica sobre conjuntos
%           difusos (Mamdani, trapmf/trimf + centroide): cada regla
%           tiene un consecuente SINGLETON A_{i,j}, calculado de
%           forma algebraica a partir de las ganancias Kp, Kd del
%           PD clasico (mismas obtenidas con pidtune):
%
%               FR^{(i,j)}: IF e es TE_i AND de es TDE_j
%                           THEN u es A_{i,j}
%               A_{i,j} = Kp*c_i^{e} + Kd*c_j^{de}
%
%           Esta es la version de 2 entradas (P,D) de la formula
%           A_q = Kp*c_i^e + Ki*c_j^{eI} + Kd*c_k^{de} vista en el
%           apendice de PID Sugeno continuo -- aqui sin termino
%           integral (I), consistente con que esta planta ya tiene
%           un polo en el origen y en todo el curso se trabaja como
%           PD, no PID, para este ejemplo.
%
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
%
%    2) Con el RANGO de esa data (e, de) construye los conjuntos
%       difusos de ENTRADA mediante Estrategia 1 (distribucion
%       uniforme, l=5 centros equiespaciados) + Estrategia 2
%       (solapamiento controlado, semiancho w = paso entre centros
%       => cruce en mu=0.5), exactamente igual que en la version
%       Mamdani. El universo de cada senal es simetrico
%       [-max|x|, max|x|] => c_3 = 0 en ambas entradas.
%
%    3) Calcula el singleton A_{i,j} = Kp*c_i^e + Kd*c_j^{de} para
%       cada una de las l^2 = 25 reglas (i,j = 1..5) y arma un FIS
%       Sugeno (sugfis) con 25 funciones de membresia 'constant' en
%       la salida -- una por regla, sin tabla de reglas por
%       etiqueta: la antisimetria y la agresividad diagonal salen
%       solas de la formula (c_i^e, c_j^{de} son antisimetricas
%       alrededor de 0 por construccion).
%
%    4) Verifica equilibrio (A_{3,3} debe ser 0 exacto, ya que
%       c_3^e = c_3^{de} = 0), exporta a 'fuzzy.fis' y simula en el
%       modelo Simulink 'fuzzy_controlPD' (mismo bloque "Fuzzy
%       Logic Controller" que lee fuzzy.fis con readfis -- Sugeno y
%       Mamdani son intercambiables para ese bloque, no requiere
%       cambios en el modelo). Compara contra el PD clasico y,
%       opcionalmente, contra el Fuzzy PD Mamdani ya generado.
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
fprintf('  Estas mismas Kp, Kd se usan mas abajo para calcular los singletons A_{i,j}.\n');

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

%% Particiones de ENTRADA: distribucion uniforme + solapamiento controlado
%  Estrategia 1: l=5 centros equiespaciados sobre [xmin,xmax]:
%     c_i = xmin + (i-1)*(xmax-xmin)/(l-1),  i=1..l  (c_1=xmin, c_l=xmax)
%  Estrategia 2: semiancho w = paso entre centros = (xmax-xmin)/(l-1)
%     -> conjuntos vecinos cruzan en mu=0.5, particion de la unidad.
%  Universo simetrico [-max|x|, max|x|] -> el centro medio (ZE) cae
%  exactamente en 0 para AMBAS entradas -> A_{3,3} = Kp*0 + Kd*0 = 0
%  garantizado por construccion (no hace falta forzarlo aparte).
l = 5;
re  = [-max(abs(e)),  max(abs(e))];
rde = [-max(abs(de)), max(abs(de))];

ce  = linspace(re(1),  re(2),  l);
cde = linspace(rde(1), rde(2), l);

fprintf('  Centros de entrada: ce(3)=%.3g  cde(3)=%.3g  (deben ser ~0)\n', ce(3), cde(3));

%% Calculo algebraico de los singletons A_{i,j} = Kp*c_i^e + Kd*c_j^{de}
%  Un valor DISTINTO por cada una de las l^2 = 25 reglas -- no se
%  reutilizan 5 conjuntos de salida como en la version Mamdani.
Aq_all = zeros(l, l);
for i = 1:l
    for j = 1:l
        Aq_all(i, j) = Kp*ce(i) + Kd*cde(j);
    end
end

% Verificacion de antisimetria: A_{i,j} debe ser exactamente
% -A_{l+1-i, l+1-j} porque ce y cde son antisimetricas alrededor de 0.
check_antisym = max(max(abs(Aq_all + rot90(Aq_all, 2))));
fprintf('  Verificacion de antisimetria: max|A_{i,j}+A_{l+1-i,l+1-j}| = %.3g (debe ser ~0)\n', ...
        check_antisym);

% Universo de salida = rango efectivo de los singletons (simetrico)
ru = [-max(abs(Aq_all(:))), max(abs(Aq_all(:)))];

%%
%  Construccion del FIS Sugeno (consecuente singleton)
%  Entradas : e (error),  de (derivada del error)  -- identicas a Mamdani
%  Salida   : u (senal de control) -- 25 singletons, uno por regla
fis = sugfis('Name', 'fuzzy_PD_singleton');
% AND: min o producto son ambas validas (coinciden en los cruces
% mu=0.5 por construccion); se usa producto, habitual en Sugeno.
fis.AndMethod             = 'prod';
fis.DefuzzificationMethod = 'wtaver';   % promedio ponderado: u* = sum(alpha_q*A_q)/sum(alpha_q)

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

% --- Output: u -- 25 singletons (uno por regla) ---
fis = addOutput(fis, ru, 'Name', 'u');

ruleList = zeros(l*l, 5);
idx = 1;
for i = 1:l
    for j = 1:l
        Aq  = Aq_all(i, j);
        fis = addMF(fis, 'u', 'constant', Aq, 'Name', sprintf('A%d', idx));
        ruleList(idx, :) = [i, j, idx, 1, 1];   % [e, de, u, peso, AND]
        idx = idx + 1;
    end
end
fis = addRule(fis, ruleList);

fprintf('  FIS Sugeno creado: %d inputs, %d output, %d reglas (consecuente singleton)\n', ...
        numel(fis.Inputs), numel(fis.Outputs), numel(fis.Rules));

% --- Figura: MFs ---
figure('Name','Funciones de Membresia (Sugeno)', ...
'NumberTitle','off','Color','w','Position',[50 400 900 280]);
subplot(1,3,1); plotmf(fis,'input',1);  title('MFs -- $e$');
set(gca, 'TickLabelInterpreter', 'latex');
subplot(1,3,2); plotmf(fis,'input',2);  title('MFs -- $\dot{e}$');
set(gca, 'TickLabelInterpreter', 'latex');
% plotmf no soporta salidas Sugeno ("Plotting output membership functions
% for Sugeno systems not supported"): en vez de eso, se muestra Aq_all
% como mapa de calor -- mas informativo, ademas revela directamente el
% patron diagonal-agresivo/antisimetrico de los 25 singletons.
subplot(1,3,3);
imagesc(1:l, 1:l, Aq_all);
axis xy square; colorbar;
xlabel('$j$ ($\dot e$)'); ylabel('$i$ ($e$)');
xticks(1:l); yticks(1:l);
xticklabels({'LN','N','ZE','P','LP'}); yticklabels({'LN','N','ZE','P','LP'});
title('Singletons $A_{i,j}$ (25 reglas)');
set(gca, 'TickLabelInterpreter', 'latex');
colormap(gca, parula);
sgtitle('Entradas: distribucion uniforme, solapamiento en $\mu=0.5$ -- Salida: consecuente singleton');

%%
% --- Chequeo de equilibrio: (e=0, de=0) debe dar u=0 exacto ---
u_eq = evalfis(fis, [0, 0]);
fprintf('  evalfis(fis,[0,0]) = %.4g  (debe ser ~0; si no, u se integra sin limite)\n', u_eq);
if abs(u_eq) > 1e-6
    warning('El FIS no da u=0 en el equilibrio (u_eq=%.4g). Con G con polo en el origen, esto produce una rampa no acotada en y(t).', u_eq);
end

figure('Name','Superficie FIS (Sugeno)','NumberTitle','off','Color','w');
gensurf(fis);
title('Superficie de control $u^*(e,\dot{e})$ -- consecuente singleton');
xlabel('Error $e$'); ylabel('Derivada del error $\dot{e}$'); zlabel('Control $u$');
set(gca, 'TickLabelInterpreter', 'latex');
colormap parula; grid on;

%%
% Exportacion del FIS (mismo nombre que espera el bloque Fuzzy Logic
% Controller del modelo 'fuzzy_controlPD' -- Sugeno y Mamdani son
% intercambiables para ese bloque, no requiere cambios en Simulink)
writeFIS(fis, 'fuzzy.fis');

% Diagrama FIS
figure('Name','Estructura FIS (Sugeno)','NumberTitle','off','Color','w');
plotfis(fis);
title('Estructura del FIS fuzzy\_PD\_singleton');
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
fprintf('  Simulacion Fuzzy PD Sugeno completada en %.3f s\n', toc);

% --- Extraer senales ---
t_f  = out_fuzzy.t(:);
e_f  = out_fuzzy.e(:);
de_f = out_fuzzy.de(:);
u_f  = out_fuzzy.u(:);
y_f  = out_fuzzy.y(:);

% --- Guardar datos Fuzzy PD Sugeno ---
save('fuzzy_control_data.mat', 't_f', 'e_f', 'de_f', 'u_f', 'y_f', 'dt', 'tEnd');
fprintf('  Guardado: fuzzy_control_data.mat\n');

%%
r_vec = ones(N_pts, 1);
figure('Name','PD clasico vs Fuzzy PD Sugeno (singleton)', ...
'NumberTitle','off','Color','w','Position',[50 350 950 520]);

subplot(3,1,1);
plot(t_f, y_f,   'b',  'LineWidth', 2.0); hold on;
plot(t,   y_sim, 'r--','LineWidth', 1.5);
plot(t_f, r_vec, 'k--','LineWidth', 1.0); hold off;
ylabel('$y(t)$'); title('Salida $y(t)$');
legend('Fuzzy PD Sugeno','PD clasico','Referencia','Location','best'); grid on;
set(gca, 'TickLabelInterpreter', 'latex');

subplot(3,1,2);
plot(t_f, e_f, 'b',  'LineWidth', 1.5); hold on;
plot(t,   e,   'r--','LineWidth', 1.5);
yline(0, 'k--', 'LineWidth', 0.8); hold off;
ylabel('$e(t)$'); title('Error $e(t)$');
legend('Fuzzy PD Sugeno','PD clasico','Location','best'); grid on;
set(gca, 'TickLabelInterpreter', 'latex');

subplot(3,1,3);
plot(t_f, u_f, 'b',  'LineWidth', 1.5); hold on;
plot(t,   u,   'r--','LineWidth', 1.5); hold off;
ylabel('$u(t)$'); xlabel('Tiempo (s)'); title('Control $u(t)$');
legend('Fuzzy PD Sugeno','PD clasico','Location','best'); grid on;
set(gca, 'TickLabelInterpreter', 'latex');

sgtitle(sprintf('PD clasico vs Fuzzy PD Sugeno (singleton) -- dt=%.3f s,  %d puntos', dt, N_pts));

% --- Retrato de fase e vs de ---
figure('Name','Retrato de fase (Sugeno)', ...
'NumberTitle','off','Color','w','Position',[600 350 500 420]);
plot(e_f, de_f, 'b', 'LineWidth', 1.5); hold on;
plot(e,   de,   'r--','LineWidth', 1.2);
plot(e_f(1),   de_f(1),   'go','MarkerSize',10,'MarkerFaceColor','g');
plot(e_f(end), de_f(end), 'rs','MarkerSize',10,'MarkerFaceColor','r');
hold off;
xlabel('$e(t)$'); ylabel('$\dot{e}(t)$');
title('Retrato de fase $e$ vs $\dot{e}$ -- Fuzzy PD Sugeno');
legend('Fuzzy PD Sugeno','PD clasico','Inicio','Final','Location','best');
grid on;
set(gca, 'TickLabelInterpreter', 'latex');

% --- Superficie FIS + trayectoria de la simulacion ---
figure('Name','Superficie FIS + trayectoria (Sugeno)', ...
'NumberTitle','off','Color','w','Position',[600 50 560 440]);
gensurf(fis_loaded); hold on;
plot3(e_f, de_f, u_f, 'r.', 'MarkerSize', 3);
hold off;
legend('Superficie FIS (singleton)','Trayectoria','Location','best');
title('$u^*(e,\dot{e})$ -- trayectoria de simulacion (Sugeno)');
set(gca, 'TickLabelInterpreter', 'latex');