%% ================================================================
%  Caso de Estudio -- Sintonizacion de PID con Algoritmos Geneticos
%  Planta:  G(s) = 10 / (s^2 + 3s + 2)
%
%  Genera las dos figuras usadas en las diapositivas:
%    fig_pid_step.png  -> "Respuesta al Escalon -- Z-N vs. AG-PID"
%    fig_pid_conv.png  -> "Convergencia del AG" (Implementacion en MATLAB)
%
%  Requiere: Control System Toolbox, Global Optimization Toolbox
% ================================================================
clear; clc; close all
rng(42)   % reproducibilidad -- ver diapositiva "Resultados y Observaciones"

%% 0) Interprete LaTeX por defecto para TODAS las figuras ---------
%    (titulos, ejes, leyendas y ticklabels de todo el script)
set(groot, 'defaultTextInterpreter',           'latex');
set(groot, 'defaultAxesTickLabelInterpreter',  'latex');
set(groot, 'defaultLegendInterpreter',         'latex');

%% 1) Planta ------------------------------------------------------
G = tf(10, [1 3 2]);              % G(s) = 10 / (s^2+3s+2)
t = 0:0.01:15;                    % vector de tiempo de simulacion

%% 2) Controlador base: Ziegler-Nichols ---------------------------
%  G(s) es de 2do orden con todos los coeficientes positivos: bajo
%  control P puro nunca cruza el eje imaginario (Routh-Hurwitz
%  siempre estable), asi que el metodo de ganancia ultima no aplica.
%  Estas ganancias se obtuvieron con el metodo de la curva de
%  reaccion (lazo abierto) y son las reportadas en la tabla
%  "Comparacion de metodos" de la diapositiva de resultados.
Kp_zn = 5.40;  Ki_zn = 3.60;  Kd_zn = 2.02;
C_zn  = pid(Kp_zn, Ki_zn, Kd_zn);
T_zn  = feedback(C_zn*G, 1);

%% 3) Sintonizacion con AG (minimizando ITAE) ---------------------
lb = [0  0  0];
ub = [20 10 5];

opts = optimoptions('ga', ...
    'PopulationSize',    50, ...
    'MaxGenerations',    100, ...
    'EliteCount',        5, ...
    'CrossoverFraction', 0.8, ...
    'PlotFcn',           @gaplotbestf, ...
    'Display',           'iter');

[theta_ga, Jopt] = ga(@fitness_pid, 3, [],[],[],[], lb, ub, [], opts);
convFig = gcf;   % 'PlotFcn' deja la figura de convergencia como la activa

Kp_ga = theta_ga(1);  Ki_ga = theta_ga(2);  Kd_ga = theta_ga(3);
C_ga  = pid(Kp_ga, Ki_ga, Kd_ga);
T_ga  = feedback(C_ga*G, 1);

fprintf('\n--- Ganancias optimizadas por el AG ---\n');
fprintf('Kp = %.2f   Ki = %.2f   Kd = %.2f   (J_ITAE = %.2f)\n\n', ...
        Kp_ga, Ki_ga, Kd_ga, Jopt);

%% 4) Figura 1 -- Respuesta al escalon (fig_pid_step.png) ---------
figure('Color', 'w', 'Position', [100 100 780 480]);
[y_zn, t_zn] = step(T_zn, t);
[y_ga, t_ga] = step(T_ga, t);
plot(t_zn, y_zn, 'LineWidth', 1.8); hold on
plot(t_ga, y_ga, 'LineWidth', 1.8);
yline(1, '--', 'Color', [0.45 0.45 0.45]);
grid on
xlabel('Tiempo (s)');
ylabel('$y(t)$');
title('Respuesta al escal\''on unitario');
legend({'Ziegler-Nichols', 'AG-ITAE'}, 'Location', 'southeast');
set(gca, 'FontSize', 12);
exportgraphics(gcf, 'fig_pid_step.png', 'Resolution', 200);

%% 5) Figura 2 -- Convergencia del AG (fig_pid_conv.png) ----------
figure(convFig);
set(convFig, 'Color', 'w', 'Position', [100 100 640 440]);
title('Convergencia del AG');
xlabel('Generaci\''on');
ylabel('$J_{\mathrm{ITAE}}$');
legend({'Mejor individuo', 'Media de la poblaci\''on'}, 'Location', 'northeast');
set(gca, 'FontSize', 12);
exportgraphics(convFig, 'fig_pid_conv.png', 'Resolution', 200);

%% 6) Metricas de desempeno (para actualizar la tabla de resultados)
info_zn = stepinfo(T_zn);
info_ga = stepinfo(T_ga);
J_zn    = itae_score(T_zn, t);
J_ga    = itae_score(T_ga, t);

fprintf('%-16s %10s %10s\n', 'Metrica', 'Z-N', 'AG-ITAE');
fprintf('%-16s %10.2f %10.2f\n', 'J_ITAE',      J_zn,               J_ga);
fprintf('%-16s %10.1f %10.1f\n', 'Mp (%)',       info_zn.Overshoot,  info_ga.Overshoot);
fprintf('%-16s %10.2f %10.2f\n', 'ts (s)',       info_zn.SettlingTime, info_ga.SettlingTime);
fprintf('\nNota: estos valores son los reales de esta corrida -- \n');
fprintf('actualiza la tabla "Comparacion de metodos" de la diapositiva\n');
fprintf('con estos numeros (los que aparecen ahi son ilustrativos).\n');

%% ================= Funciones locales =====================
function J = fitness_pid(params)
    % Misma funcion que aparece en la diapositiva "Implementacion en MATLAB"
    Kp = params(1); Ki = params(2); Kd = params(3);
    G  = tf(10, [1 3 2]);
    C  = pid(Kp, Ki, Kd);
    T  = feedback(C*G, 1);
    t  = (0:0.01:15)';         % columna: step() devuelve y como columna
    y  = step(T, t);           % con t columna, y sale columna -> mismo tamano
    e  = 1 - y;
    J  = trapz(t, t.*abs(e));  % t y e ya son columnas -> J es escalar
    if any(abs(y) > 10) || any(isnan(y))
        J = 1e6;
    end
end

function J = itae_score(T, t)
    y = step(T, t);
    e = 1 - y(:);
    J = trapz(t(:), t(:).*abs(e));
end