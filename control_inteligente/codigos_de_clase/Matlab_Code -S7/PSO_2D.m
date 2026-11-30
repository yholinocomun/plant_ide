%% PSO en MATLAB -- particleswarm()
% Minimiza f(x1,x2) = (x1-3)^2 + (x2-2)^2 + sin(3*x1) + cos(x2)
% sobre x1,x2 en [-5,5] -- mismo problema que "pattern_search_demo.m",
% ahora resuelto con PSO (particleswarm) en vez de patternsearch, para
% comparar ambos metodos sobre el mismo ejemplo.
%
% Requiere el Global Optimization Toolbox (funcion particleswarm).

clear; clc; close all;

%% 1) Definicion del problema --------------------------------------------
fun = @(x) (x(1)-3)^2 + (x(2)-2)^2 + sin(3*x(1)) + cos(x(2));

nvars = 2;
lb = [-5, -5];
ub = [ 5,  5];

%% 2) Opciones -- se registra el historial con una funcion de salida ------
% particleswarm no devuelve el historial de iteraciones directamente;
% se captura mediante 'OutputFcn', que el algoritmo llama en cada
% iteracion (a diferencia de patternsearch, aqui no hay x0: el enjambre
% se inicializa aleatoriamente dentro de [lb,ub]).
opts = optimoptions('particleswarm', ...
    'SwarmSize',        30, ...
    'MaxIterations',    300, ...
    'InertiaRange',     [0.1, 1.1], ...
    'SelfAdjustment',   1.49, ...
    'SocialAdjustment', 1.49, ...
    'Display',          'iter', ...
    'OutputFcn',        @registrarHistorial);

%% 3) Ejecutar particleswarm ------------------------------------------------
[x, fval, flag, out] = particleswarm(fun, nvars, lb, ub, opts);

fprintf('\n--- Resultado ---\n');
fprintf('x*    = [%.4f, %.4f]\n', x(1), x(2));
fprintf('f(x*) = %.4f\n', fval);
fprintf('flag  = %d (%s)\n', flag, interpretarFlag(flag));
fprintf('iteraciones = %d, evaluaciones de f = %d\n', out.iterations, out.funccount);

%% 4) Recuperar el historial guardado por la funcion de salida ------------
global historialIter historialBestFval historialBestX
iters  = historialIter;
fvals  = historialBestFval;
xTraj  = historialBestX(:,1);
yTraj  = historialBestX(:,2);

%% 5) Figura 1 -- curvas de nivel de f y trayectoria del mejor global ------
[X1, X2] = meshgrid(linspace(lb(1), ub(1), 300), linspace(lb(2), ub(2), 300));
F = (X1-3).^2 + (X2-2).^2 + sin(3*X1) + cos(X2);

figure('Color', 'w'); hold on; box on;
[~, hContour] = contourf(X1, X2, F, 30, 'LineStyle', 'none');
set(hContour, 'HandleVisibility', 'off');
colormap(parula);
cb = colorbar;
cb.TickLabelInterpreter = 'latex';
ylabel(cb, '$f(x_1,x_2)$', 'Interpreter', 'latex');

plot(xTraj, yTraj, '-o', 'Color', 'w', 'MarkerFaceColor', 'r', ...
    'MarkerEdgeColor', 'k', 'MarkerSize', 4, 'LineWidth', 1.2);
plot(xTraj(1), yTraj(1), 's', 'MarkerSize', 12, ...
    'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
plot(x(1), x(2), 'p', 'MarkerSize', 16, ...
    'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k', 'LineWidth', 1);

xlabel('$x_1$', 'Interpreter', 'latex');
ylabel('$x_2$', 'Interpreter', 'latex');
title('Curvas de nivel de $f$ y trayectoria del mejor global (PSO)', 'Interpreter', 'latex');
legend('Trayectoria de $\mathbf{g}_k$', 'Mejor global inicial', 'Optimo $x^*$', ...
    'Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');
axis equal;
xlim([lb(1) ub(1)]); ylim([lb(2) ub(2)]);

%% 6) Figura 2 -- convergencia de f(g_k) -----------------------------------
figure('Color', 'w'); hold on; box on;
plot(iters, fvals, '-o', 'Color', [0 0.447 0.741], ...
    'MarkerSize', 4, 'LineWidth', 1.2);
xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('$f(\mathbf{g}_k)$', 'Interpreter', 'latex');
title('Convergencia del mejor costo global', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

%% ==========================================================================
%  Funciones locales
%  ==========================================================================
function stop = registrarHistorial(optimValues, state)
% Funcion de salida de particleswarm: guarda el mejor costo global
% (bestfval) y la mejor posicion global (bestx) de cada iteracion.
% Nota: a diferencia del OutputFcn de patternsearch, el de particleswarm
% solo devuelve 'stop' (un unico argumento de salida) y no permite
% cambiar las opciones sobre la marcha.
    global historialIter historialBestFval historialBestX
    stop = false;

    switch state
        case 'init'
            historialIter      = [];
            historialBestFval  = [];
            historialBestX     = [];
        case 'iter'
            historialIter(end+1)     = optimValues.iteration;
            historialBestFval(end+1) = optimValues.bestfval;
            historialBestX(end+1,:)  = optimValues.bestx(:)';
    end
end

function texto = interpretarFlag(flag)
% Traduce el codigo de salida de particleswarm (ver tabla de la diapositiva).
    switch flag
        case 1
            texto = 'tolerancia f alcanzada';
        case 0
            texto = 'maximo de iteraciones alcanzado';
        case -1
            texto = 'detenido por el usuario';
        case -2
            texto = 'problema inviable';
        otherwise
            texto = 'codigo no reconocido';
    end
end