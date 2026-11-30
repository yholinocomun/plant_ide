%% Pattern Search en MATLAB -- patternsearch()
% Minimiza f(x1,x2) = (x1-3)^2 + (x2-2)^2 + sin(3*x1) + cos(x2)
% sobre x1,x2 en [-5,5], partiendo de x0 = [0,0].
%
% Requiere el Global Optimization Toolbox (funcion patternsearch).

clear; clc; close all;

%% 1) Definicion del problema --------------------------------------------
fun = @(x) (x(1)-3)^2 + (x(2)-2)^2 + sin(3*x(1)) + cos(x(2));

x0 = [0, 0];
lb = [-5, -5];
ub = [ 5,  5];

%% 2) Opciones -- se registra el historial con una funcion de salida ------
% patternsearch no devuelve el historial de iteraciones directamente;
% se captura mediante 'OutputFcn', que el algoritmo llama en cada paso.
opts = optimoptions('patternsearch', ...
    'MeshTolerance', 1e-6, ...
    'MaxIterations',  500, ...
    'Display',       'iter', ...
    'OutputFcn',     @registrarHistorial);

%% 3) Ejecutar patternsearch ------------------------------------------------
[x, fval, flag, out] = patternsearch(fun, x0, [], [], [], [], lb, ub, [], opts);

fprintf('\n--- Resultado ---\n');
fprintf('x*    = [%.4f, %.4f]\n', x(1), x(2));
fprintf('f(x*) = %.4f\n', fval);
fprintf('flag  = %d (%s)\n', flag, interpretarFlag(flag));
fprintf('iteraciones = %d, evaluaciones de f = %d\n', out.iterations, out.funccount);

%% 4) Recuperar el historial guardado por la funcion de salida ------------
global historialIter historialFval historialMesh historialX
iters  = historialIter;
fvals  = historialFval;
meshes = historialMesh;
xTraj  = historialX(:,1);
yTraj  = historialX(:,2);

%% 5) Figura 1 -- curvas de nivel de f y trayectoria de busqueda -----------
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
plot(x0(1), x0(2), 's', 'MarkerSize', 12, ...
    'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
plot(x(1), x(2), 'p', 'MarkerSize', 16, ...
    'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k', 'LineWidth', 1);

xlabel('$x_1$', 'Interpreter', 'latex');
ylabel('$x_2$', 'Interpreter', 'latex');
title('Curvas de nivel de $f$ y trayectoria de patternsearch', 'Interpreter', 'latex');
legend('Trayectoria de busqueda', 'Punto inicial $x_0$', 'Optimo $x^*$', ...
    'Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');
axis equal;
xlim([lb(1) ub(1)]); ylim([lb(2) ub(2)]);

%% 6) Figura 2 -- convergencia de f(x_k) y tamano de malla -----------------
figure('Color', 'w');

subplot(2,1,1); hold on; box on;
plot(iters, fvals, '-o', 'Color', [0 0.447 0.741], ...
    'MarkerSize', 4, 'LineWidth', 1.2);
xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('$f(\mathbf{x}_k)$', 'Interpreter', 'latex');
title('Convergencia del valor de la funcion objetivo', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

subplot(2,1,2); hold on; box on;
semilogy(iters, meshes, '-o', 'Color', [0.85 0.33 0.10], ...
    'MarkerSize', 4, 'LineWidth', 1.2);
xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('Tamano de malla $\Delta_k$', 'Interpreter', 'latex');
title('Reduccion del tamano de malla', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

%% ==========================================================================
%  Funciones locales
%  ==========================================================================
function [stop, options, optchanged] = registrarHistorial(optimvalues, options, flag)
% Funcion de salida de patternsearch: guarda x, f(x) y el tamano de malla
% de cada iteracion en variables globales para graficarlas despues.
    global historialIter historialFval historialMesh historialX
    stop = false;
    optchanged = false;

    switch flag
        case 'init'
            historialIter = [];
            historialFval = [];
            historialMesh = [];
            historialX    = [];
        case 'iter'
            historialIter(end+1) = optimvalues.iteration;
            historialFval(end+1) = optimvalues.fval;
            historialMesh(end+1) = optimvalues.meshsize;
            historialX(end+1, :) = optimvalues.x(:)';
    end
end

function texto = interpretarFlag(flag)
% Traduce el codigo de salida de patternsearch (ver tabla de la diapositiva).
    switch flag
        case 1
            texto = 'tolerancia de malla alcanzada';
        case 2
            texto = 'tolerancia de paso alcanzada';
        case 3
            texto = 'tolerancia de la funcion alcanzada';
        case 0
            texto = 'maximo de iteraciones alcanzado';
        case -1
            texto = 'detenido por el usuario';
        otherwise
            texto = 'codigo no reconocido';
    end
end