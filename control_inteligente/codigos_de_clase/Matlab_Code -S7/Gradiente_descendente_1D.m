%% Gradiente Descendente en 1D -- Sensibilidad al Punto Inicial
% Ilustra como la convergencia de un metodo basado en gradiente depende
% del punto de inicio x0 cuando f tiene mas de un optimo local en el
% intervalo de busqueda.
%
% Funcion de ejemplo (pozo doble asimetrico):
%   f(x)  = x^4 - 8 x^2 + 2x
%   f'(x) = 4x^3 - 16x + 2
%
% f tiene tres puntos estacionarios en el intervalo de trabajo:
%   x* ~ -2.056  -> MINIMO GLOBAL
%   x* ~  0.126  -> maximo local (separa las dos cuencas de atraccion)
%   x* ~  1.930  -> minimo LOCAL (no global)
%
% El script corre gradiente descendente desde varios x0 (incluyendo dos
% puntos muy cercanos entre si, a ambos lados del maximo local) y muestra
% que terminan en optimos distintos.

clear; clc; close all;

%% 1) Definicion del problema ---------------------------------------------
f      = @(x) x.^4 - 8*x.^2 + 2*x;
fprime = @(x) 4*x.^3 - 16*x + 2;

xmin = -3.0;  xmax = 2.5;            % intervalo de busqueda / graficado

% Puntos estacionarios exactos (raices de f'), solo como referencia
raicesFp   = roots([4 0 -16 2]);
raicesFp   = sort(real(raicesFp(abs(imag(raicesFp)) < 1e-8)));
segundaDer = 12*raicesFp.^2 - 16;

minIdx            = find(segundaDer > 0);
[~, gIdxRel]      = min(f(raicesFp(minIdx)));
idxGlobal         = minIdx(gIdxRel);
idxLocal          = setdiff(minIdx, idxGlobal);

fprintf('Puntos estacionarios de f (referencia analitica):\n');
for i = 1:numel(raicesFp)
    if segundaDer(i) > 0
        tipo = 'minimo';
    else
        tipo = 'maximo';
    end
    fprintf('  x* = %8.4f   f(x*) = %9.4f   (%s)\n', ...
        raicesFp(i), f(raicesFp(i)), tipo);
end

%% 2) Gradiente descendente ------------------------------------------------
alpha = 0.01;      % tasa de aprendizaje (fija)
tol   = 1e-6;      % criterio de parada: |f'(x_k)| < tol
kmax  = 500;       % maximo de iteraciones

% Puntos de inicio a comparar: incluye un par muy cercano (0.10 / 0.15)
% a ambos lados del maximo local (~0.126) para mostrar la sensibilidad.
x0_list = [-2.80, -1.00, 0.10, 0.15, 2.30];

colores    = lines(numel(x0_list));
resultados = struct('x0', {}, 'xk', {}, 'fk', {}, 'iters', {});

% Regla de gradiente descendente: x_{k+1} = x_k - alpha*f'(x_k),
% hasta que |f'(x_k)| < tol o se alcancen kmax iteraciones.
for i = 1:numel(x0_list)
    xk    = zeros(kmax + 1, 1);
    xk(1) = x0_list(i);
    for k = 1:kmax
        g = fprime(xk(k));
        if abs(g) < tol
            xk = xk(1:k);
            break;
        end
        xk(k+1) = xk(k) - alpha*g;
    end
    xk = xk(:);

    resultados(i).x0    = x0_list(i);
    resultados(i).xk    = xk;
    resultados(i).fk    = f(xk);
    resultados(i).iters = numel(xk) - 1;
end

fprintf('\n%8s %10s %10s %8s\n', 'x0', 'x*', 'f(x*)', 'iters');
for i = 1:numel(resultados)
    fprintf('%8.3f %10.4f %10.4f %8d\n', resultados(i).x0, ...
        resultados(i).xk(end), resultados(i).fk(end), resultados(i).iters);
end

%% 3) Figura 1 -- trayectorias sobre f(x) ----------------------------------
xx = linspace(xmin, xmax, 800);

figure('Color', 'w'); hold on; box on;
plot(xx, f(xx), 'k-', 'LineWidth', 1.5, 'DisplayName', '$f(x)$');

for i = 1:numel(resultados)
    xk = resultados(i).xk;
    fk = resultados(i).fk;
    plot(xk, fk, '-o', 'Color', colores(i,:), 'MarkerSize', 4, ...
        'MarkerFaceColor', colores(i,:), 'LineWidth', 1.0, ...
        'DisplayName', sprintf('$x_0=%.2f$', resultados(i).x0));
    plot(xk(1), fk(1), 's', 'Color', colores(i,:), 'MarkerSize', 8, ...
        'MarkerFaceColor', 'w', 'LineWidth', 1.5, 'HandleVisibility', 'off');
end

plot(raicesFp(idxGlobal), f(raicesFp(idxGlobal)), 'p', 'MarkerSize', 14, ...
    'MarkerFaceColor', [0.20 0.60 0.20], 'MarkerEdgeColor', 'k', ...
    'DisplayName', 'Minimo global');
plot(raicesFp(idxLocal), f(raicesFp(idxLocal)), 'p', 'MarkerSize', 14, ...
    'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k', ...
    'DisplayName', 'Minimo local (no global)');

xlabel('$x$', 'Interpreter', 'latex');
ylabel('$f(x)$', 'Interpreter', 'latex');
title('Gradiente descendente: la trayectoria depende de $x_0$', ...
    'Interpreter', 'latex');
legend('Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');
xlim([xmin xmax]);

%% 4) Figura 2 -- convergencia de f(x_k) por iteracion ---------------------
iterMax = max([resultados.iters]);

figure('Color', 'w'); hold on; box on;
for i = 1:numel(resultados)
    fk = resultados(i).fk;
    plot(0:numel(fk)-1, fk, '-o', 'Color', colores(i,:), 'MarkerSize', 3, ...
        'LineWidth', 1.2, 'DisplayName', sprintf('$x_0=%.2f$', resultados(i).x0));
end
plot([0 iterMax], f(raicesFp(idxGlobal))*[1 1], 'k--', 'LineWidth', 1, ...
    'DisplayName', 'Minimo global');
plot([0 iterMax], f(raicesFp(idxLocal))*[1 1], 'k:', 'LineWidth', 1, ...
    'DisplayName', 'Minimo local');

xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('$f(x_k)$', 'Interpreter', 'latex');
title('Convergencia de $f(x_k)$ segun el punto de inicio', ...
    'Interpreter', 'latex');
legend('Location', 'best', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');