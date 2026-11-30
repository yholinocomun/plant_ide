%% demo_rbf_ls_simple.m
% MT5307 - Control Inteligente | Semana 14: Redes RBF
% RBF con menos centros que datos (K < N) y sesgo w0:
%   F(x) = w0 + sum_j w_j * h_j(x)
% Entrenamiento en dos etapas:
%   Etapa 1 (no supervisada): ubicar los K centros y el ancho sigma
%   Etapa 2 (supervisada):    pesos [w0; w1; ...; wK] por minimos cuadrados
% Requiere: Statistics and Machine Learning Toolbox (kmeans, pdist)
clear; clc; close all;

%% 1. Datos (los mismos del ejemplo de interpolacion)
x = [0 6 7 8 10]';            % entradas x(k)
d = [0.8 0.2 0.4 0.6 0.3]';   % salidas deseadas d(k)
N = numel(x);

%% 2. Etapa 1: centros y ancho
% Con sesgo hay K+1 incognitas. Para que siga siendo un problema de
% minimos cuadrados (mas ecuaciones que incognitas) se necesita K+1 < N.
% Con N = 5: K = 3 (con K = 4 el sistema es cuadrado e interpola exacto).
K = 3;                        % numero de unidades ocultas

% Opcion A: centros por K-means (agrupa los datos de entrada)
rng(1);                                        % reproducibilidad
[~, C] = kmeans(x, K, 'Replicates', 10);       % C: K x 1
C = sort(C);
% Opcion B: centros equiespaciados en el rango de los datos
% C = linspace(min(x), max(x), K)';

% Ancho comun: regla heuristica sigma = d_max / sqrt(2K)
sigma = max(pdist(C)) / sqrt(2*K);
% sigma = 2;                  % pruebe un ancho menor (ver seccion 4)

fprintf('Centros c_j = %s\n', mat2str(round(C', 2)));
fprintf('Ancho sigma = %.2f\n', sigma);

%% 3. Etapa 2: pesos por minimos cuadrados (con sesgo)
% Gaussiana: elemento (k,j) = exp(-(x(k) - c_j)^2 / (2 sigma^2))
rbf = @(x, c, s) exp(-(x - c').^2 ./ (2*s^2));

H = rbf(x, C, sigma);         % activaciones: N x K
G = [ones(N,1) H];            % columna de unos para el sesgo: N x (K+1)
w = G \ d;                    % solucion LS: minimiza ||G*w - d||^2
% Equivalente: w = pinv(G)*d  o  w = (G'*G) \ (G'*d)
w0 = w(1);                    % sesgo: nivel base de la salida
wj = w(2:end);                % pesos de las K gaussianas

disp('Matriz G = [1  H]:');   disp(round(G, 3));
fprintf('Sesgo w0 = %.3f\n', w0);
disp('Pesos w_j:');           disp(round(wj', 3));

%% 4. Numero de condicion
% kappa ~ 1: bien condicionado; kappa >> 1: pequenos errores en d
% producen grandes cambios en w.
% Si sigma es grande, cada gaussiana es casi constante sobre los datos y
% se parece a la columna de unos: el sesgo y las gaussianas compiten
% y kappa crece. Compare con y sin sesgo:
fprintf('kappa(H) sin sesgo = %.1f\n', cond(H));
fprintf('kappa(G) con sesgo = %.1f\n', cond(G));

%% 5. Error en los datos
% Con K+1 < N no hay interpolacion exacta: queda un error residual.
e = d - G*w;
fprintf('Error por dato: %s\n', mat2str(round(e', 3)));
fprintf('Error maximo    = %.3f\n', max(abs(e)));

%% 6. Grafica
xx  = linspace(-0.5, 10.5, 500)';
Hxx = rbf(xx, C, sigma);      % cada columna es h_j(x)
Fxx = w0 + Hxx * wj;          % F(x) = w0 + sum_j w_j h_j(x)

figure('Color', 'w'); hold on; grid on;
h1 = plot(xx, Hxx .* wj', '--', 'Color', [0.6 0.6 0.6]); % w_j * h_j(x)
h2 = yline(w0, ':', 'Color', [0.2 0.6 0.2], 'LineWidth', 1.5); % sesgo
h3 = plot(xx, Fxx, 'b', 'LineWidth', 2);                 % F(x)
h4 = plot(x, d, 'ro', 'MarkerFaceColor', 'r');           % datos
h5 = plot(C, zeros(K,1), 'k^', 'MarkerFaceColor', 'k');  % centros
xlabel('x'); ylabel('F(x)');
legend([h1(1) h2 h3 h4 h5], 'w_j h_j(x)', 'w_0', 'F(x)', 'datos', ...
    'centros', 'Location', 'north');
title(sprintf('K = %d, \\sigma = %.2f, w_0 = %.2f, \\kappa = %.1f', ...
    K, sigma, w0, cond(G)));