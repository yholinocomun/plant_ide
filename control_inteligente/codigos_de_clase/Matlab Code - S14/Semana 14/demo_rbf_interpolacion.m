%% demo_rbf_interpolacion.m
% MT5307 - Control Inteligente | Semana 14: Redes RBF
% Ejemplo de clase: interpolacion con funciones de base radial gaussianas.
%   Parte 1: interpolacion exacta (K = N, un centro en cada dato)
%   Parte 2: efecto del ancho sigma en el numero de condicion
%   Parte 3: K < N centros (K-means o equiespaciados) + minimos cuadrados
% Requiere: Statistics and Machine Learning Toolbox (kmeans, pdist)

clear; clc; close all;

%% 1. Datos del problema
x = [0 6 7 8 10]';            % entradas x(k)   (vector columna)
d = [0.8 0.2 0.4 0.6 0.3]';   % salidas deseadas d(k)
N = numel(x);

% Funcion de base radial gaussiana.
% Devuelve una matriz de tamano numel(x) x numel(c):
%   elemento (k,j) = exp( -(x(k) - c(j))^2 / (2 sigma^2) )
% (x - c' usa expansion implicita: columna menos fila -> matriz)
rbf = @(x, c, sigma) exp(-(x - c').^2 ./ (2*sigma^2));

%% 2. Parte 1 - Interpolacion exacta (K = N, c_j = x(j))
sigma = 1;
C     = x;                    % un centro en cada dato

Phi = rbf(x, C, sigma);       % matriz de interpolacion N x N
w   = Phi \ d;                % resuelve Phi*w = d  (no usar inv(Phi)*d)

disp('Matriz de interpolacion Phi (sigma = 1):');
disp(round(Phi, 3));
disp('Pesos w = Phi \ d:');
disp(w');

% Numero de condicion: mide cuanto se amplifican los errores de d en w.
%   kappa ~ 1   -> sistema bien condicionado
%   kappa >> 1  -> pequenos cambios en d producen grandes cambios en w
fprintf('Numero de condicion kappa(Phi) = %.1f\n', cond(Phi));

% Verificacion: la red debe pasar exactamente por los datos
fprintf('Error maximo en los datos      = %.2e\n\n', max(abs(Phi*w - d)));

% Aporte de cada unidad oculta en x = 7 (dato k = 3, d = 0.4)
aporte = w' .* rbf(7, C, sigma);
fprintf('Aportes w_j*h_j(7): %s  -> suma = %.3f\n\n', ...
        mat2str(round(aporte, 3)), sum(aporte));

%% 3. Parte 2 - Efecto del ancho sigma
% Al crecer sigma, las gaussianas de los centros 6, 7 y 8 se solapan
% mucho: las columnas de Phi se parecen y el sistema se mal condiciona.
sigmas = [0.5 1 2 3];
fprintf('  sigma    kappa(Phi)    max|w_j|\n');
for s = sigmas
    Phi_s = rbf(x, C, s);
    w_s   = Phi_s \ d;
    fprintf('  %4.1f   %10.1f   %9.2f\n', s, cond(Phi_s), max(abs(w_s)));
end
fprintf('\n');

%% 4. Graficas de la Parte 1 y 2
xx = linspace(-0.5, 10.5, 500)';     % malla fina para dibujar F(x)

figure('Name', 'Interpolacion RBF', 'Color', 'w');

% (a) F(x) como suma de gaussianas ponderadas (sigma = 1)
subplot(1,2,1); hold on; grid on;
Hxx = rbf(xx, C, sigma);             % 500 x 5: cada columna es h_j(x)
plot(xx, Hxx .* w', '--', 'Color', [0.6 0.6 0.6]);   % w_j*h_j(x)
plot(xx, Hxx * w, 'b', 'LineWidth', 2);              % F(x) = suma
plot(x, d, 'ro', 'MarkerFaceColor', 'r');
xlabel('x'); ylabel('F(x)');
title('\sigma = 1: F(x) = \Sigma w_j h_j(x)');

% (b) Comparacion sigma = 1 vs sigma = 2
subplot(1,2,2); hold on; grid on;
w2 = rbf(x, C, 2) \ d;
plot(xx, rbf(xx, C, 1) * w,  'b',   'LineWidth', 2);
plot(xx, rbf(xx, C, 2) * w2, 'r--', 'LineWidth', 2);
plot(x, d, 'ko', 'MarkerFaceColor', 'k');
xlabel('x'); ylabel('F(x)');
legend('\sigma = 1', '\sigma = 2', 'datos', 'Location', 'north');
title('Ambas interpolan, con pesos muy distintos');

%% 5. Parte 3 - Menos centros que datos (K < N) + minimos cuadrados
% En la practica N es grande y no se pone un centro por dato.
% Etapa 1 (no supervisada): ubicar K centros.
% Etapa 2 (supervisada):    pesos por minimos cuadrados.
K = 3;

% --- Opcion A: centros por K-means (agrupa los datos de entrada) ---
rng(1);                                        % reproducibilidad
[~, Ck] = kmeans(x, K, 'Replicates', 10);      % Ck: K x 1
Ck = sort(Ck);                                 % ordenar para leerlos

% --- Opcion B: centros equiespaciados en el rango de los datos ---
% Ck = linspace(min(x), max(x), K)';

% Ancho comun por la regla heuristica sigma = d_max / sqrt(2K)
sigmaK = max(pdist(Ck)) / sqrt(2*K);

G  = rbf(x, Ck, sigmaK);      % N x K: matriz rectangular (5 x 3)
wK = G \ d;                   % solucion de minimos cuadrados (QR)
% Equivalente: wK = pinv(G)*d  o  (G'*G) \ (G'*d)

fprintf('K = %d centros: %s, sigma = %.2f\n', K, mat2str(round(Ck', 2)), sigmaK);
fprintf('Pesos LS: %s\n', mat2str(round(wK', 3)));
fprintf('kappa(G) = %.1f\n', cond(G));
% Con K < N ya NO hay interpolacion exacta: queda un error residual
fprintf('Error maximo en los datos = %.3f\n', max(abs(G*wK - d)));

figure('Name', 'RBF con K < N', 'Color', 'w'); hold on; grid on;
plot(xx, rbf(xx, Ck, sigmaK) * wK, 'b', 'LineWidth', 2);
plot(x, d, 'ro', 'MarkerFaceColor', 'r');
plot(Ck, zeros(K,1), 'k^', 'MarkerFaceColor', 'k');  % ubicacion de centros
xlabel('x'); ylabel('F(x)');
legend('F(x) por LS', 'datos', 'centros', 'Location', 'north');
title(sprintf('K = %d centros, \\sigma = %.2f', K, sigmaK));

%% Preguntas para la clase
% 1. Cambie sigma a 2 y 3 en la Parte 1: que pasa con kappa y con w?
% 2. En la Parte 3, active la Opcion B: cambian los centros y el error?
% 3. Con K = 5 y K-means, donde quedan los centros? Compare con la Parte 1.