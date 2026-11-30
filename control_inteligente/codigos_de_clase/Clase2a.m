%% ============================================================
%  Clase 2 - MT5307 Control Inteligente
%  T-normas y S-normas sobre los conjuntos difusos A y B
%
%  Aqui A y B son
%  CONJUNTOS difusos sobre el MISMO universo x, y las
%  T-normas/S-normas se evaluan PUNTO A PUNTO:
%
%       mu_{A t B}(x) = mu_A(x)  t  mu_B(x)
%       mu_{A s B}(x) = mu_A(x)  s  mu_B(x)
%
%  Se implementan las 4 T-normas y 4 S-normas de la diapositiva
%  "Ejemplos de T-normas / S-normas" y se grafican con fuente
%  LaTeX en textos, titulos, ejes y leyendas.
% ============================================================

clear; clc; close all;

%% 1. Configuracion de fuente LaTeX para todas las figuras -------
set(groot, 'defaultTextInterpreter', 'latex');
set(groot, 'defaultLegendInterpreter', 'latex');
set(groot, 'defaultAxesTickLabelInterpreter', 'latex');

%% 2. Universo de discurso y definicion de A, B -------------------
% Mismos numeros difusos triangulares del ejemplo de clase.
x = 0:0.01:8;

A_params = [0.5 3 5];   % mu_A: pie=0.5, pico=3, pie=5
B_params = [1   2 7];   % mu_B: pie=1,   pico=2, pie=7

muA = trimf(x, A_params);
muB = trimf(x, B_params);

%% 3. T-normas (generalizacion de la interseccion) -----------------
% 1) Interseccion difusa (minimo de Zadeh)
t_min = min(muA, muB);

% 2) Producto algebraico
t_prod = muA .* muB;

% 3) Producto acotado (Lukasiewicz)
t_bound = max(0, muA + muB - 1);

% 4) Producto drastico
%    mu_A t mu_B = mu_A   si mu_B = 1
%                = mu_B   si mu_A = 1
%                = 0      en cualquier otro caso
t_drastic = zeros(size(x));
t_drastic(muB == 1) = muA(muB == 1);
t_drastic(muA == 1) = muB(muA == 1);

%% 4. S-normas (generalizacion de la union) ------------------------
% 1) Union difusa (maximo de Zadeh)
s_max = max(muA, muB);

% 2) Suma algebraica
s_sum = muA + muB - muA .* muB;

% 3) Suma acotada (Lukasiewicz)
s_bound = min(1, muA + muB);

% 4) Suma drastica
%    mu_A s mu_B = mu_A   si mu_B = 0
%                = mu_B   si mu_A = 0
%                = 1      si mu_A, mu_B > 0
s_drastic = zeros(size(x));
s_drastic(muB == 0) = muA(muB == 0);
s_drastic(muA == 0) = muB(muA == 0);
s_drastic(muA > 0 & muB > 0) = 1;

%% 5. Graficas: T-normas individuales (2x2) ------------------------
figure('Name', 'T-normas');

subplot(2,2,1);
plot(x, muA, '--', x, muB, '--', x, t_min, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Intersecci\''on difusa: $\mu_A\,t\,\mu_B=\min\{\mu_A,\mu_B\}$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,t\,\mu_B$', 'Location', 'best');

subplot(2,2,2);
plot(x, muA, '--', x, muB, '--', x, t_prod, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Producto algebraico: $\mu_A\,t\,\mu_B=\mu_A\cdot\mu_B$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,t\,\mu_B$', 'Location', 'best');

subplot(2,2,3);
plot(x, muA, '--', x, muB, '--', x, t_bound, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Producto acotado: $\mu_A\,t\,\mu_B=\max\{0,\mu_A+\mu_B-1\}$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,t\,\mu_B$', 'Location', 'best');

subplot(2,2,4);
plot(x, muA, '--', x, muB, '--', x, t_drastic, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Producto dr\''astico: $\mu_A\,t\,\mu_B$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,t\,\mu_B$', 'Location', 'best');

sgtitle('Ejemplos de $T$-normas aplicadas a $A$ y $B$');

%% 6. Graficas: S-normas individuales (2x2) ------------------------
figure('Name', 'S-normas');

subplot(2,2,1);
plot(x, muA, '--', x, muB, '--', x, s_max, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Uni\''on difusa: $\mu_A\,s\,\mu_B=\max\{\mu_A,\mu_B\}$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,s\,\mu_B$', 'Location', 'best');

subplot(2,2,2);
plot(x, muA, '--', x, muB, '--', x, s_sum, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Suma algebraica: $\mu_A\,s\,\mu_B=\mu_A+\mu_B-\mu_A\mu_B$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,s\,\mu_B$', 'Location', 'best');

subplot(2,2,3);
plot(x, muA, '--', x, muB, '--', x, s_bound, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Suma acotada: $\mu_A\,s\,\mu_B=\min\{1,\mu_A+\mu_B\}$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,s\,\mu_B$', 'Location', 'best');

subplot(2,2,4);
plot(x, muA, '--', x, muB, '--', x, s_drastic, 'LineWidth', 2);
grid on; ylim([0 1.05]);
title('Suma dr\''astica: $\mu_A\,s\,\mu_B$');
xlabel('$x$'); ylabel('$\mu(x)$');
legend('$\mu_A$', '$\mu_B$', '$\mu_A\,s\,\mu_B$', 'Location', 'best');

sgtitle('Ejemplos de $S$-normas aplicadas a $A$ y $B$');

%% 7. Comparacion conjunta: orden entre T-normas y S-normas --------
% Propiedad general: t_D <= t_LP <= t_P <= t_M   (T-normas)
%                     s_M <= s_P  <= s_LP <= s_D  (S-normas)
figure('Name', 'Comparacion de T-normas');
plot(x, t_drastic, x, t_bound, x, t_prod, x, t_min, 'LineWidth', 2);
grid on; ylim([0 1.05]);
xlabel('$x$'); ylabel('$\mu_A\,t\,\mu_B(x)$');
legend('drastico $t_D$', 'acotado $t_{LP}$', 'producto $t_P$', ...
       'm\''inimo $t_M$', 'Location', 'best');
title('Orden entre $T$-normas: $t_D\le t_{LP}\le t_P \le t_M$');

figure('Name', 'Comparacion de S-normas');
plot(x, s_max, x, s_sum, x, s_bound, x, s_drastic, 'LineWidth', 2);
grid on; ylim([0 1.05]);
xlabel('$x$'); ylabel('$\mu_A\,s\,\mu_B(x)$');
legend('m\''aximo $s_M$', 'suma alg. $s_P$', 'acotada $s_{LP}$', ...
       'dr\''astica $s_D$', 'Location', 'best');
title('Orden entre $S$-normas: $s_M\le s_P\le s_{LP}\le s_D$');

