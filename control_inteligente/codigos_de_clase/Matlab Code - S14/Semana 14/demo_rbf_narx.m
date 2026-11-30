%% demo_rbf_narx.m
% MT5307 - Control Inteligente | Semana 14: RBF-NARX
% Identifica la planta y(k+1) = y(k)/(1 + y(k)^2) + u(k)^3 con una red RBF
% entrenada en dos etapas: K-means (centros) + minimos cuadrados (pesos).
% Notacion de las diapositivas: G = [1 H],  w = [w0; w1; ...; wK]
% Requiere: Statistics and Machine Learning Toolbox (kmeans, pdist, pdist2)

clear; clc; close all;                 % limpia memoria, consola y figuras
rng(1);                                % semilla fija: resultados repetibles

%% 1) Senal de excitacion APRBS (igual que en la Demo 5)
N = 3000;                              % numero total de muestras
u = [];                                % la senal se construye tramo a tramo
while numel(u) < N
    a = 2*rand - 1;                    % amplitud aleatoria en [-1, 1]
    L = randi([3 15]);                 % duracion aleatoria del tramo
    u = [u; a*ones(L,1)];              % agrega el tramo constante
end
u = u(1:N);

%% 2) Simulacion de la planta (experimento)
y = zeros(N,1);                        % condicion inicial y(1) = 0
for k = 1:N-1
    y(k+1) = y(k)/(1 + y(k)^2) + u(k)^3;   % ecuacion de la planta
end
y = y + 0.02*randn(N,1);               % ruido de medicion

%% 3) Datos de entrenamiento y validacion
Ne = 2000;                             % primeras 2000 muestras: entrenamiento
ue = u(1:Ne);      ye = y(1:Ne);
uv = u(Ne+1:end);  yv = y(Ne+1:end);   % ultimas 1000: validacion (no vistas)
Nv = numel(yv);

%% 4) Regresor NARX con ny = nu = 1, d = 1
% x(k) = [y(k-1), u(k-1)]  ->  objetivo T(k) = y(k)
k = 2:Ne;
X = [ye(k-1) ue(k-1)];                 % Nef x 2  (cada fila es un regresor)
T = ye(k);                             % Nef x 1

%% 5) Etapa 1 (no supervisada): centros por K-means y ancho global
K = 10;                                % numero de unidades ocultas
[~, C] = kmeans(X, K, 'Replicates', 5);    % C: K x 2, centros en el plano (y,u)
s = max(pdist(C)) / sqrt(2*K);         % regla heuristica sigma = dmax/sqrt(2K)

%% 6) Etapa 2 (supervisada): pesos por minimos cuadrados
% H(k,j) = exp(-||x(k) - c_j||^2 / (2 s^2))   activaciones
% G = [1 H]: la columna de unos (sesgo) va PRIMERO
H = exp(-pdist2(X, C).^2 / (2*s^2));   % Nef x K
G = [ones(numel(k),1) H];              % Nef x (K+1)
w = G \ T;                             % w = [w0; w1; ...; wK]
fprintf('K = %d, sigma = %.3f, kappa(G) = %.1f\n', K, s, cond(G));

%% 7) Prediccion a un paso (open-loop) en validacion: usa y medida
Xv  = [yv(1:end-1) uv(1:end-1)];       % regresores con la salida real
Hv  = exp(-pdist2(Xv, C).^2 / (2*s^2));
yOL = [yv(1); [ones(Nv-1,1) Hv] * w];  % primera muestra = condicion inicial

%% 8) Simulacion libre (modo paralelo) en validacion: usa su propia salida
yh = zeros(Nv,1);
yh(1) = yv(1);                         % arranca desde la salida medida
for kk = 2:Nv
    h = exp(-pdist2([yh(kk-1) uv(kk-1)], C).^2 / (2*s^2));   % 1 x K
    yh(kk) = [1 h] * w;                % la red se realimenta con yh
end

%% 9) Resultados
fit = @(yr, yp) 100*(1 - norm(yr - yp)/norm(yr - mean(yr)));   % fit en %
fprintf('Fit open-loop  : %5.1f %%\n', fit(yv, yOL));
fprintf('Fit paralelo   : %5.1f %%  (la prueba exigente)\n', fit(yv, yh));

figure('Color', 'w');
plot(yv, 'k'); hold on;
plot(yOL, 'g--');
plot(yh, 'b');
legend('Planta', 'RBF open-loop', 'RBF paralelo');
xlabel('k'); ylabel('y(k)'); xlim([1 300]); grid on;
title(sprintf('RBF-NARX con K = %d', K));

% Datos y centros en el espacio del regresor
figure('Color', 'w');
plot(X(:,2), X(:,1), '.', 'Color', [0.7 0.7 0.7]); hold on;
plot(C(:,2), C(:,1), 'r^', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
xlabel('u(k-1)'); ylabel('y(k-1)'); grid on;
legend('regresores x(k)', 'centros c_j');
title('K-means coloca los centros donde hay datos');

%% 10) Barrido de K: entrenamiento vs. validacion en paralelo
fprintf('\n   K   kappa(G)   fit OL train   fit paralelo val\n');
for Kb = [5 10 20 40]
    [~, Cb] = kmeans(X, Kb, 'Replicates', 5);
    sb = max(pdist(Cb)) / sqrt(2*Kb);
    Gb = [ones(numel(k),1) exp(-pdist2(X, Cb).^2 / (2*sb^2))];   % G = [1 H]
    wb = Gb \ T;
    fitTr = fit(T, Gb * wb);                         % ajuste a un paso (train)
    yb = zeros(Nv,1);  yb(1) = yv(1);                % simulacion en paralelo
    for kk = 2:Nv
        hb = exp(-pdist2([yb(kk-1) uv(kk-1)], Cb).^2 / (2*sb^2));
        yb(kk) = [1 hb] * wb;
    end
    fprintf('  %2d   %8.1f   %10.1f %%   %12.1f %%\n', ...
            Kb, cond(Gb), fitTr, fit(yv, yb));
end

%% 11) Fuera del rango de entrenamiento (u en [-1, 1])
% Con u = 3 la planta da u^3 = 27, pero ninguna gaussiana se activa:
% la RBF devuelve aproximadamente el sesgo w0. La red NO extrapola.
xfuera = [0 3];                        % y(k-1) = 0, u(k-1) = 3
hf = exp(-pdist2(xfuera, C).^2 / (2*s^2));
fprintf('\nu = 3: planta = %.2f | RBF = %.2f | w0 = %.2f\n', ...
        3^3, [1 hf]*w, w(1));