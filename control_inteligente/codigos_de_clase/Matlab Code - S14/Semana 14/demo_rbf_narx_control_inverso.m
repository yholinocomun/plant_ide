%% demo_rbf_narx_control_inverso.m
% MT5307 - Control Inteligente | Semana 14: Control inverso con RBF
% Estrategia A (inverso directo) para la planta
%       y(k+1) = y(k)/(1 + y(k)^2) + u(k)^3
% 1) Se excita la planta con una APRBS y se guardan los datos.
% 2) Se reordenan los datos: entrada [y(k+1), y(k)] -> objetivo u(k).
% 3) Se entrena una RBF inversa: K-means (centros) + LS (pesos con sesgo).
% 4) En operacion se reemplaza y(k+1) por la referencia yd(k+1).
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

%% 3) Datos reordenados para el modelo inverso
% x(k) = [y(k+1), y(k)]  ->  objetivo T(k) = u(k)
k = 1:N-1;
X = [y(k+1) y(k)];                     % (N-1) x 2  (cada fila es un regresor)
T = u(k);                              % (N-1) x 1

%% 4) Etapa 1 (no supervisada): centros por K-means y ancho global
K = 10;                                % numero de unidades ocultas
[~, C] = kmeans(X, K, 'Replicates', 5);    % C: K x 2, centros en el plano (y+,y)
s = max(pdist(C)) / sqrt(2*K);         % regla heuristica sigma = dmax/sqrt(2K)

%% 5) Etapa 2 (supervisada): pesos por minimos cuadrados
% H(k,j) = exp(-||x(k) - c_j||^2 / (2 s^2))   activaciones
% G = [1 H]: la columna de unos (sesgo) va PRIMERO
H = exp(-pdist2(X, C).^2 / (2*s^2));   % (N-1) x K
G = [ones(numel(k),1) H];              % (N-1) x (K+1)
w = G \ T;                             % w = [w0; w1; ...; wK]
fprintf('K = %d, sigma = %.3f, kappa(G) = %.1f\n', K, s, cond(G));

%% 6) Referencia: escalones dentro del rango de los datos
Ns = 300;                              % numero de pasos de simulacion
yd = zeros(Ns+1,1);
niveles = [0.5 -0.4 0.8 -0.8 0.2];     % 5 escalones de 60 muestras
for i = 1:numel(niveles)
    yd((i-1)*60+1 : i*60) = niveles(i);
end
yd(end) = yd(end-1);                   % ultima muestra = escalon final

%% 7) Lazo de control: inverso RBF vs. inverso exacto
umin = -1;  umax = 1;                  % rango usado en el entrenamiento
yR = zeros(Ns+1,1);  uR = zeros(Ns,1); % con la RBF inversa
yE = zeros(Ns+1,1);  uE = zeros(Ns,1); % con el inverso exacto (referencia)
for kk = 1:Ns
    % --- Ley de control con la RBF: y(k+1) se reemplaza por yd(k+1)
    h = exp(-pdist2([yd(kk+1) yR(kk)], C).^2 / (2*s^2));   % 1 x K
    uR(kk) = [1 h] * w;                % u = w0 + sum_j w_j h_j
    uR(kk) = min(max(uR(kk), umin), umax);           % saturacion
    yR(kk+1) = yR(kk)/(1 + yR(kk)^2) + uR(kk)^3;     % planta

    % --- Inverso exacto: u = cbrt(yd - y/(1+y^2))
    v = yd(kk+1) - yE(kk)/(1 + yE(kk)^2);
    uE(kk) = min(max(nthroot(v, 3), umin), umax);
    yE(kk+1) = yE(kk)/(1 + yE(kk)^2) + uE(kk)^3;
end

%% 8) Resultados
eR = yd(2:end) - yR(2:end);            % error de seguimiento (RBF)
fprintf('RMSE de seguimiento (RBF inversa): %.4f\n', sqrt(mean(eR.^2)));

figure('Color', 'w');
subplot(2,1,1); hold on; grid on;
stairs(0:Ns, yd, 'k--', 'LineWidth', 1.2);
plot(0:Ns, yR, 'b', 'LineWidth', 1.5);
plot(0:Ns, yE, 'g:', 'LineWidth', 1.5);
ylabel('y(k)');
legend('y_d', 'RBF inversa', 'inverso exacto', 'Location', 'best');
title('Control inverso directo (Estrategia A)');

subplot(2,1,2); hold on; grid on;
stairs(0:Ns-1, uR, 'b', 'LineWidth', 1.5);
stairs(0:Ns-1, uE, 'g:', 'LineWidth', 1.5);
xlabel('k'); ylabel('u(k)');
legend('RBF inversa', 'inverso exacto', 'Location', 'best');

%% 9) Fuera del rango de entrenamiento (y en aprox. [-1.5, 1.5])
% Con yd = 3 (muy fuera de lo visto en el entrenamiento) la red "se apaga":
% ninguna gaussiana se activa y u tiende al sesgo w0. La red NO extrapola.
xfuera = [3 0];                        % yd(k+1) = 3, y(k) = 0
hf = exp(-pdist2(xfuera, C).^2 / (2*s^2));
fprintf('\nyd = 3, y = 0: u_RBF = %.3f | u_exacto = %.3f | w0 = %.3f\n', ...
        [1 hf]*w, nthroot(3, 3), w(1));