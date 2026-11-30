%% demo03_feedforwardnet_simple.m
%  MT5307 - Control Inteligente | Redes Neuronales II
%  Version simplificada: UNA red con early stopping (feedforwardnet).
%  Mismo problema de la Demo 2: f(x) = sin(pi*x) en [-1,1], con ruido.

clear; clc; close all;                   % limpia variables, consola y figuras

%% 1) Datos: T = {x(n), d(n)}, n = 1..N
rng(1);                                  % semilla fija: resultados reproducibles
N     = 500;                              % numero de muestras
sigma = 0.2;                             % desviacion estandar del ruido
X = linspace(-1, 1, N);                  % entradas x(n): 1 x N (una columna = una muestra)
T = sin(pi*X) + sigma*randn(1, N);       % respuestas deseadas d(n) = f(x(n)) + ruido

%% 2) Creacion de la red
H   = 30;                                % neuronas ocultas (red grande a proposito)
net = feedforwardnet(H, 'trainlm');      % MLP 1-H-1, entrenado con Levenberg-Marquardt (batch)
net.layers{1}.transferFcn = 'tansig';    % activacion de la capa oculta: tanh
net.layers{2}.transferFcn = 'purelin';   % activacion de la salida: lineal (regresion)
% Nota: entradas y salidas se normalizan solas a [-1,1] con mapminmax

%% 3) Particion de datos
net.divideFcn = 'dividerand';            % particion aleatoria (datos estaticos)
net.divideParam.trainRatio = 0.70;       % 70 % entrenamiento: ajusta los pesos
net.divideParam.valRatio   = 0.15;       % 15 % validacion: decide cuando parar
net.divideParam.testRatio  = 0.15;       % 15 % prueba: solo se mira al final

%% 4) Parametros de entrenamiento y early stopping
net.trainParam.epochs   = 300;           % tope de epocas (criterio de respaldo)
net.trainParam.max_fail = 6;             % p_max: epocas seguidas sin mejorar E_val -> parar
net.trainParam.showWindow = false;       % sin ventana nntraintool (graficamos nosotros)

%% 5) Entrenamiento
[net, tr] = train(net, X, T);            % entrena en batch; devuelve los pesos de la mejor epoca tau*
% tr: registro (errores por epoca, indices, parada)
fprintf('Epocas ejecutadas : %d\n', tr.num_epochs);   % ~ tau* + p_max
fprintf('Mejor epoca tau*  : %d\n', tr.best_epoch);   % argmin E_val
fprintf('Razon de parada   : %s\n', tr.stop);         % esperado: 'Validation stop.'

%% 6) Curvas de aprendizaje
figure('Name','Demo 3 - Curvas de aprendizaje','Color','w');  % nueva figura
semilogy(tr.epoch, tr.perf,  'b', 'LineWidth', 1.5); hold on;  % E_tr por epoca
semilogy(tr.epoch, tr.vperf, 'r', 'LineWidth', 1.5);           % E_val por epoca
semilogy(tr.epoch, tr.tperf, 'g', 'LineWidth', 1.5);           % E_test por epoca (solo para mirar)
xline(tr.best_epoch, 'k--', '\tau^*');                          % marca la mejor epoca
grid on; xlabel('Época'); ylabel('MSE');                        % ejes
legend('E_{tr}', 'E_{val}', 'E_{test}');                        % leyenda
title('Early stopping: se detiene p_{max} épocas después de \tau^*');
% Equivalente del toolbox: plotperform(tr)

%% 7) Curva aprendida
xg = linspace(-1, 1, 300);               % malla fina para dibujar la red
figure('Name','Demo 3 - Curva aprendida','Color','w');         % nueva figura
plot(X(tr.trainInd), T(tr.trainInd), 'k.', 'MarkerSize', 14); hold on;  % muestras de entrenamiento
plot(X(tr.testInd),  T(tr.testInd),  'rx', 'MarkerSize', 9, 'LineWidth', 1.5); % muestras de prueba
plot(xg, sin(pi*xg), 'k--');             % funcion real f(x)
plot(xg, net(xg), 'b', 'LineWidth', 1.5);% salida de la red F(x)
grid on; xlabel('x'); ylim([-2 2]);      % ejes
legend('entrenamiento', 'prueba', 'f(x) real', 'red');         % leyenda

%% 8) Errores finales por subconjunto
Y = net(X);                              % salida de la red para todas las muestras
mse_tr   = mean((T(tr.trainInd) - Y(tr.trainInd)).^2);  % error de entrenamiento
mse_val  = mean((T(tr.valInd)   - Y(tr.valInd)).^2);    % error de validacion
mse_test = mean((T(tr.testInd)  - Y(tr.testInd)).^2);   % error de prueba (generalizacion)
fprintf('\nMSE tr = %.4f | MSE val = %.4f | MSE test = %.4f\n', ...
    mse_tr, mse_val, mse_test);      % compararlos con el piso del ruido
fprintf('Piso del ruido sigma^2 = %.4f\n', sigma^2);   % MSE de MATLAB = 2*E de las diapositivas

%% Preguntas
%  1. ¿Cuantas epocas despues de tau* se detuvo? ¿Por que?
%  2. Ponga max_fail = 1000. ¿Que pasa con MSE tr y MSE test?
%  3. ¿MSE test esta cerca de sigma^2? ¿Que significa?