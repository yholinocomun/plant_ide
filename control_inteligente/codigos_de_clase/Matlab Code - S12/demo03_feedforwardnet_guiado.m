%% demo03_es_vs_trainbr.m
%  MT5307 - Control Inteligente | Redes Neuronales II
%  Dos formas de evitar el sobreajuste con la MISMA red grande:
%    Caso A: trainlm + early stopping     (detener a tiempo)
%    Caso B: trainbr                      (regularizacion bayesiana, lambda automatico)
%  Mismo problema de la Demo 2: f(x) = sin(pi*x) en [-1,1], con ruido.

clear; clc; close all;                   % limpia variables, consola y figuras

%% 1) Datos: T = {x(n), d(n)}, n = 1..N
rng(1);                                  % semilla fija: mismos datos siempre
N     = 50;                              % numero de muestras
sigma = 0.2;                             % desviacion estandar del ruido
X = linspace(-1, 1, N);                  % entradas x(n): 1 x N (una columna = una muestra)
T = sin(pi*X) + sigma*randn(1, N);       % respuestas deseadas d(n) = f(x(n)) + ruido

%% 2) Red base (comun a los dos casos)
H   = 30;                                % neuronas ocultas: 91 parametros, red grande a proposito
net = feedforwardnet(H, 'trainlm');      % MLP 1-H-1
net.layers{1}.transferFcn = 'tansig';    % oculta: tanh
net.layers{2}.transferFcn = 'purelin';   % salida: lineal (regresion)
net.divideFcn = 'dividerand';            % particion aleatoria (datos estaticos)
net.divideParam.trainRatio = 0.70;       % 70 % entrenamiento: ajusta los pesos
net.divideParam.valRatio   = 0.15;       % 15 % validacion
net.divideParam.testRatio  = 0.15;       % 15 % prueba: solo se mira al final
net.trainParam.epochs = 300;             % tope de epocas para ambos casos
% Entradas y salidas se normalizan solas a [-1,1] con mapminmax

%% 3) Caso A: trainlm + early stopping
netA = net;                              % copia de la red base
netA.trainParam.max_fail   = 6;          % p_max: epocas seguidas sin mejorar E_val -> parar
netA.trainParam.showWindow = false;      % sin ventana nntraintool
rng(2);                                  % semilla del entrenamiento: fija particion y pesos iniciales
[netA, trA] = train(netA, X, T);         % entrena; devuelve los pesos de la mejor epoca tau*
fprintf('Caso A: %3d epocas | tau* = %3d | parada: %s\n', ...
    trA.num_epochs, trA.best_epoch, trA.stop);      % esperado: 'Validation stop.'

%% 4) Caso B: trainbr (regularizacion bayesiana)
netB = net;                              % copia de la red base
netB.trainFcn = 'trainbr';               % LM sobre beta_D*E_D + beta_W*||w||^2 (L2 con lambda automatico)
netB.trainParam.epochs     = 300;        % cambiar trainFcn reinicia trainParam: se fijan de nuevo
netB.trainParam.showWindow = false;      % sin ventana nntraintool
rng(2);                                  % misma semilla que A -> misma particion y mismos pesos iniciales
[netB, trB] = train(netB, X, T);         % entrena; NO para por validacion (no la necesita)
fprintf('Caso B: %3d epocas | parada: %s\n', trB.num_epochs, trB.stop);
fprintf('Misma particion en A y B: %d\n', ...
    isequal(trA.testInd, trB.testInd));             % 1 = comparacion justa

%% 5) Curvas de aprendizaje
figure('Name','Demo 3 - Curvas de aprendizaje','Color','w');  % nueva figura
subplot(1,2,1);                          % --- caso A
semilogy(trA.epoch, trA.perf, 'b', trA.epoch, trA.vperf, 'r', ...
    trA.epoch, trA.tperf, 'g', 'LineWidth', 1.5); hold on;  % E_tr, E_val, E_test
xline(trA.best_epoch, 'k--', '\tau^*');  % mejor epoca segun validacion
grid on; xlabel('Época'); ylabel('MSE'); title('A: trainlm + early stopping');
legend('E_{tr}', 'E_{val}', 'E_{test}');
subplot(1,2,2);                          % --- caso B
semilogy(trB.epoch, trB.perf, 'b', trB.epoch, trB.vperf, 'r', ...
    trB.epoch, trB.tperf, 'g', 'LineWidth', 1.5);           % mismas curvas
grid on; xlabel('Época'); ylabel('MSE'); title('B: trainbr');
legend('E_{tr}', 'E_{val}', 'E_{test}');

%% 6) Curvas aprendidas
xg = linspace(-1, 1, 300);               % malla fina para dibujar las redes
figure('Name','Demo 3 - Curvas aprendidas','Color','w');        % nueva figura
plot(X(trA.trainInd), T(trA.trainInd), 'k.', 'MarkerSize', 14); hold on;  % entrenamiento
plot(X(trA.testInd),  T(trA.testInd),  'rx', 'MarkerSize', 9, 'LineWidth', 1.5); % prueba
plot(xg, sin(pi*xg), 'k--');             % funcion real f(x)
plot(xg, netA(xg), 'b', 'LineWidth', 1.5);   % red A
plot(xg, netB(xg), 'm', 'LineWidth', 1.5);   % red B
grid on; xlabel('x'); ylim([-2 2]);
legend('entrenamiento', 'prueba', 'f(x) real', 'A: early stopping', 'B: trainbr');

%% 7) Errores finales por subconjunto
YA = netA(X);  YB = netB(X);             % salidas de ambas redes
itr = trA.trainInd; ival = trA.valInd; ite = trA.testInd;      % indices de la particion
fprintf('\n%-20s %8s %8s %8s\n', 'Caso', 'MSE tr', 'MSE val', 'MSE test');
fprintf('%-20s %8.4f %8.4f %8.4f\n', 'A: early stopping', ...
    mean((T(itr)-YA(itr)).^2), mean((T(ival)-YA(ival)).^2), mean((T(ite)-YA(ite)).^2));
fprintf('%-20s %8.4f %8.4f %8.4f\n', 'B: trainbr', ...
    mean((T(itr)-YB(itr)).^2), mean((T(ival)-YB(ival)).^2), mean((T(ite)-YB(ite)).^2));
fprintf('Piso del ruido sigma^2 = %.4f\n', sigma^2);   % MSE de MATLAB = 2*E de las diapositivas

%% Preguntas
%  1. A usa la validacion para parar; B no. ¿Que ventaja tiene B si N es pequeno?
%  2. ¿Cual de las dos curvas aprendidas es mas suave? ¿Por que?
%  3. ¿Cuantas epocas corrio cada caso? ¿Por que B corre mas?