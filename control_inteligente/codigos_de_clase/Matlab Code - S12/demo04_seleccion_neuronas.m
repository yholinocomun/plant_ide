%% demo04_seleccion_neuronas.m
%  MT5307 - Control Inteligente | Redes Neuronales II
%  Seleccion del numero de neuronas ocultas H con VALIDACION.
%
%  Mismos datos y misma particion que la Demo 3:
%  f(x) = sin(pi*x), N = 50, sigma = 0.2.
%
%  Estrategia practica (diapositiva Demo 4):
%    1. trainlm con valores por defecto (incluye early stopping)
%    2. Barrer H en {1, 2, 5, 10, 20}
%    3. Repetir 5 inicializaciones por H y quedarse con la de menor E_val
%    4. Elegir el MENOR H con E_val minimo (dentro de una tolerancia)
%    5. Evaluar con el conjunto de prueba SOLO al final

clear; clc; close all;

%% 1) Datos y particion (misma semilla que la Demo 3)
rng(1);
N     = 50;
sigma = 0.2;
X = linspace(-1, 1, N);
T = sin(pi*X) + sigma*randn(1, N);
[itr, ival, ite] = dividerand(N, 0.70, 0.15, 0.15);

%% 2) Barrido de H con varias inicializaciones
Hs    = [1 2 5 10 20];
nInit = 5;

Etr  = nan(numel(Hs), nInit);            % MSE de entrenamiento
Eval = nan(numel(Hs), nInit);            % MSE de validacion
mejorRed = cell(numel(Hs), 1);           % mejor red (menor E_val) por H

for h = 1:numel(Hs)
    for k = 1:nInit
        net = feedforwardnet(Hs(h), 'trainlm');
        net.divideFcn = 'divideind';
        net.divideParam.trainInd = itr;
        net.divideParam.valInd   = ival;
        net.divideParam.testInd  = [];   % la prueba NO se mira aqui
        net.trainParam.showWindow = false;

        rng(100*h + k);                  % inicializacion distinta
        [net, tr] = train(net, X, T);

        Y = net(X);
        Etr(h,k)  = mean((T(itr)  - Y(itr)).^2);
        Eval(h,k) = mean((T(ival) - Y(ival)).^2);

        if Eval(h,k) == min(Eval(h,1:k))  % guardar la mejor de este H
            mejorRed{h} = net;
        end
    end
    fprintf('H = %2d | E_tr min = %.4f | E_val min = %.4f\n', ...
            Hs(h), min(Etr(h,:)), min(Eval(h,:)));
end

%% 3) Seleccion: menor H con E_val dentro del 10 % del minimo
EvalBest = min(Eval, [], 2);             % mejor inicializacion por H
[~, iBest] = min(EvalBest);
tol  = 0.10;
iSel = find(EvalBest <= (1+tol)*EvalBest(iBest), 1, 'first');
Hsel = Hs(iSel);
fprintf('\nH con menor E_val: %d   |   H elegido (Occam, tol 10%%): %d\n', ...
        Hs(iBest), Hsel);

%% 4) Evaluacion final con el conjunto de prueba (una sola vez)
netSel = mejorRed{iSel};
Ysel   = netSel(X);
Etest  = mean((T(ite) - Ysel(ite)).^2);
fprintf('MSE de prueba de la red elegida: %.4f  (piso del ruido sigma^2 = %.4f)\n', ...
        Etest, sigma^2);

%% 5) Graficas
figure('Name','Demo 4 - Seleccion de H','Color','w');

% --- E_tr y E_val vs H (mejor inicializacion y dispersion)
subplot(1,2,1); hold on; grid on;
EtrMejor = arrayfun(@(h) Etr(h, find(Eval(h,:) == EvalBest(h), 1)), 1:numel(Hs));
plot(Hs, EtrMejor, 'b-o', 'LineWidth', 1.5);
plot(Hs, EvalBest, 'r-s', 'LineWidth', 1.5);
plot(Hs, Eval, 'r.', 'MarkerSize', 8);    % todas las inicializaciones
xline(Hsel, 'k--', sprintf('H elegido = %d', Hsel));
yline(sigma^2, 'k:', 'piso \sigma^2');
set(gca, 'XScale', 'log', 'XTick', Hs);
xlabel('Neuronas ocultas H'); ylabel('MSE');
legend('E_{tr}', 'E_{val} (mejor init.)', 'E_{val} (cada init.)', ...
       'Location', 'northeast');
title('E_{tr} siempre baja; E_{val} no');

% --- Curva aprendida por la red elegida
subplot(1,2,2); hold on; grid on;
xg = linspace(-1, 1, 300);
plot(X(itr), T(itr), 'k.', 'MarkerSize', 12);
plot(X(ival), T(ival), 'o', 'Color', [0.9 0.5 0], 'LineWidth', 1.2);
plot(X(ite), T(ite), 'rx', 'MarkerSize', 8, 'LineWidth', 1.5);
plot(xg, sin(pi*xg), 'k--');
plot(xg, netSel(xg), 'b', 'LineWidth', 1.5);
xlabel('x'); ylim([-2 2]);
legend('entrenamiento', 'validación', 'prueba', 'f(x)', 'red', ...
       'Location', 'southeast');
title(sprintf('Red elegida: H = %d', Hsel));

