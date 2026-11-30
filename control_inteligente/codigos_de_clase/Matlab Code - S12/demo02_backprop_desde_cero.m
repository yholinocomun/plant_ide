%% demo02_backprop_desde_cero.m
%  MT5307 - Control Inteligente | Redes Neuronales II
%  Backpropagation programado "a mano" (sin toolbox) para un MLP 1-H-1.
%
%  Problema: aproximar f(x) = sin(pi*x) en x en [-1,1] a partir de
%            N = 50 muestras ruidosas d(n) = f(x(n)) + nu(n).
%  Red:      capa oculta tanh (H neuronas) + salida lineal (purelin).
%
%  Cada linea del bucle de entrenamiento (funcion entrenar_mlp, al final)
%  es una ecuacion de las diapositivas: forward, gradientes locales delta,
%  actualizacion con momento.

clear; clc; close all;

%% 1) Muestra de entrenamiento T = {x(n), d(n)}, n = 1..N
rng(1);
N     = 50;
sigma = 0.05;                            % desviacion del ruido
X = linspace(-1, 1, N);                  % 1 x N (entradas)
D = sin(pi*X) + sigma*randn(1, N);       % 1 x N (respuestas deseadas)

H      = 8;                              % neuronas ocultas
epocas = 1000;

%% 2) Casos a comparar (mismos pesos iniciales en todos)
%           modo       eta    alpha
casos = { 'online',  0.05,  0.0 ;        % (a) sin momento
          'online',  0.01,  0.9 ;        % (b) con momento, eta pequeno
          'online',  0.05,  0.9 ;        % (c) con momento, eta grande
          'batch',   0.50,  0.9 };       % (d) batch
etiq = {'(a) online, \eta=0.05, \alpha=0', ...
        '(b) online, \eta=0.01, \alpha=0.9', ...
        '(c) online, \eta=0.05, \alpha=0.9', ...
        '(d) batch,  \eta=0.5,  \alpha=0.9'};

nC  = size(casos, 1);
E   = zeros(epocas, nC);                 % curva de aprendizaje de cada caso
red = cell(nC, 1);                       % pesos finales de cada caso

%% 3) Entrenamiento
for c = 1:nC
    [E(:,c), red{c}] = entrenar_mlp(X, D, H, casos{c,2}, casos{c,3}, ...
                                    casos{c,1}, epocas, 2);
    fprintf('%-36s E_av final = %.2e\n', etiq{c}, E(end,c));
end
fprintf('Piso del ruido sigma^2/2   = %.2e\n', sigma^2/2);

%% 4) Curvas de aprendizaje
figure('Name','Demo 2 - Curvas de aprendizaje','Color','w');
semilogy(E, 'LineWidth', 1.2); hold on; grid on;
yline(sigma^2/2, 'k--', 'piso del ruido \sigma^2/2');
xlabel('Época'); ylabel('E_{av}');
legend(etiq, 'Location', 'northeast');
title('Efecto de \eta, \alpha y del modo de entrenamiento');

%% 5) Funcion aprendida por cada caso
xg = linspace(-1, 1, 200);               % malla fina para graficar
figure('Name','Demo 2 - Aproximacion','Color','w');
for c = 1:nC
    subplot(2, 2, c); hold on; grid on;
    plot(X, D, 'k.', 'MarkerSize', 10);              % datos
    plot(xg, sin(pi*xg), 'k--');                     % f(x) real
    plot(xg, salida_mlp(red{c}, xg), 'LineWidth', 1.5);
    title(etiq{c}); xlabel('x'); ylim([-1.5 1.5]);
end
legend('muestras d(n)', 'f(x)', 'MLP', 'Location', 'southeast');


%% ======================================================================
%  Funciones locales
%  ======================================================================
function [E, red] = entrenar_mlp(X, D, H, eta, alpha, modo, epocas, semilla)
% Entrena un MLP 1-H-1 (tanh / purelin) con backpropagation y momento.
    rng(semilla);                        % mismos pesos iniciales
    N = numel(X);

    % --- Paso 1: inicializacion (media cero, varianza ~ 1/n_{l-1})
    W1 = randn(H, 1);        b1 = 0.5*randn(H, 1);
    W2 = randn(1, H)/sqrt(H); b2 = 0;
    dW1 = zeros(size(W1)); db1 = zeros(size(b1));      % Delta(0) = 0
    dW2 = zeros(size(W2)); db2 = 0;

    E = zeros(epocas, 1);
    for ep = 1:epocas
        if strcmp(modo, 'online')
            % --- Paso 2: barajar T; una muestra = una actualizacion
            for n = randperm(N)
                x = X(n);  d = D(n);
                % --- Paso 3: forward pass
                v1 = W1*x + b1;   y1 = tanh(v1);
                v2 = W2*y1 + b2;  y2 = v2;
                e  = d - y2;
                % --- Paso 4: backward pass (gradientes locales)
                d2 = e;                          % purelin: phi' = 1
                d1 = (1 - y1.^2) .* (W2'*d2);    % tanh:    phi' = 1 - y^2
                % --- actualizacion con momento
                dW2 = alpha*dW2 + eta*d2*y1';   db2 = alpha*db2 + eta*d2;
                dW1 = alpha*dW1 + eta*d1*x';    db1 = alpha*db1 + eta*d1;
                W2 = W2 + dW2;  b2 = b2 + db2;
                W1 = W1 + dW1;  b1 = b1 + db1;
            end
        else
            % --- Batch: las N muestras a la vez (columnas), una actualizacion
            V1 = W1*X + b1;   Y1 = tanh(V1);              % H x N
            Y2 = W2*Y1 + b2;  Ev = D - Y2;                % 1 x N
            D2 = Ev;
            D1 = (1 - Y1.^2) .* (W2'*D2);                 % H x N
            dW2 = alpha*dW2 + eta*(D2*Y1')/N;   db2 = alpha*db2 + eta*mean(D2, 2);
            dW1 = alpha*dW1 + eta*(D1*X')/N;    db1 = alpha*db1 + eta*mean(D1, 2);
            W2 = W2 + dW2;  b2 = b2 + db2;
            W1 = W1 + dW1;  b1 = b1 + db1;
        end

        % --- Paso 5: E_av al final de la epoca
        red  = struct('W1', W1, 'b1', b1, 'W2', W2, 'b2', b2);
        E(ep) = 0.5*mean((D - salida_mlp(red, X)).^2);
    end
end

function y = salida_mlp(red, x)
% Forward pass del MLP para un vector fila de entradas x.
    y = red.W2*tanh(red.W1*x + red.b1) + red.b2;
end