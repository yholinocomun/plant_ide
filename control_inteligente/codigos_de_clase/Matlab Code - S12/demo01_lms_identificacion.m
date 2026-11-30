%% demo01_lms_identificacion.m
%  MT5307 - Control Inteligente | Redes Neuronales II
%  Identificacion ARX EN LINEA con una neurona lineal entrenada por LMS.
%
%  Idea: no hay un conjunto de datos almacenado. En cada instante k llega
%  una medicion nueva y(k); con ella se hace UNA actualizacion de w
%  (modo online, B = 1).
%
%  Planta:  y(k) = a1*y(k-1) + a2*y(k-2) + b1*u(k-1) + nu(k)
%  Modelo:  yhat(k) = w' * x(k),   x(k) = [y(k-1); y(k-2); u(k-1)]
%  LMS:     w <- w + eta * e(k) * x(k),   e(k) = y(k) - yhat(k)

clear; clc; close all;
rng(1);                                  % resultados reproducibles

%% 1) Planta "desconocida" y senal de entrada
N  = 2000;                               % numero de instantes
kc = 1000;                               % instante del cambio de la planta

theta1 = [1.2; -0.5; 0.8];               % [a1; a2; b1] para k <  kc
theta2 = [1.2; -0.5; 0.4];               % [a1; a2; b1] para k >= kc (b1 cambia)

u  = sign(randn(N,1));                   % entrada +-1: excita todos los modos
nu = 0.05*randn(N,1);                    % ruido de medicion

%% 2) Tres tasas de aprendizaje
etas    = [0.005, 0.05, 0.4];            % lenta / adecuada / divergente
nombres = {'\eta = 0.005 (lenta)', '\eta = 0.05 (adecuada)', ...
    '\eta = 0.4 (divergente)'};

W = nan(3, N, numel(etas));              % historia de w(k) para cada eta
E = nan(N, numel(etas));                 % historia del error e(k)

%% 3) Identificacion en linea: una muestra = una actualizacion
for i = 1:numel(etas)
    eta = etas(i);
    y   = zeros(N,1);
    w   = zeros(3,1);                    % w(0) = 0: no sabemos nada

    for k = 3:N
        % --- parametros reales en este instante (la planta puede cambiar)
        if k < kc, th = theta1; else, th = theta2; end

        % --- llega una medicion nueva de la planta
        y(k) = th(1)*y(k-1) + th(2)*y(k-2) + th(3)*u(k-1) + nu(k);

        % --- regresor con datos pasados (lo unico que se guarda)
        x = [y(k-1); y(k-2); u(k-1)];

        % --- prediccion, error y actualizacion LMS
        e      = y(k) - w'*x;
        w      = w + eta*e*x;

        W(:,k,i) = w;
        E(k,i)   = e;

        if any(abs(w) > 1e3)             % divergencia: se detiene
            fprintf('%s diverge en k = %d\n', nombres{i}, k);
            break
        end
    end
end

%% 4) Evolucion de los parametros estimados
k   = (1:N)';
ref = [theta1(:)*ones(1,kc-1), theta2(:)*ones(1,N-kc+1)];   % valores reales
etiq = {'a_1', 'a_2', 'b_1'};

figure('Name','Demo 1 - Parametros','Color','w');
for i = 1:numel(etas)
    subplot(numel(etas),1,i); hold on; grid on;
    plot(k, W(:,:,i)', 'LineWidth', 1.2);
    plot(k, ref', 'k--');
    xline(kc, 'r:', 'cambio de planta');
    title(nombres{i}); ylabel('w(k)');
    if i < numel(etas), ylim([-1 2]); end   % el divergente usa escala libre
end
xlabel('k');
legend([etiq, {'real'}], 'Location', 'eastoutside');

%% 5) Error de prediccion (caso adecuado)
figure('Name','Demo 1 - Error','Color','w');
plot(k, E(:,2)); grid on;
xline(kc, 'r:', 'cambio de planta');
xlabel('k'); ylabel('e(k)');
title('Error de prediccion a priori, \eta = 0.05');

%% 6) Resultado final
fprintf('\nParametros reales (k >= kc): [%5.2f %5.2f %5.2f]\n', theta2);
for i = 1:2
    fprintf('%-24s w(N) = [%5.2f %5.2f %5.2f]\n', nombres{i}, W(:,N,i));
end

