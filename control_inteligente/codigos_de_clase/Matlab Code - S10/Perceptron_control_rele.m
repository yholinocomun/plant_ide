%% Perceptron simple -- Control por rele con linea de conmutacion aprendida
% Implementacion minima, sin toolboxes: solo MATLAB base.
% El perceptron aprende la linea de conmutacion de un rele clasico:
%   s(e,edot) = e + lambda*edot = 0   (la "ley experta"/profesor)
% usando exactamente el mismo algoritmo del ejemplo OR:
%   x(n) = [1; e(n); edot(n)]        (x0 = +1 fijo, bias)
%   w(n) = [b; w1; w2]
%   v(n) = w(n)' * x(n)
%   y(n) = 1 si v(n) >= 0,  0 si v(n) < 0
%   w(n+1) = w(n) + eta*[d(n)-y(n)]*x(n)

clear; clc; close all;
rng(7);                        % reproducibilidad

%% Parametros del problema
lambda  = 0.6;                  % linea real de conmutacion: e + lambda*edot = 0
N       = 40;                   % numero de puntos de entrenamiento
margen  = 0.15;                 % descarta puntos muy cerca de la frontera

%% Generar datos de entrenamiento etiquetados por el "profesor"
E = zeros(N,1); Edot = zeros(N,1); D = zeros(N,1);
k = 0;
while k < N
    e    = rand*4 - 2;          % e    en [-2, 2]
    edot = rand*4 - 2;          % edot en [-2, 2]
    s = e + lambda*edot;
    if abs(s) > margen
        k = k + 1;
        E(k) = e; Edot(k) = edot;
        D(k) = double(s > 0);   % 1 -> u=+Umax,  0 -> u=-Umax
    end
end

X = [ones(N,1), E, Edot]';      % 3 x N,  columnas = x(n)

%% Entrenamiento del perceptron
eta       = 1;
w         = [0; 0; 0];          % w(0) = 0
maxEpochs = 200;

w_hist   = w;                   % trayectoria de pesos
misclass_per_epoch = [];

for epoch = 1:maxEpochs
    errores = 0;
    for n = 1:N
        x = X(:,n);
        d = D(n);

        v = w' * x;
        y = double(v >= 0);

        e_n = d - y;
        w = w + eta * e_n * x;
        w_hist(:,end+1) = w;        %#ok<SAGROW>

        if e_n ~= 0
            errores = errores + 1;
        end
    end
    misclass_per_epoch(end+1) = errores; %#ok<SAGROW>
    if errores == 0
        break;
    end
end

fprintf('Convergencia en %d epocas (%d actualizaciones).\n', epoch, size(w_hist,2)-1);
fprintf('Pesos finales: w = [%.3f, %.3f, %.3f]^T\n', w(1), w(2), w(3));
fprintf('Pendiente real     -1/lambda = %.3f\n', -1/lambda);
fprintf('Pendiente aprendida -w1/w2   = %.3f\n', -w(2)/w(3));

%% --- Figura 1: errores por epoca (metrica de convergencia) ---
figure('Name','Errores por epoca');
bar(1:length(misclass_per_epoch), misclass_per_epoch);
xlabel('Epoca'); ylabel('Numero de patrones mal clasificados');
title('Convergencia del perceptron (errores por epoca)');
grid on;

%% --- Figura 2: trayectoria de los pesos ---
figure('Name','Trayectoria de los pesos');
iters = 0:size(w_hist,2)-1;
plot(iters, w_hist(1,:), '-o', iters, w_hist(2,:), '-s', ...
     iters, w_hist(3,:), '-^');
xlabel('Actualizacion'); ylabel('Valor del peso');
legend('b (bias)','w_1','w_2','Location','best');
title('Evolucion de los pesos');
grid on;

%% --- Figura 3: separabilidad -- plano de fase y frontera aprendida ---
figure('Name','Separabilidad: plano de fase (e, edot)');
hold on;
idx1 = (D == 1); idx0 = (D == 0);
plot(E(idx1), Edot(idx1), 'bo', 'MarkerSize', 7, 'MarkerFaceColor','b');
plot(E(idx0), Edot(idx0), 'rs', 'MarkerSize', 7, 'MarkerFaceColor','r');

e_line = linspace(-2.2, 2.2, 2);
plot(e_line, -e_line/lambda, 'k--', 'LineWidth', 1.5);        % linea real
plot(e_line, -(w(1)+w(2)*e_line)/w(3), 'Color',[0.85 0.33 0.1], ...
     'LineWidth', 2);                                          % linea aprendida

xlabel('e'); ylabel('edot');
legend('u = +U_{max}','u = -U_{max}', ...
       'linea real (profesor)','linea aprendida', 'Location','best');
title('Linea de conmutacion: real vs. aprendida por el perceptron');
axis([-2.2 2.2 -2.2 2.2]); axis square;
grid on;
hold off;