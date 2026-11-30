%% Perceptron simple -- Ejemplo OR (Rosenblatt)
% Implementacion minima, sin toolboxes: solo MATLAB base.

%   x(n) = [1; x1; x2]              (x0 = +1 fijo, bias)
%   w(n) = [w0; w1; w2]             (w0 = b)
%   v(n) = w(n)' * x(n)
%   y(n) = 1 si v(n) >= 0,  0 si v(n) < 0
%   w(n+1) = w(n) + eta*[d(n)-y(n)]*x(n)   (regla de Widrow-Hoff)

clear; clc; close all;

%% Datos de entrenamiento (tabla de verdad OR), con bias x0 = +1
X = [1 0 0;      % patron 1: (0,0)
     1 0 1;      % patron 2: (0,1)
     1 1 0;      % patron 3: (1,0)
     1 1 1];     % patron 4: (1,1)
D = [0; 1; 1; 1];            % salida deseada
X = X';                       % 3 x 4 (columnas = patrones)

eta     = 1;                  % tasa de aprendizaje
w       = [0; 0; 0];          % w(0) = 0
maxIter = 200;                 % limite de seguridad

%% Historiales para las metricas de evolucion
n_hist   = [];                 % iteracion n
w_hist   = [];                 % w(n) ANTES de actualizar (3 x N)
x_hist   = [];                 % x(n) usado en esa iteracion
d_hist   = [];                 % d(n)
y_hist   = [];                 % y(n)
e_hist   = [];                 % d(n) - y(n)
misclass_per_epoch = [];       % num. de errores por epoca

n = 0;
converged = false;

while ~converged && n < maxIter
    errores_epoca = 0;

    for p = 1:4
        x = X(:, p);
        d = D(p);

        v = w' * x;
        y = double(v >= 0);        % activacion tipo escalon

        e = d - y;

        % --- registrar ANTES de actualizar (para que coincida con la
        %     tabla de la diapositiva, que muestra w(n) en la fila n) ---
        n_hist(end+1)   = n;            %#ok<SAGROW>
        w_hist(:,end+1) = w;            %#ok<SAGROW>
        x_hist(:,end+1) = x;            %#ok<SAGROW>
        d_hist(end+1)   = d;            %#ok<SAGROW>
        y_hist(end+1)   = y;            %#ok<SAGROW>
        e_hist(end+1)   = e;            %#ok<SAGROW>

        w = w + eta * e * x;            % regla de Widrow-Hoff

        if e ~= 0
            errores_epoca = errores_epoca + 1;
        end
        n = n + 1;
    end

    misclass_per_epoch(end+1) = errores_epoca; %#ok<SAGROW>
    if errores_epoca == 0
        converged = true;
    end
end

fprintf('Convergencia en %d iteraciones (%d epocas).\n', n, numel(misclass_per_epoch));
fprintf('Pesos finales: w = [%.0f, %.0f, %.0f]^T\n\n', w(1), w(2), w(3));

%% Tabla de iteraciones (para comparar linea a linea con la diapositiva)
fprintf(' n | w0  w1  w2 | x0 x1 x2 | d  y | d-y\n');
fprintf('---+------------+----------+------+-----\n');
for k = 1:length(n_hist)
    fprintf('%2d | %2d  %2d  %2d | %2d %2d %2d | %d  %d | %+d\n', ...
        n_hist(k), w_hist(1,k), w_hist(2,k), w_hist(3,k), ...
        x_hist(1,k), x_hist(2,k), x_hist(3,k), ...
        d_hist(k), y_hist(k), e_hist(k));
end

%% --- Figura 1: evolucion del error por iteracion ---
figure('Name','Evolucion del error');
stem(n_hist, e_hist, 'filled');
xlabel('Iteracion n'); ylabel('d(n) - y(n)');
title('Error de clasificacion por iteracion');
grid on;

%% --- Figura 2: errores por epoca (metrica de convergencia) ---
figure('Name','Errores por epoca');
bar(1:length(misclass_per_epoch), misclass_per_epoch);
xlabel('Epoca'); ylabel('Numero de patrones mal clasificados');
title('Convergencia del perceptron (errores por epoca)');
grid on;

%% --- Figura 3: trayectoria de los pesos ---
w_hist_full = [w_hist, w];   % agrega el peso final tras la ultima actualizacion
figure('Name','Trayectoria de los pesos');
plot(0:size(w_hist_full,2)-1, w_hist_full(1,:), '-o', ...
     0:size(w_hist_full,2)-1, w_hist_full(2,:), '-s', ...
     0:size(w_hist_full,2)-1, w_hist_full(3,:), '-^');
xlabel('Iteracion n'); ylabel('Valor del peso');
legend('w_0 (bias)','w_1','w_2','Location','best');
title('Evolucion de los pesos');
grid on;

%% --- Figura 4: separabilidad -- puntos y frontera de decision ---
figure('Name','Separabilidad lineal');
hold on;
idx0 = (D == 0); idx1 = (D == 1);
plot(X(2,idx0), X(3,idx0), 'ro', 'MarkerSize', 10, 'MarkerFaceColor', 'r');
plot(X(2,idx1), X(3,idx1), 'bs', 'MarkerSize', 10, 'MarkerFaceColor', 'b');

x1_line = linspace(-0.5, 1.5, 100);
if w(3) ~= 0
    x2_line = -(w(1) + w(2) * x1_line) / w(3);
    plot(x1_line, x2_line, 'k-', 'LineWidth', 2);
end

xlabel('x_1'); ylabel('x_2');
title('Perceptron OR: puntos y frontera de decision final');
legend('d=0','d=1','frontera w^T x = 0','Location','best');
axis([-0.5 1.5 -0.5 1.5]);
grid on;
hold off;