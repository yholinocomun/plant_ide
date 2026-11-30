%% Identificacion de un motor DC (2 estados) con particleswarm
% ---------------------------------------------------------------------
% Mismo problema que "identificacion_motorDC_gradiente.m" (mismo modelo,
% mismos datos sinteticos con ruido), pero ahora theta = [R, b] se
% identifica con PSO (particleswarm) en vez de gradiente descendente
% manual -- para comparar ambos metodos sobre el mismo problema.
%
% Modelo (circuito de armadura + dinamica mecanica):
%   L di/dt = -R*i - K*w + V           (electrica:  i = corriente)
%   J dw/dt =  K*i - b*w               (mecanica:   w = velocidad angular)
%
% Ver la nota en identificacion_motorDC_gradiente.m sobre por que se
% mide tambien la corriente i(t) y no solo la velocidad w(t): con solo
% w(t) el par (R,b) tiene una ambiguedad estructural (dos soluciones
% distintas ajustan igual de bien los datos).
%
% Requiere el Global Optimization Toolbox (funcion particleswarm).

clear; clc; close all;

%% 1) "Motor real": parametros verdaderos y simulacion fina ----------------
theta_true = [2.0, 0.05];    % [R, b] verdaderos (desconocidos en la practica)
L  = 0.05;                   % inductancia de armadura     [H]
K  = 0.10;                   % constante de par/fem (Kt=Ke) [N.m/A] = [V.s/rad]
Jm = 0.02;                   % inercia del rotor            [kg.m^2]
V  = 12;                     % voltaje de entrada (escalon) [V]
z0 = [0; 0];                 % condiciones iniciales [i0; w0]

tfino = linspace(0, 2, 300)';
[~, Zfino] = ode45(@(t,z) motorDC(z, theta_true, L, K, Jm, V), tfino, z0);
ifino = Zfino(:,1);
wfino = Zfino(:,2);

%% 2) Datos "medidos": muestreo + ruido en corriente y velocidad -----------
rng(1);                              % misma semilla que la version gradiente
N  = 20;
tk = linspace(0, 2, N)';
[~, Zk] = ode45(@(t,z) motorDC(z, theta_true, L, K, Jm, V), tk, z0);
ik = Zk(:,1);
wk = Zk(:,2);

sigma_i = 0.03*max(ik);      % 3% del valor pico, tipico de un sensor real
sigma_w = 0.03*max(wk);
im = ik + sigma_i*randn(N,1);   % corriente medida
wm = wk + sigma_w*randn(N,1);   % velocidad medida

%% 3) Identificacion con particleswarm --------------------------------------
lb = [0.1, 0.001];    % mismas cotas de seguridad que en la version gradiente
ub = [5.0, 1.0];
nvars = 2;

fun = @(theta) costoJ(theta, tk, im, wm, z0, L, K, Jm, V);

opts = optimoptions('particleswarm', ...
    'SwarmSize',     30, ...
    'MaxIterations', 80, ...
    'Display',       'iter', ...
    'OutputFcn',     @registrarHistorial);

[theta_est, Jbest, flag, out] = particleswarm(fun, nvars, lb, ub, opts);

fprintf('\n--- Resultado ---\n');
fprintf('theta verdadero = [R=%.4f, b=%.4f]\n', theta_true(1), theta_true(2));
fprintf('theta estimado  = [R=%.4f, b=%.4f]\n', theta_est(1), theta_est(2));
fprintf('J final         = %.6f\n', Jbest);
fprintf('flag            = %d\n', flag);
fprintf('iteraciones     = %d, evaluaciones de f = %d\n', out.iterations, out.funccount);

%% 4) Recuperar el historial guardado por la funcion de salida --------------
global historialIter historialBestFval historialBestX
iters     = historialIter;
bestFvals = historialBestFval;
bestX     = historialBestX;    % mejor theta global (gbest) por iteracion

%% 5) Simular el modelo ajustado para comparar con los datos ----------------
[~, Zhat] = ode45(@(t,z) motorDC(z, theta_est, L, K, Jm, V), tfino, z0);
ihat = Zhat(:,1);
what = Zhat(:,2);

%% 6) Figura 1 -- datos y ajuste (corriente y velocidad) --------------------
figure('Color', 'w');

subplot(2,1,1); hold on; box on;
plot(tfino, ifino, 'k-', 'LineWidth', 1.5);
plot(tk, im, 'o', 'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k');
plot(tfino, ihat, '--', 'Color', [0 0.447 0.741], 'LineWidth', 1.5);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$i(t)$ [A]', 'Interpreter', 'latex');
title('Corriente de armadura (PSO)', 'Interpreter', 'latex');
legend('Real (sin ruido)', 'Medida $i_m(t_k)$', 'Ajustada $\hat{i}(t;\hat{\theta})$', ...
    'Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

subplot(2,1,2); hold on; box on;
plot(tfino, wfino, 'k-', 'LineWidth', 1.5);
plot(tk, wm, 'o', 'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k');
plot(tfino, what, '--', 'Color', [0 0.447 0.741], 'LineWidth', 1.5);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$\omega(t)$ [rad/s]', 'Interpreter', 'latex');
title('Velocidad angular (PSO)', 'Interpreter', 'latex');
legend('Real (sin ruido)', 'Medida $\omega_m(t_k)$', 'Ajustada $\hat{\omega}(t;\hat{\theta})$', ...
    'Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

%% 7) Figura 2 -- convergencia del costo y de los parametros ----------------
figure('Color', 'w');

subplot(2,1,1); hold on; box on;
semilogy(iters, bestFvals, '-o', 'Color', [0 0.447 0.741], ...
    'MarkerSize', 3, 'LineWidth', 1.2);
xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('$J(\mathbf{g}_k)$', 'Interpreter', 'latex');
title('Convergencia del mejor costo global (escala log)', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

subplot(1,1,1); hold on; box on;
plot(iters, bestX(:,1), '-', 'Color', [0 0.447 0.741], ...
    'LineWidth', 1.4, 'DisplayName', '$R$ estimado');
plot(iters, bestX(:,2), '-', 'Color', [0.85 0.33 0.10], ...
    'LineWidth', 1.4, 'DisplayName', '$b$ estimado');
plot([iters(1) iters(end)], theta_true(1)*[1 1], '--', ...
    'Color', [0 0.447 0.741], 'HandleVisibility', 'off');
plot([iters(1) iters(end)], theta_true(2)*[1 1], '--', ...
    'Color', [0.85 0.33 0.10], 'HandleVisibility', 'off');

xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('Valor del parametro', 'Interpreter', 'latex');
title('Convergencia de $\mathbf{g}_k$ hacia $\theta_{\mathrm{verdadero}}$ (linea punteada)', ...
    'Interpreter', 'latex');
legend('Location', 'best', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

%% 8) Figura 3 -- curvas de nivel de J(theta) y trayectoria del gbest -------
R_range = linspace(0.1, 4.0, 60);
b_range = linspace(0.001, 0.3, 60);
[RR, BB] = meshgrid(R_range, b_range);
Jgrid = zeros(size(RR));
for ii = 1:numel(RR)
    Jgrid(ii) = costoJ([RR(ii), BB(ii)], tk, im, wm, z0, L, K, Jm, V);
end

figure('Color', 'w'); hold on; box on;
[~, hContour] = contourf(RR, BB, log10(Jgrid), 30, 'LineStyle', 'none');
set(hContour, 'HandleVisibility', 'off');
colormap(parula);
cb = colorbar;
cb.TickLabelInterpreter = 'latex';
ylabel(cb, '$\log_{10} J(\theta)$', 'Interpreter', 'latex');

plot(bestX(:,1), bestX(:,2), '-o', 'Color', 'w', 'MarkerFaceColor', 'r', ...
    'MarkerEdgeColor', 'k', 'MarkerSize', 4, 'LineWidth', 1.2);
plot(theta_est(1), theta_est(2), 'o', 'MarkerSize', 8, ...
    'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k');
plot(theta_true(1), theta_true(2), 'p', 'MarkerSize', 16, ...
    'MarkerFaceColor', [0.20 0.60 0.20], 'MarkerEdgeColor', 'k');

xlabel('$R$ [$\Omega$]', 'Interpreter', 'latex');
ylabel('$b$ [N.m.s]', 'Interpreter', 'latex');
title('Curvas de nivel de $J(\theta)$ y trayectoria de $\mathbf{g}_k$ (PSO)', ...
    'Interpreter', 'latex');
legend('Trayectoria del mejor global $\mathbf{g}_k$', ...
    'Estimacion final $\hat{\theta}$', 'Valor verdadero $\theta_{\mathrm{true}}$', ...
    'Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

%% ==========================================================================
%  Funciones locales
%  ==========================================================================
function dz = motorDC(z, theta, L, K, Jm, V)
% Modelo electromecanico del motor DC. z = [i; w].
    i = z(1); w = z(2);
    R = theta(1);
    b = theta(2);
    di = (-R*i - K*w + V)/L;
    dw = (K*i - b*w)/Jm;
    dz = [di; dw];
end

function J = costoJ(theta, tk, im, wm, z0, L, K, Jm, V)
% Costo de minimos cuadrados combinando corriente Y velocidad. Medir
% solo w(t) deja a (R,b) parcialmente no identificable (ver nota en el
% script de gradiente); usar tambien i(t) resuelve esa ambiguedad.
    [~, Z] = ode45(@(t,z) motorDC(z, theta, L, K, Jm, V), tk, z0);
    ihat = Z(:,1);
    what = Z(:,2);
    J = sum((im - ihat).^2) + sum((wm - what).^2);
end

function stop = registrarHistorial(optimValues, state)
% Funcion de salida de particleswarm: guarda el mejor costo global
% (bestfval) y el mejor theta global (bestx) de cada iteracion.
% Nota: a diferencia de patternsearch, el OutputFcn de particleswarm
% solo devuelve 'stop' (un unico argumento de salida).
    global historialIter historialBestFval historialBestX
    stop = false;

    switch state
        case 'init'
            historialIter      = [];
            historialBestFval  = [];
            historialBestX     = [];
        case 'iter'
            historialIter(end+1)     = optimValues.iteration;
            historialBestFval(end+1) = optimValues.bestfval;
            historialBestX(end+1,:)  = optimValues.bestx(:)';
    end
end