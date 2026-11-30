%% Identificacion de un motor DC (2 estados) por gradiente descendente
% ---------------------------------------------------------------------
% Mismo flujo de trabajo que "identificacion_monod_gradiente.m", pero con
% un modelo mucho mas cercano a electronica/mecatronica: un motor DC.
%
% Modelo (circuito de armadura + dinamica mecanica):
%   L di/dt    = -R*i - K*w + V           (electrica:  i = corriente)
%   J dw/dt    =  K*i - b*w               (mecanica:   w = velocidad angular)
%
% L (inductancia), K (constante de par/fem, Kt = Ke = K), J (inercia del
% rotor) se asumen CONOCIDAS (de hoja de datos o medidas por separado).
% Se identifican theta = [R, b]: la resistencia de armadura R y el
% coeficiente de friccion viscosa b -- los dos parametros que en la
% practica cambian mas (R con la temperatura, b con el desgaste de los
% rodamientos) y por eso conviene re-identificar.
%
% Entrada de prueba: un escalon de voltaje V (facil de aplicar en un
% banco de pruebas real).
%
% NOTA IMPORTANTE sobre identificabilidad: si solo se mide la velocidad
% w(t) (lo mas comun, con un encoder), este modelo tiene una AMBIGUEDAD
% estructural -- existen en general DOS pares distintos (R,b) que
% producen la MISMA respuesta w(t) (se puede demostrar resolviendo un
% sistema cuadratico sobre los coeficientes de la funcion de
% transferencia). Por eso aqui se mide tambien la corriente i(t) (con
% un sensor de corriente, tambien muy comun en un driver de motor): con
% ambas salidas el par (R,b) queda identificado sin ambiguedad. Esta es
% la misma leccion que en el ejemplo del biorreactor -- que salidas se
% miden importa tanto como el metodo de optimizacion que se use.
%
% El gradiente de J se calcula por DIFERENCIAS FINITAS y se aplica la
% misma regla vista en clase: theta_{k+1} = theta_k - alpha .* grad(J).

clear; clc; close all;

%% 1) "Motor real": parametros verdaderos y simulacion fina ----------------
theta_true = [2.0, 0.05];    % [R, b] verdaderos (desconocidos en la practica)
L = 0.05;                    % inductancia de armadura     [H]
K = 0.10;                    % constante de par/fem (Kt=Ke) [N.m/A] = [V.s/rad]
Jm = 0.02;                   % inercia del rotor            [kg.m^2]
V  = 12;                     % voltaje de entrada (escalon) [V]
z0 = [0; 0];                 % condiciones iniciales [i0; w0]

tfino = linspace(0, 2, 300)';
[~, Zfino] = ode45(@(t,z) motorDC(z, theta_true, L, K, Jm, V), tfino, z0);
ifino = Zfino(:,1);
wfino = Zfino(:,2);

%% 2) Datos "medidos": muestreo + ruido en corriente y velocidad -----------
rng(1);
N  = 20;
tk = linspace(0, 2, N)';
[~, Zk] = ode45(@(t,z) motorDC(z, theta_true, L, K, Jm, V), tk, z0);
ik = Zk(:,1);
wk = Zk(:,2);

sigma_i = 0.03*max(ik);      % 3% del valor pico, tipico de un sensor real
sigma_w = 0.03*max(wk);
im = ik + sigma_i*randn(N,1);   % corriente medida
wm = wk + sigma_w*randn(N,1);   % velocidad medida

%% 3) Gradiente descendente con gradiente numerico --------------------------
theta0 = [1.0, 0.02];    % estimacion inicial (deliberadamente alejada)

% Tasa de aprendizaje DISTINTA por parametro: J es mucho mas sensible a
% b que a R (misma razon que mu_max/Ks en el biorreactor).
alpha = [3e-6, 5e-8];

% Cotas de seguridad (mismo "clip" usado en PSO)
lb = [0.1, 0.001];
ub = [5.0, 1.0];

h    = 1e-6;      % paso de diferencias finitas
tol  = 1e-9;      % criterio de parada: ||grad J|| < tol
kmax = 2000;      % maximo de iteraciones

theta_hist = zeros(kmax+1, 2);
J_hist     = zeros(kmax+1, 1);

theta_hist(1,:) = theta0;
J_hist(1)       = costoJ(theta0, tk, im, wm, z0, L, K, Jm, V);

for k = 1:kmax
    theta_k = theta_hist(k,:);
    g = gradienteNumerico(@(th) costoJ(th, tk, im, wm, z0, L, K, Jm, V), theta_k, h);

    theta_next = theta_k - alpha.*g;
    theta_next = min(max(theta_next, lb), ub);   % clip de seguridad

    theta_hist(k+1,:) = theta_next;
    J_hist(k+1)       = costoJ(theta_next, tk, im, wm, z0, L, K, Jm, V);

    if norm(g) < tol
        theta_hist = theta_hist(1:k+1,:);
        J_hist     = J_hist(1:k+1);
        break;
    end
end

theta_est = theta_hist(end,:);

fprintf('theta verdadero = [R=%.4f, b=%.4f]\n', theta_true(1), theta_true(2));
fprintf('theta estimado  = [R=%.4f, b=%.4f]\n', theta_est(1), theta_est(2));
fprintf('iteraciones     = %d\n', size(theta_hist,1) - 1);
fprintf('J: %.4f -> %.6f\n', J_hist(1), J_hist(end));

%% 4) Simular el modelo ajustado para comparar con los datos ----------------
[~, Zhat] = ode45(@(t,z) motorDC(z, theta_est, L, K, Jm, V), tfino, z0);
ihat = Zhat(:,1);
what = Zhat(:,2);

%% 5) Figura 1 -- datos y ajuste (corriente y velocidad) --------------------
figure('Color', 'w');

subplot(2,1,1); hold on; box on;
plot(tfino, ifino, 'k-', 'LineWidth', 1.5);
plot(tk, im, 'o', 'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k');
plot(tfino, ihat, '--', 'Color', [0 0.447 0.741], 'LineWidth', 1.5);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$i(t)$ [A]', 'Interpreter', 'latex');
title('Corriente de armadura', 'Interpreter', 'latex');
legend('Real (sin ruido)', 'Medida $i_m(t_k)$', 'Ajustada $\hat{i}(t;\hat{\theta})$', ...
    'Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

subplot(2,1,2); hold on; box on;
plot(tfino, wfino, 'k-', 'LineWidth', 1.5);
plot(tk, wm, 'o', 'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k');
plot(tfino, what, '--', 'Color', [0 0.447 0.741], 'LineWidth', 1.5);
xlabel('$t$ [s]', 'Interpreter', 'latex');
ylabel('$\omega(t)$ [rad/s]', 'Interpreter', 'latex');
title('Velocidad angular', 'Interpreter', 'latex');
legend('Real (sin ruido)', 'Medida $\omega_m(t_k)$', 'Ajustada $\hat{\omega}(t;\hat{\theta})$', ...
    'Location', 'southoutside', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

%% 6) Figura 2 -- convergencia del costo y de los parametros ----------------
figure('Color', 'w');

subplot(2,1,1); hold on; box on;
semilogy(0:length(J_hist)-1, J_hist, '-', 'Color', [0 0.447 0.741], 'LineWidth', 1.4);
xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('$J(\theta_k)$', 'Interpreter', 'latex');
title('Convergencia del costo (escala log)', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

subplot(2,1,2); hold on; box on;
iters = 0:length(J_hist)-1;
plot(iters, theta_hist(:,1), '-', 'Color', [0 0.447 0.741], ...
    'LineWidth', 1.4, 'DisplayName', '$R$ estimado');
plot(iters, theta_hist(:,2), '-', 'Color', [0.85 0.33 0.10], ...
    'LineWidth', 1.4, 'DisplayName', '$b$ estimado');
plot([iters(1) iters(end)], theta_true(1)*[1 1], '--', ...
    'Color', [0 0.447 0.741], 'HandleVisibility', 'off');
plot([iters(1) iters(end)], theta_true(2)*[1 1], '--', ...
    'Color', [0.85 0.33 0.10], 'HandleVisibility', 'off');

xlabel('Iteracion $k$', 'Interpreter', 'latex');
ylabel('Valor del parametro', 'Interpreter', 'latex');
title('Convergencia de $\hat{\theta}_k$ hacia $\theta_{\mathrm{verdadero}}$ (linea punteada)', ...
    'Interpreter', 'latex');
legend('Location', 'best', 'Interpreter', 'latex');
set(gca, 'TickLabelInterpreter', 'latex');

%% 7) Figura 3 -- curvas de nivel de J(theta) y trayectoria del gradiente ---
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

plot(theta_hist(:,1), theta_hist(:,2), '-', 'Color', 'w', 'LineWidth', 1.2);
plot(theta0(1), theta0(2), 's', 'MarkerSize', 12, ...
    'MarkerFaceColor', 'w', 'MarkerEdgeColor', 'k', 'LineWidth', 1.5);
plot(theta_est(1), theta_est(2), 'o', 'MarkerSize', 8, ...
    'MarkerFaceColor', [0.85 0.33 0.10], 'MarkerEdgeColor', 'k');
plot(theta_true(1), theta_true(2), 'p', 'MarkerSize', 16, ...
    'MarkerFaceColor', [0.20 0.60 0.20], 'MarkerEdgeColor', 'k');

xlabel('$R$ [$\Omega$]', 'Interpreter', 'latex');
ylabel('$b$ [N.m.s]', 'Interpreter', 'latex');
title('Curvas de nivel de $J(\theta)$ y trayectoria del gradiente', ...
    'Interpreter', 'latex');
legend('Trayectoria', 'Estimacion inicial $\theta_0$', ...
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
% solo w(t) deja a (R,b) parcialmente no identificable (ver nota al
% inicio del script); usar tambien i(t) resuelve esa ambiguedad.
    [~, Z] = ode45(@(t,z) motorDC(z, theta, L, K, Jm, V), tk, z0);
    ihat = Z(:,1);
    what = Z(:,2);
    J = sum((im - ihat).^2) + sum((wm - what).^2);
end

function g = gradienteNumerico(fun, theta, h)
% Gradiente por diferencias finitas centradas.
    n = numel(theta);
    g = zeros(1, n);
    for j = 1:n
        e = zeros(1, n); e(j) = h;
        g(j) = (fun(theta + e) - fun(theta - e)) / (2*h);
    end
end
