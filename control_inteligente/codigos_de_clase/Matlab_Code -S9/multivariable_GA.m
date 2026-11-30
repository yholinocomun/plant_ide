%% ================================================================
%  AG para una funcion multimodal: Rastrigin 2D
%
%    f(x1,x2) = 20 + sum_{i=1}^{2} [ xi^2 - 10*cos(2*pi*xi) ]
%
%  Dominio: xi en [-5.12, 5.12].  Minimo global: f(0,0) = 0.
%  Muchos minimos locales -> dificil para metodos de gradiente.
%
%  Requiere: Global Optimization Toolbox (ga).
%  Opcional: Optimization Toolbox (fminunc) para la comparacion
%            con un metodo de gradiente.
%
%  Diferencias con el AG visto en clase (detalle en ga_ejemplo_inicial.m):
%   - ga codifica en REALES (no hay ell bits): el individuo es x=[x1 x2].
%   - ga MINIMIZA; Rastrigin ya se minimiza, no hace falta cambiar signo.
%   - CrossoverFraction ~ p_c (fraccion de hijos creados por cruce);
%     EliteCount = individuos que pasan intactos (no mutan ni se cruzan).
%   - Seleccion, cruce y mutacion usan los valores por defecto de ga
%     para reales (stochunif, scattered, adaptfeasible con cotas).
%
%  Nota: script no ejecutado en MATLAB al escribirlo; verificar.
% ================================================================
clear; clc; close all
rng(1)   % semilla para reproducibilidad

%% ---------------- Funcion de prueba ----------------
f2  = @(x1,x2) 20 + x1.^2 - 10*cos(2*pi*x1) ...
                  + x2.^2 - 10*cos(2*pi*x2);   % version para mallas
fun = @(x) f2(x(1), x(2));                     % version para ga (x = fila 1x2)

nvars = 2;
lb = -5.12*ones(1,nvars);
ub =  5.12*ones(1,nvars);

%% ---------------- Configuracion del AG ----------------
opts = optimoptions('ga', ...
    'PopulationSize',   100, ...
    'MaxGenerations',   500, ...
    'EliteCount',         5, ...
    'CrossoverFraction', 0.8, ...
    'PlotFcn',          @gaplotbestf, ...   % mejor f por generacion
    'Display',          'final');

%% ---------------- Ejecutar ga ----------------
% ga(fun,nvars,A,b,Aeq,beq,lb,ub,nonlcon,options)
[x, fval, flag, out] = ga(fun, nvars, [],[], [],[], lb, ub, [], opts);

fprintf('\n=== Resultado de ga ===\n');
fprintf('x*    = (%.4f, %.4f)   (global: (0,0))\n', x(1), x(2));
fprintf('f(x*) = %.3e           (global: 0)\n', fval);
fprintf('generaciones = %d,  evaluaciones de f = %d\n', ...
        out.generations, out.funccount);
fprintf('mensaje: %s\n', out.message);

%% ---------------- Superficie y solucion ----------------
[X1, X2] = meshgrid(linspace(lb(1), ub(1), 300));
Z = f2(X1, X2);

figure('Color', 'w');
surf(X1, X2, Z, 'EdgeColor', 'none'); hold on
plot3(x(1), x(2), fval, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
xlabel('x_1'); ylabel('x_2'); zlabel('f(x_1,x_2)');
title('Rastrigin 2D'); colorbar; view(-35, 45);


