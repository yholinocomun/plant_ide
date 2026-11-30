%% ================================================================
%  Algoritmos Geneticos en MATLAB con ga
%  Ejemplo del curso:  max f(x) = x(10-x),  x en [0,10]
%
%  Requiere: Global Optimization Toolbox.
%  Nota: ga SIEMPRE MINIMIZA, por eso se le pasa  -f(x).
%  Nota: ga usa codificacion REAL (no binaria): cada individuo es
%        directamente el numero x, sin decodificar bits.
% ================================================================
clear; clc; close all
rng(1)   % semilla: hace reproducible la corrida (cambiar o usar
         % rng('shuffle') para ver otra corrida)

%% ---------------- Problema ----------------
f   = @(x) x.*(10 - x);     % funcion a MAXIMIZAR
fun = @(x) -f(x);           % lo que se le entrega a ga (minimiza)
nvars = 1;                  % numero de variables
lb = 0;   ub = 10;          % cotas inferior y superior de x

%% ---------------- Parametros del AG ----------------
% Equivalencia con los parametros del curso:
%   PopulationSize    -> N
%   MaxGenerations    -> k_max
%   CrossoverFraction -> aprox. p_c (fraccion de hijos creados por cruce)
%   MutationFcn       -> tipo de mutacion y su tasa p_m
N    = 4;
kmax = 100;
pc   = 0.7;
pm   = 0.01;

% Con 1 variable, el cruce por defecto (scattered) solo copia a un
% padre; crossoverintermediate si mezcla numericamente a los dos.
opts = optimoptions('ga', ...
    'PopulationSize',    N, ...
    'MaxGenerations',    kmax, ...
    'CrossoverFraction', pc, ...
    'CrossoverFcn',      @crossoverintermediate, ...
    'MutationFcn',       {@mutationuniform, pm}, ...
    'PlotFcn',           @gaplotbestf, ...   % curva de convergencia
    'Display',           'iter');

%% ---------------- Ejecutar ga ----------------
% Sintaxis completa: ga(fun,nvars,A,b,Aeq,beq,lb,ub,nonlcon,options)
% [] = sin restricciones lineales ni no lineales
[x, fval, flag, out] = ga(fun, nvars, [],[], [],[], lb, ub, [], opts);

%% ---------------- Resultados ----------------
fprintf('\n=== Resultado de ga ===\n');
fprintf('x*      = %.4f   (exacto: 5)\n',  x);
fprintf('f(x*)   = %.4f   (exacto: 25)\n', -fval);   % -fval = f(x*)
fprintf('flag    = %d\n', flag);
fprintf('generaciones = %d,  evaluaciones de f = %d\n', ...
        out.generations, out.funccount);
fprintf('mensaje: %s\n', out.message);

%% ---------------- Figura: funcion y solucion ----------------
xx = linspace(lb, ub, 200);
figure('Color', 'w');
plot(xx, f(xx), 'LineWidth', 1.5); hold on
plot(x, -fval, 'ro', 'MarkerFaceColor', 'r', 'MarkerSize', 8);
grid on
xlabel('x'); ylabel('f(x) = x(10-x)');
legend('f(x)', 'solucion de ga', 'Location', 'south');
title('Maximizacion de f(x) con ga');

%% ---------------- Valor de flag (referencia) ----------------
%   1  tolerancia de f alcanzada (FunctionTolerance)
%   3  tolerancia de paso alcanzada
%   0  maximo de generaciones
%  -1  detenido por el usuario / funcion de salida
%  -2  sin solucion factible