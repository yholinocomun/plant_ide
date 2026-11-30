%% ================================================================
%  Algoritmo 3.4 -- Genetic Algorithm, implementado A MANO (sin "ga")
%  Ejemplo del curso:  max f(x) = x(10-x),  x en [0,10]
%  Codificacion binaria de ell=5 bits, poblacion inicial = la del
%  ejemplo visto en clase (diapositivas de Reproduccion y Cruce).
%
%  Entrada:  f, N, p_c, p_m, G, ell, k_max   (ver Algoritmo 3.4)
%  Salida :  x*, f(x*)
% ================================================================
clear; clc; close all
rng(1)   % semilla -- fija el sorteo de ruleta/cruce/mutacion para que
         % la corrida sea reproducible (cambiar o usar rng('shuffle')
         % para ver otra corrida; estos pasos SI son aleatorios, por
         % lo que a partir de la Generacion 1 ya no coinciden con las
         % diapositivas -- solo la poblacion inicial coincide).

%% ---------------- Entrada ----------------
f       = @(x) x.*(10 - x);  % funcion objetivo a maximizar
a = 0;  b = 10;               % intervalo de busqueda de x
ell     = 5;                  % bits/cromosoma  (2^5-1 = 31 niveles)
N       = 4;                  % tamano de poblacion
pc      = 0.7;                % prob. de cruce
pm      = 0.05;                % prob. de mutacion (por bit)
G       = 1;                  % brecha generacional (G=1 = reemplazo total)
nG      = round(G*N);         % individuos reemplazados por generacion
kmax    = 30;                 % maximo de generaciones
epsilon = 1e-4;                % tolerancia de convergencia en f_fit

%% -------- Paso 1: Inicializar --------
% Mismos 4 cromosomas usados en el ejemplo de clase. Para una
% poblacion totalmente aleatoria, reemplazar por:
%   poblacion = randi([0 1], N, ell);
poblacion = [1 0 0 0 0;   % individuo 1
             0 1 0 1 0;   % individuo 2
             1 1 0 0 1;   % individuo 3
             0 0 0 1 1];  % individuo 4

pesos = 2.^(ell-1:-1:0);   % [2^4 2^3 2^2 2^1 2^0], bit mas a la
                           % izquierda = mas significativo

k = 0;
hist_mejor = zeros(kmax+1, 1);  % para la curva de convergencia
mejor_hist_x = cell(kmax+1,1);

while true
    %% -------- Paso 2: Evaluar --------
    dec = poblacion * pesos';                  % valor decimal c/u
    x   = a + (b-a)/(2^ell-1) * dec;            % decodificacion
    fit = f(x);                                 % f_fit(i) para todo i

    [fit_mejor, idx_mejor] = max(fit);
    hist_mejor(k+1)   = fit_mejor;
    mejor_hist_x{k+1} = poblacion(idx_mejor,:);

    fprintf('--- Generacion %d ---\n', k);
    for i = 1:N
        fprintf('  ind %d: %s  dec=%2d  x=%.3f  f(x)=%.3f\n', ...
                i, sprintf('%d',poblacion(i,:)), dec(i), x(i), fit(i));
    end
    fprintf('  mejor: x=%.3f  f(x)=%.3f\n\n', x(idx_mejor), fit_mejor);

    %% -------- Paso 7: Criterio de parada --------
    % (se revisa aqui, con la poblacion que se acaba de evaluar)
    if k >= 1
        delta_fit = abs(hist_mejor(k+1) - hist_mejor(k));
    else
        delta_fit = Inf;
    end
    if k >= kmax || delta_fit < epsilon
        break
    end

    %% -------- Paso 3: Reproduccion (seleccion por ruleta) --------
    pool   = seleccion_ruleta(fit, nG);   % indices de padres elegidos
    padres = poblacion(pool, :);

    %% -------- Paso 4: Cruce (un punto, con prob. p_c) --------
    hijos = cruce_un_punto(padres, pc, ell);

    %% -------- Paso 5: Mutacion (bit a bit, con prob. p_m) --------
    hijos = mutacion_bits(hijos, pm);

    %% -------- Paso 6: Reemplazar --------
    poblacion(1:nG, :) = hijos;   % con G=1 (nG=N) es reemplazo total

    k = k + 1;   % "ir a Paso 2"
end

%% ---------------- Salida: x*, f(x*) ----------------
x_opt   = x(idx_mejor);
f_opt   = fit_mejor;
fprintf('=== Resultado (Generacion %d, criterio de parada) ===\n', k);
fprintf('cromosoma x* = %s\n', sprintf('%d', mejor_hist_x{k+1}));
fprintf('x*     = %.4f\n', x_opt);
fprintf('f(x*)  = %.4f   (optimo exacto: f(5)=25 en x=5)\n', f_opt);

%% ---------------- Figura: convergencia ----------------
figure('Color', 'w');
plot(0:k, hist_mejor(1:k+1), 'o-', 'LineWidth', 1.5, 'Color', [0 0.447 0.741]);
grid on
xlabel('Generaci\''on k', 'Interpreter', 'latex');
ylabel('mejor $f_{\mathrm{fit}}$ de la generaci\''on', 'Interpreter', 'latex');
title('Convergencia del AG (implementaci\''on manual)', 'Interpreter', 'latex');

%% ================= Funciones locales =====================
function pool = seleccion_ruleta(fit, nG)
    % Paso 3: selecciona nG padres con prob. proporcional al fitness
    % (ruleta con reemplazo -- un mismo individuo puede salir varias
    % veces, igual que en el ejemplo de clase).
    prob      = fit / sum(fit);
    acumulada = cumsum(prob);
    pool      = zeros(nG, 1);
    for j = 1:nG
        r       = rand;
        pool(j) = find(r <= acumulada, 1, 'first');
    end
end

function hijos = cruce_un_punto(padres, pc, ell)
    % Paso 4: empareja padres consecutivos (1-2, 3-4, ...) y, con
    % probabilidad pc, intercambia los bits desde un punto de corte
    % k~U{1,...,ell-1} en adelante. Si no hay cruce, el par pasa
    % clonado (sin cambios).
    nG    = size(padres, 1);
    hijos = padres;
    for j = 1:2:nG-1
        if rand < pc
            kcorte = randi([1, ell-1]);
            hijos(j,   kcorte+1:end) = padres(j+1, kcorte+1:end);
            hijos(j+1, kcorte+1:end) = padres(j,   kcorte+1:end);
        end
    end
    % si nG es impar, el ultimo individuo queda sin pareja -> pasa igual
end

function hijos = mutacion_bits(hijos, pm)
    % Paso 5: invierte cada bit de forma independiente con prob. pm
    mascara         = rand(size(hijos)) < pm;
    hijos(mascara)  = 1 - hijos(mascara);
end