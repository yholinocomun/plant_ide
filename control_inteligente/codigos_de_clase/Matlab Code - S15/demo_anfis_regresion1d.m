%% demo_anfis_regresion1d.m
% MT5307 - Control Inteligente | Semana 15: Regresion 1D con ANFIS
% Aproxima, a partir de datos con ruido, la funcion
%       d = f(x) = sin(x)/x,   x en [-10, 10]
% con un sistema TSK de orden 1 entrenado con el algoritmo hibrido.
% Requiere: Fuzzy Logic Toolbox (genfis, anfis, evalfis, plotmf)

clear; clc; close all;                 % limpia memoria, consola y figuras
rng(1);                                % semilla fija: resultados repetibles

%% 1) Funcion a aproximar
% sin(x)/x vale 1 en x = 0; se define "a mano" para evitar 0/0
f = @(x) (x == 0) + (x ~= 0).*sin(x)./(x + (x == 0));

%% 2) Datos de entrenamiento: 51 puntos equiespaciados con ruido
xtr = linspace(-10, 10, 51)';          % 51 x 1
dtr = f(xtr) + 0.03*randn(size(xtr));  % salida medida (con ruido)

%% 3) Datos de validacion: 200 puntos aleatorios (no vistos)
xv = 20*rand(200, 1) - 10;             % uniformes en [-10, 10]
dv = f(xv) + 0.03*randn(size(xv));

%% 4) FIS inicial: 5 gaussianas sobre x  ->  M = 5 reglas TSK de orden 1
% R^j: SI x es A_j ENTONCES f_j = p_j*x + r_j
optG = genfisOptions('GridPartition');          % opciones para particion en malla
optG.NumMembershipFunctions       = 5;          % L = 5 membresias sobre x
optG.InputMembershipFunctionType  = 'gaussmf';  % premisas gaussianas (c, sigma)
optG.OutputMembershipFunctionType = 'linear';   % consecuentes lineales f_j = p_j*x + r_j
fis0 = genfis(xtr, dtr, optG);                  % crea el FIS inicial a partir de los datos
fprintf('Reglas: %d | parametros: %d\n', ...    % muestra M y el total de parametros:
    numel(fis0.Rules), 2*5 + 2*5);          % 2L de premisa + 2L de consecuente = 20

%% 5) Entrenamiento hibrido: LS (consecuentes) + gradiente (premisas)
optA = anfisOptions('InitialFIS', fis0, ...          % FIS de partida
    'EpochNumber', 100, ...          % numero de epocas
    'ValidationData', [xv dv]);      % datos no vistos [entrada salida]
optA.DisplayANFISInformation = 0;      % no muestra el resumen del FIS al inicio
optA.DisplayErrorValues      = 0;      % no muestra el error en cada epoca
optA.DisplayStepSize         = 0;      % no muestra el paso del gradiente
optA.DisplayFinalResults     = 0;      % no muestra el resumen final
% Salidas de anfis (~ descarta la salida que no se usa):
%   1) FIS de la ultima epoca           (no se usa)
%   2) errTr : RMSE de entrenamiento por epoca
%   3) tamano de paso por epoca         (no se usa)
%   4) fisVal: FIS con el MENOR error de validacion (el que se usa)
%   5) errVal: RMSE de validacion por epoca
[~, errTr, ~, fisVal, errVal] = anfis([xtr dtr], optA);   % datos: [entrada salida]

%% 6) Error por epoca (RMSE)
figure('Color', 'w');
plot(errTr, 'b', 'LineWidth', 1.5); hold on;
plot(errVal, 'r--', 'LineWidth', 1.5);
xlabel('Epoca'); ylabel('RMSE'); grid on;
legend('Entrenamiento', 'Validacion');
title('Algoritmo hibrido: error por epoca');

%% 7) Funciones de pertenencia antes y despues
figure('Color', 'w');
subplot(2,1,1); plotmf(fis0,   'input', 1); title('Membresias iniciales');
subplot(2,1,2); plotmf(fisVal, 'input', 1); title('Membresias entrenadas');

%% 8) Ajuste: funcion verdadera, datos y salida del FIS
xg = linspace(-10, 10, 400)';          % malla fina solo para graficar
yg = evalfis(fisVal, xg);
figure('Color', 'w');
plot(xg, f(xg), 'k', 'LineWidth', 1.2); hold on;
plot(xtr, dtr, 'bo', 'MarkerSize', 4);
plot(xg, yg, 'r', 'LineWidth', 1.5);
xlabel('x'); ylabel('y'); grid on;
legend('f(x) verdadera', 'datos de entrenamiento', 'ANFIS');
title('Regresion 1D con ANFIS');

%% 9) Modelos lineales locales: cada regla es una recta
% Premisa gaussmf: parametros [sigma c]; consecuente linear: [p r]
figure('Color', 'w');
plot(xg, yg, 'r', 'LineWidth', 1.5); hold on;
for j = 1:numel(fisVal.Rules)
    pm = fisVal.Inputs(1).MembershipFunctions(j).Parameters;   % [sigma c]
    pc = fisVal.Outputs(1).MembershipFunctions(j).Parameters;  % [p r]
    xl = linspace(pm(2) - pm(1), pm(2) + pm(1), 20);           % c +/- sigma
    plot(xl, pc(1)*xl + pc(2), 'b--', 'LineWidth', 1.5);       % f_j = p x + r
    plot(pm(2), pc(1)*pm(2) + pc(2), 'b^', 'MarkerFaceColor', 'b');
end
xlabel('x'); ylabel('y'); grid on; ylim([-0.6 1.4]);
legend('ANFIS', 'f_j = p_j x + r_j (en c_j \pm \sigma_j)');
title('Cada regla aporta una recta donde su premisa se activa');

%% 10) Error en validacion
rmse = sqrt(mean((dv - evalfis(fisVal, xv)).^2));
fprintf('RMSE validacion (L = 5): %.4f   (ruido: 0.03)\n', rmse);

%% 11) Comparacion: numero de reglas L = 3, 5, 9
% Parametros: premisa 2L (c, sigma) + consecuente 2L (p, r) = 4L
fprintf('\n   L   Param.   RMSE train   RMSE val\n');
for L = [3 5 9]
    o = genfisOptions('GridPartition');
    o.NumMembershipFunctions       = L;
    o.InputMembershipFunctionType  = 'gaussmf';
    o.OutputMembershipFunctionType = 'linear';
    optA.InitialFIS = genfis(xtr, dtr, o);
    [~, ~, ~, fL] = anfis([xtr dtr], optA);
    eTr = sqrt(mean((dtr - evalfis(fL, xtr)).^2));
    eV  = sqrt(mean((dv  - evalfis(fL, xv )).^2));
    fprintf('  %2d   %5d   %10.4f   %8.4f\n', L, 4*L, eTr, eV);
end

%% 12) Para discutir
% - Con L = 9 hay 36 parametros para 51 datos con ruido: ¿baja el error
%   de entrenamiento por debajo del ruido? ¿Y el de validacion?
% - ¿Donde se ubican los centros entrenados? ¿Coinciden con los picos?
% - Fuera de [-10, 10], ¿que devuelve el FIS? (pruebe evalfis(fisVal, 15))