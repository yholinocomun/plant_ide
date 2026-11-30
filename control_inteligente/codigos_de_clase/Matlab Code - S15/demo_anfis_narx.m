%% demo_anfis_narx.m
% MT5307 - Control Inteligente | Semana 14: ANFIS-NARX
% Identifica la planta y(k) = y(k-1)/(1 + y(k-1)^2) + u(k-1)^3 con un
% sistema TSK de orden 1 (malla 3x3 -> 9 reglas) entrenado con el
% algoritmo hibrido. Mismos datos que las Demos 5 y 7.
% Requiere: Fuzzy Logic Toolbox (genfis, anfis, evalfis, plotmf)

clear; clc; close all;                 % limpia memoria, consola y figuras
rng(1);                                % semilla fija: resultados repetibles

%% 1) Senal de excitacion APRBS (igual que en las Demos 5 y 7)
N = 3000;                              % numero total de muestras
u = [];                                % la senal se construye tramo a tramo
while numel(u) < N
    a = 2*rand - 1;                    % amplitud aleatoria en [-1, 1]
    L = randi([3 15]);                 % duracion aleatoria del tramo
    u = [u; a*ones(L,1)];              % agrega el tramo constante
end
u = u(1:N);

%% 2) Simulacion de la planta (experimento)
y = zeros(N,1);                        % condicion inicial y(1) = 0
for k = 1:N-1
    y(k+1) = y(k)/(1 + y(k)^2) + u(k)^3;   % ecuacion de la planta
end
y = y + 0.02*randn(N,1);               % ruido de medicion

%% 3) Datos de entrenamiento y validacion
Ne = 2000;                             % primeras 2000 muestras: entrenamiento
ue = u(1:Ne);      ye = y(1:Ne);
uv = u(Ne+1:end);  yv = y(Ne+1:end);   % ultimas 1000: validacion (no vistas)
Nv = numel(yv);

%% 4) Regresor NARX con ny = nu = 1, d = 1
% x(k) = [y(k-1), u(k-1)]  ->  objetivo d(k) = y(k)
X  = [ye(1:end-1) ue(1:end-1)];        % entrenamiento: Nef x 2
d  = ye(2:end);                        % Nef x 1
Xv = [yv(1:end-1) uv(1:end-1)];        % validacion (a un paso, con y medida)
dv = yv(2:end);

%% 5) Tarea 1: FIS inicial en malla 3x3 y entrenamiento hibrido
% R^j: SI y(k-1) es A^j Y u(k-1) es B^j ENTONCES yhat^j = p1j*y + p2j*u + rj
optG = genfisOptions('GridPartition');          % opciones para particion en malla
optG.NumMembershipFunctions       = 3;          % L = 3 por entrada -> M = 9
optG.InputMembershipFunctionType  = 'gaussmf';  % premisas gaussianas (c, sigma)
optG.OutputMembershipFunctionType = 'linear';   % consecuentes lineales (ARX local)
fis0 = genfis(X, d, optG);                      % FIS inicial a partir de los datos
fis0.Inputs(1).Name = 'y_k1';                   % nombre de la entrada 1: y(k-1)
fis0.Inputs(2).Name = 'u_k1';                   % nombre de la entrada 2: u(k-1)
fis0.Outputs(1).Name = 'y_k';                   % nombre de la salida: y(k)

optA = anfisOptions('InitialFIS', fis0, ...     % FIS de partida
                    'EpochNumber', 50, ...      % numero de epocas
                    'ValidationData', [Xv dv]); % datos no vistos [entradas salida]
optA.DisplayANFISInformation = 0;      % no muestra el resumen del FIS
optA.DisplayErrorValues      = 0;      % no muestra el error en cada epoca
optA.DisplayStepSize         = 0;      % no muestra el paso del gradiente
optA.DisplayFinalResults     = 0;      % no muestra el resumen final

% errTr/errVal: RMSE por epoca; fisVal: FIS con el menor error de validacion
[~, errTr, ~, fisVal, errVal] = anfis([X d], optA);

figure('Color', 'w');
plot(errTr, 'b', 'LineWidth', 1.5); hold on;
plot(errVal, 'r--', 'LineWidth', 1.5);
xlabel('Epoca'); ylabel('RMSE (a un paso)'); grid on;
legend('Entrenamiento', 'Validacion');
title('ANFIS-NARX: error por epoca');

%% 6) Tarea 2: membresias antes y despues; reglas como ARX locales
figure('Color', 'w');
subplot(2,2,1); plotmf(fis0,   'input', 1); title('y(k-1): inicial');
subplot(2,2,2); plotmf(fis0,   'input', 2); title('u(k-1): inicial');
subplot(2,2,3); plotmf(fisVal, 'input', 1); title('y(k-1): entrenada');
subplot(2,2,4); plotmf(fisVal, 'input', 2); title('u(k-1): entrenada');

nombres = {'Bajo', 'Medio', 'Alto'};   % etiquetas de las 3 membresias
fprintf('Reglas entrenadas (ARX locales):\n');
for j = 1:numel(fisVal.Rules)
    ia = fisVal.Rules(j).Antecedent;                     % [MF de y, MF de u]
    ic = fisVal.Rules(j).Consequent;                     % consecuente de la regla
    p  = fisVal.Outputs(1).MembershipFunctions(ic).Parameters;   % [p1 p2 r]
    fprintf(['R%d: SI y es %-5s Y u es %-5s ENTONCES ', ...
             'y(k) = %6.3f y(k-1) %+6.3f u(k-1) %+6.3f\n'], ...
            j, nombres{ia(1)}, nombres{ia(2)}, p(1), p(2), p(3));
end
% Para leer: en la planta dy(k)/dy(k-1) = (1 - y^2)/(1 + y^2)^2 y
% dy(k)/du(k-1) = 3u^2. Se espera p1 cerca de 1 en "y Medio" y pequeno en
% "y Bajo/Alto"; p2 grande en "u Bajo/Alto" y cerca de 0 en "u Medio".

%% 7) Tarea 3: superficie del FIS frente a la funcion verdadera
[Yg, Ug] = meshgrid(linspace(-1.5, 1.5, 31), linspace(-1, 1, 31));
Zv = Yg./(1 + Yg.^2) + Ug.^3;                         % funcion verdadera
Zf = reshape(evalfis(fisVal, [Yg(:) Ug(:)]), size(Yg)); % salida del FIS

figure('Color', 'w');
subplot(1,2,1); surf(Ug, Yg, Zv); shading interp;
xlabel('u(k-1)'); ylabel('y(k-1)'); zlabel('y(k)'); title('Planta');
subplot(1,2,2); surf(Ug, Yg, Zf); shading interp;
xlabel('u(k-1)'); ylabel('y(k-1)'); zlabel('y(k)'); title('ANFIS 3x3');

%% 8) Tarea 4: simulacion en paralelo y NRMSE
% NRMSE = ||y - yhat|| / ||y - media(y)||   (0 = perfecto, 1 = la media)
nrmse = @(yr, yp) norm(yr - yp) / norm(yr - mean(yr));

yOL = [yv(1); evalfis(fisVal, Xv)];    % a un paso (usa la y medida)

yh = zeros(Nv,1);                      % modo paralelo (usa su propia salida)
yh(1) = yv(1);                         % arranca desde la salida medida
for k = 2:Nv
    yh(k) = evalfis(fisVal, [yh(k-1) uv(k-1)]);   % el FIS se realimenta
end
fprintf('\nNRMSE a un paso : %.3f\n', nrmse(yv, yOL));
fprintf('NRMSE paralelo  : %.3f  (la prueba exigente)\n', nrmse(yv, yh));

figure('Color', 'w');
plot(yv, 'k'); hold on;
plot(yOL, 'g--');
plot(yh, 'b');
legend('Planta', 'ANFIS a un paso', 'ANFIS paralelo');
xlabel('k'); ylabel('y(k)'); xlim([1 300]); grid on;
title('ANFIS-NARX (malla 3x3) en validacion');

%% 9) Tarea 5: particion por agrupamiento sustractivo
optC = genfisOptions('SubtractiveClustering');  % una regla por grupo de datos
optC.ClusterInfluenceRange = 0.5;               % radio de los grupos (ajustable)
optA.InitialFIS = genfis(X, d, optC);           % FIS inicial por agrupamiento
[~, ~, ~, fisC] = anfis([X d], optA);           % entrenamiento hibrido

yC = zeros(Nv,1);  yC(1) = yv(1);               % simulacion en paralelo
for k = 2:Nv
    yC(k) = evalfis(fisC, [yC(k-1) uv(k-1)]);
end

%% 10) Numero de parametros de cada FIS
% premisa: 2 por gaussiana (c, sigma); consecuente: 3 por regla (p1, p2, r)
npar = @(F) 2*(numel(F.Inputs(1).MembershipFunctions) + ...
               numel(F.Inputs(2).MembershipFunctions)) + 3*numel(F.Rules);
