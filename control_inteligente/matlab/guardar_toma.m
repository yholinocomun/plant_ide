function [datos,carpeta_imagenes] = guardar_toma(archivo_csv,carpeta_salida)
% POSTPROCESAMIENTO: datos originales, variables de clase y figuras ordenadas.
% No filtra ni normaliza: preserva unidades fisicas y muestras originales.
arguments
    archivo_csv (1,1) string
    carpeta_salida (1,1) string = ""
end

%% 1. Leer la captura completa
registro = readtable(archivo_csv);
variables = {'seq','t_us','dt_us','theta_deg','theta_dot_dps','x_m', ...
    'x_dot_ms','u_ctrl','d_pwm','u_cmd','u_applied','setpoint_deg','control_on','pos_on','sat'};
assert(all(ismember(variables,registro.Properties.VariableNames)), ...
    'Formato incompatible: se esperan las 15 columnas de captura_lqr.');
assert(height(registro)>=2,'El CSV tiene menos de dos muestras. Se conserva para diagnostico.');
assert(all(isfinite(registro{:,variables}),'all'),'Hay valores no finitos en el CSV.');
root = fileparts(fileparts(mfilename('fullpath')));
[~,nombre] = fileparts(archivo_csv);
if carpeta_salida=="", carpeta_salida=root; end
carpeta_imagenes = fullfile(carpeta_salida,'imagen de toma de data','01_capturas_lqr',nombre);
carpeta_datos = fullfile(carpeta_salida,'datos','formato_clase');
if ~isfolder(carpeta_imagenes), mkdir(carpeta_imagenes); end
if ~isfolder(carpeta_datos), mkdir(carpeta_datos); end

%% 2. Elegir un segmento activo continuo para las variables de clase
% Un corte, reinicio o muestra perdida inicia otro segmento. No se unen.
activo = registro.control_on==1;
salto = [true; diff(registro.seq)~=1 | diff(registro.t_us)<=0 | ...
    diff(registro.t_us)>12000];
inicios = find(activo & ([true; ~activo(1:end-1)] | salto));
fines = find(activo & ([~activo(2:end); true] | [salto(2:end); true]));
filas = [];
if ~isempty(inicios)
    [~,indice] = max(fines-inicios+1);
    filas = (inicios(indice):fines(indice))';
end
T = registro(filas,:);
if isempty(filas)
    warning('toma:SinControl','No hubo control activo. Se guardan el registro completo y las figuras.');
    t=zeros(0,1);
else
    t=(T.t_us-T.t_us(1))*1e-6;
end

%% 3. Formato de clase (referencia constante en este firmware)
y = T.theta_deg;                         % Salida: angulo [deg]
r = T.setpoint_deg;                      % Referencia [deg]
e = r-y;                                % Error [deg]
assert(isempty(r) || all(r==r(1)), ...
    'Este calculo de de presupone referencia constante.');
de = -T.theta_dot_dps;                   % Derivada del error usando giroscopio
if numel(t)>=2, ei=cumtrapz(t,e); else, ei=zeros(size(t)); end
u = T.u_applied;                         % Entrada real PWM al actuador
x = T.x_m; dx = T.x_dot_ms;              % Encoders promediados por el ESP32
u_controlador = T.u_ctrl;                % Salida LQR antes de compensacion
excitacion = T.d_pwm;                    % Senal externa anadida al mando
% u no es par medido ni voltaje. x no son cuentas individuales de encoder.
datos = struct('t',t,'y',y,'r',r,'e',e,'de',de,'ei',ei,'u',u, ...
    'x',x,'dx',dx,'u_controlador',u_controlador,'excitacion',excitacion, ...
    'filas_originales',filas,'archivo_original',archivo_csv);

%% 4. Indicadores de la captura (no certifican identificabilidad)
calidad.muestras_totales=height(registro);
calidad.muestras_activas=sum(activo);
calidad.muestras_segmento=numel(filas);
calidad.segmentos_activos=numel(inicios);
calidad.muestras_perdidas=sum(max(diff(registro.seq)-1,0));
calidad.reinicio_o_desorden=any(diff(registro.seq)<=0 | diff(registro.t_us)<=0);
calidad.hubo_excitacion=any(registro.d_pwm(activo)~=0);
calidad.saturacion_pct=NaN;
calidad.duracion_segmento_s=0;
calidad.rms_error_deg=NaN;
if ~isempty(t)
    calidad.duracion_segmento_s=t(end);
    calidad.saturacion_pct=100*mean(T.sat);
    calidad.rms_error_deg=sqrt(mean(e.^2));
end
% Para identificacion se revisaran excitacion, cobertura y validacion aparte.

%% 5. Guardar datos en MAT y CSV; registro contiene TODAS las muestras
save(fullfile(carpeta_datos,nombre+".mat"),'registro','datos','calidad', ...
    't','y','r','e','de','ei','u','x','dx','u_controlador','excitacion');
clase=table(t,y,r,e,de,ei,u,x,dx,u_controlador,excitacion);
writetable(clase,fullfile(carpeta_datos,nombre+"_clase.csv"));
writetable(struct2table(calidad),fullfile(carpeta_datos,nombre+"_calidad.csv"));

%% 6. Figuras del registro COMPLETO, incluso arranque y paradas
% Insertar NaN en discontinuidades para no unir visualmente tramos separados.
todo_t=(registro.t_us-registro.t_us(1))*1e-6;
series={ [registro.theta_deg registro.setpoint_deg], ...
    registro.theta_dot_dps, [registro.x_m registro.x_dot_ms], ...
    [registro.u_ctrl registro.u_applied registro.d_pwm] };
f=nuevaFigura(); tiledlayout(f,2,1,'TileSpacing','compact');
nexttile; trazar(series{1}); ylabel('Angulo (deg)');
legend('Medido','Referencia','Location','best');title('Registro: respuesta angular');
nexttile; trazar(series{2}); ylabel('Velocidad angular (deg/s)');
exportar(f,'01_angulo_y_velocidad');

f=nuevaFigura(); tiledlayout(f,2,1,'TileSpacing','compact');
nexttile; trazar(series{3}(:,1)); ylabel('Posicion (m)');title('Registro: encoders promediados');
nexttile; trazar(series{3}(:,2)); ylabel('Velocidad (m/s)');
exportar(f,'02_posicion_y_velocidad');

f=nuevaFigura(); tiledlayout(f,2,1,'TileSpacing','compact');
nexttile; trazar(series{4}(:,1:2)); ylabel('Mando (PWM)');
legend('LQR antes de compensacion','Aplicado al motor','Location','best');title('Registro: entrada y excitacion');
nexttile; trazar(series{4}(:,3)); ylabel('Excitacion (PWM)');
exportar(f,'03_control_y_excitacion');

f=nuevaFigura(); tiledlayout(f,3,1,'TileSpacing','compact');
nexttile; trazar([registro.control_on registro.sat]); ylim([-.1 1.1]);
ylabel('Estado (0/1)'); legend('LQR activo','Saturacion','Location','best');title('Calidad del registro');
nexttile; trazar(registro.dt_us*1e-3); ylabel('Periodo control (ms)');
nexttile; trazar([NaN; diff(registro.t_us)*1e-3]); ylabel('Periodo recibido (ms)');
exportar(f,'04_estado_y_muestreo');
disp(struct2table(calidad));
fprintf('MAT y CSV de clase: %s\nFiguras: %s\n',carpeta_datos,carpeta_imagenes);

    function trazar(valores)
        % Cada tramo se representa sin interpolar huecos.
        cortes=find(salto); limites=[cortes; height(registro)+1];
        tt=[]; vv=[];
        for j=1:numel(limites)-1
            q=limites(j):limites(j+1)-1;
            tt=[tt;todo_t(q);NaN]; %#ok<AGROW>
            vv=[vv;valores(q,:);NaN(1,size(valores,2))]; %#ok<AGROW>
        end
        plot(tt,vv,'LineWidth',1.2);grid on;xlabel('Tiempo desde inicio del registro (s)');
        set(gca,'FontSize',11,'TickLabelInterpreter','none');
    end
    function exportar(fig,base)
        exportgraphics(fig,fullfile(carpeta_imagenes,string(base)+".png"),'Resolution',300);
        exportgraphics(fig,fullfile(carpeta_imagenes,string(base)+".pdf"),'ContentType','vector');
        close(fig);
    end
end
function f=nuevaFigura()
f=figure('Visible','off','Color','w','Position',[100 100 1100 720]);
end
