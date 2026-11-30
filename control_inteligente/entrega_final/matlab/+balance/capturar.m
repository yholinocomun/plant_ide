function archivo = capturar(puerto,segundos,etiqueta)
% Recibe captura_lqr V3 autonomo. El control permanece en el ESP32 a 100 Hz.
% Un unico propietario del puerto; ninguna orden de motores al conectar.
arguments
    puerto (1,1) string
    segundos (1,1) double {mustBePositive} = 90
    etiqueta (1,1) string = "lqr_lazo_cerrado"
end
assert(~isempty(regexp(etiqueta,'^[a-zA-Z0-9_-]+$','once')),'Etiqueta invalida');

%% 1. Abrir puerto y preparar cierre garantizado
root = fileparts(fileparts(mfilename('fullpath')));
out = fullfile(root,'datos','crudos');
if ~isfolder(out), mkdir(out); end
archivo = fullfile(out,etiqueta+"_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'))+".csv");
try
    s = serialport(puerto,230400,'Timeout',0.2);
catch err
    error('captura:Puerto','No se pudo abrir %s. Cierre Monitor serie, Serial Plotter u otra captura. Detalle: %s',puerto,err.message);
end
configureTerminator(s,"LF");
% Esta funcion es dueña del puerto. Al retornar se libera su objeto serial.

%% 2. Identificar firmware antes de enviar comandos de control
probe = tic; identified = false; pending = ""; lastProbe = -1;
while toc(probe)<8
    if toc(probe)-lastProbe>0.5
        write(s,'?','char'); lastProbe = toc(probe);
    end
    if s.NumBytesAvailable>0
        pending = pending + string(char(read(s,s.NumBytesAvailable,'uint8')));
        if contains(pending,"# CAPTURA_LQR_V3_AUTO"), identified=true; break; end
        if strlength(pending)>4096, pending=extractAfter(pending,strlength(pending)-2048); end
    end
    pause(0.02);
end
assert(identified,'No se detecto captura_lqr V3 autonomo. Verifique firmware y puerto. No se activaron motores.');
flush(s);
write(s,'f','char'); % Solicitar signo y ganancias reales de la placa.
fid = fopen(archivo,'w'); assert(fid>=0,'No se pudo abrir el CSV');
cleanupArchivo = onCleanup(@()fclose(fid));
fidEventos=fopen(replace(archivo,'.csv','_eventos.txt'),'w');
assert(fidEventos>=0,'No se pudo abrir registro de eventos');
cleanupEventos=onCleanup(@()fclose(fidEventos));
fprintf(fid,'seq,t_us,dt_us,theta_deg,theta_dot_dps,x_m,x_dot_ms,u_ctrl,d_pwm,u_cmd,u_applied,setpoint_deg,control_on,pos_on,sat\n');

%% 3. Ventana de mando (MATLAB no recalcula el LQR)
f = figure('Name','Toma de datos reales - LQR','NumberTitle','off','Position',[100 100 800 390]);
cleanupVentana = onCleanup(@()cerrarVentana(f));
uicontrol(f,'Style','pushbutton','String','ACTIVAR LQR','Position',[20 325 180 40], ...
    'Callback',@(~,~)write(s,'a','char'));
uicontrol(f,'Style','pushbutton','String','PARAR MOTORES','Position',[220 325 180 40], ...
    'Callback',@(~,~)parar(s));
uicontrol(f,'Style','pushbutton','String','Excitacion ON/OFF','Position',[420 325 180 40], ...
    'Callback',@(~,~)write(s,'e','char'));
botonInvertir=uicontrol(f,'Style','pushbutton','String','Invertir mando (i)', ...
    'Position',[20 270 180 40],'Callback',@(~,~)write(s,'i','char'));
uicontrol(f,'Style','pushbutton','String','Espacio: ON/OFF', ...
    'Position',[220 270 180 40],'Callback',@(~,~)write(s,' ','char'));
configuracion=uicontrol(f,'Style','text','Position',[20 215 760 45], ...
    'String','Esperando signo confirmado por el ESP32...');
aviso=uicontrol(f,'Style','text','Position',[20 160 760 50], ...
    'String','Autonomo: inv=-1 al arrancar. Cerrar ventana SOLO finaliza la captura.');
status = uicontrol(f,'Style','text','Position',[20 10 760 145], ...
    'FontSize',12,'String','El LQR arranca al colocar el robot vertical. No requiere MATLAB.');

%% 4. Recibir CSV y mantener comunicacion con el firmware
inicio = tic; inicioControl = NaN; ultimaFila = 0;
buffer = ""; n = 0; terminar = false; motivo = "Ventana cerrada por usuario";
try
    while isgraphics(f) && ~terminar
        ahora = toc(inicio);
        if s.NumBytesAvailable>0
            buffer = buffer + string(char(read(s,s.NumBytesAvailable,'uint8')));
            lines = split(buffer,newline); buffer=lines(end);
            for k=1:numel(lines)-1
                ln = strtrim(lines(k));
                if startsWith(ln,"#")
                    fprintf(fidEventos,'%.3f %s\n',ahora,ln);
                    fprintf('%s\n',ln);
                    if startsWith(ln,"# CONFIG")
                        set(configuracion,'String',ln);
                    else
                        set(aviso,'String',ln);
                    end
                    continue;
                end
                v=str2double(split(ln,','));
                if numel(v)~=15 || ~all(isfinite(v)), continue; end
                fprintf(fid,'%s\n',ln); n=n+1; ultimaFila=ahora;
                if v(13)==1, set(botonInvertir,'Enable','off');
                else, set(botonInvertir,'Enable','on'); end
                if v(13)==1 && isnan(inicioControl), inicioControl=ahora; end
                if ~isnan(inicioControl) && v(13)==0
                    motivo="El ESP32 desactivo el control; revisar el registro";
                    terminar=true;
                end
                if mod(n,10)==0
                    transcurrido=0;
                    if ~isnan(inicioControl), transcurrido=ahora-inicioControl; end
                    set(status,'String',sprintf(['Tiempo activo: %.1f / %.1f s | Filas: %d\n' ...
                        'Angulo: %.2f deg | PWM aplicado: %.0f\nControl activo: %d | Excitacion: %.1f PWM'], ...
                        transcurrido,segundos,n,v(4),v(11),v(13),v(9)));
                end
            end
        end
        if ~isnan(inicioControl) && ahora-inicioControl>=segundos
            motivo="Duracion completada"; terminar=true;
        elseif isnan(inicioControl) && ahora>120
            motivo="No se activo el LQR en 120 s"; terminar=true;
        elseif ahora-ultimaFila>2
            motivo="Sin telemetria durante 2 s"; terminar=true;
        end
        drawnow; pause(0.002);
    end
catch err
    motivo="Captura interrumpida: "+string(err.message);
    warning('captura:Interrumpida','%s. Se conserva el CSV parcial.',motivo);
end
% Finalizar captura NO desactiva el controlador autonomo.
fprintf("Captura finalizada. El LQR sigue activo salvo orden de parada o caida.\n");
fprintf('%s. %d filas guardadas en:\n%s\n',motivo,n,archivo);
end

function parar(s)
try
    write(s,'s','char');
catch
    warning("No se pudo enviar parada: use la desconexion fisica de motores.");
end
end
function cerrarVentana(f)
if isgraphics(f), delete(f); end
end
