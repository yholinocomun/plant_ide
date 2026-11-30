function archivo = registrar_controlador(puerto,tecnica,segundos)
% Uso explícito en banco: registrar_controlador("COM5",2,30)
% Selecciona y lee. El usuario pulsa ARMAR con el robot sujeto en vertical.
arguments
    puerto (1,1) string
    tecnica (1,1) double {mustBeInteger,mustBeInRange(tecnica,1,5)}
    segundos (1,1) double {mustBePositive}=30
end
base=fileparts(mfilename('fullpath'));
carpeta=fullfile(base,'datos','ensayos_reales'); if ~isfolder(carpeta), mkdir(carpeta); end
prefijo="modo"+tecnica+"_"+string(datetime('now','Format','yyyyMMdd_HHmmss_SSS'));
archivo=fullfile(carpeta,prefijo+".csv");
s=serialport(puerto,230400,'Timeout',.15); configureTerminator(s,"LF");
% Sólo '?' hasta reconocer la placa final y la versión exacta de las tablas.
modelo=load(fullfile(base,'resultados','disenos.mat'),'C');
firma=balance.firma(modelo.C);
respuesta=esperar(s,'?',sprintf('# BALANCE_FINAL_V1 %08x',firma));
finSeguro=onCleanup(@()write(s,'s','char')); write(s,'s','char');
esperar(s,char('0'+tecnica),sprintf('# MODO %d',tecnica));
fid=fopen(archivo,'w'); assert(fid>=0); cerrar=onCleanup(@()fclose(fid));
evt=fopen(fullfile(carpeta,prefijo+"_eventos.txt"),'w'); assert(evt>=0);
cerrarEvt=onCleanup(@()fclose(evt)); fprintf(evt,'%s\n',respuesta);
fprintf(fid,['seq,t_us,dt_us,theta_deg,theta_dot_dps,x_m,x_dot_ms,u_ctrl,' ...
    'd_pwm,u_cmd,u_applied,setpoint_deg,control_on,pos_on,sat,modo,inferencia_us\n']);
f=figure('Name','Ensayo físico','NumberTitle','off','MenuBar','none','Position',[200 200 510 150]);
cerrarFig=onCleanup(@()cerrarFigura(f));
uicontrol(f,'String','ARMAR','Position',[20 80 125 40],'Callback',@(~,~)write(s,'a','char'));
uicontrol(f,'String','PARAR','Position',[165 80 125 40],'Callback',@(~,~)parar());
etq=uicontrol(f,'Style','text','Position',[15 10 470 50],'String','Esperando armado manual');
inicio=tic; tActivo=NaN; ultima=0; latido=-1; buffer=""; salir=false;
while isgraphics(f) && ~salir && toc(inicio)<120+segundos
    ahora=toc(inicio);
    if ahora-latido>.12, write(s,'~','char'); latido=ahora; end
    if s.NumBytesAvailable>0
        buffer=buffer+string(char(read(s,s.NumBytesAvailable,'uint8')));
        lineas=split(buffer,newline); buffer=lineas(end);
        for linea=lineas(1:end-1)'
            linea=strtrim(linea);
            if startsWith(linea,"#"), fprintf(evt,'%.3f %s\n',ahora,linea); continue; end
            v=str2double(split(linea,','));
            if numel(v)~=17 || any(~isfinite(v)) || v(16)~=tecnica, continue; end
            fprintf(fid,'%s\n',linea); ultima=ahora;
            if v(13)==1 && isnan(tActivo), tActivo=ahora; end
            if ~isnan(tActivo) && (v(13)==0 || ahora-tActivo>=segundos), salir=true; end
            if mod(v(1),10)==0
                set(etq,'String',sprintf('Modo %d | %.2f grados | PWM %d | activo %d',tecnica,v(4),v(11),v(13)));
            end
        end
    end
    if ahora-ultima>2, error('Telemetría interrumpida. CSV parcial conservado.'); end
    drawnow; pause(.002);
end
write(s,'s','char');
    function parar()
        write(s,'s','char'); salir=true;
    end
end

function linea=esperar(s,orden,esperada)
inicio=tic; ultimo=-1;
while toc(inicio)<8
    if toc(inicio)-ultimo>.4, write(s,orden,'char'); ultimo=toc(inicio); end
    if s.NumBytesAvailable>0
        linea=strtrim(readline(s));
        if isequal(linea,string(esperada)), return; end
    else, pause(.005); end
end
error('La placa no confirmó %s. Revise el firmware y los parámetros cargados.',esperada);
end

function cerrarFigura(f)
if isgraphics(f), close(f); end
end
