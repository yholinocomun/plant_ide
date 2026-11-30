%% TOMA DE DATOS REALES EN LAZO CERRADO - ROBOT BALANCIN
% Ejecutar este archivo completo con Run/F5.
% El ESP32 ejecuta el LQR. MATLAB activa, recibe y guarda las mediciones.
% Cerrar Monitor serie y Serial Plotter de Arduino antes de ejecutar.
% Estilo por secciones del material MT5307; las mediciones son de TU planta.

%% 1. Parametros de la captura (editar solo esta seccion)
puerto = "";                   % Automatico; o "/dev/ttyACM0", "COM5", etc.
duracion = 90;                 % Segundos desde que se confirma LQR activo
nombre = "lqr_lazo_cerrado";    % Nombre del ensayo, sin espacios

%% 2. Carpeta de trabajo y puerto del ESP32
addpath(fileparts(mfilename('fullpath')));
if puerto == ""
    puertos = string(serialportlist("available"));
    if isunix && ~ismac
        puertos = puertos(startsWith(puertos,"/dev/ttyACM") | ...
                          startsWith(puertos,"/dev/ttyUSB"));
    end
    assert(~isempty(puertos), ...
        'No se detecta el ESP32. Conecte USB de datos y cierre el monitor serie.');
    assert(isscalar(puertos), ...
        'Hay varios puertos: ejecute serialportlist y escriba el puerto arriba.');
    puerto = puertos(1);
end

%% 3. Capturar la planta real con el LQR activo
% El LQR arranca autonomamente al colocar el robot vertical.
% La excitacion es opcional y manual; queda registrada si se activa.
% PARAR MOTORES detiene el robot. Cerrar/terminar captura NO lo detiene.
archivo_csv = capturar(puerto,duracion,nombre);

%% 4. Guardar MAT, formato de clase y figuras PNG (300 dpi) / PDF vectorial
% Conserva todo el registro. Para variables de clase selecciona el segmento
% continuo activo mas largo, sin unir cortes ni rellenar muestras perdidas.
[datos,carpeta_imagenes] = guardar_toma(archivo_csv);

%% 5. Variables de clase disponibles en Workspace
% t[s], y[deg], e[deg], de[deg/s], ei[deg*s], u[PWM realmente aplicado].
% x[m] y dx[m/s] proceden de los encoders promediados por el firmware.
t = datos.t;
y = datos.y;
r = datos.r;
e = datos.e;
de = datos.de;
ei = datos.ei;
u = datos.u;
x = datos.x;
dx = datos.dx;
u_controlador = datos.u_controlador;
excitacion = datos.excitacion;
disp("Datos: " + archivo_csv);
disp("Imagenes: " + carpeta_imagenes);
