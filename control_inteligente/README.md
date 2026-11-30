# Control inteligente del balancín: captura en lazo cerrado

La entrega final en Windows está en [entrega_final](entrega_final/README.md). El punto de entrada reproducible es [main.m](entrega_final/matlab/main.m).

Primera etapa: adquirir datos reales con el controlador LQR seleccionado por el usuario, revisar calidad y normalizar sin perder unidades ni procedencia. El proyecto anterior se conserva como referencia. La base seleccionada es `balancin/proyecto/firmware/balance_LQR.ino`: Kang_p=59.50, Kang_d=1.70, Kpos_p=30.36, Kpos_d=61.09, calibración indicada por el usuario: GYRO_BIAS_FIJO=0.268195, ANGULO_CERO_FIJO=4.977598 y SETPOINT_FIJO=0.0. Se conserva usePos=false y gyroSign=-1; inv=-1 reproduce una inversion del mando. Las ganancias son las guardadas en el archivo LQR; la calibración procede exclusivamente del código H-infinito pegado por el usuario el 29 de noviembre de 2026. No se trasladan HGAIN ni los coeficientes IIR. Los cambios por teclado del firmware original no se guardan al reiniciar. No se han adquirido datos nuevos ni se ha validado este firmware en el robot.

## Funcionamiento autonomo V3

El firmware actual es `firmware/captura_lqr/captura_lqr.ino` y responde `CAPTURA_LQR_V3_AUTO`. Sustituye V1/V2: ya no exige heartbeat ni activacion desde MATLAB. Arranca una sola vez, despues del primer segundo y al medir menos de 3 grados respecto al cero suministrado. Si se enciende inclinado, espera a que se coloque cerca de la vertical. No existe espera de conexion USB.

El signo inicial ahora es inv=-1, equivalente a pulsar i una vez con el LQR original, segun la secuencia descrita por el usuario. Esto es una configuracion de partida, no una validacion fisica de estabilidad. Se conservan las ganancias y la calibracion suministrada. `i`/`I` invierte el mando solo estando apagado y cancela un arranque automatico pendiente; `a` o espacio permite activar despues. `s` o espacio durante el control detiene y bloquea el rearranque automatico hasta un reinicio o una orden explicita.

El corte angular vuelve a ANG_CAIDA=35 grados, como el controlador original. La caida queda enclavada: no rearma al levantarlo sin una orden. El tiempo real de cada ciclo sigue registrado pero ya no se corta por un unico ciclo >20 ms. El limite de 10 grados del preprocesamiento sigue siendo un criterio para seleccionar datos de identificacion, no un corte del firmware. No hacer ensayos de identificacion cerca del limite de caida.

**Al cargar o reiniciar, puede activar motores al quedar vertical. Cerrar MATLAB, finalizar la captura o desconectar el USB NO detiene el LQR. Para detener usar PARAR MOTORES, enviar s o desconectar la alimentacion de motores.** Abrir un puerto serie puede reiniciar algunas configuraciones ESP32; mantener el robot preparado para el arranque automatico.

## Captura directa desde MATLAB

1. Cargar una vez el firmware V3 y preparar la planta para el arranque automatico.
2. Si se observa desde Arduino, seleccionar 230400 baudios. El monitor no es necesario para controlar. Con f se consulta el estado: control=1 indica controlador habilitado.
3. Cerrar Monitor serie y Serial Plotter antes de MATLAB. Arduino IDE puede permanecer abierto.
4. Ejecutar `matlab/toma_de_datos.m` completo con Run/F5. Parametros: puerto, duracion y nombre. No es necesario pulsar ACTIVAR si ya esta funcionando.
5. MATLAB confirma V3, registra y guarda sin enviar parada al conectar ni al terminar. PARAR MOTORES es una orden explicita distinta de cerrar la ventana. La excitacion es opcional y manual.

El flujo es `toma_de_datos.m` → `capturar.m` → `guardar_toma.m`:

- CSV completo: `datos/crudos/`; eventos y configuracion: `<nombre>_eventos.txt`.
- MAT completo y variables de clase: `datos/formato_clase/`.
- Figuras PNG de 300 dpi y PDF vectorial: `imagen de toma de data/01_capturas_lqr/<nombre_fecha>/`.
- Workspace: t, y, r, e, de, ei, u, x, dx, u_controlador, excitacion. Se conserva el registro entero y se elige el segmento activo continuo mas largo para las variables de clase, sin unir cortes.

`u` es PWM aplicado despues de compensacion; `u_controlador` es el calculo LQR incluso si esta desactivado. `y` es angulo de la IMU; `x`, `dx` proceden de encoders promediados (no cuentas individuales). `de` usa el giroscopio con referencia constante; `ei` integra desde el inicio del segmento.

Una captura sin excitacion describe el equilibrio, pero no garantiza identificabilidad. Para normalizacion posterior usar preparar_datos con tres corridas independientes. Si se interrumpe el script, regenerar figuras con `guardar_toma("/ruta/archivo.csv")`. Un archivo de menos de dos muestras se conserva sin figuras.

## Requisitos del curso y distribución

Las consignas adjuntas, secciones 1.3, 2.1 y 7.3, exigen **5 técnicas para 4 integrantes**, no cuatro: Mamdani; técnica evolutiva GA/PSO; neuronal; neurodifusa ANFIS; una adicional (se propone Sugeno). Propuesta de reparto: un responsable por módulo y Sugeno compartido. Los identificadores neuronal/ANFIS deben integrarse en un esquema de control para mostrar funcionamiento real. LQR, H infinito, IMC, LQG y MPC son referencias, no reemplazan esos módulos.

El informe final debe usar la plantilla IFAC de dos columnas, máximo seis páginas. Se requieren además video de funcionamiento, archivos MATLAB/Simulink y presentación en video de máximo 20 minutos. El aviso adjunto indica entrega el 29 de noviembre a las 23:59. El PDF recibido es el avance, no el proyecto editable del informe final; falta la carpeta comprimida anunciada para integrar allí las figuras.

## Qué significa identificar en lazo cerrado

Se mantiene el controlador base C0 activo. Se añade una excitación pequeña d al mando: u_cmd = saturar(C0 + d). El actuador aplica compensación de zona muerta y límites, generando u_applied. Se registra la salida angular antes de aplicar el mando de cada ciclo.

El modelo buscado es de u_applied a theta (o un modelo multivariable con posición), no de referencia a theta: esa última relación incluye el controlador. En realimentación, entrada y ruido pueden estar correlacionados. No basta ajustar una transferencia con mínimos cuadrados o reproducir la salida del controlador. Usar estimación adecuada con modelo de ruido y validación independiente; comprobar residuos, predicción y simulación del lazo completo. Una planta inestable no debe descartarse porque diverge al simularla en lazo abierto con condiciones iniciales imprecisas.

Referencia de metodología: https://www.mathworks.com/help/ident/data-preparation.html y https://www.mathworks.com/help/ident/gs/system-identification-workflow.html . Material revisado: semanas 13 y 14 (NARX, RBF, ANFIS); el ZIP S15 contiene demo_anfis_narx.m. Los ejemplos docentes no son datos del balancín.

## Observaciones para interpretar los datos

- El LQR anterior controla a 100 Hz pero registra a 50 Hz. Para identificación se necesita conocer cada mando aplicado entre muestras.
- Su u_pwm no es el PWM final: setMot añade 30 al módulo, limita a 255 y anula mandos menores a 3. La copia registra ambas señales.
- La telemetría anterior no confirma control activo y carece de excitación externa registrada. Sus CSV sirven para inspección histórica, no se aceptan automáticamente para identificación.
- El firmware usa ISR RISING en un solo canal, pero PPR=1945 proviene de una cuenta x2. Se conserva PPR=1945 según el código suministrado. La identificación inicial será angular; la escala de posición queda pendiente de corroboración si se usa posteriormente para identificar un modelo multivariable.
- El signo del modelo angular del informe y la convención del firmware deben verificarse. No transferir ganancias directamente entre radianes/grados o convenciones de giro.
- El informe llama 98 ms al tiempo de caída; 1/10.23 s es la constante de crecimiento del modo inestable, no un tiempo de caída universal.

## Archivos y resultados

- `firmware/captura_lqr/captura_lqr.ino`: versión a utilizar. La copia H-infinito queda como referencia; el capturador actualizado exige V3_AUTO y no acepta versiones anteriores.
- `matlab/capturar.m`: adquisición incremental con ventana y parada; conserva CSV crudo.
- `matlab/preparar_datos.m`: validaciones, tres particiones y escalador reutilizable en dataset.mat; no identifica aún un modelo.
- `matlab/auditar_historicos.m`: métricas descriptivas de los CSV anteriores, separadas de la campaña nueva.
- `datos/crudos/`: capturas reales nuevas (vacío hasta conectar el robot).
- `datos/procesados/`: MAT y CSV normalizados de las tres corridas.
- `resultados/`: auditoría histórica; las futuras simulaciones se separarán por técnica.

El primer piloto sin excitación se revisa con `revisar_piloto(archivo)`. No pasará `preparar_datos`, porque este exige excitación para identificación.

Columnas del firmware: seq, t_us, dt_us, theta_deg, theta_dot_dps, x_m, x_dot_ms, u_ctrl, d_pwm, u_cmd, u_applied, setpoint_deg, control_on, pos_on, sat. u_applied es PWM firmado después de la compensación, no voltaje ni par medido. Ambos motores reciben el mismo mando. El reloj micros se desborda aproximadamente a los 71 min; usar corridas breves y no concatenar reinicios.

## Orden previsto para las evidencias

01: calidad de adquisición y cobertura; 02: validación del modelo; 03: Mamdani; 04: ajuste GA/PSO; 05: neuronal; 06: ANFIS; 07: Sugeno; 08: comparación simulada; 09: comparación real. Separar etiquetas SIMULACIÓN y EXPERIMENTO. Mantener mismos escenarios y unidades; usar IAE, ISE, ITAE, RMS angular, pico absoluto, tiempo de establecimiento con banda explícita, esfuerzo y saturación. Para regulación a cero, no usar sobreimpulso porcentual con referencia cero como denominador.

No se han generado todavía las simulaciones de las cinco técnicas ni se ha modificado el informe recibido: dependen de la captura/validación y de la carpeta editable del informe.


## Verificación de la base LQR

`python3 control_inteligente/tests/verificar_lqr.py` comprueba la calibración suministrada y compara la ley de control extraída del original contra la copia instrumentada en 8000 casos, con ambos signos y con/sin posición. Pasó la comparación exacta sin excitación. Comprueba también que la lectura del sensor y la compensación del actuador se conservaron. Esta prueba de escritorio no sustituye compilar para ESP32-S3 ni el piloto físico.

`matlab/iniciar_piloto.m` descubre el puerto cuando solo hay un candidato USB disponible (ttyACM/ttyUSB en Linux), captura durante 60 segundos y ejecuta `revisar_piloto` para guardar las gráficas y la tabla de calidad. Si no hay puerto, termina con indicaciones; si hay varios, muestra la lista y requiere seleccionar uno. No arma motores automáticamente.
