# Plant IDE — robot balancín · ciclo 2026-2

Proyecto de identificación y control de un péndulo invertido sobre dos ruedas: captura de datos, identificación del motor y del péndulo, construcción del modelo, diseño de controladores y comparación de resultados. Autor: Yholiño Walder Comun Perez.

## Hardware y modelo

El material utiliza ESP32-S3, motores JGA25-370B con reducción 74.8:1, encoders GM25 de 13 CPR y una IMU MPU6050. El conteo empleado es 1945 pulsos por vuelta. Consulte los pines y convenciones de signo del firmware elegido antes de conectarlo: las variantes corresponden a distintos experimentos.

Parámetros registrados: cuerpo de 0.710 kg, ruedas de 0.095 kg cada una, radio 0.037 m y distancia del eje al centro de masa de 0.10 m. El modelo WIP usa estados `[x, velocidad, theta, velocidad angular]`, entrada de par motor y salidas `[x, theta]`. No debe confundirse el par con PWM ni con una fuerza de carro. Los parámetros identificados están en `python_tools/ensamblar_modelo.py` y su interpretación en `resultados/modelo_final.md`.

## Organización y material conservado

| Carpeta | Uso |
|---|---|
| `firmware/` | Experimentos de identificación del motor y péndulo. |
| `data/` | CSV originales de identificación y reportes de captura. |
| `python_tools/` | Captura, identificación, validación y diseño LQR. |
| `plots/`, `resultados/` | Gráficas y conclusiones de identificación y validación. |
| `balancin/` | Modelos y simulaciones MATLAB/Python y variantes Arduino. |
| `balancin/proyecto/` | Firmware, extracción, métricas y comparación experimental por controlador. |
| `control_inteligente/` | Captura LQR/H-infinito, pruebas de escritorio y ejemplos de clase. |
| `control_inteligente/entrega_final/` | Entrega autónoma: datos, modelos, control inteligente, artículo y presentación. |

Se mantienen las rutas originales que utilizan los scripts. Las copias de datos y figuras de la entrega autónoma y de los documentos se conservan porque permiten ejecutar o compilar cada paquete por separado. Se eliminaron cachés, auxiliares de LaTeX y la copia exacta redundante de los ejemplos S10. Los modelos `.slx`, `.mat`, `.fis`, los CSV y los PDF finales se conservan. El registro de limpieza y comprobación está en `VERIFICACION.json`.

## Preparación

Desde la raíz del repositorio, con Python 3. En Windows active UTF-8 para las salidas con símbolos: `$env:PYTHONUTF8="1"` en PowerShell.

```bash
python -m venv .venv
# Windows PowerShell: .venv/Scripts/Activate.ps1
# Linux/macOS: source .venv/bin/activate
python -m pip install -r python_tools/requirements.txt
python python_tools/verificar_setup.py --help
```

Para las capturas se necesita Arduino IDE con soporte ESP32 y el firmware correspondiente. No se proporciona una versión fijada del core Arduino: no se garantiza compilación con cualquier versión. Los experimentos usan Arduino/Wire; revise el código de la variante. En Linux, configure el acceso al puerto serie según `GUIA_TOMA_DATOS.md`; en Windows sustituya `/dev/ttyACM0` por el puerto `COM` real. Cierre el monitor serie antes de capturar. No ejecute captura o control sin preparar el montaje descrito en la guía o en el protocolo de banco.

## De la captura a la identificación

La [guía de toma de datos](GUIA_TOMA_DATOS.md) describe montajes, unidades y experimentos. Desde la raíz:

```bash
python python_tools/verificar_setup.py --puertos
# Cargar firmware/exp1_motor/exp1_motor.ino para el motor:
python python_tools/analizar_motor.py --port /dev/ttyACM0 --exp A --duracion 40
python python_tools/analizar_motor.py --port /dev/ttyACM0 --exp B --duracion 30
python python_tools/analizar_motor.py --port /dev/ttyACM0 --exp C --duracion 5
# Cargar firmware/exp2_pendulo/exp2_pendulo.ino para oscilacion libre:
python python_tools/analizar_pendulo.py --port /dev/ttyACM0 --duracion 15 --M 0.710 --l 0.10
```

Para trabajar sin robot con las capturas conservadas:

```bash
python python_tools/analizar_motor.py --analizar data/motor_B_20260628_202400.csv --tipo escalera
python python_tools/analizar_pendulo.py --analizar data/pendulo_20260628_212859.csv --M 0.710 --l 0.10
python python_tools/ensamblar_modelo.py
python python_tools/diseno_lqr.py --R 0.002 --no-sim
```

La identificación entrega ganancia, constante de tiempo y zona muerta del motor, e inercia del péndulo. Revise y traslade los valores medidos al diccionario `PARAMS` antes de ensamblar: no existe una importación automática de todas las identificaciones. El ensamblador calcula A/B/C/D y verifica controlabilidad y observabilidad. `diseno_lqr.py` diseña por Riccati; el valor predeterminado actual de R es 1.0, por eso el ejemplo lo especifica explícitamente. Las fechas de los datos originales se conservan aunque sean anteriores al cierre del ciclo.

## Comparación de controladores clásicos

Desde `balancin/proyecto`, consulte su [README](balancin/proyecto/README.md) y `firmware/BLOQUE_TELEMETRIA.md`. Las variantes disponibles incluyen LQR, cascada, IMC, FOPID, LQG, H-infinito y MPC; la presencia de firmware no demuestra por sí sola un ensayo físico completo.

```bash
cd balancin/proyecto
python extraccion/extraer_datos.py --help
# Con el controlador cargado y el montaje preparado:
python extraccion/extraer_datos.py --controlador lqr --port /dev/ttyUSB0 --seg 25
# Sustituir por el CSV producido:
python extraccion/graficar.py resultados/lqr_FECHA.csv
python extraccion/comparativa.py
```

La telemetría uniforme contiene tiempo, ángulo, velocidad angular, posición, velocidad lineal, PWM, referencia y modo. Los CSV, JSON y gráficas existentes están en `balancin/proyecto/resultados`. Las simulaciones generales están en `balancin/python` y `balancin/matlab`; IMC, FOPID y H-infinito también requieren python-control (`python -m pip install control`).

## Entrega de control inteligente

Abra `control_inteligente/entrega_final/matlab/main.m` y ejecútelo desde su carpeta en MATLAB. El punto de entrada llama a `balance.ejecutar`, fija la semilla 5307, diagnostica los datos, entrena modelos, diseña cinco controladores y ejecuta cuatro escenarios por controlador. Después genera métricas, modelos, tablas de firmware, figuras, artículo y diapositivas. Esta ejecución regenera resultados y puede ser prolongada.

Según la entrega existente requiere MATLAB R2026a, Fuzzy Logic Toolbox, Global Optimization Toolbox, Java y `pdflatex` en PATH. Véase el [README de la entrega](control_inteligente/entrega_final/README.md). Para capturas reales, use las entradas `registrar_lqr.m` y `registrar_controlador.m` después de leer `matlab/hardware/BANCO.md`.

Resultados finales conservados:

- [Artículo PDF](control_inteligente/entrega_final/informe_final/articulo.pdf) y su fuente LaTeX.
- [Presentación PDF](control_inteligente/entrega_final/slides/presentacion.pdf) y su fuente Beamer.
- Modelos y métricas en `control_inteligente/entrega_final/matlab/resultados`.
- Gráficas en `control_inteligente/entrega_final/matlab/imagenes`.

Las corridas de los controladores inteligentes de esta entrega son simuladas. Los bloques cronológicos de entrenamiento, validación y prueba no son tres capturas independientes. Las demostraciones físicas y videos pendientes se describen en el README de la entrega; no se presentan como resultados ya realizados.

## Alcance de la comprobación

Se comprueba sintaxis de Python y existencia de entradas y recursos conservados; las ejecuciones realizadas y sus resultados se registran en `VERIFICACION.json`. La organización no implica una nueva validación física, compilación de todos los firmwares ni repetición del entrenamiento MATLAB. Para reproducir con otro robot se deben medir nuevamente los parámetros, comprobar signos y usar el protocolo de banco.

Las versiones del entorno Python comprobado se conservan en python_tools/requirements-verificados.txt (Python 3.12, Windows).
