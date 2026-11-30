# Control inteligente del robot balancín

Abra `matlab/main.m` en MATLAB y pulse **Run**. El programa comprueba la captura real, entrena los modelos, ajusta el PD con PSO, ejecuta veinte simulaciones, exporta las tablas del ESP32 y compila el artículo y la presentación. Requiere MATLAB con Fuzzy Logic Toolbox, Global Optimization Toolbox, Java y `pdflatex` accesible desde MATLAB. Probado en R2026a. El main trabaja fuera de línea. Conserve juntas las carpetas siguientes al trasladar la entrega.

| Carpeta | Contenido |
| --- | --- |
| `matlab/+balance` | Funciones del main. El espacio de nombres evita confundirlas con los ejemplos del curso. |
| `matlab/datos` | Capturas crudas con eventos, datos de clase y futuros ensayos con los controladores. |
| `matlab/imagenes` | PDF vectoriales y PNG a 300 ppp por técnica, comparación y adquisición. Los gráficos históricos de las dos corridas se agrupan en `img_toma_datos/capturas`. |
| `matlab/resultados` | Diagnóstico, modelos y métricas. Cada técnica contiene un CSV por escenario. Los auxiliares de LaTeX quedan en `latex`. |
| `matlab/hardware` | Los dos firmwares para ESP32-S3 y el protocolo de banco. |
| `informe_final` | Artículo editable en la clase de dos columnas suministrada por el curso, PDF, cifras e imágenes. |
| `slides` | Presentación editable en el formato Beamer del avance, PDF, cifras e imágenes. |

El directorio de trabajo principal en el repositorio del robot es `control_inteligente/entrega_final`. La carpeta del curso contiene una copia autónoma del paquete. Elija una copia para editar y ejecute allí el main. No se agregan árboles de laboratorios al path. El artículo y las diapositivas consumen recursos relativos dentro de su propia carpeta y pueden compilarse por separado con dos pasadas de pdfLaTeX.

## Qué leer en MATLAB

1. `diagnosticar.m` compara MAT, CSV crudo y CSV de clase de la corrida de 90 s. La otra toma tiene sólo 26 muestras activas y 53.85 % de saturación en su segmento. Se conserva como diagnóstico de arranque.
2. `derivada.m` y `actuador.m` describen la mecánica y la compensación PWM, incluidas las convenciones de signo.
3. `disenar.m` construye las cinco leyes. `sintonizar.m` ajusta el PD; `aprender.m` usa los tres bloques cronológicos, entrena ANFIS y las redes, y comprueba el modelo físico a diez pasos con PWM medido. La selección de muestras no equivale a tres corridas independientes.
4. `simular.m` aplica la misma tabla Q4 que el firmware. `ejecutar.m` define el orden de los cuatro ensayos. `figuras.m`, `tablas_tex.m` y `compilar.m` publican resultados y comprueban el límite de páginas.
5. `registrar_lqr.m` y `registrar_controlador.m` son entradas manuales para el banco. Antes de usarlas, lea `matlab/hardware/BANCO.md`.

## Procedencia y estado experimental

El modelo mecánico procede del avance de semana 8. La captura y calibración proceden de los archivos originales del robot. Se adaptaron la agregación difusa de L3 FuzzyControlStudent, la sintonía con `particleswarm` de L4_A1 y el entrenamiento supervisado de Lab6_ANFIS_Simulink. La retropropagación toma como referencia `demo02_backprop_desde_cero.m` de la semana 12. Las corridas inteligentes disponibles en esta versión son simuladas. La comparación de banco se actualiza desde CSV de la placa verificados por firma.

Para la entrega del curso faltan las cinco demostraciones físicas, sus registros y videos, y la exposición grabada de hasta 20 minutos. La sección 6 de las consignas exige autorización explícita del docente para usar IA generativa en el entregable. Este material de trabajo fue desarrollado con asistencia de IA.
