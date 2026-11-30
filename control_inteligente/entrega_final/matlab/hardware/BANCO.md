# Banco del robot

El main prepara los parámetros sin abrir puertos. Use un único programa como propietario del puerto. Los dos proyectos se compilan para ESP32-S3 con Arduino-ESP32 3.x. El directorio de cada sketch contiene su archivo de igual nombre. Los dos archivos de `control_final` deben permanecer juntos. Al cambiar las leyes, ejecute el main, compile y vuelva a cargar ese sketch. MATLAB comprueba la firma CRC de las cinco tablas contra `disenos.mat`.

## 1. Adquisición con el LQR existente

`captura_lqr/captura_lqr.ino` es la copia del firmware autónomo V3 que generó las capturas. Conserva el cero de 4.977598°, el sesgo 0.268195°/s, el signo del giróscopo −1 y la referencia de 0°. Su arranque es automático cerca de la vertical. **Abrir el puerto puede reiniciar la placa. Al cerrar la adquisición el LQR puede seguir moviendo los motores.** El botón de parada y el corte de alimentación del banco siguen disponibles.

Desde la carpeta `matlab`, consulte el puerto con `serialportlist("available")` y use, por ejemplo, `registrar_lqr("COM5",90)`. El botón de excitación alterna la señal del firmware con control activo. La amplitud histórica de 2 PWM es candidata. Revise si diferentes signos modifican efectivamente la señal aplicada tras truncamiento y zona muerta. El CSV conserva por separado excitación, mando previo, orden entera y PWM aplicado.

**Identificación en lazo cerrado.** Adquiera tres sesiones distintas, cada una con un tramo inicial en equilibrio, un tramo con excitación acotada supervisada y un tramo final de recuperación. Registre el estado de batería, carga, superficie, calibración y límites de recorrido. En V3 la semilla binaria es fija al reiniciar. Para disponer de secuencias distintas sin cambiar el firmware, mantenga la placa encendida entre corridas, pare y rearme el lazo manualmente entre sesiones y confirme secuencias distintas en los CSV. Seleccione la amplitud y duración en el banco según respuesta y espacio de recorrido. Interrumpa si se aproxima al límite de recorrido o se pierde el equilibrio. Reserve sesiones completas para ajuste, selección de retardos y prueba final; ajuste las escalas sólo en la primera. Verifique cobertura de entrada, espectro, continuidad, saturación y autocorrelación de residuos. Para contrastar la planta, use el PWM aplicado en k para predecir el ángulo futuro y la excitación externa registrada como posible instrumento, comprobando relevancia y ausencia de correlación con el ruido. Compare predicción libre y por pasos con persistencia y con el modelo mecánico.

## 2. Ensayo de las cinco técnicas

`control_final/control_final.ino` comparte las señales, sensores, pines y compensación del LQR. La placa ejecuta la realimentación a 100 Hz. MATLAB registra y supervisa. El firmware arranca desarmado y sólo acepta selección de modo mientras está detenido.

| Modo | Técnica |
| --- | --- |
| 1 | Mamdani |
| 2 | PD sintonizado con PSO |
| 3 | Control neuronal |
| 4 | ANFIS |
| 5 | Sugeno |

1. Con los motores sin alimentación, revise montaje, cero, signos del ángulo y giróscopo y sentido de las ruedas en el soporte del banco. Use el perfil de placa y USB que ya funcionaba con la adquisición. Verifique que haya espacio libre para el avance.
2. Con el firmware final cargado, ejecute en MATLAB, por ejemplo, `registrar_controlador("COM5",1,30)`. El número 1 selecciona Mamdani. Confirme técnica y telemetría antes de habilitar potencia. Sujete el robot y use **ARMAR** cerca de la vertical. El botón **PARAR** termina el ensayo. Una caída, pérdida de comunicación, fallo de IMU o ciclo excesivo detienen el mando. Un corte físico de la alimentación permanece disponible.
3. Guarde video del robot y anote batería, superficie, carga y condición inicial. Repita cada técnica con la misma configuración y, cuando sea posible, varias veces. Registre los intentos interrumpidos. Para pruebas de recuperación, anote magnitud e instante de la perturbación física.
4. Ejecute el main. El CSV de comparación usa las primeras 401 muestras activas continuas, comprueba modo y firma, inicia la simulación con el estado medido y compara en los tiempos recibidos. Los ensayos cortos, discontinuos o de otra versión quedan identificados en el CSV. Las corridas con otras perturbaciones deben analizarse según el evento real registrado.

El LQR de adquisición y las cinco técnicas comparten la convención física de PWM. La salida del modelo mecánico usa la conversión al signo de par del avance. El tiempo de inferencia se mide en la placa; el tiempo de ejecución en Windows no representa ese costo.

Una vez adquiridas tres sesiones excitadas, procese sus CSV crudos con `balance.preparar_datos(archivoEntrenamiento,archivoValidacion,archivoPrueba)`. La función conserva filas de procedencia, controles de calidad y escalas en `matlab/datos/procesados`.
