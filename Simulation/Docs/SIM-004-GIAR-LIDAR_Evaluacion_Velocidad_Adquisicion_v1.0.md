# GIAR Low Cost 3D LiDAR — Evaluación de la velocidad de adquisición y escena grande con robot MiniPI

**Código:** GIAR-LIDAR-SIM-004  
**Versión:** 1.0  
**Fecha:** 11/12/2026  
**Estado:** Implementado y probado en el banco de pruebas (sin CoppeliaSim). Falta la prueba en CoppeliaSim EDU en la PC del usuario.  
**Alcance:** Límites reales de velocidad del LIDAR (TFMini‑S, motores, firmware y enlace serie), comparación con la simulación, nuevo modelo de tiempos del ESP32 virtual, escena grande con un robot MiniPI en movimiento.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 11/12/2026 | Primera versión: evaluación de velocidad, ESP32 virtual v1.3, cliente v1.3, constructor v1.4 con `--escena-grande`, script `minipi_recorrido_v1.0.lua`, banco de pruebas v1.2. | Emitido para revisión |

## Criterios de lectura

- "Equipo real" es el hardware del repositorio con el firmware `Software/src/main.cpp` tal como está hoy.
- "Firmware optimizado" es el mismo hardware con el `loop()` sin los `delay(1000)` y sin texto de depuración. Es una propuesta: **no se modificó el firmware**.
- Los valores marcados **(estimado)** o **(supuesto)** no salen de una hoja de datos ni de una medición. Hay que confirmarlos en el banco.
- Las velocidades se expresan en mediciones por segundo (med/s) y en milisegundos por punto.

# 1. Resumen

1. **El cuello de botella del equipo real no es el sensor.** El `loop()` del firmware tiene `delay(1000)` dos veces, así que procesa **un comando cada ~2 s**. Un punto de la nube necesita dos comandos (mover y medir), o sea **~4 s por punto (0,25 med/s)**. El escaneo por defecto de 5580 puntos tarda **~6 h**.
2. Sin esos `delay` (firmware optimizado), el límite pasa a ser el movimiento del motor de giro más el enlace serie a 115200 bit/s. Con pasos de giro de 2°, eso da **~27 ms por punto (~37 med/s)**. El mismo escaneo de 5580 puntos tarda **~2,6 min**.
3. El TFMini‑S entrega hasta **1000 mediciones/s**, así que no limita. Con el esquema "mover, parar, medir", el sensor usa menos del 4 % de su capacidad.
4. **La simulación v1.2 no respetaba ninguno de los dos casos.** Medía al instante, no contaba el enlace serie y, con el paso de simulación de 50 ms, cada comando tardaba como mínimo un paso. Daba ~10 med/s, que es **40 veces más rápido que el equipo real actual** y **4 veces más lento que el firmware optimizado**.
5. El **ESP32 virtual v1.3** agrega un modelo de tiempos con tres perfiles: `firmware_actual`, `firmware_optimizado` (por defecto) e `ideal`. Con un paso de simulación de 5 ms, el perfil optimizado da 35 ms por punto, a menos del 30 % del equipo real. El perfil actual reproduce los ~4 s por punto.
6. Hallazgos del firmware que afectan la velocidad: H‑15 a H‑18 (sección 4).
7. Se agrega una **escena grande** de 10 × 8 × 3 m con un **robot MiniPI** que recorre un rectángulo a 0,05 m/s. El LIDAR lo detecta y se ve cómo se desplaza entre barridos (figura 1).

# 2. Límites reales de cada componente

## 2.1 TFMini‑S

Fuente: hoja de datos del TFmini‑S (Benewake, publicada por SparkFun).

| Dato | Valor | Efecto en la adquisición |
|---|---|---|
| Frecuencia de trama | 100 Hz por defecto, configurable de 1 a 1000 Hz | Hasta 1000 med/s. El firmware configura 1003 Hz (H‑16) |
| Interfaz | UART 115200 8N1, trama de 9 bytes | 0,78 ms para recibir una trama |
| Alcance | 0,1 a 12 m (90 % de reflectividad), 7 m (10 %) | Igual en la simulación |
| Exactitud | ±6 cm hasta 6 m, ±1 % desde 6 m | Ruido de la simulación: σ = 3 cm y 0,5 % |
| Campo de visión | 2° | Mancha de 14 cm a 4 m. La simulación usa un rayo único (sección 6) |
| Intensidad mínima | 100 | Por debajo, la medición es inválida. Pasa en el piso con incidencia rasante |

## 2.2 Lectura del TFMini‑S en el firmware

`dataRxTFmini()` vacía la UART2, busca la cabecera `59 59` del flujo continuo durante **1200 µs** como máximo y lee 7 bytes más.

- A 1000 Hz, la espera es de 0 a 1 ms (0,5 ms en promedio), más 0,78 ms de lectura. En total, **~1,3 ms por medición**.
- Por debajo de ~830 Hz (período mayor que 1,2 ms), la cabecera puede no llegar a tiempo. La función devuelve error, pero el `loop()` igual envía la trama con variables **sin inicializar** (H‑17).

## 2.3 Motores

| Eje | Motor y transmisión | Grados por pulso (16 µpasos) | Velocidad con `timeStep` = 100 µs | Máximo sin perder pasos |
|---|---|---|---|---|
| Giro | NEMA17 42HB34F08AB, 1,8°, correa GT2 20T → 125T (6,25:1) | 0,018° | 5000 pulsos/s → **90°/s** | ~600 pasos completos/s sin rampa **(estimado)** → ~173°/s, `timeStep` ≥ 52 µs |
| Inclinación | Micromotor 18°/paso, reductor 118,067:1 | 0,00953° | 5000 pulsos/s → **47,6°/s** | 600 PPS de arranque y 800 PPS en marcha (hoja de datos) → 91°/s, `timeStep` ≥ 52 µs |

- `pasosMotor()` genera cada pulso con `delayMicroseconds(timeStep)` en alto y otro en bajo. **Período = 2 × timeStep.** Durante el movimiento el ESP32 queda bloqueado.
- El firmware no tiene rampa de aceleración, así que el límite que vale es el de **arranque**, no el de marcha. El del NEMA17 depende de la inercia de la torreta y de la tensión del driver; no figura en la hoja de datos y debe medirse (P‑06).
- Un paso de giro de 2° son 111 pulsos: **22,2 ms**. Uno de 0,5° son 28 pulsos: **5,6 ms**.

## 2.4 Enlace serie con la PC

- UART0 a **115200 bit/s**, 8N1: 10 bits por byte, o sea **86,8 µs por byte**.
- El comando de movimiento tiene 10 bytes (0,87 ms) y el de medición 6 bytes (0,52 ms).
- La respuesta de medición tiene 12 bytes (1,04 ms) y el aviso de fin de movimiento (extensión) 14 bytes (1,22 ms).
- La latencia del conversor USB‑serie de la placa se suma a cada ida y vuelta: ~1 a 2 ms con CP210x/CH340 **(estimado)**; hasta 16 ms con FTDI y su configuración por defecto en Windows.
- Por WiFi, la latencia típica es de 2 a 10 ms por ida y vuelta **(estimado)**.

## 2.5 El `loop()` del firmware actual

| Fuente de demora | Tiempo |
|---|---|
| `delay(1000)` × 2 en cada vuelta del `loop()` | **2 s por comando**, aunque no haya nada que hacer |
| `statusDriver()` (estado del TMC2208) | +1 s (`delay(1000)`) |
| Reset del TFMini‑S | +1 s |
| Texto de depuración (`LABEL_ON_*` = 1) | ~600 bytes por medición = ~52 ms, por la misma UART que los datos |

# 3. Tiempo por punto: equipo real y simulación

## 3.1 Cálculo para el equipo real

Con el cliente v1.3, cada punto es: mover el giro + medir. Los dos comandos se envían juntos y la FIFO del firmware los encola.

```
t_punto ≈ t_rx(mover) + t_mov + t_TFMini + t_tx(medición) + latencia USB
        ≈ 0,87 ms   + N·2·timeStep + 1,3 ms + 1,04 ms + ~2 ms
```

| Caso | Firmware actual | Firmware optimizado |
|---|---|---|
| Paso de giro de 2° (111 pulsos, 22,2 ms) | ~4,1 s/punto → **0,24 med/s** | ~27 ms/punto → **~37 med/s** |
| Paso de giro de 0,5° (28 pulsos, 5,6 ms) | ~4,1 s/punto | ~11 ms/punto → **~90 med/s** |
| Escaneo por defecto: 180 × 31 = 5580 puntos (2° × 3°) | **~6,3 h** | **~2,6 min** |
| Límite con los motores al máximo (`timeStep` = 52 µs) | igual | 2°: ~16 ms → ~60 med/s |
| Límite del TFMini‑S | 1000 med/s | 1000 med/s |

## 3.2 Simulación antes y después

Mediciones con el cliente v1.3 contra el banco de pruebas v1.2, que ejecuta el mismo script Lua que CoppeliaSim con su reloj de simulación en tiempo real.

| Configuración | Paso de giro | Tiempo por punto | med/s | Comparación con el real |
|---|---|---|---|---|
| ESP32 virtual v1.2, dt = 50 ms (como en la prueba del usuario) | 2° | ~100 ms | ~10 | 40 veces más rápido que el actual; 4 veces más lento que el optimizado |
| v1.3 `firmware_actual`, dt = 5 ms | 2° | **3,64 s** | 0,27 | ✔ equivalente al equipo actual |
| v1.3 `firmware_optimizado`, dt = 50 ms | 2° | 110 ms | 9,1 | ✘ el paso de 50 ms domina |
| v1.3 `firmware_optimizado`, dt = 5 ms | 2° | **35 ms** | 28,6 | ✔ ~30 % más lento que el real (27 ms) |
| v1.3 `firmware_optimizado`, dt = 5 ms | 0,5° | **15 ms** | 66 | ✔ ~35 % más lento que el real (11 ms) |
| v1.3 `ideal` (sin tiempos), dt = 5 ms | 1,5° | 5 ms | 198 | Sólo para pruebas rápidas |

La diferencia que queda con dt = 5 ms es la cuantización: el script atiende el TCP una vez por paso, así que cada ida y vuelta del cliente cuesta como mínimo un paso (5 ms). Para acercarse más se puede usar dt = 2 ms, si la PC sostiene el tiempo real.

**Por eso el constructor v1.4 fija dt = 5 ms y el modo tiempo real.** Si no puede, lo indica y hay que fijarlo a mano: panel de simulación → *dt* → *custom* = 5 ms, y botón *real‑time*. Con dt mayor que 10 ms, el ESP32 virtual avisa en la consola.

# 4. Hallazgos nuevos del firmware (continuación de SIM‑001)

| ID | Hallazgo | Impacto | Propuesta |
|---|---|---|---|
| H‑15 | `loop()` con `delay(1000)` × 2: un comando cada 2 s | Escaneos 150 veces más lentos que lo que permite el hardware | Sacar los `delay`; parpadear el LED con `millis()` |
| H‑16 | `configBaudRateTFmini(1003)`: el TFMini‑S admite 1 a 1000 Hz | Puede rechazar la configuración y quedar en 100 Hz → ver H‑17 | Configurar 1000 Hz y verificar el eco del sensor |
| H‑17 | Si no llega la cabecera en 1200 µs, se envía la trama con `distancia`, `intensidad` y `temperatura` sin inicializar | Con el sensor a menos de ~830 Hz, la mayoría de las mediciones son basura. Con 100 Hz, en el banco fallaron 40 de 40 | Inicializar en 0xFFFF / 0 y esperar al menos 1,2 períodos |
| H‑18 | Sin rampa de aceleración en `pasosMotor()` | Con `timeStep` < ~52 µs (16 µpasos) los motores pierden pasos sin aviso | Rampa trapezoidal, o limitar `timeStep` mínimo en `configTimeStep()` |

El ESP32 virtual v1.3 reproduce H‑15 (perfil `firmware_actual`), H‑17 (responde 0 cm / intensidad 0 y cuenta los *timeouts*) y H‑18 (el motor no se mueve y avisa en la consola).

# 5. Modelo de tiempos del ESP32 virtual v1.3

## 5.1 Qué se modela

| Elemento | Modelo |
|---|---|
| Recepción del comando | `bytes × 10 / 115200` desde que llega por TCP |
| Transmisión de respuestas y texto | Cola serie a 115200 bit/s. Las respuestas llegan al cliente cuando sale el último byte. Si la cola supera 128 bytes (FIFO de la UART), la CPU espera |
| Ejecución | Reloj virtual: se pueden ejecutar varios comandos dentro de un mismo paso de simulación, cada uno en su instante |
| Medición | Espera hasta la próxima trama del TFMini‑S según su frecuencia (fase aleatoria), más 0,78 ms. Si la espera supera 1200 µs: *timeout* (H‑17) |
| Movimiento | `pulsos × 2 × timeStep`, con la torreta animada durante el movimiento |
| Pérdida de pasos | Si `1e6 / (2·timeStep) / micropasos` supera el límite de arranque del motor, el eje no se mueve (H‑18) |
| Accesos al TMC2208 | 2 ms (configuración y estado) |
| `firmware_actual` | 2 s por vuelta de `loop()`, +1 s en estado y en reset, tiempo del texto de depuración aunque no se envíe |

En la consola de CoppeliaSim se informa cada 10 s la velocidad de adquisición, los comandos procesados, los *timeouts* del TFMini‑S y las pérdidas de pasos.

## 5.2 Parámetros nuevos de `CFG`

| Parámetro | Por defecto | Efecto |
|---|---|---|
| `PERFIL` | `'firmware_optimizado'` | `'firmware_actual'`, `'firmware_optimizado'` o `'ideal'` |
| `EMULATE_LOOP_DELAY`, `TIMING` | `nil` | `nil` = los decide el perfil. Se pueden forzar como en v1.2 |
| `UART_BPS`, `TFMINI_UART_BPS` | 115200 | Velocidad de los enlaces serie |
| `TFMINI_RATE_MAX` | 1000 | Frecuencia máxima real del TFMini‑S |
| `FW_FRAME_TIMEOUT_US` | 1200 | Timeout de `find_frame_start_TFmini()` |
| `CMD_OVERHEAD_US`, `TMC_UART_US` | 50, 2000 | Procesamiento de un comando y acceso al TMC2208 |
| `STALL_MODEL` | `true` | Activa la pérdida de pasos |
| `NEMA17_MAX_FULLSTEP_HZ` | 600 | Límite de arranque del NEMA17 **(estimado)** |
| `MICRO_MAX_FULLSTEP_HZ` | 600 | Límite de arranque del micromotor (hoja de datos) |
| `WARN_DT_S` | 0,010 | Avisa si el paso de simulación es mayor |

## 5.3 Cambios en el cliente v1.3

- **Encadena** "mover giro + medir" sin esperar la respuesta intermedia. Se ahorra una ida y vuelta por punto. `--sin-encadenar` vuelve al comportamiento de v1.2.
- Corrige una espera de 50 ms al buscar una respuesta que ya había llegado.
- Columna `t_s` en el CSV (tiempo de cada punto desde el inicio del barrido), med/s y tiempo restante en el progreso, y un resumen al final.
- Descarta las mediciones inválidas (0 cm o intensidad 0), que son los *timeouts* de H‑17.
- `--repetir N` repite el barrido y guarda `salida_001.ply`, `salida_002.ply`, …, para seguir un objeto que se mueve.
- Avisa si el ángulo real de un movimiento difiere del pedido (pérdida de pasos, fin de recorrido o posición no sincronizada).

# 6. Escena grande con el robot MiniPI

## 6.1 Salón

`python build_giar_lidar_model_v1.4.py --escena-grande` construye el LIDAR en el origen y un salón de **10 × 8 × 3 m** (x de −4 a 6 m, y de −3 a 5 m). Tiene:

- puerta de 1 × 2,1 m en la pared x = −4 m;
- dos columnas de Ø0,4 m;
- mesa con cuatro patas, estantería y dos cajas;
- techo y pared y = −3 m semitransparentes, para ver el interior.

Todo es detectable por el TFMini‑S. La pared más lejana está a 7,8 m, dentro del alcance del sensor. La escena se guarda en `CoppeliaSim/scenes/GIAR_LIDAR_Escena_Grande_v1.0.ttt`.

## 6.2 Robot MiniPI (UTN‑FRBA)

Datos del paper *MiniPI: Plataforma Inteligente de Tamaño Reducido* (UTN‑FRBA):

- **100 × 100 mm**, ~500 g, estructura de acrílico de alto impacto;
- **tracción diferencial** con motorreductores Pololu 25D 47:1 con encoder de 48 CPR;
- velocidad máxima de 1,2 m/s;
- 4 sensores CNY70, sensor IR Sharp GP2Y0A21 (10 a 80 cm) y sonar LV‑MaxSonar‑EZ1;
- placa LPC2148 con FreeRTOS.

El modelo es una aproximación con primitivas:

- dos placas de acrílico celeste semitransparente con cuatro separadores;
- dos motores, dos ruedas con una marca amarilla para ver el giro, y rueda loca trasera;
- Sharp y MaxSonar adelante, CNY70 abajo, placa LPC2148 y pack de baterías.

| Dato **supuesto** (no está en el paper) | Valor usado |
|---|---|
| Altura total | ~90 mm (placas a 46,5 y 86,5 mm) |
| Ruedas | Ø42 × 19 mm |
| Trocha | 81 mm |
| Ubicación de motores y rueda loca | Aproximada |

`--escala-minipi 3` lo agranda (por ejemplo, para verlo mejor en el banco).

## 6.3 Recorrido preestablecido

El script `minipi_recorrido_v1.0.lua` mueve el robot en forma cinemática. Recorre el rectángulo (1,5; 1,0) → (3,5; 1,0) → (3,5; 2,5) → (1,5; 2,5) y vuelve a empezar:

- avanza a **0,05 m/s**;
- gira en el lugar a 20°/s en cada esquina;
- tarda **~158 s por vuelta**;
- las ruedas giran según la velocidad de cada una;
- el recorrido se dibuja en el piso.

Los puntos, la velocidad, la pausa en cada punto y la repetición se cambian en la tabla `ROBOT` del script. Al llegar a cada punto escribe el tiempo en la consola.

## 6.4 Cómo escanear el robot

El haz está a 138 mm del piso y el robot mide ~90 mm. Con inclinación 0° el haz le pasa por arriba, así que hay que barrer **hacia abajo**. El robot ocupa 1,4° de giro a 4 m, por eso se usa un paso de 0,5°.

```
python giar_lidar_client_v1.3.py --tcp 127.0.0.1:5005 escanear --giro -80 -25 0.5 --incl -4 -0.5 0.5 --repetir 5 --salida minipi.ply
```

Cada barrido son 888 puntos. Tardan **~13,5 s** en la simulación (dt = 5 ms) y **~10 s** estimados en el equipo real con firmware optimizado. Con el firmware actual tardarían **~1 h**.

![Figura 1. Izquierda: barrido completo del salón. Derecha: tres barridos seguidos del sector del robot; el MiniPI avanza ~0,7 m entre barridos sobre el lado y = 1 m del recorrido.](Figuras/escena_grande_minipi_v1.0.png)

**Observación:** en un barrido de 14 s el robot se mueve 0,7 m, así que sus puntos quedan **corridos** (en el barrido 1 ocupan 35 cm de largo para un robot de 10 cm). Pasaría igual con el equipo real. Para objetos en movimiento conviene un sector chico, pocas filas de inclinación y el firmware optimizado.

# 7. Validación

| Prueba (banco v1.2 + cliente v1.3) | Resultado |
|---|---|
| Barrido de 273 puntos, perfil optimizado, dt = 5 ms | 35 ms/punto estable (266 de 272 intervalos), 0 inválidas ✔ |
| Mismo barrido sin encadenar | 48 ms/punto ✔ (el encadenado ahorra ~27 %) |
| Perfil `firmware_actual` | 3,64 s/punto ✔ |
| dt = 50 ms | 110 ms/punto. El script avisa que dt es grande ✔ |
| TFMini‑S a 100 Hz / 1000 Hz | 40 de 40 inválidas / 0 de 40 ✔ (H‑17) |
| `timeStep` = 20 µs en el giro | Aviso de pérdida de pasos; el eje no se mueve ✔ (H‑18) |
| Estado, Hall, límite de inclinación, eco de muestras, modo compatible con texto | Sin cambios respecto de v1.2 ✔ |
| Escena grande, 3 barridos del sector del robot | El MiniPI se detecta en x = 1,93 → 2,67 → 3,40 m sobre y = 0,99 m (recorrido real y = 1,0 m), z máx. 79 mm ✔ |
| Script del MiniPI (200 s de simulación) | Llega a los puntos en 40,0 / 74,5 / 118,9 / 153,4 s; vuelta de 158 s ✔ |
| Constructor v1.4 con una imitación de la API | 115 objetos, 3 scripts, escala ×3 aplicada a ruedas y trocha ✔ |

Falta probar en CoppeliaSim: el constructor v1.4 (dt, tiempo real, primitivas esféricas, juntas de las ruedas) y el script del MiniPI.

# 8. Pendientes

| ID | Pendiente |
|---|---|
| P‑06 | Medir en el equipo real el `timeStep` mínimo sin pérdida de pasos de ambos motores (hoy 600 pasos/s del NEMA17 es una estimación) |
| P‑07 | Medir en el equipo real el tiempo por punto con el firmware optimizado, para calibrar `CMD_OVERHEAD_US` y la latencia USB |
| P‑08 | Confirmar con el autor o con fotos del MiniPI la altura, el diámetro de rueda y la trocha |
| P‑09 | Decidir si se corrigen H‑15 a H‑18 en el firmware (requiere aprobación: fuera de `Simulation/`) |

# 9. Referencias

1. Benewake / SparkFun, *TFmini‑S LiDAR Module Datasheet*: <https://cdn.sparkfun.com/assets/1/3/a/3/c/TFmini-S_LiDAR_Module_Datasheet.pdf>
2. UTN‑FRBA, *MiniPI: Plataforma Inteligente de Tamaño Reducido*: <https://www.academia.edu/17512038/MiniPI_Plataforma_Inteligente_de_Tama%C3%B1o_Reducido>
3. Repositorio GIAR‑Low_Cost_3D_LIDAR: `Software/src/main.cpp`, hojas de datos de los motores (ver SIM‑001).
4. SIM‑001 Análisis del repositorio, SIM‑002 Manual del LIDAR virtual, SIM‑003 Protocolo de comunicación.
