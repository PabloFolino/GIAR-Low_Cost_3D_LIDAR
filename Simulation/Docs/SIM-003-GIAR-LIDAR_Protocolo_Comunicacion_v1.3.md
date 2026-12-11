# GIAR Low Cost 3D LiDAR — Protocolo de comunicación PC ↔ ESP32 (real y virtual)

**Código:** GIAR-LIDAR-SIM-003  
**Versión:** 1.3  
**Fecha:** 12/12/2026  
**Estado:** Protocolo del firmware actual documentado. Extensiones v1.0 (estado, fin de movimiento, Hall), v2.0 (barrido embebido) y v3.0 (inicialización con los Hall) implementadas en el LIDAR virtual y verificadas con `verificar_protocolo_v1.1.py` (53 de 53 pruebas). Las extensiones todavía no están en el firmware real.  
**Alcance:** Formato de trama, comandos, respuestas, codificación numérica, transporte (UART por USB o WiFi en el equipo real, TCP en el virtual) y tramas nuevas de barrido embebido.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 10/12/2026 | Documentación del protocolo de `Software/src/main.cpp` y definición de las extensiones v1.0 (estado de motor, fin de movimiento, sensores Hall). | Emitido para revisión |
| 1.1 | 10/12/2026 | Sentido de DIR = 0 del giro confirmado por el usuario (hacia el lado opuesto al NEMA17); recorrido de la inclinación de ~90° (−15° a +75°), configurable. | Emitido para revisión |
| 1.3 | 12/12/2026 | **Frente del LIDAR = extremo de los LED**: 0/0 = láser hacia los LED y paralelo al piso. Sensores Hall en su posición del CAD (giro −90°, inclinación +20°). **EXTENSIÓN v3.0: inicialización** con offsets en memoria (02/07 leer, 02/08 escribir, 02/09 inicializar giro, inclinación o general). Radio del cono aclarado (grados). | Emitido para revisión |
| 1.2 | 12/12/2026 | Muestras por segundo: 100 Hz por defecto, 1 a 1200 Hz aceptados (estable hasta 1000), el resto se rechaza; el reinicio vuelve a 100 Hz; −1 (`FF FF`) fuera de rango. Posición 0/0 = láser hacia adelante (+Y), como en Rhino. **EXTENSIÓN v2.0: barrido embebido (DISP 03)** con buffer, bloques, envío en vivo y cono fino. Sección 8 de verificación. | Emitido para revisión |

## Criterios de lectura

- **FIRMWARE:** comportamiento del `main.cpp` actual, reproducido por el LIDAR virtual.
- **EXTENSIÓN v1.0:** trama nueva, implementada sólo en el LIDAR virtual (`CFG.EXTENSIONS = true`). Se propone incorporarla al firmware.
- **EXTENSIÓN v3.0:** inicialización con los sensores Hall (sección 4.3).
- **EXTENSIÓN v2.0:** barrido embebido (sección 7). El diseño, los cálculos de ancho de banda y el uso para detectar pozos están en **SIM-006**.
- Todos los valores se escriben en hexadecimal salvo que se indique otra cosa.

# 1. Transporte

| Equipo | Canal | Parámetros |
|---|---|---|
| LIDAR real | UART0 del ESP32 por USB | 115200 bps, 8N1 |
| LIDAR real (futuro) | WiFi del ESP32, socket TCP | Mismo flujo de bytes que por USB. El cliente usa `--tcp IP:5005` igual que con el virtual |
| LIDAR virtual | TCP, el script de CoppeliaSim actúa como servidor | `0.0.0.0:5005` por defecto (`CFG.HOST`, `CFG.PORT`) |

El flujo de bytes es **idéntico** en ambos casos. El cliente sólo cambia el transporte (`--serial COM5` o `--tcp 127.0.0.1:5005`). Por la UART real también llega texto de depuración (`LABEL_ON_*`). El LIDAR virtual lo imita si `CFG.DEBUG_TEXT = true`. El cliente separa texto y tramas buscando `59 59` y validando longitud y checksum.

# 2. Formato de trama

```
59 59 | LONG | DISP | CMD | DATOS (0..n) | CHK
```

| Campo | Descripción |
|---|---|
| `59 59` | Encabezado |
| `LONG` | Cantidad total de bytes de la trama, incluidos el encabezado y el checksum. **PC → ESP32: máximo 15** (buffer del firmware). ESP32 → PC: hasta 255 (bloques de datos de la v2.0) |
| `DISP` | 01 LIDAR · 02 motores · 03 barrido embebido (ext. v2.0) · 04 Hall de giro (ext.) · 05 Hall de inclinación (ext.) |
| `CMD` | Comando |
| `CHK` | Suma de todos los bytes anteriores, módulo 256 |

## 2.1 Valores de 16 bits (hallazgo H‑01)

Se envían en el orden `LL HH`. El firmware actual los **decodifica como `HH × 255 + LL`**:

| Modo (`CFG.DECODE_MODE` / `--modo`) | Decodificación | Ejemplo: 3200 pulsos |
|---|---|---|
| `firmware` (por defecto) | `HH*255 + LL` | `8C 0C` |
| `estandar` | `HH*256 + LL` | `80 0C` |

Las **respuestas** del ESP32 (distancia, intensidad, temperatura y los campos de las extensiones) siempre usan `HH*256 + LL`, porque el firmware las arma con `& 0xFF` y `>> 8`. Los números de 32 bits de las extensiones son enteros con signo en complemento a dos, con el byte menos significativo primero.

# 3. Comandos del LIDAR (DISP = 01)

| CMD | Envío | Acción | Respuesta |
|---|---|---|---|
| 01 | `59 59 06 01 01 BA` | Medición simple | `59 59 0C 01 01 DL DH IL IH TL TH CHK` (ver 3.1) |
| 02 | `59 59 06 01 02 BB` | Reinicia el TFMini‑S | Ninguna |
| 03 | `59 59 08 01 03 LL HH CHK` (p. ej. `59 59 08 01 03 64 00 22` = 100 Hz) | Muestras por segundo | Eco del valor **vigente**: `59 59 08 01 03 LL HH CHK` (×256) |

## 3.0 Reglas del TFMini‑S (pedido del 11/12/2026)

| Regla | Comportamiento (LIDAR virtual v1.5 y cliente v1.5) |
|---|---|
| Valor por defecto | **100 Hz** al encender y después de 01/02 (reinicio, 1 s). El firmware actual fuerza 1003 Hz en `setup()` (H‑16); el perfil `firmware_actual` lo imita |
| 1 a 1000 Hz | Rango estable (hoja de datos) |
| 1001 a 1200 Hz | Se acepta con aviso: posible, sin garantía de estabilidad |
| 0 o más de 1200 Hz | **No viable: se rechaza** y el eco devuelve el valor que sigue vigente |
| Fuera de rango | Distancia `FF FF` (−1) si no hay blanco entre 0,1 y 12 m o la intensidad es menor que 100. Con intensidad 0 |
| Respuesta | Siempre distancia, intensidad y temperatura cruda |

Ejemplos (modo `firmware`, `HH*255+LL`): 1000 Hz = `59 59 08 01 03 EB 03 AC`; 1200 Hz = `59 59 08 01 03 B4 04 76`, eco `59 59 08 01 03 B0 04 72`. Consultar la tasa vigente sin cambiarla: enviar 0 Hz (`59 59 08 01 03 00 00 BE`), que se rechaza y devuelve el valor actual. Sin blanco: `59 59 0C 01 01 FF FF 00 00 C8 08 8E`.

## 3.1 Respuesta de medición

| Bytes | Significado |
|---|---|
| `DL DH` | Distancia en cm. `FF FF` (−1) indica que no hay blanco: fuera de 0,1 a 12 m o intensidad menor que 100 |
| `IL IH` | Intensidad de la señal (0 a 65000) |
| `TL TH` | Temperatura cruda del TFMini‑S: °C = valor/8 − 256 (25 °C = 2248 = `C8 08`) |

Ejemplo: `59 59 0C 01 01 FE 00 B0 13 C8 08 51` equivale a 254 cm, intensidad 5040 y 25 °C.

**Compatibilidad (H‑02):** el firmware actual responde `59 59 0B 01 01 DL DH IL IH TL TH` (11 bytes, sin checksum). Con `CFG.LIDAR_FRAME_COMPAT = true` el LIDAR virtual responde igual. El cliente acepta las dos formas.

# 4. Comandos de motores (DISP = 02)

`M` selecciona el motor: `00` NEMA17 (giro de la torreta) y `01` micromotor (inclinación del cabezal).

| CMD | Envío | Acción | Respuesta FIRMWARE | Respuesta EXTENSIÓN v1.0 |
|---|---|---|---|---|
| 01 | `59 59 07 02 01 M CHK` | Estado del motor | Sólo texto | Trama de estado (4.1) |
| 02 | `59 59 09 02 02 M LL HH CHK` | `timeStep` en µs (pulso = 2 × timeStep; máximo 1000) | Ninguna | Ninguna |
| 04 | `59 59 08 02 04 M µP CHK` | Micropasos: 1, 2, 4, 8, 16, 32, 64 o 128 | Ninguna | Ninguna |
| 05 | `59 59 09 02 05 M LL HH CHK` | Corriente rms en mA (máximo 600) | Ninguna | Ninguna |
| 06 | `59 59 0A 02 06 M DIR LL HH CHK` | Mover `HHLL` pulsos. DIR 00 = HORARIO, 01 = ANTIHORARIO | Ninguna | Fin de movimiento (4.2) |

Ejemplos en modo `firmware`:

| Trama | Significado |
|---|---|
| `59 59 09 02 02 00 C8 00 87` | timeStep del NEMA17 = 200 µs |
| `59 59 08 02 04 01 10 D1` | 16 micropasos en el micromotor |
| `59 59 09 02 05 00 91 01 54` | 400 mA en el NEMA17 |
| `59 59 0A 02 06 00 00 8C 0C 5C` | NEMA17, 3200 pulsos con DIR 0: +57,6° de la torreta (hacia el lado opuesto al NEMA17) |
| `59 59 0A 02 06 00 01 6E 4E 81` | NEMA17, 20 000 pulsos con DIR 1: una vuelta completa de la torreta en sentido contrario |
| `59 59 0A 02 06 01 01 D0 0E A4` | Micromotor, 3778 pulsos en sentido antihorario: el haz sube 36,0° |

Los movimientos son **bloqueantes**, igual que `pasosMotor()`: mientras un motor se mueve, los comandos siguientes esperan en la FIFO de 15 entradas.

## 4.1 EXTENSIÓN v1.0: estado del motor (respuesta a 02/01)

```
59 59 17 02 01 M DIR µP TSL TSH RML RMH P0 P1 P2 P3 A0 A1 A2 A3 OCUP HALL CHK
```

| Campo | Significado |
|---|---|
| `DIR` | Última dirección ordenada |
| `µP` | Micropasos vigentes |
| `TSL TSH` | timeStep en µs |
| `RML RMH` | Corriente rms en mA |
| `P0..P3` | Posición acumulada en pulsos (int32), con los micropasos vigentes |
| `A0..A3` | Ángulo del eje en milésimas de grado (int32). Positivo = antihorario |
| `OCUP` | 1 si el motor se está moviendo |
| `HALL` | Estado del Hall del eje (0 = imán detectado) |

## 4.2 EXTENSIÓN v1.0: fin de movimiento (después de 02/06)

```
59 59 0E 02 06 M DIR PL PH A0 A1 A2 A3 CHK
```

Se envía cuando termina el movimiento. `PL PH` son los pulsos ejecutados y `A0..A3` es el ángulo final del eje en milésimas de grado (int32).

## 4.3 EXTENSIÓN v3.0: inicialización con los Hall y offsets en memoria

Cada motor tiene un sensor Hall y un imán (sección 5). La **rutina de inicialización** vive en el ESP32:

1. Si el Hall ya da `00`, el eje se aleja en sentido contrario hasta dejar el imán atrás, más 1°.
2. Avanza en el **sentido de búsqueda** (DIR guardado) pulso a pulso hasta que el Hall da `00`. Inclinación: si llega al tope de recorrido sin verlo, baja, pasa el imán y lo vuelve a buscar subiendo, así siempre llega al imán desde el mismo lado.
3. Da **OFFSET** pulsos en sentido contrario. El offset está guardado en memoria (en el ESP32 real, NVS con `Preferences`; en el virtual, `sim.persistentDataWrite`).
4. Responde con el resultado y marca el motor como inicializado.

Así el láser queda **hacia adelante (hacia los LED) y paralelo al piso**. Con offsets bien calibrados el error es de un pulso (0,018° en giro y 0,0095° en inclinación).

| CMD | Envío | Acción | Respuesta |
|---|---|---|---|
| 07 | `59 59 07 02 07 M CHK` | **Leer** el offset del motor M (00 giro, 01 inclinación, FF los dos) | `59 59 0E 02 07 M DIR µP O0 O1 O2 O3 REF CHK`, una por motor (FF: primero 01 y después 00) |
| 08 | `59 59 0C 02 08 M DIR O0 O1 O2 O3 CHK` | **Escribir** el offset: DIR = sentido de **búsqueda** del Hall; O = pulsos (uint32, LSB primero) con los micropasos vigentes | La misma trama que 07 (relectura) |
| 09 | `59 59 07 02 09 M CHK` | **Inicializar**: M = 00 giro, 01 inclinación, **FF general** (inclinación y después giro) | `59 59 10 02 09 M ERR P0 P1 P2 P3 A0 A1 A2 A3 CHK`, una por motor, al terminar |

| Campo | Significado |
|---|---|
| `DIR` | Sentido con que se busca el Hall. El offset se recorre en el sentido contrario |
| `µP` | Micropasos con que se escribió el offset. Si después se cambian, el ESP32 lo escala (`offset × µP actual / µP guardado`) |
| `REF` | 1 si el motor ya se inicializó desde el encendido |
| `ERR` | 00 correcto · 01 no se encontró el Hall · 02 ocupado (hay un barrido en curso) |
| `P0..P3` | Pulsos dados durante la búsqueda (uint32) |
| `A0..A3` | Ángulo final del eje en milésimas de grado (int32). En el virtual es el ángulo real, así que sirve para calibrar: si no da 0, el offset está mal |

Valores por defecto (calculados desde el CAD, 16 µP):

| Motor | Hall activo en | Búsqueda | Borde del Hall | Offset por defecto |
|---|---|---|---|---|
| Giro (NEMA17) | −90° ± 2° | DIR 01: horario visto desde arriba | −88° | **4889 pulsos** (88,0°) con DIR 00 |
| Inclinación | +20° ± 2° | DIR 01: el haz sube | +18° | **1890 pulsos** (18,0°) con DIR 00 (baja) |

Ejemplos:

| Trama | Significado |
|---|---|
| `59 59 07 02 07 FF C1` | Leer los dos offsets |
| `59 59 0E 02 07 00 01 10 19 13 00 00 01 07` | Respuesta, giro: busca con DIR 01, 16 µP, 4889 pulsos, inicializado |
| `59 59 0C 02 08 01 01 62 07 00 00 33` | Escribir el offset de inclinación: busca con DIR 01, 1890 pulsos |
| `59 59 0C 02 08 00 01 19 13 00 00 F5` | Escribir el offset de giro: busca con DIR 01, 4889 pulsos |
| `59 59 07 02 09 00 C4` | Inicializar sólo el giro |
| `59 59 07 02 09 01 C5` | Inicializar sólo la inclinación |
| `59 59 07 02 09 FF C3` | Inicialización general |
| `59 59 10 02 09 00 00 65 30 00 00 00 00 00 00 62` | Giro inicializado: 12 389 pulsos de búsqueda, ángulo final 0,000° |
| `59 59 10 02 09 01 01 72 12 00 00 F2 24 01 00 6A` | Inclinación: error 01, no encontró el Hall (quedó en +74,994°) |

Calibración: poner el láser a mano hacia los LED y horizontal (con `mover`), escribir offset 0, inicializar (el eje queda sobre el borde del Hall), contar los pulsos hasta la posición buscada y escribir ese valor. El cliente lo hace con `offset --motor giro --calibrar`.

# 5. EXTENSIÓN v1.0: sensores Hall (DISP = 04 y 05)

| Envío | Sensor | Respuesta |
|---|---|---|
| `59 59 06 04 01 BD` | Hall inferior: index del giro de la torreta | `59 59 07 04 01 S CHK` |
| `59 59 06 05 01 BE` | Hall superior: home de la inclinación | `59 59 07 05 01 S CHK` |

`S = 00`: imán detectado (A3144 activo bajo). `S = 01`: libre. Ventana de detección de ±2° (`CFG.HALL_WINDOW_DEG`). Ejemplo: `59 59 06 04 01 BD` → `59 59 07 04 01 00 BE` (imán detectado); `59 59 07 05 01 01 C0` = Hall de inclinación libre.

Posición de los sensores (del CAD, `meshes_manifest_v1.0.csv`):

| Hall | Sensor | Imán | Activo en |
|---|---|---|---|
| Giro (DISP 04) | `Perfil_Sensor_efecto_hall` en la torreta, a 23 mm del eje | `Perfil_Iman_neodinio` fijo en la base, a 18 mm del eje, hacia atrás | Giro = **−90°** (el láser apunta a la derecha) |
| Inclinación (DISP 05) | `Perfil_Sensor_efecto_hall_2` en el soporte del cabezal (5 mm adelante, 14 mm bajo el eje) | `Perfil_Iman_neodinio_2` en el cabezal, 12 mm bajo el eje | Inclinación = **+20°** (haz hacia arriba) |

# 6. Convenciones geométricas

| Elemento | Convención |
|---|---|
| Marco del LIDAR | Origen en el piso, sobre el eje de giro. Z hacia arriba. **+Y = adelante = extremo redondeado de la base, donde están los LED.** Con ambos ejes en 0 (después de inicializar) el láser apunta a +Y, hacia los LED, paralelo al piso |
| Base | Adelante (+Y): LED naranja (z 48 mm) y LED rojo (z 13 mm) en el centro del extremo redondeado. Atrás (−Y): NEMA17 y la cara plana con el pulsador, la traba PUSH‑OPEN y la ficha de 14‑20 V. En el CAD de Rhino el frente es −X; el modelo de CoppeliaSim se coloca girado −90° para que el frente quede en +Y del mundo. Ver SIM‑006 §9 |
| Giro (NEMA17) | Rotación sobre +Z, 360°. **DIR 00 = ángulo positivo = antihorario visto desde arriba** (de +Y hacia −X, a la izquierda mirando hacia adelante). Sentido confirmado por el usuario el 10/12/2026 |
| Inclinación (micromotor) | Rotación sobre +X, a 138 mm del piso. DIR 00 (HORARIO) baja el haz (ángulo negativo; a confirmar). Recorrido actual de ~90°: de −15° a +75° (`CFG.TILT_MIN_DEG/MAX_DEG`). Por debajo de unos −16° el haz toca la tapa de la torreta. El motor se va a reemplazar |
| Grados por pulso (16 µP) | Giro 0,018°; inclinación 0,009 529° |
| Punto medido | `r = 0,0105 + d`; `y' = r·cos(incl)`; `z' = r·sin(incl)`; `x = −y'·sin(giro)`; `y = y'·cos(giro)`; `z = 0,138 + z'` (en metros) |

Los sentidos se ajustan con `CFG.PAN_SIGN_HORARIO` y `CFG.TILT_SIGN_HORARIO` en el script y con `SIGN_HORARIO` en el cliente, cuando se confirme el sentido real (pendiente P‑02).

# 7. EXTENSIÓN v2.0: barrido embebido (DISP = 03)

El ESP32 recorre solo una grilla o un cono, guarda las muestras en un **buffer** y las entrega **por bloques** (cuando la PC los pide) o **en vivo** (a medida que se llenan). La PC ya no manda un "mover + medir" por punto: con el firmware optimizado eso cuesta unos 27 ms por punto (SIM‑004); con el barrido continuo embebido el equipo mide a la frecuencia del TFMini‑S (hasta ~930 muestras/s medidas en el banco de pruebas a 1000 Hz).

Reglas de codificación de las tramas v2.0 (son nuevas, así que no heredan H‑01):

- Valores de 16 bits siempre `LL HH` = `HH*256 + LL`.
- Ángulos en **centésimas de grado**, `int16` con signo (−327,68° a +327,67°). Pasos y radios en `uint16`.
- Contadores de 32 bits sin signo, byte menos significativo primero.
- Los ángulos se cuantizan a pulsos enteros de cada motor (0,018° y 0,009 529° con 16 µP): por ejemplo 10,00° se ejecuta como 556 pulsos = 10,008°.

| CMD | Sentido | Trama | Datos | Respuesta |
|---|---|---|---|---|
| 01 | PC → ESP32 | `59 59 0C 03 01 INI(2) FIN(2) PASO(2) CHK` | Rango de **giro** | Ninguna |
| 02 | PC → ESP32 | `59 59 0C 03 02 INI(2) FIN(2) PASO(2) CHK` | Rango de **inclinación** (se recorta a −15°..+75°). En modo continuo PASO separa las filas | Ninguna |
| 03 | PC → ESP32 | `59 59 0B 03 03 MODO ENVIO FMT VEL(2) CHK` | MODO 00 grilla (para y mide) · 01 continuo (mide al vuelo). ENVIO 00 buffer · 01 en vivo. FMT (7.1). VEL en centésimas de °/s del giro en modo continuo (0 = la que da el timeStep) | ACK |
| 03 | ESP32 → PC | `59 59 0E 03 03 ERR TOTAL(4) FMT EST(2) CHK` | ERR 00 ok · 01 configuración · 02 buffer insuficiente · 03 ocupado · 04 pérdida de pasos (velocidad imposible). TOTAL de puntos previstos. FMT efectivo. EST duración estimada en s | |
| 04 | PC → ESP32 | `59 59 06 03 04 BF` | Estado | `59 59 11 03 04 FASE HECHOS(4) TOTAL(4) BLOQUES(2) CHK`. FASE 00 libre · 01 midiendo · 02 terminado · 03 abortado |
| 05 | PC → ESP32 | `59 59 08 03 05 BLK(2) CHK` | Pedir el bloque BLK | Bloque (7.1) |
| 05 | ESP32 → PC | `59 59 LONG 03 05 BLK(2) IDX0(4) N FMT DATOS CHK` | Bloque: N muestras desde la muestra IDX0. En vivo se envía solo cuando se llena y al final | |
| 06 | PC → ESP32 | `59 59 06 03 06 C1` | Abortar | Estado (04) y FIN (08) con lo medido |
| 07 | PC → ESP32 | `59 59 0F 03 07 CG(2) CI(2) RADIO(2) PASO(2) OPC CHK` | **Cono fino**: dirección central (giro, inclinación), RADIO = **ángulo en centésimas de grado** entre el haz central y el borde del cono (a la distancia d cubre un círculo de radio d·tan(RADIO): 6° a 1,3 m = 13,7 cm) y PASO = separación entre haces en centésimas de grado. OPC bit 7 = en vivo, bit 0 = continuo. Siempre FMT 02 | ACK (como 03) |
| 08 | ESP32 → PC | `59 59 12 03 08 TOTAL(4) VALIDOS(4) T_MS(4) CHK` | Fin del barrido: muestras, válidas y duración en ms | |

Mientras hay un barrido en curso, 02/06 (mover) se ignora y un segundo 03/03 o 03/07 responde ERR 03. Se puede consultar el estado, pedir bloques ya completos o abortar.

## 7.1 Formatos de muestra y bloques

| FMT | Bytes por muestra | Contenido | Muestras por bloque | Uso |
|---|---|---|---|---|
| 00 | 4 | `DL DH IL IH` | 60 | Grilla. La PC reconstruye los ángulos con la misma regla que el ESP32 (serpentina, 7.2) |
| 01 | 2 | `DL DH` | 120 | Grilla, máximo rendimiento del enlace |
| 02 | 8 | `GL GH IL IH DL DH SL SH` (giro, inclinación en centésimas, distancia, intensidad) | 30 | Continuo y cono: ángulo real en el instante de la medición |

Un bloque ocupa como máximo 240 bytes de datos (254 bytes de trama). Distancia `FF FF` = −1 = sin blanco (igual que 01/01).

## 7.2 Orden de los puntos de la grilla

Fila por fila de inclinación, desde INI hasta FIN. Las filas pares recorren el giro de INI a FIN y las impares de FIN a INI (**serpentina**, para no volver al inicio). Muestra `k` = fila `k div nG`, columna según el sentido de la fila. En el cono, las filas son de largo variable y el ángulo viaja en cada muestra (FMT 02).

## 7.3 Ejemplos

| Trama | Significado |
|---|---|
| `59 59 0C 03 01 90 E8 70 17 64 00 25` | Giro de −60,00° a +60,00° con paso 1,00° |
| `59 59 0C 03 02 24 FA D4 FE 96 00 49` | Inclinación de −15,00° a −3,00° con paso 1,50° (9 filas) |
| `59 59 0B 03 03 01 01 02 00 00 C7` | Iniciar: continuo, en vivo, FMT 02, velocidad del timeStep |
| `59 59 0B 03 03 00 00 00 00 00 C3` | Iniciar: grilla, al buffer, FMT 00 |
| `59 59 0E 03 03 00 E6 2E 00 00 02 0D 00 E9` | ACK: sin error, 12 006 puntos, FMT 02, ~13 s |
| `59 59 06 03 04 BF` → `59 59 11 03 04 01 88 13 00 00 E6 2E 00 00 A7 00 21` | Estado: midiendo, 5000 de 12 006, 167 bloques |
| `59 59 08 03 05 00 00 C2` | Pedir el bloque 0 |
| `59 59 1E 03 05 00 00 00 00 00 00 02 02 90 E8 24 FA 34 00 7A 26 99 E8 24 FA 35 00 E4 25 23` | Bloque 0, desde la muestra 0, 2 muestras FMT 02: (−60,00°, −15,00°, 52 cm, 9850) y (−59,91°, −15,00°, 53 cm, 9700) |
| `59 59 0F 03 07 00 00 44 FD F4 01 19 00 81 9B` | Cono: centro 0°/−7°, radio 5°, paso 0,25°, en vivo y continuo |
| `59 59 06 03 06 C1` | Abortar |
| `59 59 12 03 08 DF 2E 00 00 DF 2E 00 00 8C 32 00 00 A7` | FIN: 11 999 muestras, 11 999 válidas, 12,94 s |

## 7.4 Límites

| Parámetro | Valor | Origen |
|---|---|---|
| Buffer del ESP32 | 256 KiB en el virtual (`CFG.SCAN_BUFFER_BYTES`): 32 768 muestras FMT 02, 65 536 FMT 00, 131 072 FMT 01. En el ESP32 real se recomiendan 96 a 128 KiB si se usa WiFi | SIM‑006 §3 |
| Velocidad del giro en continuo | La exige el NEMA17 sin rampa: ≤ 600 pasos completos/s ≈ 172 °/s. Más rápido: ERR 04 | SIM‑004, H‑18 |
| En vivo a 115200 bps | FMT 02: hasta ~1360 muestras/s; FMT 00: ~2720; FMT 01: ~5440. A 1000 Hz alcanza con los tres formatos | SIM‑006 §3 |

# 8. Verificación automática

`Python/tests/verificar_protocolo_v1.1.py` lanza el banco de pruebas (o usa `--tcp` / `--serial`) y comprueba las tramas y convenciones de las secciones 2 a 7. Resultado del 12/12/2026 con el ESP32 virtual v1.6: **53 de 53 pruebas pasan**.

| Sección | Qué se verifica |
|---|---|
| §2 | Checksum de los 12 ejemplos del documento |
| §3 | Medición de 12 bytes; temperatura cruda (2248 = 25 °C); 100, 1000 y 1200 Hz aceptados; 0, 1300 y 2000 Hz rechazados; reinicio a 100 Hz; −1 sin blanco |
| §4 | timeStep 200 µs, 400 mA, micropasos 1 a 128 (3 se rechaza), límite de 600 mA, trama de estado de 23 bytes, fin de movimiento de 14 bytes, DIR 00 y 01 |
| §4.3 | Inicialización general desde giro 135° e inclinación 30° (banco con `--arranque 135 30`): ambos ejes a 0° ± 0,02°; lectura y escritura de offsets; offset +105 pulsos = 1,0° más abajo; inicialización individual de cada motor |
| §5 | Hall de giro: 00 a −90°, −88,5° y −91,9°; 01 a 0°, −87,5° y −80°. Hall de inclinación: 00 a +20°, +18,5° y +21,9°; 01 a 0° y +17,5° |
| §6 | 0/0 = láser a +Y (pared a 4,98 m); 3200 pulsos DIR 00 = +57,600°; 0,018°/pulso; 3778 pulsos DIR 01 del micromotor = +35,999° (haz arriba); 0,009 529°/pulso; +45° apunta a la columna de (−3,5; 3,5) |
| §7 | Grilla 11 × 2 por bloques con ángulos reconstruidos y serpentina; ocupado (ERR 03); estado; continuo en vivo a 1000 Hz; cono dentro del radio; abortar; buffer insuficiente (ERR 02) |

# 9. Cambios sugeridos al firmware para igualar al LIDAR virtual

1. Decodificar los valores de 16 bits como `HH*256 + LL` (`<< 8`) y usar `--modo estandar` en el cliente.
2. Respuesta de medición: `datoTF[2] = 0x0C` y `Serial.write(datoTF, 12)`.
3. Implementar las extensiones v1.0: estado binario (02/01), fin de movimiento (02/06) y lectura de los Hall (04/05).
4. Separar el texto de depuración de las respuestas binarias, o desactivarlo (`LABEL_ON_* = 0`) cuando se usa el cliente.
5. Quitar los `delay(1000)` del ciclo principal o reemplazarlos por un parpadeo sin bloqueo con `millis()`.
6. `setup()`: dejar el TFMini‑S en 100 Hz (o el valor pedido) en lugar de 1003 Hz, y aceptar 01/03 sólo entre 1 y 1200 Hz devolviendo el valor vigente.
7. Implementar la extensión v2.0 (sección 7): un estado de barrido en `loop()` que mueve los dos motores, lee el TFMini‑S en modo continuo (interrupción de UART2 o DMA), guarda en un buffer estático y transmite bloques por UART0 (o WiFi) sin bloquear. Pseudocódigo en SIM‑006 §4.
8. Implementar la extensión v3.0 (sección 4.3): rutina de inicialización en el ESP32 y offsets en NVS (`Preferences`), y llamarla al encender.
