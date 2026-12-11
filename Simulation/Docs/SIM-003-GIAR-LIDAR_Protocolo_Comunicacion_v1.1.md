# GIAR Low Cost 3D LiDAR — Protocolo de comunicación PC ↔ ESP32 (real y virtual)

**Código:** GIAR-LIDAR-SIM-003  
**Versión:** 1.1  
**Fecha:** 10/12/2026  
**Estado:** Protocolo del firmware actual documentado y extensiones v1.0 implementadas en el LIDAR virtual. Las extensiones todavía no están en el firmware real.  
**Alcance:** Formato de trama, comandos, respuestas, codificación numérica y transporte (UART por USB en el equipo real, TCP en el virtual).

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 10/12/2026 | Documentación del protocolo de `Software/src/main.cpp` y definición de las extensiones v1.0 (estado de motor, fin de movimiento, sensores Hall). | Emitido para revisión |
| 1.1 | 10/12/2026 | Sentido de DIR = 0 del giro confirmado por el usuario (hacia el lado opuesto al NEMA17); recorrido de la inclinación de ~90° (−15° a +75°), configurable. | Emitido para revisión |

## Criterios de lectura

- **FIRMWARE:** comportamiento del `main.cpp` actual, reproducido por el LIDAR virtual.
- **EXTENSIÓN v1.0:** trama nueva, implementada sólo en el LIDAR virtual (`CFG.EXTENSIONS = true`). Se propone incorporarla al firmware.
- Todos los valores se escriben en hexadecimal salvo que se indique otra cosa.

# 1. Transporte

| Equipo | Canal | Parámetros |
|---|---|---|
| LIDAR real | UART0 del ESP32 por USB | 115200 bps, 8N1 |
| LIDAR virtual | TCP, el script de CoppeliaSim actúa como servidor | `0.0.0.0:5005` por defecto (`CFG.HOST`, `CFG.PORT`) |

El flujo de bytes es **idéntico** en ambos casos. El cliente sólo cambia el transporte (`--serial COM5` o `--tcp 127.0.0.1:5005`). Por la UART real también llega texto de depuración (`LABEL_ON_*`). El LIDAR virtual lo imita si `CFG.DEBUG_TEXT = true`. El cliente separa texto y tramas buscando `59 59` y validando longitud y checksum.

# 2. Formato de trama

```
59 59 | LONG | DISP | CMD | DATOS (0..n) | CHK
```

| Campo | Descripción |
|---|---|
| `59 59` | Encabezado |
| `LONG` | Cantidad total de bytes de la trama, incluidos el encabezado y el checksum (máximo 15 en recepción) |
| `DISP` | 01 LIDAR · 02 motores · 04 Hall de giro (ext.) · 05 Hall de inclinación (ext.) |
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
| 03 | `59 59 08 01 03 LL HH CHK` (p. ej. `59 59 08 01 03 64 00 22` = 100 Hz) | Muestras por segundo | Eco: `59 59 08 01 03 LL HH CHK` |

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

# 5. EXTENSIÓN v1.0: sensores Hall (DISP = 04 y 05)

| Envío | Sensor | Respuesta |
|---|---|---|
| `59 59 06 04 01 BD` | Hall inferior: index del giro de la torreta | `59 59 07 04 01 S CHK` |
| `59 59 06 05 01 BE` | Hall superior: home de la inclinación | `59 59 07 05 01 S CHK` |

`S = 00`: imán detectado (A3144 activo bajo). `S = 01`: libre. Ventana de detección de ±2° (`CFG.HALL_WINDOW_DEG`).

# 6. Convenciones geométricas

| Elemento | Convención |
|---|---|
| Marco del LIDAR | Origen en el piso, sobre el eje de giro. Z hacia arriba. Con ambos ejes en 0 el haz apunta a +Y |
| Giro (NEMA17) | Rotación sobre +Z, 360°. **DIR 00 gira el haz hacia el lado opuesto al NEMA17** (de +Y hacia −X): antihorario visto desde arriba, ángulo positivo. Confirmado por el usuario el 10/12/2026 |
| Inclinación (micromotor) | Rotación sobre +X, a 138 mm del piso. DIR 00 (HORARIO) baja el haz (ángulo negativo; a confirmar). Recorrido actual de ~90°: de −15° a +75° (`CFG.TILT_MIN_DEG/MAX_DEG`). Por debajo de unos −16° el haz toca la tapa de la torreta. El motor se va a reemplazar |
| Grados por pulso (16 µP) | Giro 0,018°; inclinación 0,009 529° |
| Punto medido | `r = 0,0105 + d`; `y' = r·cos(incl)`; `z' = r·sin(incl)`; `x = −y'·sin(giro)`; `y = y'·cos(giro)`; `z = 0,138 + z'` (en metros) |

Los sentidos se ajustan con `CFG.PAN_SIGN_HORARIO` y `CFG.TILT_SIGN_HORARIO` en el script y con `SIGN_HORARIO` en el cliente, cuando se confirme el sentido real (pendiente P‑02).

# 7. Cambios sugeridos al firmware para igualar al LIDAR virtual

1. Decodificar los valores de 16 bits como `HH*256 + LL` (`<< 8`) y usar `--modo estandar` en el cliente.
2. Respuesta de medición: `datoTF[2] = 0x0C` y `Serial.write(datoTF, 12)`.
3. Implementar las extensiones v1.0: estado binario (02/01), fin de movimiento (02/06) y lectura de los Hall (04/05).
4. Separar el texto de depuración de las respuestas binarias, o desactivarlo (`LABEL_ON_* = 0`) cuando se usa el cliente.
5. Quitar los `delay(1000)` del ciclo principal o reemplazarlos por un parpadeo sin bloqueo con `millis()`.
