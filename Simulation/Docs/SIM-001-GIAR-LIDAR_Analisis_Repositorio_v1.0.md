# GIAR Low Cost 3D LiDAR — Análisis del repositorio para el LIDAR virtual

**Código:** GIAR-LIDAR-SIM-001  
**Versión:** 1.0  
**Fecha:** 10/12/2026  
**Estado:** Análisis completo; base de datos de diseño para el gemelo digital en CoppeliaSim EDU.  
**Alcance:** Relevamiento de dimensiones, motores, transmisiones, sensores, firmware ESP32 y protocolo de comandos, con los hallazgos que afectan al LIDAR virtual.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 10/12/2026 | Primer relevamiento exhaustivo del repositorio `GIAR-Low_Cost_3D_LIDAR` (copia local). | Emitido para revisión |

## Criterios de lectura

- **Dato del repositorio:** valor tomado de un archivo concreto (se indica la fuente).
- **Dato derivado:** calculado a partir de datos del repositorio (se indica el cálculo).
- **Estimado:** no figura en el repositorio; se adopta un valor razonable que debe confirmarse.
- **Hallazgo:** diferencia entre documentos, o comportamiento del firmware que conviene revisar.

# 1. Fuentes revisadas

| Área | Archivos |
|---|---|
| Firmware | `Software/src/main.cpp` (850 líneas), `Software/src/main copy.cpp`, `Software/platformio.ini` (ESP32 `esp32dev`, Arduino, 240 MHz), `Software/lib/TMCStepper-master` |
| Documentación | `README.md`, `Documentation/GIAR_Low_Cost_3D_LIDAR_Engineering_Manual.md`, `Publications/LIDAR-Low_Cost/…Engineering_Manual.md`, `Documentation/Figures/Hardware_general.png` |
| Planos | `Documentation/Planos PDF LIDAR/*.pdf` (despiece 0.00 y planos 1.0 a 24.1, autor M. Pierpaoli Gazzo) |
| CAD | `Hardware/Part_desing/STL/Archivos STL - Pierpaoli/Conjunto V3.0 (plano).stp` (ensamble con posiciones), 40 STL por pieza, STL Rhino `Base_ver18`, `Apoya_base_ver19`, `Tapa_de_base_ver22`, `Traba_ruleman_ver21`, `cabezal`, 25 versiones `LIDAR_completo_verN.3dm` |
| Hojas de datos | `Hardware/DataSheet/`: NEMA17 42HB34F08AB, micromotor paso a paso 5 V con reductor, TFMini‑S, TMC2225 (manual), polea GT2 20 dientes, dientes GT2, rulemán 696, sensor Hall A3144, fuente Mini560 |

El ensamble STEP **Conjunto V3.0 (plano)** fue la fuente principal de posiciones: se leyeron sus 96 instancias (`NEXT_ASSEMBLY_USAGE_OCCURRENCE`) con las matrices de ubicación de cada pieza. La base fija proviene del modelo Rhino (versiones 18 a 22), porque el conjunto V3.0 sólo modela la torreta giratoria.

# 2. Arquitectura del equipo

El LIDAR 3D es un **telémetro de un solo punto (TFMini‑S) montado sobre dos ejes**:

1. **Eje de giro (pan, "movimiento en XY")**: la torreta completa gira alrededor del eje vertical Z. La mueve un motor **NEMA17** ubicado en la base fija, mediante una correa **GT2** de una polea de **20 dientes** a una polea de **125 dientes** solidaria a la torreta.
2. **Eje de inclinación (tilt, "movimiento en Z")**: el cabezal cilíndrico que contiene el TFMini‑S gira alrededor de un eje horizontal (X del ensamble), apoyado en dos rulemanes. Lo mueve un **micromotor paso a paso de 5 V con reductor 118:1**, acoplado directo al eje del cabezal.

El ESP32, los dos drivers TMC2208 y el micromotor viajan en la torreta; la alimentación y las señales pasan por un anillo deslizante de 8 canales. Dos sensores Hall A3144 con imanes de neodimio dan las referencias (index / home) de cada eje.

![Ensamble del modelo virtual armado con las mallas del repositorio (gris: base fija, azul: torreta, naranja: cabezal)](Figuras/ensamble_mallas_v1.0.png)

# 3. Mecánica y dimensiones

## 3.1 Dimensiones generales (marco del modelo virtual)

Marco adoptado: origen en el piso, en el eje de giro de la torreta; Z hacia arriba; X hacia el lado del micromotor (y del NEMA17); Y es la dirección del haz con ambos ejes en cero.

| Elemento | Valor | Tipo / fuente |
|---|---|---|
| Huella de la base fija | 125 × 100 mm (X −45…+80, Y −50…+50) | Dato, STL Rhino `Apoya_base_ver19` |
| Altura de la base fija (con tapa) | 86,7 mm | Dato, `Tapa_de_base_ver22` |
| Diámetro de la torreta (base, cubierta) | 90 mm | Dato, `Perfil base lidar`, `Perfil cubierta lidar` |
| Altura de la cubierta | 35 mm | Dato, plano 14.0 |
| Tapa de la torreta | Ø 85 × 4 mm, cara superior a 125,7 mm | Dato, plano 17.0 + STEP |
| Altura del eje de inclinación | **138,0 mm** sobre el piso (58,8 mm en el marco V3.0) | Dato, STEP |
| Distancia entre asientos de rulemanes del cabezal | 59,2 mm (x = ±29,6 mm) | Dato, STEP |
| Cabezal (soporte LIDAR) | tubo Ø 25 × 65,7 mm, eje en X | Dato, plano 24.1 |
| TFMini‑S | 42 × 15 × 16 mm, cara frontal a 10,5 mm del eje de inclinación | Dato, hoja de datos + STEP |
| Altura total | 151,5 mm | Derivado |
| Polea grande | 2GT, 125 dientes, Ø exterior 84,07 mm, alto 18,2 mm, paso angular 2,88° | Dato, plano 1.0 |
| Rodamiento central | Ø 68 × 15 mm | Dato, STL |
| Rulemanes del cabezal | 696ZZ (6 × 15 × 5 mm) | Dato, `Ruleman_696.docx` (el STL mide 14 × 5) |

**Unión base fija ↔ torreta (estimado).** Los modelos Rhino y V3.0 tienen orígenes distintos. Se alinearon haciendo coincidir la traba del rulemán (`Traba_ruleman_ver21` en Rhino con `Perfil traba ruleman` del V3.0). Así la polea de 125 dientes queda a ras de la tapa de la base (86,7 mm en ambos modelos), lo que confirma el criterio. Desplazamientos: z_modelo = z_Rhino + 60,2 mm y z_modelo = z_V3.0 + 79,2 mm.

## 3.2 Posiciones relevantes tomadas del ensamble V3.0

| Pieza | Posición (mm, marco V3.0) | Uso en el modelo |
|---|---|---|
| Polea 2GT‑125 | (0, 0, 0) | Torreta |
| Base LIDAR | (0, 0, 8,5) | Torreta |
| Cubierta | (0, 0, 9,5) | Torreta |
| Tapa LIDAR | (0, 0, 43,5) | Torreta |
| Conjunto micromotor | (37,4, 0, 38,7) | Torreta; eje de salida coaxial con el cabezal |
| Eje del micromotor | (32,4, 0, 58,8), eje en X | Cabezal |
| Conjunto sensor LIDAR | (0, 0, 58,8) | Cabezal |
| Sensor Hall inferior (pan) | (18, 0, 11,58), en la torreta | Index de giro |
| Imán inferior | (18, 0, 7), en la parte fija | Index de giro |
| Sensor Hall superior (tilt) | (−18,5, 0, 44,8), en la tapa | Home de inclinación |
| Imán del cabezal | (−18,5, 0, 46,8) con inclinación 0 | Home de inclinación |

## 3.3 Transmisión del eje de giro

- Polea motora GT2 de 20 dientes (`PoleaGT2_20dientes.odt`) y polea conducida 2GT de 125 dientes: **relación 125/20 = 6,25**.
- Correa GT2 de 140 dientes, 280 mm, 6 mm de ancho (manual de ingeniería).
- Distancia entre centros derivada de la longitud de correa (diámetros primitivos 12,73 y 79,58 mm): **C ≈ 57,8 mm**. Coincide con el ensanche de la base hacia +X (hasta x = 80 mm), que aloja un NEMA17 de 42,3 mm. En el modelo virtual el NEMA17 se ubica en (57,8, 0) (estimado, a confirmar con el modelo Rhino).
- Una correa abierta no invierte el sentido: el motor y la torreta giran en el mismo sentido.

# 4. Motores y drivers

## 4.1 NEMA17 42HB34F08AB‑06 (eje de giro)

| Parámetro | Valor |
|---|---|
| Ángulo de paso | 1,8° ± 5 % (200 pasos/vuelta) |
| Tensión / corriente nominal | 4,96 V / 0,8 A por fase |
| Resistencia / inductancia | 6,2 Ω / 10 mH por fase |
| Par de retención | 2,4 kg·cm (0,235 N·m) |
| Dimensiones | 42,3 × 42,3 × 34 mm; eje Ø 5 × 20 mm con plano (D) |
| Fijación | 4 × M3, distancia entre agujeros 31 mm |

Nota: la figura `Hardware_general.png` indica 12 V, 1,5 A y 0,4 N·m, valores típicos de otro NEMA17; prevalece la hoja de datos del modelo 42HB34F08AB.

## 4.2 Micromotor paso a paso 5 V con reductor 118:1 (eje de inclinación)

| Parámetro | Valor |
|---|---|
| Tipo | Paso a paso bipolar, 2 fases, 4 hilos, Ø 15 mm |
| Ángulo de paso del motor | 18°/paso (20 pasos/vuelta) |
| Resistencia | 40 Ω ± 7 %, 5 V |
| Reducción | 118:1 nominal, **118,067:1 exacta** |
| Paso a la salida | 0,15° (paso completo) |
| Frecuencia máxima | 600 PPS de arranque, 800 PPS en marcha (paso completo) |
| Velocidad de salida máxima | 20,3 rpm a 800 PPS |
| Par a la salida | 118 gf·cm (arrastre) y 147,6 gf·cm (pull‑out) |
| Eje de salida | Ø 3 mm con plano, 10,6 + 18 mm de largo |

Nota: el manual y la figura de arquitectura lo llaman "micromotor DC" con salida de 0,5 a 1 rpm. La hoja de datos y el firmware (driver TMC2208 con STEP/DIR) indican que es un **motor paso a paso**.

## 4.3 Drivers TMC2208 (TMC2225 en la carpeta de hojas de datos)

- Control por STEP/DIR/EN y configuración por UART (librería TMCStepper, `R_SENSE = 0,11 Ω`).
- Valores por defecto del firmware: `toff = 5`, corriente 400 mA rms (máximo 600 mA), **16 micropasos**, StealthChop con `pwm_autoscale`.
- Los dos drivers comparten la UART1: el firmware reasigna los pines RX/TX según el motor a configurar.

## 4.4 Resolución y velocidad derivadas (16 micropasos)

| Eje | Pulsos por vuelta del eje | Grados por pulso | Velocidad con `timeStep` = 100 µs | Con `timeStep` = 1000 µs |
|---|---|---|---|---|
| Giro (NEMA17 + 20/125) | 200 × 16 × 6,25 = **20 000** | **0,018°** | 90 °/s | 9 °/s |
| Inclinación (micromotor + 118,067) | 20 × 16 × 118,067 = **37 781** | **0,009 529°** | 47,6 °/s | 4,76 °/s |

El firmware genera cada pulso con `timeStep` µs en alto y `timeStep` µs en bajo, es decir **2 × timeStep por pulso** (100 µs da 5000 pulsos/s).

# 5. Sensores

## 5.1 TFMini‑S (Benewake)

| Parámetro | Valor |
|---|---|
| Alcance | 0,1 a 12 m (manual y figura de arquitectura) |
| Exactitud | ±6 cm hasta 6 m, ±1 % más allá (hoja de datos del fabricante) |
| Campo de visión | 2° (la figura del repositorio dice 2,3°) |
| Frecuencia de trama | 1 a 1000 Hz; el firmware configura 1003 Hz (ver hallazgo H‑01) |
| Interfaz | UART 115200 bps 8N1, 5 V |
| Trama de datos | `59 59 Dist_L Dist_H Str_L Str_H Temp_L Temp_H CHK` (9 bytes; distancia en cm) |
| Comandos usados | Reinicio `5A 04 02 60`; frecuencia `5A 06 03 LL HH CHK` |
| Medición inválida | Intensidad < 100 o saturación: distancia = 0xFFFF (−1) |
| Temperatura | Valor crudo: °C = Temp/8 − 256 |

## 5.2 Sensores Hall A3144

Salida digital de colector abierto, activa en **nivel bajo** cuando detecta el imán, con alimentación de 3,5 a 24 V. Hay uno para el index del giro (en la torreta, sobre un imán fijo) y otro para el home de la inclinación (en la tapa, debajo del imán del cabezal). El firmware actual **no los lee**: no tienen pines asignados ni comandos.

# 6. Firmware del ESP32 (`Software/src/main.cpp`)

## 6.1 Asignación de pines y puertos

| Recurso | Pines / parámetros |
|---|---|
| UART0 (USB, PC) | 115200 bps; recibe comandos y emite respuestas binarias **mezcladas con texto de depuración** |
| UART2 (TFMini‑S) | RX 16, TX 17, 115200 bps |
| UART1 (TMC2208, compartida) | NEMA17: RX 36, TX 10. Micromotor: RX 32, TX 33. 115200 bps |
| NEMA17 | EN 14, STEP 13, DIR 12 |
| Micromotor | EN 25, STEP 26, DIR 27 |
| VIO de los TMC2208 | GPIO 19 |
| LED | GPIO 2 (activo bajo) |
| Reservados | TX_EXT 23, RX_EXT 22 (sin uso) |

No hay código de WiFi en este `main.cpp`: hoy el único canal es la UART0 por USB.

## 6.2 Ciclo principal

1. Si hay bytes en la UART0, `dataRxExterior()` busca `59 59`, lee todo lo disponible, verifica longitud y checksum y encola el comando en `comandosRx` (FIFO de 15 entradas).
2. Si la FIFO no está vacía, ejecuta el primer comando y lo quita.
3. Hace parpadear el LED con `delay(1000)` dos veces e imprime `NNNN-Hola...`. **Cada vuelta del ciclo dura más de 2 s**, y `pasosMotor()` bloquea mientras genera los pulsos.

## 6.3 Protocolo de comandos (PC → ESP32)

Trama: `0x59 0x59 | LONG | DISPOSITIVO | COMANDO | DATOS… | CHECKSUM`

- `LONG`: cantidad total de bytes de la trama, incluidos los dos `0x59` y el checksum.
- `CHECKSUM`: suma de todos los bytes anteriores, módulo 256.
- Valores de 16 bits: byte bajo primero. **El firmware los decodifica como `HH × 255 + LL`** (ver hallazgo H‑01).

| Disp. | Cmd | Trama enviada | Acción | Respuesta binaria |
|---|---|---|---|---|
| 01 LIDAR | 01 | `59 59 06 01 01 BA` | Medición simple | `59 59 0B 01 01 DL DH IL IH TL TH` (+CHK no enviado, H‑02) |
| 01 LIDAR | 02 | `59 59 06 01 02 BB` | Reinicia el TFMini‑S y vuelve a configurar 1003 Hz | Ninguna |
| 01 LIDAR | 03 | `59 59 08 01 03 LL HH CHK` | Muestras por segundo | `59 59 08 01 03 LL HH CHK` (eco) |
| 02 Motor | 01 | `59 59 07 02 01 M CHK` | Estado del driver (M = 0 NEMA17, 1 micromotor) | Ninguna (sólo texto) |
| 02 Motor | 02 | `59 59 09 02 02 M LL HH CHK` | `timeStep` en µs (máximo 1000) | Ninguna |
| 02 Motor | 04 | `59 59 08 02 04 M µP CHK` | Micropasos (1, 2, 4, …, 128) | Ninguna |
| 02 Motor | 05 | `59 59 09 02 05 M LL HH CHK` | Corriente rms en mA (máximo 600) | Ninguna |
| 02 Motor | 06 | `59 59 0A 02 06 M DIR PL PH CHK` | Mover: DIR 0 = horario, 1 = antihorario; PL/PH = pulsos | Ninguna |
| (B6) | — | `59 59 04 B6` | Trama vacía de prueba | Ninguna |

El comentario de `dataRxExterior()` menciona los dispositivos 3 (micromotor), 4 (switch de la torreta) y 5 (switch del micromotor), pero el código sólo implementa 1 y 2. El micromotor se maneja con el dispositivo 2 y el selector M = 1.

# 7. Hallazgos que afectan al LIDAR virtual

| ID | Hallazgo | Impacto / tratamiento en la simulación |
|---|---|---|
| H‑01 | Los valores de 16 bits se decodifican como `HH*0xFF+LL` (×255 en lugar de ×256). Los ejemplos de pulsos del comentario están codificados así (`8C 0C` = 3200), pero los de `timeStep` y corriente no (`90 01` da 399, no 400). `configBaudRateTFmini(1003)` termina pidiendo 1003 Hz, fuera de rango. | El emulador reproduce el ×255 por defecto (`DECODE_MODE = "firmware"`), y el cliente Python codifica igual. Ambos tienen la opción `"estandar"` (×256) para cuando se corrija el firmware. |
| H‑02 | La respuesta de medición declara `LONG = 0x0B` y envía 11 bytes con `Serial.write(datoTF,11)`, así que el checksum calculado en `datoTF[11]` nunca sale. | El emulador envía la trama corregida (`LONG = 0x0C`, 12 bytes, con checksum). Con `LIDAR_FRAME_COMPAT = true` imita al firmware actual. El cliente acepta ambas. Corrección sugerida en el firmware: `datoTF[2]=0x0C` y `Serial.write(datoTF,12)`. |
| H‑03 | Para los comandos de LIDAR se escribe `comandosRx[i][6]`, pero el arreglo tiene 6 columnas (índices 0 a 5): escritura fuera de rango. | No se reproduce. |
| H‑04 | Micropasos: se acepta 246 en lugar de 256, y 256 no entra en un `uint8_t`. | El emulador acepta 1 a 128. |
| H‑05 | `configTimeStep()`: si el micromotor supera el máximo, se limita `timeStepNema17` en lugar de `timeStepMicromotor`. | El emulador limita el motor correcto y lo documenta. |
| H‑06 | `dataRxExterior()` lee todos los bytes disponibles: dos tramas seguidas se mezclan y fallan por longitud. | El emulador separa tramas por `LONG`. El cliente espera cada respuesta antes de enviar la siguiente. |
| H‑07 | El ciclo principal tiene dos `delay(1000)`: hasta 2 s de latencia por comando. | Opcional en el emulador (`EMULATE_LOOP_DELAY`, apagado por defecto). |
| H‑08 | El texto de depuración (`LABEL_ON_*`) sale por la misma UART que las respuestas binarias. El carácter `Y` es `0x59`. | El cliente resincroniza buscando `59 59` y valida longitud y checksum. El emulador puede imitar el texto (`DEBUG_TEXT`). |
| H‑09 | Los comandos de motor no devuelven tramas binarias, por lo que la PC no puede saber posición ni fin de movimiento. | Extensión propuesta (sección 8): estado binario del motor, aviso de fin de movimiento y lectura de los sensores Hall. Marcada como **extensión v1.0**; el firmware real puede adoptarla. |
| H‑10 | `RxNema17 = 36`: GPIO36 es sólo entrada, pero `setup()` lo configura como salida para el arranque de PDN_UART. | Sin efecto en la simulación. Revisar en el hardware. |
| H‑11 | `readChopConfTMC2208()` lee de `Serial` en lugar de `TMCSerial`. La interpretación de `DRV_STATUS` (temperatura bits 8 a 15, corriente bits 24 a 31) no coincide con el registro del TMC2208. | El estado simulado entrega valores nominales. |
| H‑12 | La temperatura del TFMini‑S se informa como "Centígrados", pero es el valor crudo (°C = T/8 − 256). | El emulador entrega el valor crudo, como el sensor real (25 °C = 2248). |
| H‑13 | `limpiarBuffer()` usa `sizeof` de un puntero y sólo borra 4 bytes. | Sin impacto. |
| H‑14 | Documentación: el README menciona "LIDAR 2D + sensor de profundidad"; el manual habla de "micromotor DC" y de TMC2208, mientras que la carpeta de hojas de datos trae el TMC2225. | Se modela lo que está construido: TFMini‑S de un punto y micromotor paso a paso. |

# 8. Decisiones para el LIDAR virtual

1. **Geometría:** mallas STL del repositorio ubicadas con las matrices del STEP V3.0 (torreta y cabezal) y del modelo Rhino (base), simplificadas para CoppeliaSim. NEMA17 y polea de 20 dientes como primitivas con medidas de la hoja de datos.
2. **Cinemática:** dos juntas de revolución en modo cinemático. Giro sobre Z en (0, 0). Inclinación sobre X a 138 mm. Los ángulos se calculan desde los pulsos con las relaciones de la sección 4.4. Velocidad = 1 pulso cada 2 × `timeStep` µs.
3. **Sensor:** sensor de proximidad tipo rayo, de 0,1 a 12 m, con origen en la cara del TFMini‑S. Agrega ruido según la exactitud del fabricante, intensidad sintética y 0xFFFF cuando no hay blanco.
4. **Hall:** se calculan desde el ángulo de cada eje: nivel bajo dentro de una ventana de ±2° alrededor de cero.
5. **ESP32 virtual:** script interno (Lua) con servidor TCP (por defecto `0.0.0.0:5005`). Recibe y entrega exactamente el mismo flujo de bytes que la UART0 del equipo real, con la FIFO de comandos y la ejecución bloqueante de movimientos.
6. **Extensiones v1.0 (no presentes en el firmware):** estado binario de motor (02/01), aviso de fin de movimiento (02/06), lectura de Hall (dispositivos 04 y 05) y modo de codificación estándar ×256. Se documentan en el manual de protocolo para que puedan llevarse al firmware real.

# 9. Pendientes de confirmación

| ID | Tema | Valor adoptado |
|---|---|---|
| P‑01 | Posición exacta del NEMA17 y de la polea de 20 dientes en la base | (57,8, 0) mm, polea a la altura de la polea de 125 dientes |
| P‑02 | Sentido físico de giro para DIR = 0 ("horario") en cada eje | Giro: horario visto desde arriba. Inclinación: horario mirando desde el micromotor (+X) hacia el eje, el haz baja |
| P‑03 | Orientación de la torreta en el index del Hall inferior | Haz hacia +Y con ambos ejes en 0 |
| P‑04 | Límites mecánicos de la inclinación (cables del TFMini‑S) | Sin límite; configurable en el script |
| P‑05 | Versión vigente de la base (Rhino ver18, ver19 y ver22 coexisten) | `Apoya_base_ver19`, `Base_ver18`, `Tapa_de_base_ver22` |
