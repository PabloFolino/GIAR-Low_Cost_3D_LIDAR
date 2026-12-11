# GIAR Low Cost 3D LiDAR — Barrido embebido, detección de bordes y pozos, y nube para IA

**Código:** GIAR-LIDAR-SIM-006  
**Versión:** 1.1  
**Fecha:** 12/12/2026  
**Estado:** Diseño implementado en el LIDAR virtual (ESP32 virtual v1.5, cliente v1.5, percepción v1.0) y probado en el banco de pruebas con la escena de 10 × 10 m y un pozo. Falta implementarlo en el firmware real y probarlo en CoppeliaSim EDU.  
**Alcance:** Tramas nuevas de barrido (resumen; el detalle byte a byte está en SIM‑003 v1.3 §7), cálculos de tiempo, enlace y memoria, algoritmo de bordes y pozos, mapa 2.5D, lógica difusa, propuesta de IA, reconstrucción de la escena y ubicación del pulsador y los LED según Rhino. Pensado también como material para una exposición.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 12/12/2026 | Primera versión. | Emitido para revisión |
| 1.1 | 12/12/2026 | Unidades del cono explicadas (§4.2). LED naranja y rojo al frente, láser en 0/0 hacia los LED (§9). Sensores Hall y rutina de inicialización (§10). Cliente v1.6. | Emitido para revisión |

## Criterios de lectura

- **Medido:** resultado del banco de pruebas (`mock_coppelia_esp32_v1.4.py`), que ejecuta el mismo script Lua que CoppeliaSim con el modelo de tiempos de SIM‑004.
- **Calculado:** cuenta a partir de hojas de datos y del firmware.
- **Propuesta:** diseño todavía no implementado en el equipo real.

# 1. Resumen para la exposición

| Pregunta | Respuesta corta |
|---|---|
| ¿Qué cambia? | El ESP32 hace el barrido solo. La PC pide "barré esta zona" con 3 tramas cortas y recibe los datos en bloques |
| ¿Cuánto más rápido? | De ~37 mediciones/s (mover y medir punto a punto, firmware optimizado) a **~930 mediciones/s** (barrido continuo a 1000 Hz). **Medido** |
| ¿Cómo se buscan pozos? | Barrido grueso hacia el piso → saltos de distancia y comparación con el piso esperado → cono fino sobre cada zona sospechosa → mapa 2.5D |
| ¿Funciona? | El pozo de 0,6 × 0,6 × 0,25 m de la escena se detectó de x −0,31 a +0,31 m e y 0,91 a 1,60 m (real: ±0,30 m, 0,90 a 1,50 m) en 21 s, con un barrido de ±60° y un cono fino. Con la "cortina" frontal (§6.2) se detectó en **0,7 s**, con su ancho de ±0,30 m. **Medido** |
| ¿Y la IA? | La nube se convierte en un mapa de alturas y una transitabilidad difusa (0 a 1). Ese mapa es la entrada natural de una red neuronal o de un planificador. La misma información reconstruye la escena en CoppeliaSim |

![Barrido continuo de la escena de 10 × 10 m a 1000 Hz: 22 000 muestras en 23,6 s](Figuras/barrido_continuo_1000hz_v1.0.png)

# 2. Por qué un barrido embebido

Hoy cada punto exige que la PC mande "mover" y "medir" y espere la respuesta. Aunque se quiten los `delay(1000)` (SIM‑004), cada punto paga el viaje por la UART, la espera de la trama del TFMini‑S y el arranque del motor. El TFMini‑S, en cambio, entrega hasta 1000 mediciones por segundo por su cuenta. La solución es que el ESP32:

1. reciba una sola vez la zona a barrer y la forma de entregar los datos;
2. mueva los **dos motores a la vez** (grilla) o el giro a **velocidad constante** mientras lee el TFMini‑S al vuelo (continuo);
3. guarde cada muestra en un **buffer** y la transmita por **bloques**, cuando la PC los pide o apenas se llena cada bloque (**en vivo**).

| Modo | Cómo mide | Ventaja | Velocidad medida |
|---|---|---|---|
| Punto a punto (actual) | PC: mover, medir, esperar | Simple, compatible | ~37 med/s (firmware optimizado, paso de 2°) |
| Grilla embebida (MODO 00) | ESP32: mueve ambos ejes, espera la próxima trama del TFMini‑S y mide | Ángulo exacto en cada punto | ~29 med/s con paso de 2° y 100 Hz; ~205 med/s con paso de 0,25° y 1000 Hz |
| Continuo embebido (MODO 01) | ESP32: el giro avanza a velocidad constante y cada trama del TFMini‑S se guarda con el ángulo interpolado | Usa toda la frecuencia del sensor | **~930 med/s a 1000 Hz** |
| Cono fino (CMD 07) | Igual que grilla o continuo, pero sólo dentro de un cono | Más definición donde importa | ~880 med/s continuo |

# 3. Cálculos de enlace, memoria y tiempo

## 3.1 Enlace serie (115200 bps, 8N1 = 11 520 bytes/s)

Un bloque es una trama de hasta 254 bytes (240 de datos + 14 de encabezado). **Calculado:**

| FMT | Bytes por muestra (con encabezado) | Muestras/s máximas en vivo | ¿Alcanza a 1000 Hz? | ¿Alcanza a 1200 Hz? |
|---|---|---|---|---|
| 02 (ángulos + D + I) | 8,47 | ~1360 | Sí (74 % del enlace) | Justo (88 %) |
| 00 (D + I) | 4,23 | ~2720 | Sí | Sí |
| 01 (D) | 2,12 | ~5440 | Sí | Sí |

Por WiFi (TCP) el enlace deja de ser el límite.

## 3.2 Memoria del ESP32

| Buffer | FMT 02 | FMT 00 | FMT 01 |
|---|---|---|---|
| 256 KiB (virtual, `CFG.SCAN_BUFFER_BYTES`) | 32 768 muestras | 65 536 | 131 072 |
| 96 KiB (recomendado en el ESP32 real con WiFi) | 12 288 | 24 576 | 49 152 |

Si el barrido no entra en el buffer, el ACK responde ERR 02. En vivo no hace falta guardar todo: alcanza con un buffer circular de unos pocos bloques.

## 3.3 Velocidad del giro en continuo

El NEMA17 sin rampa pierde pasos por encima de ~600 pasos completos/s (SIM‑004, H‑18). Con la reducción 6,25:1 eso da **≈ 172 °/s** de la torreta. Con timeStep = 100 µs y 16 µP el giro va a 90 °/s. A 1000 Hz, la separación entre muestras es 0,09° (2,4 mm a 1,5 m).

## 3.4 Presupuesto de tiempo para no caer en un pozo

El robot avanza a velocidad `v`. El LIDAR ve el piso hasta una distancia `L` hacia adelante (depende de la altura `h` y de la inclinación más baja que no es rasante). Hace falta:

```
v · (T_barrido + T_proceso + T_comunicación) + d_frenado  <  L
```

Con el LIDAR a h = 0,138 m (apoyado en el piso, como en la escena): a −15° el haz toca el piso a 0,50 m y a −4° a 1,96 m. Por debajo de ~4° el retorno es rasante y se pierde (§5.1). Montado sobre un robot a 0,30 m, a −8° llega a 2,1 m con buen ángulo.

| Estrategia | T_barrido | Robot a 0,05 m/s (MiniPI) | Robot a 0,30 m/s |
|---|---|---|---|
| Barrido grueso ±60°, 9 filas, 1000 Hz (`bordes`) | 13 s | avanza 0,65 m: **justo** | avanza 3,9 m: **no alcanza** |
| Cortina frontal ±30° a una inclinación, ida y vuelta (§6.2) | 0,35 a 0,7 s | 0,02 a 0,04 m | 0,10 a 0,21 m: **alcanza** con L = 1 m |
| Sector frontal ±30°, 4 filas (−12°, −9°, −6°, −4°) | ~2,8 s | 0,14 m | 0,84 m: alcanza si L > 1 m |

T_proceso (análisis de 12 000 muestras en la PC): **42 a 62 ms medidos**. T_comunicación en vivo: un bloque cada 30 muestras (30 ms a 1000 Hz).

# 4. Tramas nuevas (resumen)

El detalle byte a byte, con ejemplos y checksums, está en **SIM‑003 v1.2 §7**.

| CMD | Nombre | Datos principales |
|---|---|---|
| 03/01 | RANGO_GIRO | INI, FIN, PASO (centésimas de grado) |
| 03/02 | RANGO_INCL | INI, FIN, PASO |
| 03/03 | INICIAR | MODO (grilla/continuo), ENVIO (buffer/vivo), FMT (0/1/2), VEL (°/s) → ACK con TOTAL y duración estimada |
| 03/04 | ESTADO | FASE, HECHOS, TOTAL, BLOQUES |
| 03/05 | BLOQUE | Pedido (PC) y bloque de datos (ESP32) |
| 03/06 | ABORTAR | — |
| 03/07 | CONO | Centro giro/incl, RADIO, PASO, OPC (vivo, continuo) |
| 03/08 | FIN | TOTAL, VÁLIDOS, T_ms |

Secuencia típica (en vivo):

```
PC → 59 59 0C 03 01 ...      rango de giro
PC → 59 59 0C 03 02 ...      rango de inclinación
PC → 59 59 0B 03 03 01 01 02 00 00 C7     iniciar continuo, en vivo, FMT 02
ESP32 → 59 59 0E 03 03 00 ...             ACK: 12 006 puntos, ~13 s
ESP32 → 59 59 FE 03 05 ...  (×400)        bloques de 30 muestras a medida que se miden
ESP32 → 59 59 12 03 08 ...                FIN
```

Por buffer: después del ACK la PC consulta 03/04 cada 0,5 s y, al terminar, pide los bloques de a 8 (la FIFO del firmware admite 15 comandos).

## 4.1 Unidades del cono (CMD 07 y `cono --centro G I --radio R --paso P`)

Todos los valores del cono son **ángulos en grados** (en la trama, centésimas de grado). No son pasos, micropasos ni centímetros.

| Parámetro | Significado | Ejemplo `--centro 0 -8 --radio 6 --paso 0.25` |
|---|---|---|
| `--centro G I` | Dirección del haz central: giro G e inclinación I | Hacia adelante (0°) y 8° hacia abajo |
| `--radio R` | Ángulo entre el haz central y el borde del cono (semiapertura) | 6°: el cono tiene 12° de punta a punta |
| `--paso P` | Separación angular entre haces vecinos (filas y columnas) | 0,25° |

Tamaño en el piso o en una pared a la distancia `d` del sensor: círculo de radio `d · tan(R)`, separación entre puntos `d · tan(P)`.

| Distancia | Radio cubierto con R = 6° | Separación con P = 0,25° |
|---|---|---|
| 1,0 m | 10,5 cm | 4,4 mm |
| 1,3 m (el piso a −6° con h = 0,138 m) | 13,7 cm | 5,7 mm |
| 3,0 m | 31,5 cm | 13 mm |

Cantidad aproximada de puntos: `π·R² / P²` = π·36/0,0625 ≈ 1810 en grilla. En continuo depende de la frecuencia del TFMini‑S y de la velocidad de giro.

## 4.2 Pseudocódigo para el firmware (propuesta)

```c
// loop() sin delay(): atiende la UART0 y avanza el barrido sin bloquear
if (barrido.fase == MIDIENDO) {
  if (barrido.modo == CONTINUO) {
    if (fila_terminada()) { mover_incl_a(siguiente_fila); arrancar_giro(vel, sentido_alterno); }
    if (tfmini_trama_lista()) {                       // ISR de UART2 a 1000 Hz
      int16_t g = angulo_giro_actual();               // contador de pulsos del timer
      guardar(g, incl_actual, dist, intensidad);
      if (envio_vivo && bloque_lleno()) enviar_bloque_DMA();
    }
  } else {                                           // GRILLA
    if (!motores_moviendo()) { esperar_trama(); guardar(...); mover_ambos_a(siguiente_punto); }
  }
}
```

Los pulsos de los dos motores se generan con timers (o el periférico RMT/MCPWM del ESP32), no con `delayMicroseconds()`, para poder medir mientras se mueven.

# 5. Detección de bordes y pozos

Implementado en `Python/giar_percepcion_v1.0.py` y usado por `giar_lidar_client_v1.6.py bordes`.

## 5.1 Modelo de piso

Si el haz baja con inclinación `t < 0` desde la altura `h`, el piso plano debería aparecer a:

```
d_piso(t) = h / sin(−t) − 0,0105 m
```

Cada muestra se clasifica por la altura `z` del punto medido (umbral ±3 cm):

| Clase | Condición | Significado |
|---|---|---|
| Piso | \|z\| ≤ 0,03 m | Transitable |
| Obstáculo | 0,03 < z ≤ 0,5 m | Algo que el robot puede chocar |
| Alto | z > 0,5 m | Pared o mueble alto |
| **Pozo** | z < −0,03 m, **o** distancia mayor que `d_piso + max(0,15 m; 6 %)` con inclinación ≤ −4° | El haz pasó el nivel del piso, o llegó más lejos que el piso esperado: el piso falta |
| **Sin retorno donde se esperaba piso** | `FF FF` con `d_piso` < 4 m e inclinación ≤ −4° | Posible pozo profundo, escalera o material negro |

Con incidencia rasante (menos de ~4°) el TFMini‑S pierde el retorno del piso aunque el piso esté, así que esas muestras no se cuentan como pozo.

## 5.2 Saltos de distancia

En cada fila (misma inclinación) se comparan muestras vecinas. Hay **borde** si la distancia cambia más que `max(0,15 m; 6 % de d)` o si el retorno aparece o desaparece. El umbral está por encima del ruido del TFMini‑S (σ = 3 cm hasta 6 m, ver SIM‑002).

## 5.3 Zona de sombra

El LIDAR casi nunca ve el fondo de un pozo: el haz pasa el borde cercano y pega en la pared lejana. Por eso, para cada muestra "pozo", se marca también el tramo del haz entre el cruce con z = 0 (`d_piso`) y el punto medido. Así la región de riesgo empieza en el **borde cercano**, que es lo que importa para frenar. En el mapa esas celdas se marcan como pozo de profundidad desconocida (al menos 5 cm).

## 5.4 Regiones y conos finos

La segunda condición de "pozo" es la que detecta un pozo visto con poca inclinación: a −6° el haz cruza z = 0 a 1,31 m y pega en la pared lejana del pozo a 1,51 m, sólo 2 cm por debajo del piso, pero 20 cm más lejos que el piso esperado.

Los puntos de riesgo se agrupan en celdas de 10 cm con vecindad de 8 (componentes conexas). Para cada región se calcula el cono que la cubre con 10 cm de margen (radio entre 1,5° y 8°) y se lo barre con paso fino (0,3° por defecto) en modo continuo y en vivo.

## 5.5 Resultado medido

Escena grande con el pozo de 0,6 × 0,6 × 0,25 m centrado en (0; 1,2) m, LIDAR en el origen a 1000 Hz:

| Paso | Muestras | Tiempo | Resultado |
|---|---|---|---|
| 1. Barrido grueso continuo ±60°, −15° a −3° cada 1,5° | 11 999 | 12,9 s | — |
| 2. Análisis | — | 63 ms | 1 región "pozo" a 1,32 m |
| 3. Cono fino: centro +0,09°/−5,98°, radio 8°, paso 0,3° | 7 304 | 8,3 s | — |
| 4. Mapa 2.5D (celda 5 cm) | 19 305 | < 0,5 s | Pozo de x −0,31 a +0,31 m e y **0,91** a 1,60 m (real: ±0,30 m, 0,90 a 1,50 m). Pared a 5,0 m como obstáculo |
| **Total** | | **21,4 s** | |

El borde cercano, que es el que importa para frenar, sale con 1 cm de error. El borde lejano sale 0,10 m más allá porque la zona de sombra (§5.3) llega hasta donde el haz pegó en la pared del pozo.

**Cortina frontal (§6.2), medida:** una pasada continua a −6° de −30° a +30° a 170 °/s y 1000 Hz dejó 353 muestras en 0,69 s (incluido el movimiento al inicio). El análisis marcó el pozo de x −0,31 a +0,30 m.

![Cortina frontal: una sola pasada a −6° detecta el pozo](Figuras/cortina_frontal_pozo_v1.0.png)

![Detección del pozo: mapa de alturas, clases y transitabilidad difusa](Figuras/deteccion_pozo_mapa_v1.0.png)

# 6. Propuestas alternativas

## 6.1 Cono fino (pedido)

Ya implementado (CMD 07, unidades en §4.1). El cono es un cono angular real: se mide el ángulo entre cada haz y la dirección central, no un rectángulo en giro/inclinación. Cerca de los polos de inclinación ensancha el giro automáticamente.

## 6.2 Cortina frontal de seguridad (recomendada para pozos)

Para un robot en marcha conviene una **línea** delante del robot más que un cono: una sola fila de inclinación fija (por ejemplo −6°, el piso a 1,3 m) barrida en ida y vuelta ±30°. Con el modo continuo: `RANGO_INCL` con INI = FIN y `RANGO_GIRO` −30..+30. A 172 °/s cada pasada dura 0,35 s y deja ~350 muestras (medido: 353 muestras en 0,69 s incluyendo el movimiento al inicio). Un pozo aparece como un tramo con `z < 0` o sin retorno, y una caída de distancia en la misma fila. Es la forma más rápida de detectar un pozo con este hardware. El barrido completo se usa sólo para mapear cada tanto.

## 6.3 Seguimiento del rumbo

La cortina se centra en el rumbo del robot (giro = dirección de avance) y su inclinación se ajusta con la velocidad: más rápido, más lejos (`L = v·T + d_frenado`).

## 6.4 Barrido adaptativo

Después del barrido grueso, sólo se refinan las regiones con borde (§5.4). Es lo que hace `bordes`. Ahorra tiempo frente a un barrido fino completo: un barrido de ±60° de −15° a −3° con filas cada 0,3° llevaría ~55 s; grueso + cono llevan 21 s.

# 7. Nube para IA y navegación

## 7.1 Cadena de procesamiento

| Etapa | Implementado en v1.0 | Próximo paso |
|---|---|---|
| 1. Limpieza | Descarta `FF FF` e intensidad 0 (pero los usa para "sin retorno") | Filtro de valores aislados (vecinos a menos de 5 cm) |
| 2. Piso | Modelo de piso plano a la altura conocida | Ajuste de plano por RANSAC (robot inclinado, rampas) |
| 3. Mapa 2.5D | Grilla de 5 cm: altura mínima, máxima y cantidad de puntos por celda; clases libre, obstáculo, pozo, desconocido | Fusión de varios barridos con la odometría del robot |
| 4. Transitabilidad | **Lógica difusa** (Sugeno de orden 0), §7.2. Un pozo bloquea siempre | Ajustar las funciones de pertenencia con datos reales |
| 5. Aprendizaje | Exporta CSV, JSON y PNG | Red neuronal (§7.3) |
| 6. Escena | Cajas equivalentes en CoppeliaSim (§8) | Mallas por reconstrucción de superficie |

## 7.2 Lógica difusa de transitabilidad

Entradas por celda: **escalón** (máxima diferencia de altura con las 8 vecinas), **rugosidad** (altura máxima menos mínima en la celda) y **confianza** (cantidad de mediciones).

| Regla | Salida |
|---|---|
| Si escalón BAJO y rugosidad BAJA | Transitable (1,0) |
| Si escalón MEDIO o rugosidad MEDIA | Precaución (0,5) |
| Si escalón ALTO o rugosidad ALTA | Bloqueado (0,0) |
| Si hay pozo (regla de seguridad, con prioridad) | Bloqueado (0,0) |

Funciones trapezoidales con el escalón máximo de 3 cm y la rugosidad máxima de 2 cm (ajustables). La salida se acerca a 0,5 cuando hay pocas mediciones (confianza baja). El resultado es un mapa de 0 a 1 que un planificador (A*, campos de potencial) usa directamente como costo.

## 7.3 Red neuronal (propuesta)

| Opción | Entrada | Ventaja | Datos para entrenar |
|---|---|---|---|
| CNN 2D sobre el mapa 2.5D | Imagen de 3 canales (altura, rugosidad, confianza) | Liviana, corre en una PC o un Raspberry Pi | Generados en CoppeliaSim: escenas al azar con pozos, escalones y objetos, con la etiqueta exacta |
| PointNet / PointNet++ | Nube directa (x, y, z, intensidad) | No pierde detalle por la grilla | Igual |
| Clasificador por muestra (MLP) | (giro, inclinación, d, intensidad, d_piso, vecinos) | Muy rápido, se puede llevar al ESP32 | Igual |

La ventaja del simulador es que la **etiqueta es gratis**: CoppeliaSim sabe qué objeto tocó cada rayo. Se propone agregar al script Lua un campo con el nombre del objeto detectado para generar datos de entrenamiento.

# 8. Reconstrucción de la escena

`CoppeliaSim/scripts/reconstruir_escena_v1.0.py` lee el JSON del mapa (`cajas_escena`) y crea en CoppeliaSim, al costado de la escena original (x + 12 m), un piso, cajas azules para los obstáculos y cajas rojas semitransparentes para los pozos. Los objetos no son detectables por el rayo, así que no alteran mediciones nuevas. Permite comparar lo que "ve" el LIDAR con el ambiente real, y es el punto de partida para que una IA dibuje el entorno del robot.

```
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 barrido --modo continuo --giro -30 30 1 --incl -6 -6 1 --vel 170 --muestras 1000
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 bordes --png bordes.png
python CoppeliaSim/scripts/reconstruir_escena_v1.0.py bordes_giar_lidar_mapa.json
```

# 9. Pulsador, traba y LED según Rhino

Medidas tomadas de las vistas de Rhino del 11/12/2026 (escala ~6,55 px/mm). Cierra el pendiente P‑10 de SIM‑005. **Corrección del 12/12/2026 (constructor v1.8):** el frente del LIDAR es el extremo redondeado. Los LED van en su centro, donde el CAD tiene dos agujeros grises, y el láser en 0/0 apunta hacia ellos, paralelo al piso.

Coordenadas del CAD de Rhino en mm (frente = −X del CAD = +Y del marco del LIDAR y de la escena):

| Elemento | Ubicación (CAD, mm) | Modelo v1.8 |
|---|---|---|
| Pulsador rojo con aro blanco | Cara plana +X, y = +25, z = 40 | `Pulsador_Capuchon` Ø7,5 y `Pulsador_Aro` Ø10 |
| Traba PUSH‑OPEN | y = −1,5, z = 27, 15 × 15 mm | `Traba_Push_Open` |
| Ficha de alimentación 14‑20 V | y = +23,4, z = 8,4, Ø10,7 | `Ficha_Alimentacion_14_20V` |
| Orificio | y = −27, z = 10, Ø3 | `Orificio_3mm` |
| LED **naranja** de 5 mm | Centro del extremo redondeado: (−45; 0; 48) | `LED_Naranja` |
| LED **rojo** de 5 mm | Centro del extremo redondeado: (−45; 0; 13) | `LED_Rojo` |
| Láser en 0/0 | Hacia los LED, paralelo al piso. La torreta se monta girada +90° respecto del CAD y el modelo se coloca con `--yaw -90`, así el frente mira a +Y de la escena | `Junta_Giro` |

La cara plana con el pulsador queda **atrás**. En v1.7 los LED estaban a un costado (verdes); en v1.8 están al frente.

# 10. Sensores Hall e inicialización

Cada motor tiene un Hall (A3144, `00` = imán detectado, `01` = libre, ventana ±2°). Sus posiciones salen del CAD:

- **Giro:** el Hall va en la torreta y el imán está fijo en la base, hacia atrás. Se activa con el giro en **−90°**.
- **Inclinación:** el imán va en el cabezal y el Hall en el soporte. Se activa con la inclinación en **+20°**.

La rutina de **inicialización** corre en el ESP32. Busca el Hall girando en un sentido y después vuelve un **offset** de pulsos guardado en memoria, para dejar el láser hacia los LED y horizontal. Tramas nuevas (SIM‑003 v1.3 §4.3):

| Trama | Uso |
|---|---|
| `59 59 07 02 07 M CHK` | Leer el offset (M = 00 giro, 01 inclinación, FF los dos) |
| `59 59 0C 02 08 M DIR O0 O1 O2 O3 CHK` | Escribir el offset y el sentido de búsqueda |
| `59 59 07 02 09 00 C4` / `… 01 C5` / `… FF C3` | Inicializar el giro, la inclinación o los dos (general) |

**Medido en el banco** con el LIDAR arrancado en giro 135° e inclinación 30°: la inicialización general deja los dos ejes en 0° ± 0,02°. La inclinación arrancó por encima del Hall: subió hasta el tope, bajó pasando el imán y lo encontró subiendo.

```
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 hall --motor giro
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 home                      (general)
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 home --motor incl
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 offset                    (lee los dos)
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 offset --motor giro --pulsos 4889 --dir-busqueda 1
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 offset --motor incl --calibrar
```

Para ensayarla en CoppeliaSim: en `CFG` del script poner `ARRANQUE_GIRO_DEG = 135` y `ARRANQUE_INCL_DEG = 30`, o usar el botón **"Inicializar (Hall + offset)"** del panel. Con `HOME_AL_ARRANCAR = true` se inicializa sola al dar Play.

![LED al frente, posición de los Hall y rutina de inicialización](Figuras/inicializacion_hall_leds_v1.0.png)

# 11. Archivos

| Archivo | Versión | Contenido |
|---|---|---|
| `CoppeliaSim/scripts/esp32_virtual_v1.6.lua` | 1.6 | ESP32 virtual con extensiones v2.0 (barrido) y v3.0 (inicialización) |
| `CoppeliaSim/scripts/build_giar_lidar_model_v1.8.py` | 1.8 | LED al frente, láser hacia los LED, pulsador atrás, pozo en la escena |
| `CoppeliaSim/scripts/reconstruir_escena_v1.0.py` | 1.0 | Escena reconstruida desde el mapa |
| `Python/giar_lidar_client_v1.6.py` | 1.6 | Subcomandos `barrido`, `cono`, `bordes`, `mapa`, `home`, `offset` |
| `Python/giar_percepcion_v1.0.py` | 1.0 | Bordes, pozos, mapa 2.5D, lógica difusa, cajas |
| `Python/tests/mock_coppelia_esp32_v1.5.py` | 1.5 | Banco de pruebas con el pozo y `--arranque GIRO INCL` |
| `Python/tests/verificar_protocolo_v1.1.py` | 1.1 | Verificación de SIM‑003 (53 pruebas) |

# 12. Pendientes

| Código | Pendiente | Responsable |
|---|---|---|
| P‑13 | Probar el barrido embebido en CoppeliaSim EDU (el banco de pruebas imita la API) | Pablo |
| P‑14 | Implementar la extensión v2.0 en el firmware (timers para los pulsos, ISR de UART2, buffer) | Equipo de firmware |
| P‑15 | Definir la altura de montaje del LIDAR sobre el robot (cambia `--altura` y el alcance del piso) | Pablo |
| P‑16 | Confirmar el sentido de DIR 00 de la inclinación (sigue P‑02) | Pablo |
| P‑18 | Confirmar en el equipo real los offsets de inicialización (por defecto 4889 y 1890 pulsos con 16 µP) | Pablo |
| P‑17 | Agregar la etiqueta del objeto detectado en el Lua para generar datos de entrenamiento | Simulación |
