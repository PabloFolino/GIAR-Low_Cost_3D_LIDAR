# GIAR Low Cost 3D LiDAR — Manual del LIDAR virtual en CoppeliaSim

**Código:** GIAR-LIDAR-SIM-002  
**Versión:** 1.7  
**Fecha:** 12/12/2026  
**Estado:** Implementado y probado en CoppeliaSim EDU: el modelo se construye, el servidor TCP responde y el cliente genera la nube 3D.  
**Alcance:** Estructura de `Simulation/`, construcción del modelo y de las escenas, ESP32 virtual, cliente Python, configuración y validación.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 10/12/2026 | Primera versión: modelo con dimensiones reales, ESP32 virtual por TCP, cliente Python con nube 3D y banco de pruebas. | Emitido para revisión |
| 1.7 | 12/12/2026 | Panel de control v1.1 (unidades y estilos del gráfico, SIM‑007 v1.1). | Emitido para revisión |
| 1.6 | 12/12/2026 | Panel de control `giar_lidar_panel_v1.1.py` (§5.3 y SIM‑007). | Emitido para revisión |
| 1.5 | 12/12/2026 | LED naranja y rojo al frente y láser en 0/0 hacia los LED (constructor v1.8); Hall en su posición del CAD e inicialización con offsets (ESP32 virtual v1.6, tramas 02/07‑09); cliente v1.6 (`home`, `offset`, `--giro INI FIN [PASO]`, ejemplos); verificación v1.1 (53 pruebas). Detalle en SIM‑006 v1.1 §9‑10. | Emitido para revisión |
| 1.4 | 12/12/2026 | Pulsador, traba, ficha de 14‑20 V y LED verdes según Rhino; pozo en el piso de la escena grande (constructor v1.7); TFMini‑S a 100 Hz por defecto y 1 a 1200 Hz (ESP32 virtual v1.5); barrido embebido, cono, detección de bordes y pozos, mapa 2.5D (cliente v1.5, `giar_percepcion_v1.0.py`); verificación del protocolo; reconstrucción de la escena. Detalle en SIM‑006. | Emitido para revisión |
| 1.3 | 11/12/2026 | Correa GT2 animada, pulsador y LED, colores del CAD, escena de 10 × 10 m por defecto con MiniPI de forma real, panel de motores y nube en vivo (constructor v1.6, ESP32 virtual v1.4, cliente v1.4, banco v1.3). Detalle en SIM‑005. | Emitido para revisión |
| 1.2 | 11/12/2026 | Modelo de tiempos realista (ESP32 virtual v1.3, perfiles), escena grande con robot MiniPI (constructor v1.4, `minipi_recorrido_v1.1.lua`), cliente v1.3 (velocidad de adquisición, encadenado, `--repetir`), banco de pruebas v1.2. Detalle en SIM‑004. | Emitido para revisión |
| 1.1 | 10/12/2026 | Primera ejecución exitosa en CoppeliaSim EDU (modelo, servidor TCP y nube de 1722 puntos). Nuevas versiones: constructor v1.3 (diagnóstico de conexión, `sim.createShape`), ESP32 virtual v1.2 (sentido de giro confirmado, inclinación de −15° a +75°) y cliente v1.1. | Emitido para revisión |

# 1. Qué es

El LIDAR virtual es un **gemelo digital** del GIAR Low Cost 3D LiDAR para CoppeliaSim EDU:

- **Modelo físico:** las mallas reales del repositorio (ensamble V3.0 y base Rhino), con dos juntas de revolución que respetan las transmisiones del equipo. El giro lo hace el NEMA17 con correa GT2 20T/125T (relación 6,25). La inclinación la hace el micromotor de 18° por paso con reductor 118,067:1.
- **ESP32 virtual:** un script Lua interno del modelo que reproduce el firmware `main.cpp`. Escucha en una **dirección IP y un puerto TCP** y habla exactamente el mismo protocolo que el equipo real por USB.
- **Cliente Python externo:** envía comandos, escanea y muestra la nube de puntos 3D. El mismo programa funciona con el LIDAR real por puerto serie.

```
 ┌──────────────── PC ────────────────┐        ┌──────────── CoppeliaSim EDU ─────────────┐
 │ giar_lidar_client_v1.6.py          │  TCP   │ GIAR_LIDAR_Virtual                      │
 │  · comandos 59 59 …                ├───────►│  └ script esp32_virtual_v1.6.lua        │
 │  · escaneo giro × inclinación      │ :5005  │      · FIFO de comandos (firmware)      │
 │  · nube 3D (.ply / .csv)           │◄───────┤      · Junta_Giro / Junta_Inclinacion   │
 └────────────────────────────────────┘        │      · TFMini_S_Rayo (0,1..12 m)        │
            │ USB 115200 (mismo protocolo)     └──────────────────────────────────────────┘
            ▼
      LIDAR real (ESP32)
```

# 2. Contenido de `Simulation/`

| Ruta | Contenido |
|---|---|
| `CoppeliaSim/meshes/` | 30 mallas STL simplificadas, ya ubicadas en el marco del modelo (mm), y `meshes_manifest_v1.0.csv` |
| `CoppeliaSim/scripts/esp32_virtual_v1.6.lua` | ESP32 virtual: script interno del modelo, con modelo de tiempos |
| `CoppeliaSim/scripts/minipi_recorrido_v1.1.lua` | Robot MiniPI: recorrido preestablecido (escena grande) |
| `CoppeliaSim/scripts/build_giar_lidar_model_v1.8.py` | Constructor del modelo, de la escena de prueba y de la escena grande (ZeroMQ Remote API) |
| `CoppeliaSim/models/`, `CoppeliaSim/scenes/` | Destino del `.ttm` y del `.ttt` que genera el constructor |
| `Python/giar_lidar_client_v1.6.py` | Cliente externo: comandos, escaneo y visualización 3D |
| `CoppeliaSim/scripts/reconstruir_escena_v1.0.py` | Crea en CoppeliaSim la escena equivalente a un mapa 2.5D (SIM‑006 §8) |
| `Python/giar_lidar_panel_v1.1.py` | Panel de control en el navegador: botones para todas las funciones y nube 3D de cada barrido (SIM‑007) |
| `Python/giar_percepcion_v1.0.py` | Bordes, pozos, mapa 2.5D, transitabilidad difusa y cajas de escena |
| `Python/tests/mock_coppelia_esp32_v1.5.py` | Banco de pruebas: ejecuta el mismo script Lua sin CoppeliaSim (escena grande con pozo) |
| `Python/tests/verificar_protocolo_v1.1.py` | Verificación automática del protocolo SIM‑003 (53 pruebas) |
| `Python/requirements_v1.1.txt` | Dependencias de Python |
| `tools/build_meshes_v1.0.py` | Regenera las mallas desde los STL y el STEP del repositorio |
| `tools/md2html_v1.0.py` | Convierte la documentación `.md` a `.html` con el estilo GIAR |
| `Docs/` | SIM‑001 Análisis, SIM‑002 Manual, SIM‑003 Protocolo, SIM‑004 Velocidad de adquisición, SIM‑005 Correa, escena grande y panel, SIM‑006 Barrido embebido, pozos e IA, SIM‑007 Panel de control, bitácora y hoja de estilo |

# 3. Instalación

1. Instalar **CoppeliaSim EDU** 4.6 o posterior. La ZeroMQ Remote API viene activada (puerto 23000).
2. Python 3.9 o posterior:

```
cd Simulation/Python
pip install -r requirements_v1.1.txt
```

`requirements_v1.1.txt` incluye `coppeliasim-zmqremoteapi-client`, `numpy`, `matplotlib`, `pyserial` y `lupa`. `open3d` es opcional y da un visor 3D más fluido.

# 4. Construir el modelo (una sola vez)

1. Abrir CoppeliaSim EDU con una escena vacía.
2. Ejecutar:

```
cd Simulation/CoppeliaSim/scripts
python build_giar_lidar_model_v1.8.py                    (LIDAR + escena de 10 x 10 m con el MiniPI, por defecto)
python build_giar_lidar_model_v1.8.py --escena-prueba    (habitación chica de 5 x 4 m)
python build_giar_lidar_model_v1.8.py --sin-escena       (sólo el LIDAR)
```

3. El constructor:
   - importa las mallas;
   - crea `Junta_Giro` (eje Z, en el centro) y `Junta_Inclinacion` (eje X, a 138 mm);
   - crea el sensor `TFMini_S_Rayo` en la cara del TFMini‑S;
   - agrega el script `ESP32_Virtual`;
   - fija el paso de simulación en 5 ms y el modo tiempo real (necesarios para tiempos realistas, ver SIM‑004);
   - crea la correa GT2 animada (SIM‑005), el pulsador, la traba PUSH‑OPEN y la ficha de 14‑20 V atrás, y los LED naranja y rojo al frente (SIM‑006 §9);
   - monta la torreta para que en 0/0 el láser apunte hacia los LED, paralelo al piso, y coloca el modelo con el frente hacia +Y de la escena (`--yaw -90` por defecto);
   - guarda `CoppeliaSim/models/GIAR_LIDAR_Virtual_v1.4.ttm` y la escena elegida:
     - `--escena-prueba`: `GIAR_LIDAR_Escena_Prueba_v1.3.ttt`, habitación de 5 × 4 × 2,4 m con dos cajas;
     - por defecto: `GIAR_LIDAR_Escena_Grande_v1.3.ttt`, 10 × 10 m con paredes de 1,8 m sin techo, LIDAR en el centro, columnas, mesa, silla, pino, pelota, cubo, un MiniPI que recorre un rectángulo a 0,05 m/s (SIM‑005) y un **pozo** de 0,6 × 0,6 × 0,25 m centrado en (0; 1,2) m, delante del LIDAR (SIM‑006).

Opciones: `--x`, `--y` y `--yaw` ubican el modelo. `--dt` cambia el paso de simulación. `--escala-minipi` agranda el robot. `--no-guardar` construye sin guardar.

Las piezas del LIDAR se crean **no detectables**, para que el rayo no se mida a sí mismo dentro del tubo. Los objetos del entorno deben quedar **detectables**, que es el valor por defecto de las formas nuevas en CoppeliaSim.

Después se puede arrastrar el `.ttm` a cualquier escena.

# 5. Usar el LIDAR virtual

1. Abrir la escena y presionar **Play**. En la consola aparece:
   `[ESP32 virtual] Servidor TCP escuchando en *:5005 (modo firmware, extensiones true, perfil firmware_optimizado, tiempos realista)`
   Cada 10 s informa la velocidad de adquisición (mediciones/s). Además aparece el panel **"GIAR LIDAR virtual - motores"** con flechas para mover los dos motores y medir (SIM‑005, sección 5).
2. Desde otra terminal:

```
cd Simulation/Python
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 medir
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 mover --motor giro --grados 90
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 mover --motor incl --pulsos 3778 --dir 1
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 estado --motor giro
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 hall --motor incl
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 -v raw 59 59 06 01 01 BA
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 escanear --giro -180 178 2 --incl -30 45 3 --vivo
python giar_lidar_client_v1.6.py ver nube_giar_lidar.ply
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 consola
```

- `escanear` dibuja la nube 3D **en vivo** mientras mide (`--sin-vivo` para verla sólo al final) y recorre la grilla en serpentina. Guarda `.ply` (se abre con CloudCompare o MeshLab) y `.csv` (x, y, z, giro, inclinación, distancia, intensidad, tiempo `t_s`), y muestra la nube en 3D. `--vivo` la actualiza fila por fila.
- Al terminar informa la **velocidad de adquisición** (med/s y ms por punto). `--repetir N` repite el barrido (`salida_001.ply`, …). `--sin-encadenar` espera el fin de cada movimiento antes de medir.
- Escena grande, sector del robot MiniPI: `escanear --giro -80 -25 0.5 --incl -4 0 0.5 --repetir 5 --salida minipi.ply`.
- Dentro de CoppeliaSim, cada punto medido se dibuja en rojo (`CFG.SHOW_POINTS`).
- Desde otra PC se usa la IP de la máquina con CoppeliaSim (`--tcp 192.168.x.y:5005`), con `CFG.HOST = '*'` y el puerto habilitado en el firewall.

## 5.1 Barrido embebido, cono, bordes y mapa (cliente v1.5)

El ESP32 virtual v1.5 hace el barrido solo (extensión v2.0, SIM‑003 §7) y lo entrega por bloques o en vivo:

```
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 barrido --modo continuo --giro -90 90 1 --incl -15 15 3 --muestras 1000
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 barrido --modo grilla --envio buffer --fmt 0 --giro -30 30 2 --incl -10 0 5
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 cono --centro 0 -7 --radio 5 --paso 0.25
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 barrido --modo continuo --giro -30 30 1 --incl -6 -6 1 --vel 170 --muestras 1000
python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 bordes --png bordes.png
python giar_lidar_client_v1.6.py mapa bordes_giar_lidar.csv --png mapa.png
python ../CoppeliaSim/scripts/reconstruir_escena_v1.0.py bordes_giar_lidar_mapa.json
```

| Subcomando | Qué hace |
|---|---|
| `barrido` | Grilla (para y mide) o continuo (mide al vuelo a la frecuencia del TFMini‑S). `--envio vivo` dibuja a medida que llegan los bloques; `--envio buffer` los pide al final. `--fmt 0/1/2` elige el formato. El CSV guarda **todas** las muestras, también las sin blanco (65535) |
| `cono` | Barrido fino dentro de un cono (centro giro/inclinación, radio y paso). `--grilla` para medir parado en cada punto |
| `bordes` | Barrido grueso continuo hacia el piso, detección de bordes y pozos, cono fino sobre cada región de riesgo, mapa 2.5D, transitabilidad y JSON con regiones y cajas de escena |
| `mapa` | Procesa una nube guardada (CSV) |
| `config --muestras N` | 1 a 1200 Hz (más de 1000 con aviso). 0 o más de 1200 se rechazan |
| `hall --motor giro/incl` | Lee el Hall: 00 imán detectado, 01 libre (giro activo en −90°, inclinación en +20°) |
| `home [--motor giro/incl]` | Inicialización en el ESP32: busca el Hall y vuelve el offset. Sin `--motor`, general |
| `offset` | Lee los offsets. `--motor M --pulsos N --dir-busqueda D` los escribe; `--calibrar` toma la posición actual como frente |

`--giro` y `--incl` de `barrido` y `bordes` aceptan `INI FIN` o `INI FIN PASO` en grados. En `cono`, `--radio` y `--paso` son **ángulos en grados** (SIM‑006 §4.1). Todos los ejemplos están en `python giar_lidar_client_v1.6.py --help`.

Verificación del protocolo completo (lanza el banco de pruebas solo): `python tests/verificar_protocolo_v1.1.py`.

## 5.2 Mismo cliente con el LIDAR real

```
python giar_lidar_client_v1.6.py --serial COM5 --sin-extensiones --texto medir
```

`--sin-extensiones` es necesario mientras el firmware no tenga las tramas v1.0: el cliente espera el tiempo del movimiento más los 2 s del ciclo principal. `--texto` muestra los mensajes de depuración del ESP32.

## 5.3 Panel de control

```
python giar_lidar_panel_v1.1.py
```

Abre en el navegador una pantalla de control con la conexión (TCP al simulador o al LIDAR por WiFi, o USB), el TFMini‑S, los dos motores (mover, timeStep, micropasos, corriente, Hall), los offsets y la inicialización, los cinco tipos de barrido con la nube 3D dentro del panel, el catálogo de tramas y el registro TX/RX. Manual completo en SIM‑007.

# 6. Configuración del ESP32 virtual (`CFG` en `esp32_virtual_v1.6.lua`)

| Parámetro | Por defecto | Efecto |
|---|---|---|
| `HOST`, `PORT` | `'*'`, `5005` | Dirección y puerto TCP |
| `DECODE_MODE` | `'firmware'` | `HH*255+LL` como `main.cpp`; `'estandar'` usa `HH*256+LL` |
| `LIDAR_FRAME_COMPAT` | `false` | `true` envía la respuesta de medición como el firmware actual (11 bytes, sin CHK) |
| `EXTENSIONS` | `true` | Tramas de estado, fin de movimiento y Hall. `false` = firmware puro |
| `DEBUG_TEXT` | `false` | Imita los mensajes de texto del firmware y el `NNNN-Hola...` cada 2 s |
| `PERFIL` | `'firmware_optimizado'` | Tiempos del equipo: `'firmware_actual'` (1 comando cada 2 s, como `main.cpp` hoy), `'firmware_optimizado'` (sin `delay`: UART, TFMini‑S y motores) o `'ideal'` (instantáneo). Ver SIM‑004 |
| `EMULATE_LOOP_DELAY`, `TIMING` | `nil` | Los decide `PERFIL`; se pueden forzar como en v1.2 |
| `UART_BPS`, `TFMINI_RATE_MAX`, `FW_FRAME_TIMEOUT_US` | 115200, 1000, 1200 | Enlace serie, frecuencia máxima del TFMini‑S y timeout de búsqueda de trama del firmware |
| `STALL_MODEL`, `*_MAX_FULLSTEP_HZ` | `true`, 600, 600 | Pérdida de pasos si se supera la frecuencia de arranque del motor |
| `UI_PANEL`, `UI_PASO_IDX` | `true`, 3 | Panel de motores (simUI) y paso inicial (5°) |
| `BELT_ANIM` | `true` | Animación de la correa GT2 |
| `NOISE` | `true` | Ruido gaussiano: σ = 3 cm hasta 6 m y 0,5 % de la distancia más allá |
| `SHOW_POINTS`, `MAX_POINTS`, `POINT_SIZE` | `true`, 200000, 3 | Dibujo de los puntos en la escena |
| `HALL_WINDOW_DEG`, `HALL_*_ZERO_DEG` | 2,0; 0; 0 | Ventana y posición de los imanes |
| `TFMINI_RATE_DEFAULT`, `TFMINI_RATE_LIMIT` | 100, 1200 | Frecuencia al encender y después del reinicio; máximo aceptado por 01/03 |
| `FW_BOOT_RATE_HZ` | `nil` | Frecuencia que fuerza `setup()`. `nil`: la decide `PERFIL` (1003 Hz en `'firmware_actual'`, como `main.cpp`) |
| `HALL_PAN_ZERO_DEG`, `HALL_TILT_ZERO_DEG` | −90, +20 | Ángulos en que cada Hall ve su imán (del CAD) |
| `HOME_GIRO_DIR`, `HOME_INCL_DIR` | 1, 1 | Sentido de búsqueda del Hall (DIR del protocolo) |
| `HOME_GIRO_OFFSET`, `HOME_INCL_OFFSET` | `nil` | Offset en pulsos (16 µP). `nil` = 4889 y 1890, calculados del CAD. Lo que se escribe con 02/08 se guarda entre simulaciones |
| `HOME_AL_ARRANCAR` | `false` | Inicializa los dos motores al dar Play |
| `ARRANQUE_GIRO_DEG`, `ARRANQUE_INCL_DEG` | 0, 0 | Posición física al dar Play, para ensayar la inicialización (p. ej. 135 y 30) |
| `SCAN_BUFFER_BYTES`, `SCAN_STREAM_WARN_S` | 262144, 1,0 | Buffer del barrido embebido y aviso si el envío en vivo se atrasa |
| `PAN_SIGN_HORARIO`, `TILT_SIGN_HORARIO` | +1, −1 | Sentido físico de DIR = 0. En el giro, DIR = 0 mueve el haz hacia el lado opuesto al NEMA17 (confirmado) |
| `TILT_MIN_DEG`, `TILT_MAX_DEG` | −15, +75 | Recorrido actual del micromotor (~90°). Ajustar al cambiar el motor; `nil` = sin límite |

Para cambiarlos: doble clic en el script `ESP32_Virtual` del modelo, editar la tabla `CFG` y volver a dar Play.

# 7. Modelo del sensor TFMini‑S

| Aspecto | Implementación |
|---|---|
| Geometría | Rayo único desde la cara del sensor (y = 10,5 mm del eje de inclinación), dirección +Y local |
| Alcance | 0,1 a 12 m. Fuera de rango, distancia `0xFFFF` e intensidad 0 |
| Intensidad | `30000·cos(θi)/d² + 200·cos(θi)`, con un máximo de 65000. Si es menor que 100, la medición es inválida (como el sensor real) |
| Temperatura | `(TEMP_C + 256) × 8`, en formato crudo |
| Momento de la medición | En la próxima trama del TFMini‑S después del comando 01/01 (según su frecuencia), con la posición de las juntas en ese instante. Si la trama no llega en 1200 µs, responde 0 cm / intensidad 0, como el *timeout* del firmware (H‑17). En los perfiles optimizado e ideal la espera es de 1,2 períodos (corrección propuesta), así que a 100 Hz no hay timeouts |
| Frecuencia | 100 Hz por defecto y después del reinicio (01/02). 01/03 acepta 1 a 1200 Hz |

El FOV real de 2° no se modela: un rayo representa el centro del haz. Se puede cambiar el sensor por uno tipo cono desde las propiedades del objeto si hiciera falta.

# 8. Validación realizada

Se probó con el banco `Python/tests/mock_coppelia_esp32_v1.1.py` (v1.2 desde SIM‑002 v1.2). El banco ejecuta **el mismo script Lua** (Lua 5.4/5.5 mediante `lupa`), con una API de CoppeliaSim imitada que intersecta el rayo contra la misma habitación de la escena de prueba.

| Prueba | Resultado |
|---|---|
| Medición simple (trama corregida) | `59 59 0C 01 01 FE 00 B0 13 C8 08 51` → 254 cm a la pared y = 2,5 m (2,49 m teórico) ✔ |
| Medición en modo compatible + texto de depuración | Trama de 11 bytes, sin checksum, mezclada con texto. El cliente la separa ✔ |
| 3200 pulsos en modo `firmware` (`8C 0C`) | −57,6° de la torreta ✔ |
| Estado de motor, fin de movimiento, Hall en 0° y lejos de 0° | Tramas correctas ✔ |
| Eco de muestras por segundo | `59 59 08 01 03 64 00 22` ✔ |
| Escaneo 180 × 26 (3120 puntos) | 154 s. Pared x = 3 m medida en 2,990 m (σ 3,4 cm); y = 2,5 m en 2,488 m; piso en 0,001 m; techo 2,4 m en 2,390 m ✔ |
| Constructor del modelo | Probado en CoppeliaSim EDU el 10/12/2026: jerarquía completa, servidor TCP en 5005, nube de 1722 puntos ✔ |
| Modelo de tiempos, escena grande y MiniPI (v1.3 / v1.4) | Probado en el banco de pruebas, ver SIM‑004 sección 7 |
| Correa, escena de 10 × 10 m, panel y nube en vivo (v1.6 / v1.4) | Probado en el banco y con API imitada, ver SIM‑005 sección 7. Falta probar en CoppeliaSim |
| Protocolo completo (v1.5) | `verificar_protocolo_v1.1.py`: 41 de 41 pruebas pasan (SIM‑003 §8) |
| Barrido embebido y pozo (v1.5 / v1.7) | Continuo a 1000 Hz: 22 000 muestras en 23,6 s (931 med/s). Pozo detectado con su borde cercano a 1 cm en 21,4 s (`bordes`) o en 0,7 s (cortina). Ver SIM‑006 §5.5 |

![Nube de 3120 puntos de la habitación de prueba obtenida con el cliente y el ESP32 virtual](Figuras/escaneo_banco_prueba_v1.0.png)

Para repetir la prueba sin CoppeliaSim:

```
python Python/tests/mock_coppelia_esp32_v1.5.py [--escena grande] [--perfil firmware_actual]   (terminal 1)
python Python/giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 escanear --giro -180 178 3 --incl -40 60 4
```

# 9. Problemas conocidos y soluciones

| Síntoma | Causa probable / solución |
|---|---|
| `module 'socket' not found` en la consola | La instalación de CoppeliaSim no trae LuaSocket. Verificar `lua/socket.lua` en la carpeta de CoppeliaSim, o instalar LuaSocket para Lua 5.4 |
| `no se pudo abrir el puerto 5005` | Otro proceso (u otra simulación) usa el puerto. Cambiar `CFG.PORT` |
| La medición da siempre `sin blanco` | Los objetos de la escena no son detectables. Activar *Object special properties → Detectable* |
| El constructor falla en `createMeshShape` o `createProximitySensor` | Diferencias de API entre versiones de CoppeliaSim. Informar la versión y el mensaje para ajustar el constructor |
| El escaneo es más lento que lo esperado | Paso de simulación de 50 ms (aviso en la consola). Usar dt = 5 ms y modo tiempo real. Para pruebas rápidas, `PERFIL = 'ideal'` |
| El escaneo tarda horas | `PERFIL = 'firmware_actual'`: es la velocidad real del firmware de hoy (H‑15) |
| `ATENCIÓN: ... pierde pasos` | `timeStep` demasiado chico para los micropasos elegidos (H‑18). Subirlo |
| No aparece el MiniPI en la nube | El haz (138 mm) le pasa por arriba: barrer con inclinación negativa y paso de giro de 0,5° |

# 10. Próximos pasos

1. Probar el constructor v1.7 (pulsador y LED, pozo) y el barrido embebido en CoppeliaSim EDU.
2. Confirmar los pendientes P‑01 a P‑05 de SIM‑001 (posición del NEMA17, sentidos de giro y límites de inclinación).
3. Llevar las extensiones v1.0 y las correcciones H‑01 y H‑02 al firmware real, con aprobación.
