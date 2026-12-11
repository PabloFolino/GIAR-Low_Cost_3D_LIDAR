# GIAR Low Cost 3D LiDAR — Manual del LIDAR virtual en CoppeliaSim

**Código:** GIAR-LIDAR-SIM-002  
**Versión:** 1.1  
**Fecha:** 10/12/2026  
**Estado:** Implementado y probado en CoppeliaSim EDU: el modelo se construye, el servidor TCP responde y el cliente genera la nube 3D.  
**Alcance:** Estructura de `Simulation/`, construcción del modelo, ESP32 virtual, cliente Python, configuración y validación.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 10/12/2026 | Primera versión: modelo con dimensiones reales, ESP32 virtual por TCP, cliente Python con nube 3D y banco de pruebas. | Emitido para revisión |
| 1.1 | 10/12/2026 | Primera ejecución exitosa en CoppeliaSim EDU (modelo, servidor TCP y nube de 1722 puntos). Nuevas versiones: constructor v1.3 (diagnóstico de conexión, `sim.createShape`), ESP32 virtual v1.2 (sentido de giro confirmado, inclinación de −15° a +75°) y cliente v1.1. | Emitido para revisión |

# 1. Qué es

El LIDAR virtual es un **gemelo digital** del GIAR Low Cost 3D LiDAR para CoppeliaSim EDU:

- **Modelo físico:** las mallas reales del repositorio (ensamble V3.0 y base Rhino), con dos juntas de revolución que respetan las transmisiones del equipo. El giro lo hace el NEMA17 con correa GT2 20T/125T (relación 6,25). La inclinación la hace el micromotor de 18° por paso con reductor 118,067:1.
- **ESP32 virtual:** un script Lua interno del modelo que reproduce el firmware `main.cpp`. Escucha en una **dirección IP y un puerto TCP** y habla exactamente el mismo protocolo que el equipo real por USB.
- **Cliente Python externo:** envía comandos, escanea y muestra la nube de puntos 3D. El mismo programa funciona con el LIDAR real por puerto serie.

```
 ┌──────────────── PC ────────────────┐        ┌──────────── CoppeliaSim EDU ─────────────┐
 │ giar_lidar_client_v1.1.py          │  TCP   │ GIAR_LIDAR_Virtual                      │
 │  · comandos 59 59 …                ├───────►│  └ script esp32_virtual_v1.2.lua        │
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
| `CoppeliaSim/scripts/esp32_virtual_v1.2.lua` | ESP32 virtual: script interno del modelo |
| `CoppeliaSim/scripts/build_giar_lidar_model_v1.3.py` | Constructor del modelo y de la escena de prueba (ZeroMQ Remote API) |
| `CoppeliaSim/models/`, `CoppeliaSim/scenes/` | Destino del `.ttm` y del `.ttt` que genera el constructor |
| `Python/giar_lidar_client_v1.1.py` | Cliente externo: comandos, escaneo y visualización 3D |
| `Python/tests/mock_coppelia_esp32_v1.1.py` | Banco de pruebas: ejecuta el mismo script Lua sin CoppeliaSim |
| `Python/requirements_v1.1.txt` | Dependencias de Python |
| `tools/build_meshes_v1.0.py` | Regenera las mallas desde los STL y el STEP del repositorio |
| `tools/md2html_v1.0.py` | Convierte la documentación `.md` a `.html` con el estilo GIAR |
| `Docs/` | SIM‑001 Análisis, SIM‑002 Manual, SIM‑003 Protocolo, bitácora y hoja de estilo |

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
python build_giar_lidar_model_v1.3.py --escena-prueba
```

3. El constructor:
   - importa las mallas;
   - crea `Junta_Giro` (eje Z, en el centro) y `Junta_Inclinacion` (eje X, a 138 mm);
   - crea el sensor `TFMini_S_Rayo` en la cara del TFMini‑S;
   - agrega el script `ESP32_Virtual`;
   - guarda `CoppeliaSim/models/GIAR_LIDAR_Virtual_v1.0.ttm` y, con `--escena-prueba`, la escena `CoppeliaSim/scenes/GIAR_LIDAR_Escena_Prueba_v1.0.ttt`. La escena tiene una habitación de 5 × 4 × 2,4 m con dos cajas.

Opciones: `--x`, `--y` y `--yaw` ubican el modelo. `--no-guardar` construye sin guardar.

Las piezas del LIDAR se crean **no detectables**, para que el rayo no se mida a sí mismo dentro del tubo. Los objetos del entorno deben quedar **detectables**, que es el valor por defecto de las formas nuevas en CoppeliaSim.

Después se puede arrastrar el `.ttm` a cualquier escena.

# 5. Usar el LIDAR virtual

1. Abrir la escena y presionar **Play**. En la consola aparece:
   `[ESP32 virtual] Servidor TCP escuchando en *:5005 (modo firmware, extensiones true)`
2. Desde otra terminal:

```
cd Simulation/Python
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 medir
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 mover --motor giro --grados 90
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 mover --motor incl --pulsos 3778 --dir 1
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 estado --motor giro
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 hall --motor incl
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 -v raw 59 59 06 01 01 BA
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 escanear --giro -180 178 2 --incl -30 45 3 --vivo
python giar_lidar_client_v1.1.py ver nube_giar_lidar.ply
python giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 consola
```

- `escanear` recorre la grilla en serpentina. Guarda `.ply` (se abre con CloudCompare o MeshLab) y `.csv` (x, y, z, giro, inclinación, distancia, intensidad), y muestra la nube en 3D. `--vivo` la actualiza fila por fila.
- Dentro de CoppeliaSim, cada punto medido se dibuja en rojo (`CFG.SHOW_POINTS`).
- Desde otra PC se usa la IP de la máquina con CoppeliaSim (`--tcp 192.168.x.y:5005`), con `CFG.HOST = '*'` y el puerto habilitado en el firewall.

## 5.1 Mismo cliente con el LIDAR real

```
python giar_lidar_client_v1.1.py --serial COM5 --sin-extensiones --texto medir
```

`--sin-extensiones` es necesario mientras el firmware no tenga las tramas v1.0: el cliente espera el tiempo del movimiento más los 2 s del ciclo principal. `--texto` muestra los mensajes de depuración del ESP32.

# 6. Configuración del ESP32 virtual (`CFG` en `esp32_virtual_v1.2.lua`)

| Parámetro | Por defecto | Efecto |
|---|---|---|
| `HOST`, `PORT` | `'*'`, `5005` | Dirección y puerto TCP |
| `DECODE_MODE` | `'firmware'` | `HH*255+LL` como `main.cpp`; `'estandar'` usa `HH*256+LL` |
| `LIDAR_FRAME_COMPAT` | `false` | `true` envía la respuesta de medición como el firmware actual (11 bytes, sin CHK) |
| `EXTENSIONS` | `true` | Tramas de estado, fin de movimiento y Hall. `false` = firmware puro |
| `DEBUG_TEXT` | `false` | Imita los mensajes de texto del firmware y el `NNNN-Hola...` cada 2 s |
| `EMULATE_LOOP_DELAY` | `false` | 2 s entre comandos, como los `delay(1000)` del ciclo principal |
| `TIMING` | `'realista'` | Los movimientos duran `pulsos × 2 × timeStep`. `'instantaneo'` los aplica al instante, para escaneos rápidos |
| `NOISE` | `true` | Ruido gaussiano: σ = 3 cm hasta 6 m y 0,5 % de la distancia más allá |
| `SHOW_POINTS`, `MAX_POINTS`, `POINT_SIZE` | `true`, 200000, 3 | Dibujo de los puntos en la escena |
| `HALL_WINDOW_DEG`, `HALL_*_ZERO_DEG` | 2,0; 0; 0 | Ventana y posición de los imanes |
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
| Momento de la medición | Al ejecutar el comando 01/01, con la posición actual de las juntas, igual que el firmware real (lee la trama más reciente) |

El FOV real de 2° no se modela: un rayo representa el centro del haz. Se puede cambiar el sensor por uno tipo cono desde las propiedades del objeto si hiciera falta.

# 8. Validación realizada

Se probó con el banco `Python/tests/mock_coppelia_esp32_v1.1.py`. El banco ejecuta **el mismo script Lua** (Lua 5.4/5.5 mediante `lupa`), con una API de CoppeliaSim imitada que intersecta el rayo contra la misma habitación de la escena de prueba.

| Prueba | Resultado |
|---|---|
| Medición simple (trama corregida) | `59 59 0C 01 01 FE 00 B0 13 C8 08 51` → 254 cm a la pared y = 2,5 m (2,49 m teórico) ✔ |
| Medición en modo compatible + texto de depuración | Trama de 11 bytes, sin checksum, mezclada con texto. El cliente la separa ✔ |
| 3200 pulsos en modo `firmware` (`8C 0C`) | −57,6° de la torreta ✔ |
| Estado de motor, fin de movimiento, Hall en 0° y lejos de 0° | Tramas correctas ✔ |
| Eco de muestras por segundo | `59 59 08 01 03 64 00 22` ✔ |
| Escaneo 180 × 26 (3120 puntos) | 154 s. Pared x = 3 m medida en 2,990 m (σ 3,4 cm); y = 2,5 m en 2,488 m; piso en 0,001 m; techo 2,4 m en 2,390 m ✔ |
| Constructor del modelo | Probado en CoppeliaSim EDU el 10/12/2026: jerarquía completa, servidor TCP en 5005, nube de 1722 puntos ✔ |

![Nube de 3120 puntos de la habitación de prueba obtenida con el cliente y el ESP32 virtual](Figuras/escaneo_banco_prueba_v1.0.png)

Para repetir la prueba sin CoppeliaSim:

```
python Python/tests/mock_coppelia_esp32_v1.1.py          (terminal 1)
python Python/giar_lidar_client_v1.1.py --tcp 127.0.0.1:5005 escanear --giro -180 178 3 --incl -40 60 4
```

# 9. Problemas conocidos y soluciones

| Síntoma | Causa probable / solución |
|---|---|
| `module 'socket' not found` en la consola | La instalación de CoppeliaSim no trae LuaSocket. Verificar `lua/socket.lua` en la carpeta de CoppeliaSim, o instalar LuaSocket para Lua 5.4 |
| `no se pudo abrir el puerto 5005` | Otro proceso (u otra simulación) usa el puerto. Cambiar `CFG.PORT` |
| La medición da siempre `sin blanco` | Los objetos de la escena no son detectables. Activar *Object special properties → Detectable* |
| El constructor falla en `createMeshShape` o `createProximitySensor` | Diferencias de API entre versiones de CoppeliaSim. Informar la versión y el mensaje para ajustar el constructor |
| Los movimientos tardan | `TIMING = 'realista'` con un paso de simulación de 50 ms. Usar `'instantaneo'`, bajar el paso de simulación o subir la velocidad (`timeStep` menor) |

# 10. Próximos pasos

1. Primera ejecución del constructor en CoppeliaSim EDU, ajustes de API si hicieran falta, y publicación del `.ttm` y el `.ttt`.
2. Confirmar los pendientes P‑01 a P‑05 de SIM‑001 (posición del NEMA17, sentidos de giro y límites de inclinación).
3. Llevar las extensiones v1.0 y las correcciones H‑01 y H‑02 al firmware real, con aprobación.
