# GIAR Low Cost 3D LiDAR — Panel de control

**Código:** GIAR-LIDAR-SIM-007  
**Versión:** 1.1  
**Fecha:** 12/12/2026  
**Estado:** Implementado (`giar_lidar_panel_v1.1.py`) y probado contra el banco de pruebas (`mock_coppelia_esp32_v1.5.py`, que ejecuta el mismo Lua que CoppeliaSim) por TCP y por un puerto serie virtual. Falta probarlo con CoppeliaSim EDU y con el LIDAR real.  
**Alcance:** Programa externo al simulador para probar todas las funciones del LIDAR con botones: conexión, TFMini‑S, motores, micropasos, offsets e inicialización con los Hall, barridos con la nube 3D dentro del panel, catálogo de tramas y registro TX/RX.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 12/12/2026 | Primera versión. | Emitido para revisión |
| 1.1 | 12/12/2026 | Panel v1.1: la unidad va después de cada valor en los campos de los motores (§4.2). Estilos del gráfico: fondo, paleta, color por distancia, altura o intensidad, rango mín/máx calibrable, tamaño de punto y barra de colores (§4.4.1). | Emitido para revisión |

# 1. Resumen

| Pregunta | Respuesta |
|---|---|
| ¿Qué es? | Una pantalla de control que corre **fuera** del simulador. Es un programa Python que abre una página en el navegador |
| ¿Con qué se conecta? | Con el LIDAR virtual (TCP 127.0.0.1:5005), con el LIDAR real por WiFi (TCP a la IP del ESP32) o por USB (puerto COM). Se elige en la tarjeta *Conexión*; el resto del panel es igual para los tres |
| ¿Qué hace? | Mide, cambia la tasa del TFMini‑S, mueve los motores en grados o en pulsos, cambia timeStep, micropasos y corriente, lee los Hall, lee, carga y calibra los offsets, inicializa (general o por motor), hace 5 tipos de barrido y los grafica en 3D, y envía cualquier trama en hexadecimal |
| ¿Qué necesita? | Python 3 con numpy y matplotlib (los mismos que el cliente). pyserial sólo para USB. No usa bibliotecas web: el servidor es el de la biblioteca estándar |
| ¿Dónde guarda? | En `Simulation/Python/panel_salidas/`: un `.ply` y un `.csv` por barrido; en *bordes*, además el mapa 2.5D (`_mapa.png` y `_mapa.json`) |

![Panel de control conectado al banco de pruebas, después de un barrido continuo de ±90° × −14..10°](Figuras/panel_control_v1.1.png)

*Figura 1. Panel conectado al banco de pruebas después de un barrido continuo de −180..90° × −14..25° cada 2° a 1000 Hz, coloreado por distancia al LIDAR con la paleta Turbo (rango automático 0,55 a 6,71 m).*

# 2. Cómo se ejecuta

```
cd Simulation\Python
python giar_lidar_panel_v1.1.py
```

Se abre el navegador en `http://127.0.0.1:8050/`. Opciones:

| Opción | Uso |
|---|---|
| `--puerto-web 8060` | Otro puerto para la página, si el 8050 está ocupado |
| `--sin-navegador` | No abre el navegador; se entra a mano a la dirección |

Para cerrarlo, Ctrl+C en la consola. Si se recarga la página, el panel recupera la conexión, el estado y la última nube.

El panel usa la clase `GiarLidar` de `giar_lidar_client_v1.6.py`, así que habla exactamente el mismo protocolo (SIM‑003 v1.3) y los dos archivos tienen que estar en la misma carpeta.

# 3. Conexión transparente

| Destino | Qué se elige en el panel | Ejemplo |
|---|---|---|
| LIDAR virtual (CoppeliaSim) | TCP, IP `127.0.0.1`, puerto `5005` | Simulación en la misma PC |
| LIDAR virtual en otra PC | TCP, IP de esa PC, puerto `5005` | Simulación en un servidor del laboratorio |
| LIDAR real por WiFi | TCP, IP del ESP32, el puerto que use el firmware | `192.168.1.50` : `5005` |
| LIDAR real por USB | USB (serie), puerto COM y velocidad | `COM5`, 115200 bps |

- El botón ⟳ actualiza la lista de puertos COM.
- Al abrir el puerto serie se esperan 2 s, porque el ESP32 se reinicia.
- **16 bits:** *firmware* (HH·255+LL, como `main.cpp`) o *estándar* (HH·256+LL).
- **extensiones:** se marca si el equipo tiene las extensiones v1.x a v3.0 (estado de los motores, barrido embebido, offsets e inicialización). El LIDAR virtual las tiene. El firmware real todavía no (SIM‑003 §9); sin ellas sólo funcionan medir, muestras/s, reinicio, mover, timeStep, micropasos, corriente, Hall y el barrido punto a punto.

Al conectar, el panel lee el estado de los dos motores y los dos offsets.

# 4. Tarjetas del panel

## 4.1 TFMini‑S

| Control | Trama |
|---|---|
| Medir | `59 59 06 01 01 BA` → distancia en cm, intensidad, temperatura. `-1 (sin blanco)` si responde `FF FF` |
| Muestras/s + Aplicar | `01 03` con el valor (1 a 1200; 0 o más de 1200 se rechazan) |
| Reiniciar | `01 02` (el TFMini‑S vuelve a 100 Hz) |

## 4.2 Motores

Una sección para el giro (NEMA17) y otra para la inclinación (micromotor):

- **Estado:** ángulo, pulsos, micropasos, timeStep, corriente, última DIR, ocupado y Hall (`02 01`).
- **° − / + :** mueve los grados del campo en un sentido u otro. **Ir a** va al ángulo absoluto; **0°** vuelve al frente. **Hall** lee el sensor (00 imán, 01 libre).
- **pulsos + DIR + Mover:** mueve una cantidad exacta de pulsos (`02 06`).
- **timeStep [µs], micropasos, corriente [mA] + Aplicar:** `02 02`, `02 04` (1, 2, 4, 8, 16, 32, 64 o 128; sin unidad) y `02 05`. Cada campo muestra la unidad después del valor: *timeStep 100 µs*, *micropasos 16*, *corriente 400 mA*. Al cambiar los micropasos el ESP32 reescala los pulsos para conservar el ángulo.

## 4.3 Inicialización (Hall + offset)

| Botón | Qué hace | Trama |
|---|---|---|
| Inicializar general | Inclinación y después giro | `59 59 07 02 09 FF C3` |
| Sólo giro / Sólo inclinación | Un motor | `02 09 00` / `02 09 01` |
| Leer | Lee los dos offsets y muestra su equivalente en grados | `59 59 07 02 07 FF C1` |
| Cargar | Escribe el offset del campo (pulsos al µP actual) y la DIR de búsqueda | `02 08 M DIR O0..O3` |
| Calibrar aquí | Toma la posición ACTUAL como 0°: busca el Hall, mide los pasos y guarda el offset. Pide confirmación | `02 09` + `02 08` |

Valores por defecto a 16 µP: giro 4889 pulsos (88,0°) y inclinación 1890 pulsos (18,0°), búsqueda DIR 01 (giro horario, inclinación hacia arriba). El detalle está en SIM‑006 v1.1 §10.

## 4.4 Barridos y vista 3D

| Tipo | Qué hace | Campos |
|---|---|---|
| Embebido continuo | El ESP32 mide al vuelo mientras gira (extensión v2.0) | giro, inclinación, Hz, envío (en vivo o al buffer), vel |
| Embebido en grilla | Para en cada punto y mide | giro, inclinación, Hz, envío, formato |
| Cono fino | Barrido en espiral alrededor de un punto | centro giro/incl, radio y paso **en grados** (el panel muestra cuánto cubre a 1 m) |
| Punto a punto (PC) | La PC mueve y mide cada punto; funciona también con el firmware actual | giro, inclinación |
| Bordes y pozos | Barrido grueso + análisis + conos finos + mapa 2.5D | giro, inclinación, Hz, vel |

- Los rangos se escriben como *inicio, fin, paso* en grados.
- **Iniciar barrido** limpia la vista; los puntos aparecen a medida que llegan.
- **Abortar** corta el barrido (`03 06`) y conserva lo medido.
- Al terminar se muestran los archivos guardados y, en *bordes*, las regiones encontradas. El botón **Mapa 2.5D** muestra el mapa.
- **Vista:** arrastrar = girar, rueda = zoom, clic derecho = mover, doble clic = centrar. Botones 3D, Superior, Frente y Lateral. El color indica la altura. Los ejes son los del LIDAR (Y adelante, hacia los LED); el punto rojo es el láser.

### 4.4.1 Estilo del gráfico

El recuadro **Estilo** (arriba a la derecha de la vista; se pliega con un clic en el título) cambia cómo se ve la nube. La elección se guarda en el navegador.

| Grupo | Opciones | Para qué |
|---|---|---|
| Fondo | Oscuro, Gris, Claro | Claro sirve para proyectar o imprimir |
| Paleta | Turbo, Arcoíris, Calor, Viridis, Grises | Turbo y Arcoíris tienen más contraste; Viridis y Grises se leen bien impresos |
| Color por | Distancia al LIDAR, Altura (z), Intensidad | Distancia separa lo cercano de lo lejano; altura muestra el piso, los pozos y los obstáculos |
| Rango | mínimo y máximo, **Auto**, **Invertir** | Auto toma del 2 % al 98 % de los valores. Escribir un mínimo y un máximo calibra la escala a mano: todo lo que está por debajo del mínimo toma el primer color y lo que está por encima del máximo, el último. Por ejemplo, 1 a 3 m reparte toda la paleta entre 1 y 3 m. Invertir da vuelta la paleta |
| Punto | 0,5 a 5 px | Puntos más grandes para nubes ralas, más chicos para nubes densas |

La barra de colores, abajo a la derecha, muestra el rango vigente con su unidad.

![Fondo claro, paleta Arcoíris, color por altura: cono fino sobre el piso](Figuras/panel_control_claro_v1.1.png)

*Figura 2. Fondo claro, paleta Arcoíris y color por altura después de un cono de radio 6° y paso 0,25° (4906 muestras en 7,2 s).*

Tiempos medidos en el banco (escena de 10 × 10 m):

| Barrido | Muestras | Tiempo |
|---|---|---|
| Continuo −60..60 × −14..10 cada 2°, 1000 Hz | 17333 | 18,7 s |
| Continuo −90..90 × −14..10 cada 2°, 1000 Hz | 26000 | 27,9 s |
| Grilla al buffer −30..30 cada 3° × −10..0 cada 5° | 63 | 3,4 s |
| Cono radio 4°, paso 0,5° | 1023 | 1,6 s |
| Punto a punto −20..20 cada 5° × −10..0 cada 5° | 27 | 2,2 s |
| Bordes −60..60 × −14..4 | 28218 puntos, 5 regiones | 36 s |

## 4.5 Tramas del protocolo

- **Catálogo:** todos los comandos (LIDAR, motores, inicialización, Hall, barrido) con su trama de ejemplo y la respuesta esperada. Al elegir uno se copia la trama.
- **Calcular CHK:** escribir `59 59 LONG DISP CMD datos` (con o sin CHK) y el panel corrige LONG y agrega el CHK (suma mod 256).
- **Enviar:** manda la trama y muestra las respuestas binarias recibidas durante *espera* segundos (para inicializar conviene 20 s).

## 4.6 Registro TX / RX

Todo lo que se transmite (TX, azul) y recibe (RX, verde), con hora, más los mensajes del ESP32 y del panel. Los filtros ocultan TX, RX o mensajes; *Borrar* limpia la vista.

# 5. Arquitectura

```
navegador (HTML + JS, vista 3D en canvas)
      │  HTTP local 127.0.0.1:8050, JSON
giar_lidar_panel_v1.1.py  (servidor de la biblioteca estándar)
      │  clase GiarLidar de giar_lidar_client_v1.6.py
transporte TCP ──► CoppeliaSim (esp32_virtual_v1.6.lua) o ESP32 real por WiFi
transporte serie ─► ESP32 real por USB
```

- Un solo comando por vez sobre el LIDAR; mientras corre un barrido o una inicialización los demás botones responden "El LIDAR está ocupado".
- La página sólo escucha en 127.0.0.1: no queda expuesta a la red.
- La API es `POST /api/<acción>` con JSON. Acciones: `sesion`, `conectar`, `desconectar`, `puertos`, `estado`, `medir`, `muestras`, `reset_lidar`, `mover`, `config`, `hall`, `offset_leer`, `offset_escribir`, `offset_calibrar`, `inicializar`, `raw`, `comandos`, `log`, `barrido`, `abortar`, `trabajo`. Sirve para automatizar pruebas desde otro programa.

# 6. Pruebas realizadas

| Prueba | Resultado |
|---|---|
| Conexión TCP al banco, estado de los dos motores y offsets | OK |
| Medir, mover en grados y en pulsos, micropasos 16 → 32 → 16 (el ángulo se conserva: 6,408°) | OK |
| Leer, cargar y calibrar offsets; inicialización general (ambos ejes a 0,000°) | OK |
| Trama `59 59 07 02 07 FF C1` desde el catálogo | 2 respuestas correctas |
| Los 5 tipos de barrido, con la nube en el panel | OK (tabla §4.4) |
| Abortar un barrido continuo a los 3 s | Corta y guarda 1784 puntos |
| Conexión **USB** con un puerto serie virtual unido al banco: medir, offsets, mover y cono | OK |
| Recargar la página con la sesión abierta | Recupera conexión, estado y nube |

# 7. Pendientes

| Id | Pendiente |
|---|---|
| P-19 | Probar el panel con CoppeliaSim EDU y con el LIDAR real (WiFi y USB) |
| P-20 | Implementar las extensiones v1.x a v3.0 en el firmware para habilitar todo el panel con el equipo real |
