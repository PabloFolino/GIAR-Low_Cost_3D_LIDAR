# GIAR Low Cost 3D LiDAR — Bitácora de trabajo de la simulación

**Código:** GIAR-LIDAR-CHA-001  
**Versión:** 1.5  
**Fecha de apertura:** 10/12/2026  
**Última actualización:** 11/12/2026  
**Estado:** LIDAR virtual probado en CoppeliaSim EDU. Modelo de tiempos y escena grande probados en el banco; falta probarlos en CoppeliaSim.

## Control de versiones

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 10/12/2026 | LOG-0001 a LOG-0004: análisis, mallas, ESP32 virtual, cliente, constructor y documentación. | Registro inicial |
| 1.1 | 10/12/2026 | LOG-0005: el constructor quedaba colgado sin conexión; versión 1.1 con diagnóstico. | Corrección |
| 1.7 | 12/12/2026 | LOG-0013: ajustes del panel (unidades y estilos del gráfico). | Corrección |
| 1.6 | 12/12/2026 | LOG-0012: panel de control con conexión transparente (simulador, WiFi o USB). | Avance |
| 1.5 | 12/12/2026 | LOG-0011: LED al frente, láser hacia los LED, Hall e inicialización, error de `barrido --giro -60 60`. | Corrección y avance |
| 1.4 | 12/12/2026 | LOG-0010: pulsador y LED según Rhino, reglas del TFMini‑S, barrido embebido (extensión v2.0), detección de pozos, mapa 2.5D, verificación del protocolo. | Avance |
| 1.3 | 11/12/2026 | LOG-0008: no aparecía el salón (constructor v1.5). LOG-0009: correa, escena de 10 × 10 m, MiniPI real, panel y nube en vivo. | Avance |
| 1.2 | 11/12/2026 | LOG-0006: sentido de giro, límites de inclinación y cliente que no terminaba. LOG-0007: velocidad de adquisición y escena grande con MiniPI. | Avance |

# Registro

## LOG-0001 — Análisis del repositorio

**Fecha:** 12/12/2026  
**Área:** Ingeniería inversa / documentación  
**Trabajo:** Lectura de `main.cpp`, de los planos PDF, de las hojas de datos y del ensamble STEP *Conjunto V3.0* (96 instancias con sus matrices). Relevamiento de dimensiones, transmisiones y protocolo. Se identificaron 14 hallazgos (H‑01 a H‑14).  
**Archivos:** `Docs/SIM-001-GIAR-LIDAR_Analisis_Repositorio_v1.0.md/.html`  
**Pruebas:** No aplica.  
**Estado:** COMPLETED.

## LOG-0002 — Mallas del gemelo digital

**Trabajo:** Se transformaron 30 piezas STL al marco del modelo usando las matrices del STEP (torreta y cabezal) y las coordenadas Rhino (base). Se alinearon por la traba del rulemán y se simplificaron de unos 1,3 M a 118 k triángulos.  
**Archivos:** `tools/build_meshes_v1.0.py`, `CoppeliaSim/meshes/*`  
**Pruebas:** Render de verificación (`Docs/Figuras/ensamble_mallas_v1.0.png`). El eje de inclinación coincide con el eje del micromotor y con los rulemanes (z = 138 mm).  
**Estado:** COMPLETED.

## LOG-0003 — ESP32 virtual y cliente Python

**Trabajo:** Script Lua con servidor TCP y el protocolo del firmware (FIFO, movimientos bloqueantes, codificación ×255), más las extensiones v1.0. Cliente Python con transportes TCP y serie, escaneo y nube 3D. Banco de pruebas que ejecuta el mismo Lua sin CoppeliaSim.  
**Archivos:** `CoppeliaSim/scripts/esp32_virtual_v1.0.lua`, `Python/giar_lidar_client_v1.0.py`, `Python/tests/mock_coppelia_esp32_v1.0.py`  
**Pruebas:** Medición, movimiento, estado, Hall, eco, modo compatible con texto y escaneo de 3120 puntos. La geometría medida coincide con la habitación de prueba con un error de pocos centímetros (ver SIM‑002 §8).  
**Estado:** TESTING: falta la prueba dentro de CoppeliaSim.

## LOG-0004 — Constructor del modelo CoppeliaSim

**Trabajo:** Script ZeroMQ Remote API que crea la jerarquía, las juntas cinemáticas, el sensor de rayo, el NEMA17 con su polea de 20T, el script del ESP32 y la escena de prueba, y guarda `.ttm` y `.ttt`.  
**Archivos:** `CoppeliaSim/scripts/build_giar_lidar_model_v1.0.py`  
**Pruebas:** Ejecución completa contra una API simulada, sin errores. Pendiente en CoppeliaSim EDU.  
**Estado:** TESTING.  
**Próximo paso:** Ejecutar en la PC con CoppeliaSim EDU y registrar la versión usada.

## LOG-0005 — El constructor queda colgado en la PC del usuario

**Fecha:** 10/12/2026  
**Área:** Constructor del modelo  
**Problema:** Con CoppeliaSim abierto, `build_giar_lidar_model_v1.0.py` (venv con Python 3.14.2) no imprimía nada ni creaba objetos. La v1.0 no mostraba mensajes antes de conectar, y la ZeroMQ Remote API espera indefinidamente si nadie responde.  
**Trabajo:** Nueva versión `build_giar_lidar_model_v1.1.py`, que:

- muestra el progreso en 4 pasos;
- verifica que el puerto 23000 esté abierto;
- informa las versiones de pyzmq y Python;
- corta la conexión a los 15 s (`--timeout`) con una lista de causas;
- agrega la opción `--diagnostico`.

Se agrega `requirements_v1.1.txt`, que incluye `pyzmq` y `cbor2` y explica qué hacer si falla la compilación de `cbor`.  
**Pruebas:** Con el puerto cerrado da el error claro y sale con código 1. Con el puerto abierto pero sin respuesta corta a los 5 s y sale con código 2.  
**Estado:** TESTING: falta ejecutarlo en la PC del usuario.

## LOG-0006 — Sentido de giro, recorrido de inclinación y cliente que no terminaba

**Fecha:** 10/12/2026  
**Problema:** El usuario confirmó que DIR = 0 gira hacia el lado opuesto al NEMA17, que el giro es de 360° y que el micromotor recorre ~90°. Luego, `giar_lidar_client_v1.1.py` "no se detenía".  
**Trabajo:**

- ESP32 virtual v1.2: `PAN_SIGN_HORARIO = +1`, inclinación limitada de −15° a +75°.
- Constructor v1.3 (inserta el script v1.2).
- Cliente v1.2: el cliente v1.1 usaba el sentido nuevo contra un modelo construido con el sentido viejo, así que `ir_a` divergía. Además, el escaneo por defecto (5580 puntos) no mostraba avance. La v1.2 autodetecta el sentido, muestra progreso y guarda lo medido con Ctrl+C.

**Pruebas:** En el banco, con el script viejo el sentido se corrige solo y el escaneo termina.  
**Estado:** DONE.

## LOG-0007 — Velocidad de adquisición y escena grande con MiniPI

**Fecha:** 11/12/2026  
**Pedido:** Evaluar si la velocidad de adquisición simulada respeta los límites reales, y diseñar una escena grande con paredes y un robot tipo MiniPI (UTN‑FRBA) que haga un camino preestablecido a baja velocidad.  
**Hallazgos:** El equipo real con el firmware actual hace ~0,25 med/s por los `delay(1000)` del `loop()` (H‑15). Sin ellos, haría ~37 med/s con pasos de 2°. El TFMini‑S (1000 Hz) no es el límite. La simulación v1.2 no coincidía con ninguno de los dos casos (~10 med/s). Nuevos hallazgos H‑15 a H‑18.  
**Trabajo:**

- ESP32 virtual v1.3 con modelo de tiempos y perfiles.
- Cliente v1.3: encadenado, métricas de velocidad, `--repetir`, corrección de una espera de 50 ms.
- Constructor v1.4: dt = 5 ms, tiempo real, `--escena-grande`.
- `minipi_recorrido_v1.0.lua`.
- Banco de pruebas v1.2.
- SIM‑004, SIM‑002 v1.2, README v1.1.

**Pruebas:** Detalle en SIM‑004, sección 7:

- 35 ms por punto con dt = 5 ms, contra 27 ms estimados para el equipo real;
- 3,64 s por punto con el perfil actual;
- MiniPI detectado y seguido en tres barridos.

**Estado:** TESTING: falta ejecutar el constructor v1.4 en CoppeliaSim EDU.

## LOG-0008 — No aparecían el salón ni el MiniPI

**Fecha:** 10/12/2026  
**Problema:** En CoppeliaSim sólo estaba el LIDAR. En la carpeta se había guardado `GIAR_LIDAR_Virtual_v1.1.ttm` pero ninguna escena, así que el constructor v1.4 había corrido sin `--escena-grande`.  
**Trabajo:** Constructor v1.5 con `--solo-escena grande|prueba`, para agregar el entorno a la escena abierta, y con un resumen de objetos y errores por parte. Desde v1.6 la escena grande es la opción por defecto.  
**Estado:** DONE.

## LOG-0009 — Correa GT2, escena de 10 × 10 m, MiniPI real, panel de motores y nube en vivo

**Fecha:** 11/12/2026  
**Pedido:**

- correa dentada animada; pulsador, botón y LED; algunos colores;
- escena grande por defecto de 10 × 10 m con paredes de 1,8 m sin techo y el LIDAR al centro;
- columnas, mesa, silla, pino, pelota, cubo y el MiniPI con su forma real;
- panel con flechas para los dos motores;
- nube 3D en vivo en el cliente.

**Trabajo:** Detalle en SIM‑005.

- constructor v1.6;
- ESP32 virtual v1.4 (correa y panel simUI);
- `minipi_recorrido_v1.1.lua`;
- cliente v1.4 (vista en vivo);
- banco v1.3 (nueva escena).

Las formas se tomaron de fotogramas de los videos del usuario.  
**Pruebas:** Detalle en SIM‑005, sección 7:

- largo de la correa: 281,9 mm (GT2 de 280 mm);
- panel y animación probados con simUI imitado;
- 3346 mediciones en vivo a 186 med/s en el banco.

**Estado:** TESTING: falta ejecutarlo en CoppeliaSim EDU.

## LOG-0010 — Rhino, reglas del TFMini‑S, barrido embebido, pozos e IA

**Fecha:** 12/12/2026  
**Pedido:**

- ubicar el pulsador y los LED como en las vistas de Rhino; 0/0 = láser hacia adelante;
- mantener el formato de trama de SIM‑003 para el cliente (TCP con el simulador; USB o WiFi con el equipo real);
- TFMini‑S: medición simple, reinicio, 100 Hz por defecto, estable hasta 1000 Hz, más de 1200 Hz no viable, −1 fuera de rango, intensidad y temperatura cruda;
- drivers: estado, timeStep, micropasos 1 a 128, corriente, DIR 00/01; Hall 00/01 con ventana de ±2°; verificar las convenciones y los grados por pulso;
- trama nueva de barrido embebido con buffer y envío por bloques; trama de cono fino para bordes y pozos; propuestas alternativas;
- nube para IA, lo más rápida posible, documentación para exposición y reconstrucción de la escena.

**Trabajo:** Detalle en SIM‑006 y SIM‑003 v1.2.

- ESP32 virtual v1.5 (reglas del TFMini‑S, extensión v2.0 DISP 03);
- constructor v1.7 (Rhino, pozo); `reconstruir_escena_v1.0.py`;
- cliente v1.5 (`barrido`, `cono`, `bordes`, `mapa`); `giar_percepcion_v1.0.py`;
- banco v1.4 (pozo); `verificar_protocolo_v1.0.py`.

**Pruebas:**

- verificación del protocolo: 41 de 41 pruebas pasan;
- barrido continuo a 1000 Hz: 931 med/s;
- pozo de 0,6 m: borde cercano detectado a 1 cm, en 21,4 s (`bordes`) o 0,7 s (cortina frontal).

**Estado:** TESTING: falta ejecutarlo en CoppeliaSim EDU e implementar la extensión v2.0 en el firmware.

## LOG-0011 — LED al frente, láser hacia los LED, Hall e inicialización

**Fecha:** 12/12/2026  
**Pedido:**

- los LED quedaron a un costado: van al frente, donde están los circulitos grises; uno naranja y otro rojo;
- el láser en 0/0 tiene que apuntar hacia los LED, paralelo al piso;
- poner los Hall donde indica la documentación; rutina de inicialización en el ESP32 (buscar el Hall y volver una cantidad de pasos guardada en memoria) para cada motor y general;
- tramas para leer y escribir esos dos valores y para inicializar;
- ejemplos en el cliente de Hall, inicialización y offsets;
- error: `barrido --modo continuo --giro -60 60 --incl -14 10 2 --muestras 1000` no se aceptaba;
- explicar las unidades del radio del cono.

**Causa del error:** `--giro` pedía exactamente tres valores (INI FIN PASO) y el ejemplo de la ayuda tenía dos, así que tomaba `--incl` como el tercero. Desde el cliente v1.6 acepta `INI FIN` o `INI FIN PASO`.  
**Trabajo:** Detalle en SIM‑006 v1.1 §4.1, §9 y §10 y en SIM‑003 v1.3 §4.3.

- constructor v1.8 (LED, torreta girada 90°, modelo con el frente a +Y);
- ESP32 virtual v1.6 (Hall a −90° y +20°, extensión v3.0 02/07‑09, botón en el panel);
- cliente v1.6 (`home`, `offset`, ejemplos);
- banco v1.5 (`--arranque`);
- verificación v1.1.

**Pruebas:**

- 53 de 53 pruebas pasan;
- inicialización general desde 135°/30°: los dos ejes a 0° ± 0,02°;
- el ejemplo que fallaba ahora mide 17 333 muestras.

**Estado:** TESTING: falta probarlo en CoppeliaSim EDU.

## LOG-0012 — Panel de control

**Fecha:** 12/12/2026  
**Pedido:** convertir el cliente v1.6 en un panel de control que corra fuera del simulador:

- leer, cargar e inicializar los offsets de cada motor con botones;
- hacer distintos barridos y graficar cada uno dentro del panel;
- configurar campos como la cantidad de pasos y los micropasos de cada driver;
- consultar todo el estado y todos los comandos;
- conectarse en forma transparente al simulador, al LIDAR real por IP (WiFi) o por USB.

**Decisión:** panel web local. Un programa Python con el servidor de la biblioteca estándar sirve la página y traduce los botones a la clase `GiarLidar` del cliente v1.6. No agrega dependencias y la vista 3D se dibuja en el navegador.  
**Trabajo:** `Python/giar_lidar_panel_v1.0.py` y SIM‑007 v1.0.  
**Pruebas (banco v1.5):**

- conexión TCP y por un puerto serie virtual unido al banco;
- medir, mover, micropasos 16 → 32 → 16, Hall, offsets, calibrar e inicializar;
- los cinco tipos de barrido con la nube en el panel; abortar;
- tramas desde el catálogo; recarga de la página.

**Estado:** TESTING: falta probarlo con CoppeliaSim EDU y con el LIDAR real.

## LOG-0013 — Ajustes del panel de control

**Fecha:** 12/12/2026  
**Pedido:**

- la unidad tiene que ir después del valor: timeStep 100 µs, micropasos 16 sin unidad, corriente 400 mA;
- el gráfico queda muy oscuro: botones de estilo y de color;
- un rango de distancias calibrable para distinguir mejor lo cercano de lo lejano.

**Trabajo:** `Python/giar_lidar_panel_v1.1.py` y SIM‑007 v1.1:

- campos de los motores reordenados;
- recuadro *Estilo* con fondo, paleta, color por distancia, altura o intensidad, rango mín/máx con Auto e Invertir, tamaño de punto;
- barra de colores con la unidad.

**Pruebas:** barrido continuo de 54 540 muestras y cono de 4906 en el banco, con fondo oscuro y claro.  
**Corrección (misma v1.1):** al agregar el recuadro *Estilo* se había borrado el contenedor del mapa 2.5D y *Iniciar barrido* fallaba con un error de JavaScript. Se restituyó, el recuadro *Estilo* bajó para no tapar *Limpiar*, la barra de botones se acomoda en pantallas angostas y el barrido avisa en su propia tarjeta si no hay conexión.  
**Estado:** TESTING.
