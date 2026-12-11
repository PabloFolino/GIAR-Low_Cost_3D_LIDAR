# GIAR Low Cost 3D LiDAR — Bitácora de trabajo de la simulación

**Código:** GIAR-LIDAR-CHA-001  
**Versión:** 1.0  
**Fecha de apertura:** 10/12/2026  
**Última actualización:** 10/12/2026  
**Estado:** LIDAR virtual implementado; pendiente de la primera ejecución en CoppeliaSim EDU.

## Control de versiones

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 10/12/2026 | LOG-0001 a LOG-0004: análisis, mallas, ESP32 virtual, cliente, constructor y documentación. | Registro inicial |

# Registro

## LOG-0001 — Análisis del repositorio

**Fecha:** 10/12/2026  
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
