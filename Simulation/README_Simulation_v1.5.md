# GIAR Low Cost 3D LiDAR — Simulation (v1.5)

LIDAR virtual para **CoppeliaSim EDU**, con las dimensiones y los motores del equipo real, y un ESP32 virtual que responde por **TCP (IP:puerto)** con el mismo protocolo que el equipo real por USB. Los tiempos de adquisición respetan los límites reales (SIM‑004). Desde v1.2 el modelo tiene la correa GT2 animada, la escena por defecto es de 10 × 10 m con un MiniPI en movimiento, hay un panel para mover los motores y el cliente dibuja la nube en vivo (SIM‑005). Desde v1.3 el ESP32 virtual hace **barridos embebidos** (grilla, continuo a la frecuencia del TFMini‑S y cono fino) con buffer y envío por bloques, el cliente detecta **bordes y pozos** y arma un mapa 2.5D con transitabilidad difusa, la escena tiene un pozo delante del LIDAR y el pulsador y los LED siguen las vistas de Rhino (SIM‑006). Desde v1.4 el frente del LIDAR es el de los LED (naranja y rojo), el láser en 0/0 apunta hacia ellos y el ESP32 virtual tiene la **rutina de inicialización** con los sensores Hall y offsets en memoria (SIM‑006 §10). Desde v1.5 hay un **panel de control** en el navegador que prueba todas las funciones con botones y grafica cada barrido en 3D, conectado de la misma forma al simulador, al LIDAR real por WiFi o por USB (SIM‑007).

Inicio rápido:

```
pip install -r Python/requirements_v1.1.txt
# 1) CoppeliaSim abierto con una escena vacía
python CoppeliaSim/scripts/build_giar_lidar_model_v1.8.py
# 2) Play en CoppeliaSim
python Python/giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 escanear --giro -180 178 2 --incl -12 40 4
python Python/giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 escanear --giro -80 -25 0.5 --incl -4 0 0.5 --repetir 5 --salida minipi.ply
python Python/giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 barrido --modo continuo --giro -90 90 1 --incl -15 15 3 --muestras 1000
python Python/giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 home                (inicialización con los Hall)
python Python/giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 bordes --png bordes.png
python Python/tests/verificar_protocolo_v1.1.py          (verificación del protocolo, sin CoppeliaSim)
python Python/giar_lidar_panel_v1.0.py                   (panel de control en http://127.0.0.1:8050)
```

Sin CoppeliaSim (banco de pruebas): `python Python/tests/mock_coppelia_esp32_v1.5.py --escena grande`

Documentación (`Docs/`):

| Código | Documento |
|---|---|
| SIM‑001 | [Análisis del repositorio](Docs/SIM-001-GIAR-LIDAR_Analisis_Repositorio_v1.0.html) |
| SIM‑002 | [Manual del LIDAR virtual](Docs/SIM-002-GIAR-LIDAR_Manual_LIDAR_Virtual_v1.6.html) |
| SIM‑003 | [Protocolo de comunicación](Docs/SIM-003-GIAR-LIDAR_Protocolo_Comunicacion_v1.3.html) |
| SIM‑004 | [Velocidad de adquisición y escena grande con MiniPI](Docs/SIM-004-GIAR-LIDAR_Evaluacion_Velocidad_Adquisicion_v1.0.html) |
| SIM‑005 | [Correa GT2, escena de 10 × 10 m, MiniPI, panel y nube en vivo](Docs/SIM-005-GIAR-LIDAR_Escena_Grande_Correa_Panel_v1.0.html) |
| SIM‑006 | [Barrido embebido, detección de bordes y pozos, y nube para IA](Docs/SIM-006-GIAR-LIDAR_Barrido_Embebido_Deteccion_Pozos_IA_v1.1.html) |
| SIM‑007 | [Panel de control](Docs/SIM-007-GIAR-LIDAR_Panel_de_Control_v1.0.html) |
| CHA‑001 | [Bitácora de trabajo](Docs/CHA-001-GIAR-LIDAR-SIM_Bitacora_de_Trabajo_v1.6.html) |
