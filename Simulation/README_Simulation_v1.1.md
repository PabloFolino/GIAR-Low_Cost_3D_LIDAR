# GIAR Low Cost 3D LiDAR — Simulation (v1.1)

LIDAR virtual para **CoppeliaSim EDU**, con las dimensiones y los motores del equipo real, y un ESP32 virtual que responde por **TCP (IP:puerto)** con el mismo protocolo que el equipo real por USB. Desde v1.1 los tiempos de adquisición respetan los límites reales (SIM‑004), y hay una escena grande con un robot MiniPI en movimiento.

Inicio rápido:

```
pip install -r Python/requirements_v1.1.txt
# 1) CoppeliaSim abierto con una escena vacía
python CoppeliaSim/scripts/build_giar_lidar_model_v1.4.py --escena-grande
# 2) Play en CoppeliaSim
python Python/giar_lidar_client_v1.3.py --tcp 127.0.0.1:5005 escanear --giro -180 178 2 --incl -12 60 4
python Python/giar_lidar_client_v1.3.py --tcp 127.0.0.1:5005 escanear --giro -80 -25 0.5 --incl -4 -0.5 0.5 --repetir 5 --salida minipi.ply
```

Sin CoppeliaSim (banco de pruebas): `python Python/tests/mock_coppelia_esp32_v1.2.py --escena grande`

Documentación (`Docs/`):

| Código | Documento |
|---|---|
| SIM‑001 | [Análisis del repositorio](Docs/SIM-001-GIAR-LIDAR_Analisis_Repositorio_v1.0.html) |
| SIM‑002 | [Manual del LIDAR virtual](Docs/SIM-002-GIAR-LIDAR_Manual_LIDAR_Virtual_v1.2.html) |
| SIM‑003 | [Protocolo de comunicación](Docs/SIM-003-GIAR-LIDAR_Protocolo_Comunicacion_v1.1.html) |
| SIM‑004 | [Velocidad de adquisición y escena grande con MiniPI](Docs/SIM-004-GIAR-LIDAR_Evaluacion_Velocidad_Adquisicion_v1.0.html) |
| CHA‑001 | [Bitácora de trabajo](Docs/CHA-001-GIAR-LIDAR-SIM_Bitacora_de_Trabajo_v1.2.html) |
