# Verificación del protocolo GIAR LIDAR (10/12/2026 23:00)

Resultado: **41 de 41 pruebas PASAN**

| Sección | Prueba | Resultado | Detalle |
|---|---|---|---|
| §2 | checksum de los 12 ejemplos del documento | PASA |  |
| §3.1 | ejemplo 254 cm / 5040 / 25 °C | PASA |  |
| §3.1 | medición simple: 12 bytes, LONG 0C, CHK | PASA | 59 59 0C 01 01 F2 01 7D 05 C8 08 05 |
| §3.1 | temperatura cruda T/8-256 | PASA | T=2248 -> 25.0 °C |
| §6 | 0/0 = láser hacia +Y: pared y = +5 m | PASA | 498 cm, intensidad 1405 |
| §3.3 | muestras por segundo 100 Hz aceptado | PASA |  |
| §3.3 | muestras por segundo 1000 Hz aceptado | PASA |  |
| §3.3 | muestras por segundo 1200 Hz aceptado | PASA |  |
| §3.3 | 0 Hz rechazado (el eco conserva el valor vigente) | PASA | eco 1200 |
| §3.3 | 1300 Hz rechazado (el eco conserva el valor vigente) | PASA | eco 1200 |
| §3.3 | 2000 Hz rechazado (el eco conserva el valor vigente) | PASA | eco 1200 |
| §3.2 | reinicio: vuelve a 100 Hz | PASA | 59 59 08 01 03 64 00 22 |
| §3.4 | sin blanco (más de 12 m / cielo abierto) = -1 (0xFFFF) | PASA | (None, 0, 25.0) |
| §4.1 | estado NEMA17: timeStep 200 µs, 400 mA | PASA | {'motor': 0, 'ultima_dir': 0, 'micropasos': 16, 'time_step_us': 200, 'rms_mA': 400, 'pulsos': 0, 'grados': 0.0, 'ocupado': False, 'hall': 0} |
| §4.1 | trama de estado: LONG 0x17 (23 bytes) + CHK | PASA | 59 59 17 02 01 00 00 10 C8 00 90 01 00 00 00 00 00 00 00 00 00 00 35 |
| §4 | micropasos 1..128 (potencias de 2); 3 se rechaza | PASA | 128 / 128 |
| §4 | corriente máxima limitada a 600 mA | PASA | 600 mA |
| §4.2 | fin de movimiento: LONG 0x0E | PASA | 59 59 0E 02 06 00 00 80 0C 00 E1 00 00 35 |
| §6 | DIR 00 + 3200 pulsos = +57,6° (hacia -X, lado opuesto al NEMA17) | PASA | +57.600° |
| §6 | NEMA17 con 16 µP: 0,018°/pulso | PASA | 0.018000 |
| §4 | DIR 01 vuelve (sentido contrario) | PASA |  |
| §6 | micromotor DIR 01 + 3778 pulsos = haz sube 36,0° | PASA | +35.999° |
| §6 | micromotor con 16 µP: 0,009529°/pulso | PASA | 0.009529 |
| §6 | giro +45° apunta a la columna 2 en (-3,5; 3,5) | PASA | (462, 1105, 25.0) |
| §6 | giro -45° apunta a la esquina (5; 5) a ~7 m | PASA | (708, 566, 25.0) |
| §5 | Hall de giro a +0.0° = 00 | PASA | leído 0 |
| §5 | Hall de giro a +1.5° = 00 | PASA | leído 0 |
| §5 | Hall de giro a -1.9° = 00 | PASA | leído 0 |
| §5 | Hall de giro a +2.5° = 01 | PASA | leído 1 |
| §5 | Hall de giro a +10.0° = 01 | PASA | leído 1 |
| §5 | Hall de inclinación a +0.0° = 00 | PASA | leído 0 |
| §5 | Hall de inclinación a +2.5° = 01 | PASA | leído 1 |
| §7.3 | INICIAR grilla 11 x 2 = 22 puntos, formato 0 | PASA | {'error': 0, 'total': 22, 'fmt': 0, 'estimado_s': 1, 'texto': 'ok', 'modo': 0, 'vivo': False} |
| §7.3 | segundo INICIAR durante el barrido = error 3 (ocupado) | PASA | {'error': 3, 'total': 0, 'fmt': 0, 'estimado_s': 0, 'texto': 'ocupado'} |
| §7.5 | bloques por buffer: 22 muestras con ángulos reconstruidos | PASA | 22 muestras, FIN {'total': 22, 'validos': 22, 't_ms': 682} |
| §7.5 | orden serpentina (fila 2 de +10° a -10°) | PASA | (10.008000000000001, 0.0) ... (-10.008000000000001, 0.0) |
| §7.4 | ESTADO: fase 2 (terminado), 22/22, 1 bloque | PASA | {'fase': 2, 'hechos': 22, 'total': 22, 'bloques': 1} |
| §7.3 | continuo en vivo (formato 2) a 1000 Hz | PASA | 3333 muestras en 3975 ms = 838 med/s |
| §7.7 | CONO continuo: todas las muestras dentro de 4° del centro | PASA | 1011 muestras, máx 3.99° |
| §7.6 | ABORTAR: fase 3 y FIN con lo medido | PASA | {'total': 0, 'validos': 0, 't_ms': 527} |
| §7.3 | buffer insuficiente (1,3 M puntos x 8 B) = error 2 | PASA | {'error': 2, 'total': 1303381, 'fmt': 2, 'estimado_s': 0, 'texto': 'buffer insuficiente', 'modo': 0, 'vivo': False} |
