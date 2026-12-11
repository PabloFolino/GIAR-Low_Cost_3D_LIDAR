# GIAR Low Cost 3D LiDAR — Correa GT2, escena de 10 × 10 m, MiniPI, panel de motores y nube en vivo

**Código:** GIAR-LIDAR-SIM-005  
**Versión:** 1.0  
**Fecha:** 11/12/2026  
**Estado:** Implementado y probado en el banco de pruebas y con una imitación de la API de CoppeliaSim. Falta probarlo en CoppeliaSim EDU.  
**Alcance:** Cambios pedidos el 10/12/2026 sobre el modelo, la escena, el control manual de los motores y el cliente Python.

## Control de versiones del documento

| Versión | Fecha | Cambios | Estado |
|---|---|---|---|
| 1.0 | 11/12/2026 | Primera versión: constructor v1.6, ESP32 virtual v1.4, `minipi_recorrido_v1.1.lua`, cliente v1.4, banco de pruebas v1.3. | Emitido para revisión |

## Criterios de lectura

- Las formas del LIDAR y del MiniPI se tomaron de **fotogramas** de los videos `lidar_small.mp4` (CAD del LIDAR) y `minipi.mp4` (MiniPI real). Lo que no se puede medir en una imagen figura como **(estimado)**.
- El diseño general del LIDAR en CoppeliaSim no cambia. Sólo se agregan los detalles pedidos.

# 1. Resumen de cambios

| Pedido | Implementación | Archivo |
|---|---|---|
| Correa dentada GT2 entre el eje del NEMA17 y la torreta, moviéndose | 140 segmentos de 2 mm (correa cerrada de 282 mm, GT2 280 comercial) animados según el giro | `build_giar_lidar_model_v1.6.py`, `esp32_virtual_v1.4.lua` |
| Pulsador, botón y LEDs | Pulsador rojo, conector USB y LED verde y rojo en la cara plana de la base (lado del NEMA17) | constructor v1.6 |
| Colores | Colores del CAD: base verde translúcida, polea 125T negra, aro cian, cubierta transparente, soportes amarillos, polea 20T amarilla, lentes azul y rojo del TFMini‑S | constructor v1.6 |
| Escena grande al generar el modelo | Es la **opción por defecto**: 10 × 10 m, paredes de 1,8 m, **sin techo**, LIDAR en el centro | constructor v1.6 |
| Columnas, mesa, silla, pino, pelota, cubo | Dos columnas Ø0,35 m, mesa de 1,4 × 0,8 m, silla con respaldo, pino de 1,6 m frente a la pared y = +5 m, pelota Ø0,4 m, cubo de 0,5 m | constructor v1.6 |
| MiniPI con su forma real, mismo tamaño y velocidad | Carcasa azul con "ojos" de sonar, ruedas blancas de 5 rayos, chasis blanco, placa amarilla, PCB verde con batería LiPo y cables. 0,05 m/s | constructor v1.6, `minipi_recorrido_v1.1.lua` |
| Panel con flechas para mover los dos motores | Ventana emergente **"GIAR LIDAR virtual - motores"** al dar Play | `esp32_virtual_v1.4.lua` |
| El cliente grafica la nube 3D mientras escanea | Nube en vivo **por defecto** | `giar_lidar_client_v1.4.py` |

# 2. Correa GT2

## 2.1 Geometría

- Polea 125T de la torreta: zona dentada entre z = 75 y 82 mm (medida en `Perfil_polea_2GT-125d-6mm.stl`). Diámetro primitivo 79,6 mm.
- Polea 20T del NEMA17: diámetro primitivo 12,7 mm. Distancia entre centros 57,8 mm (SIM‑001, P‑01).
- La correa es abierta, de 6 mm de ancho, a z = 78,5 mm. Su largo calculado es **281,9 mm ≈ 140 dientes**. Coincide con la correa comercial **GT2 de 280 mm**, lo que confirma la distancia entre centros estimada en SIM‑001.
- La polea 20T del modelo se dibujó amarilla, con pestañas, cubo y una marca roja, sobre una prolongación del eje del NEMA17, como en el CAD.

![Figura 1. Izquierda: recorrido de la correa calculado. Derecha: vista previa de las primitivas del MiniPI.](Figuras/correa_minipi_v1.0.png)

## 2.2 Animación

- El constructor crea los segmentos `Correa_GT2_Seg_001` a `_140` dentro del dummy `Correa_GT2`. Los segmentos alternan negro y gris, y el primero es blanco, para que se vea el avance.
- El ESP32 virtual (`updateBelt()`) los ubica en cada paso a lo largo del recorrido, desplazados `ángulo de giro × R(125T)`. La correa avanza con la superficie de la polea grande, y la polea 20T gira 6,25 veces más. No son piezas dinámicas: no afectan a la física ni al TFMini‑S (no detectables).
- `CFG.BELT_ANIM = false` desactiva la animación.

# 3. Escena grande (por defecto)

`python build_giar_lidar_model_v1.6.py` construye el LIDAR y la escena, y guarda:

- `models/GIAR_LIDAR_Virtual_v1.2.ttm`
- `scenes/GIAR_LIDAR_Escena_Grande_v1.1.ttt`

`--escena-prueba` construye la habitación chica. `--sin-escena` construye sólo el LIDAR. `--solo-escena grande` agrega el entorno a la escena abierta.

| Objeto | Posición (centro) [m] | Medidas |
|---|---|---|
| LIDAR | (0, 0) | — |
| Paredes | x, y = ±5 | 1,8 m de alto, 0,1 m de espesor, sin techo. Hueco de puerta de 1 m en x = −5 (y = 1..2) |
| Columnas | (3,0; −3,0) y (−3,5; 3,5) | Ø0,35 × 1,8 m |
| Mesa | (−2,8; −2,6) | 1,4 × 0,8 m, tapa a 0,75 m, cuatro patas |
| Silla | (−2,8; −1,85) | Asiento 0,45 × 0,45 m a 0,45 m, respaldo hasta 0,92 m |
| Pino | (−1,5; 4,4), frente a la pared y = +5 | Tronco Ø0,12 × 0,4 m y tres conos (Ø0,9 / 0,7 / 0,48 m). Alto 1,6 m |
| Pelota | (1,8; −2,2) | Ø0,4 m, roja |
| Cubo | (−2,5; 1,2) | 0,5 m, amarillo |
| MiniPI | Rectángulo (1,5; 1,0) → (3,5; 1,0) → (3,5; 2,5) → (1,5; 2,5) | 100 × 100 × ~115 mm, 0,05 m/s |

![Figura 2. Barrido completo de la escena con el cliente v1.4 (nube dibujada en vivo, captura final). Se ven las paredes sin techo, las columnas, la mesa, la silla, el pino, la pelota, el cubo y los anillos del piso.](Figuras/escena_10x10_nube_en_vivo_v1.0.png)

**Pino frente a la pared:** a cada inclinación, el haz corta la copa a un radio distinto. En la nube el pino aparece como anillos que se achican con la altura, delante de la pared y = 5 m. El modelo de la simulación es un rayo único. El TFMini‑S real tiene 2° de campo, así que en los bordes de la copa mezcla el pino con la pared y mide una distancia intermedia ("puntos fantasma"). La simulación no reproduce ese efecto.

# 4. MiniPI con su forma real

Según los fotogramas de `minipi.mp4`:

- carcasa azul de 100 × 100 × 48 mm con dos transductores de sonar ("ojos") y una abertura al frente;
- un número verde en el costado y orificios de ventilación;
- ruedas blancas grandes de 5 rayos a los costados, con cubo gris;
- chasis blanco con los motorreductores y rueda loca trasera;
- placa base amarilla;
- arriba, PCB verde con batería LiPo plateada, conector rojo, alarma azul y cables rojo y negro.

| Dato | Valor | Origen |
|---|---|---|
| Huella | 100 × 100 mm | Paper MiniPI |
| Velocidad | 0,05 m/s, giro en el lugar 20°/s | Igual que v1.0 (confirmado por el usuario) |
| Alto total | ~115 mm | **Estimado** de los fotogramas |
| Ruedas | Ø52 × 10 mm | **Estimado** |
| Trocha | 94 mm | **Estimado** |

Con 115 mm de alto, el robot sigue debajo del haz (138 mm). Para escanearlo:

```
python giar_lidar_client_v1.4.py --tcp 127.0.0.1:5005 escanear --giro -80 -25 0.5 --incl -4 0 0.5 --repetir 5 --salida minipi.ply
```

# 5. Panel de control de los motores

Al dar **Play** aparece la ventana **"GIAR LIDAR virtual - motores"** (plugin simUI de CoppeliaSim):

| Control | Acción |
|---|---|
| ▲ Subir / ▼ Bajar | Mueve la inclinación un paso hacia arriba o abajo |
| ◄ Antihorario / Horario ► | Mueve el giro un paso (visto desde arriba) |
| Inicio 0° / 0° | Vuelve los dos ejes a cero |
| Paso por clic | 0,5° / 1° / 5° / 15° / 45° / 90° (por defecto 5°) |
| Medir distancia | Una medición del TFMini‑S, mostrada en el panel |
| Etiquetas | Ángulos actuales, última distancia y estado (libre / moviendo / en cola) |

Notas:

- Los comandos del panel entran en la **misma FIFO** que los de la UART, con el mismo modelo de tiempos (SIM‑004). Un clic sobre 90° de giro tarda 1 s, igual que el equipo real.
- Las respuestas de los movimientos del panel **no se envían** al cliente TCP. Si un cliente está conectado, conviene no mover los motores desde el panel durante un escaneo.
- `CFG.UI_PANEL = false` desactiva el panel. Si la instalación no tiene simUI, la consola lo indica y el resto funciona igual.

# 6. Nube 3D en vivo en el cliente

`giar_lidar_client_v1.4.py escanear` abre una ventana 3D (matplotlib) y agrega los puntos mientras llegan:

- el título muestra la cantidad de puntos, el avance y las med/s;
- al terminar, la ventana queda abierta hasta cerrarla;
- con `--repetir N` se reutiliza la misma ventana;
- `--sin-vivo` vuelve al comportamiento anterior (nube al final).

Para no frenar la adquisición:

- se actualiza una sola colección de puntos;
- el intervalo de redibujo se ajusta solo, para que dibujar ocupe menos del 10 % del tiempo.

En el banco, el barrido de 3346 puntos dio 186 med/s con la vista en vivo, contra 198 med/s sin ella.

# 7. Validación

| Prueba | Resultado |
|---|---|
| Constructor v1.6 con imitación de la API | LIDAR + correa (140 segmentos, 281,9 mm) + pulsador/LED + escena + MiniPI: 213 primitivas, 2 scripts, sin errores ✔ |
| Recorrido de la correa (Lua) | Continuo: paso máximo igual al teórico en 2000 puntos ✔ |
| Panel (simUI imitado) + animación | 45° de giro y de inclinación desde el panel, medición de 197 cm en el panel; el segmento 1 se desplaza 31,4 mm (45° × 40 mm) ✔ |
| Cliente v1.4 contra banco v1.3, escena grande | 3346 mediciones en 18 s con nube en vivo; paredes sin techo y objetos visibles ✔ (figura 2) |
| Vista previa de las primitivas del MiniPI | Proporciones correctas (figura 1) ✔ |

Falta probarlo en CoppeliaSim. En particular: creación del cono (`primitiveshape_cone`), panel simUI, rendimiento de la animación de 140 segmentos y colores dentro de las formas agrupadas.

# 8. Pendientes

| ID | Pendiente |
|---|---|
| P‑10 | Confirmar la ubicación del pulsador, del conector y de los LED. Se ubicaron en la cara plana del lado del NEMA17 según el CAD; el usuario mencionó un pulsador "atrás" |
| P‑11 | Confirmar el alto del MiniPI, el diámetro de rueda y la trocha (estimados de video) |
| P‑12 | Si hace falta, modelar el campo de visión de 2° del TFMini‑S con varios rayos (puntos fantasma en bordes) |
