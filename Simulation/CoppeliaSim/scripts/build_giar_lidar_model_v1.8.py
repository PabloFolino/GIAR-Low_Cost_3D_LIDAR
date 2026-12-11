#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Constructor del modelo para CoppeliaSim EDU
 Archivo : build_giar_lidar_model_v1.8.py     Versión: 1.8   Fecha: 12/12/2026
 v1.8: el FRENTE del LIDAR es el extremo redondeado de la base: dos LED (naranja arriba,
       rojo abajo) en el centro de ese extremo (los "circulitos grises" del CAD); con los
       dos ejes en 0 el láser apunta hacia los LED, paralelo al piso (la torreta se monta
       girada 90° respecto del CAD). El modelo se coloca con el frente hacia +Y del mundo
       (--yaw -90 por defecto), así el haz en 0/0 sigue yendo a +Y de la escena. Usa
       esp32_virtual_v1.6.lua (Hall en su posición, inicialización). Modelo v1.4, escenas v1.3.
 v1.7: pulsador, traba PUSH-OPEN, ficha de alimentación (14-20 V) y dos LED verdes
       ubicados según las vistas de Rhino (SIM-005 P-10 cerrado); 0/0 = láser hacia +Y
       (adelante, como en Rhino); POZO de 0,6 x 0,6 x 0,25 m en el piso, delante del LIDAR
       en (0; 1,2) m, para probar la detección de bordes (SIM-006); usa esp32_virtual_v1.6.lua
       (barrido embebido DISP 03). Guarda GIAR_LIDAR_Virtual_v1.4.ttm y la escena v1.2.
 v1.6: correa GT2 de 140 dientes animada entre la polea 20T del NEMA17 y la 125T;
       pulsador, conector y dos LED en la cara del NEMA17; colores como el CAD;
       escena grande POR DEFECTO: 10 x 10 m, paredes de 1,8 m sin techo, LIDAR en el
       centro, columnas, mesa, silla, pino, pelota, cubo y MiniPI con su forma real
       (minipi_recorrido_v1.1.lua); panel de control de motores (esp32_virtual_v1.4.lua).
 v1.5: --solo-escena grande|prueba agrega sólo el entorno (sin volver a construir el
       LIDAR) a la escena abierta; muestra un resumen de los objetos creados y los
       errores de cada parte en lugar de cortar todo.
 v1.4: inserta esp32_virtual_v1.3.lua (modelo de tiempos, SIM-004); fija el paso de
       simulación en 5 ms y el modo tiempo real; nueva opción --escena-grande: salón
       de 10 x 8 x 3 m con puerta, columnas, mesa, estantería y un robot MiniPI
       (UTN-FRBA) que recorre un rectángulo a 0,05 m/s (minipi_recorrido_v1.0.lua).
 v1.3: inserta esp32_virtual_v1.2.lua (sentido de giro confirmado, límites de inclinación).
 v1.2: usa sim.createShape (API actual); sim.createMeshShape sólo como respaldo.
 v1.1: mensajes de progreso, verificación del puerto 23000, timeout de conexión
       con diagnóstico claro y opción --diagnostico.
--------------------------------------------------------------------------------
 Construye el LIDAR virtual dentro de CoppeliaSim (que debe estar abierto) por
 medio de la ZeroMQ Remote API, y guarda el modelo (.ttm) y, opcionalmente, una
 escena de prueba (.ttt).

   Jerarquía creada (dimensiones reales, ver SIM-001 Análisis del repositorio):
     GIAR_LIDAR_Virtual            (base del modelo, en el piso; script ESP32 virtual)
      ├─ Base_Fija                 (Apoya_base_ver19 + Base_ver18 + rodamiento central + imán)
      ├─ Tapa_Base                 (Tapa_de_base_ver22, semitransparente)
      ├─ NEMA17_42HB34F08AB        (42,3 x 42,3 x 34 mm, en x = 57,8 mm)
      │   └─ Junta_Eje_NEMA17 ─ Polea_GT2_20T     (sólo visual, gira 6,25 x la torreta)
      └─ Junta_Giro  (eje Z, en el centro)       <- NEMA17 + correa GT2 20T/125T
          ├─ Torreta                (polea 125T, base, MCU, driver, micromotor, tapa, Hall)
          ├─ Cubierta               (semitransparente)
          └─ Junta_Inclinacion (eje X, z = 138 mm)  <- micromotor 18°/paso, 118,067:1
              ├─ Cabezal            (tubo soporte LIDAR, eje, imán)
              ├─ TFMini_S           (cuerpo del sensor)
              └─ TFMini_S_Rayo      (sensor de proximidad tipo rayo, 0,1..12 m, +Y)

 Requisitos:  pip install coppeliasim-zmqremoteapi-client numpy
 Uso:
   1) Abrir CoppeliaSim EDU (escena vacía).
   2) python build_giar_lidar_model_v1.8.py                    (LIDAR + escena grande con MiniPI)
      python build_giar_lidar_model_v1.8.py --escena-prueba      (habitación chica de prueba)
      python build_giar_lidar_model_v1.8.py --sin-escena         (sólo el LIDAR)
      (sólo probar la conexión: python build_giar_lidar_model_v1.8.py --diagnostico)
   3) Se guardan ../models/GIAR_LIDAR_Virtual_v1.4.ttm y ../scenes/GIAR_LIDAR_Escena_*_v1.3.ttt
================================================================================
"""
import argparse, csv, math, os, socket, struct, sys, threading, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIMROOT = os.path.abspath(os.path.join(HERE, '..'))
MESHES = os.path.join(SIMROOT, 'meshes')
LUA = os.path.join(HERE, 'esp32_virtual_v1.6.lua')
LUA_MINIPI = os.path.join(HERE, 'minipi_recorrido_v1.1.lua')
DT = 0.005                 # paso de simulación recomendado [s] (SIM-004)
MM = 0.001

H_TILT = 0.138             # eje de inclinación [m]
LENS_Y = 0.0105            # cara del TFMini-S [m]
NEMA_X = 0.0578            # distancia entre centros de la correa [m] (derivado)
# Correa GT2 de 6 mm (zona dentada de la polea 125T: z = 75..82 mm). Radios a la línea media.
BELT = dict(R=0.0400, r=0.0066, D=NEMA_X, Z=0.0785, N=140, ancho=0.006, espesor=0.0014)

# Colores por pieza, tomados del CAD del equipo (video lidar_small.mp4): base verde
# translúcida, polea 125T negra, aro cian, cubierta transparente, soportes amarillos.
GRIS, METAL, CIAN, AMARILLO = [0.88, 0.88, 0.90], [0.72, 0.72, 0.75], [0.15, 0.82, 0.88], [0.95, 0.78, 0.10]
FILE_COLORS = {
    'Apoya_base_ver19.stl': ([0.94, 0.94, 0.94], None),
    'Base_ver18.stl': ([0.90, 0.90, 0.92], None),
    'Tapa_de_base_ver22.stl': ([0.30, 0.85, 0.45], 0.55),
    'Perfil_Rodamiento_central.stl': (METAL, None),
    'Perfil_Iman_neodinio.stl': (METAL, None), 'Perfil_Iman_neodinio_2.stl': (METAL, None),
    'Perfil_polea_2GT-125d-6mm.stl': ([0.12, 0.12, 0.12], None),
    'Perfil_base_lidar.stl': (CIAN, None),
    'Perfil_traba_ruleman.stl': ([0.45, 0.45, 0.48], None),
    'Perfil_Sensor_efecto_hall.stl': ([0.1, 0.1, 0.1], None), 'Perfil_Sensor_efecto_hall_2.stl': ([0.1, 0.1, 0.1], None),
    'Driver_motor.stl': ([0.45, 0.20, 0.70], None),
    'Perfil_MCU.stl': ([0.10, 0.12, 0.14], None),
    'Perfil_cubierta_lidar.stl': ([0.86, 0.90, 0.95], 0.75),
    'Perfil_motor_pazo_a_pazo.stl': (METAL, None),
    'Soporte_motor_lateral.stl': (AMARILLO, None), 'Soporte_motor_lateral_espejado.stl': (AMARILLO, None),
    'Perfil_tapa_lidar.stl': (GRIS, None),
    'Perfil_tapa_motor_paso_a_paso.stl': (CIAN, None),
    'Perfil_Rodamiento_Lidar.stl': (METAL, None), 'Perfil_Rodamiento_Lidar_2.stl': (METAL, None),
    'Perfil_eje_motor_paso_a_paso.stl': (METAL, None),
    'Perfil_soporte_lidar.stl': ([0.86, 0.90, 0.95], 0.45),
    'Perfil_sensor_lidar.stl': ([0.13, 0.13, 0.15], None),
}


def belt_point(s, R=BELT['R'], r=BELT['r'], D=BELT['D']):
    """Igual que beltPoint() de esp32_virtual_v1.4.lua: (x, y, rumbo) a la distancia s."""
    beta = math.asin((R - r) / D); Ls = math.sqrt(D * D - (R - r) ** 2); au = math.pi / 2 - beta
    LA, LC = R * (math.pi + 2 * beta), r * (math.pi - 2 * beta)
    L = LA + 2 * Ls + LC
    s %= L
    if s < LA:
        a = au + s / R; return R * math.cos(a), R * math.sin(a), a + math.pi / 2
    s -= LA
    if s < Ls:
        x0, y0, x1, y1 = R * math.cos(-au), R * math.sin(-au), D + r * math.cos(-au), r * math.sin(-au)
        f = s / Ls; return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, math.atan2(y1 - y0, x1 - x0)
    s -= Ls
    if s < LC:
        a = -au + s / r; return D + r * math.cos(a), r * math.sin(a), a + math.pi / 2
    s -= LC
    x0, y0, x1, y1 = D + r * math.cos(au), r * math.sin(au), R * math.cos(au), R * math.sin(au)
    f = s / Ls; return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, math.atan2(y1 - y0, x1 - x0)


def belt_length(R=BELT['R'], r=BELT['r'], D=BELT['D']):
    beta = math.asin((R - r) / D)
    return R * (math.pi + 2 * beta) + 2 * math.sqrt(D * D - (R - r) ** 2) + r * (math.pi - 2 * beta)

COLORS = {
    'fija': [0.62, 0.62, 0.62], 'fija_transp': [0.80, 0.85, 0.80],
    'torreta': [0.16, 0.50, 0.75], 'torreta_transp': [0.62, 0.83, 0.90],
    'cabezal': [0.88, 0.48, 0.22], 'cabezal_sensor': [0.10, 0.10, 0.10],
}


# ----------------------------------------------------------------- utilidades
def read_stl(path):
    with open(path, 'rb') as f:
        data = f.read()
    n = struct.unpack('<I', data[80:84])[0]
    if 84 + 50 * n == len(data):
        rec = np.frombuffer(data[84:84 + 50 * n], dtype=np.dtype([('n', '<3f4'), ('v', '<9f4'), ('a', '<u2')]))
        v = rec['v'].reshape(-1, 3).astype(np.float64)
    else:   # STL ASCII
        v = np.array([[float(x) for x in l.split()[1:4]] for l in data.decode(errors='ignore').splitlines()
                      if l.strip().startswith('vertex')])
    uv, idx = np.unique(np.round(v, 5), axis=0, return_inverse=True)
    return uv * MM, idx.reshape(-1).astype(np.int64)


class Builder:
    def __init__(self, sim):
        self.sim = sim

    def _try(self, *fns):
        err = None
        for fn in fns:
            try:
                return fn()
            except Exception as e:   # distintas versiones de CoppeliaSim
                err = e
        raise err

    def mesh(self, path, color, transp=None):
        s = self.sim
        v, i = read_stl(path)
        vl, il = v.reshape(-1).tolist(), i.tolist()
        h = self._try(lambda: s.createShape(0, math.radians(25), vl, il),
                      lambda: s.createShape(0, math.radians(25), vl, il, [], [], None, None),
                      lambda: s.createMeshShape(0, math.radians(25), vl, il))
        self.color(h, color, transp)
        return h

    def color(self, h, rgb, transp=None):
        s = self.sim
        try:
            s.setShapeColor(h, None, s.colorcomponent_ambient_diffuse, rgb)
            if transp is not None:
                s.setShapeColor(h, None, s.colorcomponent_transparency, [transp])
        except Exception:
            pass

    def prim(self, kind, size, pos, color, parent=-1, alias=None, ori=None):
        s = self.sim
        t = {'box': 'primitiveshape_cuboid', 'cyl': 'primitiveshape_cylinder', 'sph': 'primitiveshape_spheroid',
             'cone': 'primitiveshape_cone'}[kind]
        h = self._try(lambda: s.createPrimitiveShape(getattr(s, t), size, 0),
                      lambda: s.createPureShape({'box': 0, 'sph': 1, 'cyl': 2, 'cone': 3}[kind], 16, size, 0.1, None))
        s.setObjectPosition(h, -1, pos)
        if ori:
            s.setObjectOrientation(h, -1, ori)
        self.color(h, color)
        if parent != -1:
            s.setObjectParent(h, parent, True)
        if alias:
            self.alias(h, alias)
        return h

    def alias(self, h, name):
        s = self.sim
        self._try(lambda: s.setObjectAlias(h, name), lambda: s.setObjectName(h, name))

    def static(self, h, detectable):
        """Forma estática, no respondable; 'detectable' define si la ve el TFMini-S."""
        s = self.sim
        for fn in (lambda: s.setObjectInt32Param(h, s.shapeintparam_static, 1),
                   lambda: s.setObjectInt32Param(h, s.shapeintparam_respondable, 0)):
            try:
                fn()
            except Exception:
                pass
        try:
            det = getattr(s, 'objectspecialproperty_detectable', None)
            if det is None:
                det = s.objectspecialproperty_detectable_all
            props = (s.objectspecialproperty_collidable | s.objectspecialproperty_measurable | det) if detectable else 0
            s.setObjectSpecialProperty(h, props)
        except Exception:
            try:
                s.setBoolProperty(h, 'detectable', bool(detectable))
            except Exception:
                pass

    def group(self, hs, alias, parent):
        s = self.sim
        h = hs[0] if len(hs) == 1 else s.groupShapes(hs)
        self.alias(h, alias)
        s.setObjectParent(h, parent, True)
        self.static(h, False)
        return h

    def joint(self, alias, pos, ori, parent):
        s = self.sim
        mode = getattr(s, 'jointmode_kinematic', None)
        if mode is None:
            mode = s.jointmode_passive
        h = s.createJoint(s.joint_revolute_subtype, mode, 0, [0.03, 0.006])
        s.setObjectPosition(h, -1, pos)
        s.setObjectOrientation(h, -1, ori)
        try:
            s.setObjectInt32Param(h, s.jointintparam_motor_enabled, 0)
        except Exception:
            pass
        s.setJointInterval(h, True, [0, 2 * math.pi])      # cíclica (sin límites)
        self.alias(h, alias)
        s.setObjectParent(h, parent, True)
        return h

    def script(self, base, path=None, alias='ESP32_Virtual', code=None):
        s = self.sim
        if code is None:
            code = open(path or LUA, encoding='utf-8').read()
        try:     # CoppeliaSim >= 4.6: los scripts son objetos
            sh = s.createScript(s.scripttype_simulation, code, 0, 'lua')
            s.setObjectParent(sh, base, True)
            self.alias(sh, alias)
            return sh
        except Exception:
            sh = s.addScript(s.scripttype_childscript)
            s.setScriptStringParam(sh, s.scriptstringparam_text, code)
            s.associateScriptWithObject(sh, base)
            return sh


def build(sim, args):
    B = Builder(sim)
    rows = list(csv.reader(open(os.path.join(MESHES, 'meshes_manifest_v1.0.csv'), encoding='utf-8'), delimiter=';'))[1:]
    by_link = {}
    for r in rows:
        by_link.setdefault(r[1], []).append(r[0])

    base = sim.createDummy(0.02)
    B.alias(base, 'GIAR_LIDAR_Virtual')
    try:
        sim.setModelProperty(base, 0)                        # marca como modelo
    except Exception:
        pass

    def load(link):
        hs = []
        for f in by_link.get(link, []):
            print('  malla', f, flush=True)
            col, tr = FILE_COLORS.get(f, (COLORS[link], 0.65 if 'transp' in link else None))
            hs.append(B.mesh(os.path.join(MESHES, f), col, tr))
        return hs

    print('Base fija...', flush=True)
    B.group(load('fija'), 'Base_Fija', base)
    for h in load('fija_transp'):
        B.group([h], 'Tapa_Base', base)
    nema = B.prim('box', [0.0423, 0.0423, 0.034], [NEMA_X, 0, 0.048], [0.15, 0.15, 0.15], base, 'NEMA17_42HB34F08AB')
    B.static(nema, False)
    zb = BELT['Z']
    jn = B.joint('Junta_Eje_NEMA17', [NEMA_X, 0, zb], [0, 0, 0], base)
    eje = B.prim('cyl', [0.005, 0.005, zb - 0.065], [NEMA_X, 0, (0.065 + zb) / 2], METAL, jn, 'Eje_NEMA17')
    pul = B.prim('cyl', [0.0120, 0.0120, 0.0065], [NEMA_X, 0, zb], AMARILLO, jn, 'Polea_GT2_20T')
    fl1 = B.prim('cyl', [0.0160, 0.0160, 0.0008], [NEMA_X, 0, zb - 0.0037], AMARILLO, pul, 'Polea_GT2_20T_Pestana_1')
    fl2 = B.prim('cyl', [0.0160, 0.0160, 0.0008], [NEMA_X, 0, zb + 0.0037], AMARILLO, pul, 'Polea_GT2_20T_Pestana_2')
    cubo = B.prim('cyl', [0.0140, 0.0140, 0.0060], [NEMA_X, 0, zb + 0.0071], AMARILLO, pul, 'Polea_GT2_20T_Cubo')
    mark = B.prim('box', [0.006, 0.002, 0.0010], [NEMA_X + 0.004, 0, zb + 0.0106], [0.9, 0.1, 0.1], pul, 'Marca_Polea')
    for h in (eje, pul, fl1, fl2, cubo, mark):
        B.static(h, False)

    print('Correa GT2...', flush=True)
    corr = sim.createDummy(0.005); B.alias(corr, 'Correa_GT2'); sim.setObjectParent(corr, base, True)
    L = belt_length(); paso = L / BELT['N']
    for i in range(BELT['N']):
        x, y, hd = belt_point(i * paso)
        col = [0.92, 0.92, 0.92] if i == 0 else ([0.07, 0.07, 0.07] if i % 2 == 0 else [0.20, 0.20, 0.20])
        h = B.prim('box', [paso * 0.98, BELT['espesor'], BELT['ancho']], [x, y, zb], col, corr,
                   f'Correa_GT2_Seg_{i + 1:03d}', ori=[0, 0, hd])
        B.static(h, False)
    print(f'  {BELT["N"]} segmentos, largo {L * 1000:.1f} mm (GT2 de {BELT["N"] * 2} mm aprox.)', flush=True)

    print('Pulsador, traba, ficha y LED (vistas de Rhino)...', flush=True)
    # Cara plana +X (lado del NEMA17), vista desde +X: Y a la derecha, Z arriba (medido en Rhino).
    xf = 0.0800
    eje_x = [0, math.pi / 2, 0]                 # cilindro con su eje a lo largo de X
    for name, kind, size, pos, col, ori in (
            ('Pulsador_Aro', 'cyl', [0.0100, 0.0100, 0.0020], [xf + 0.0010, 0.0250, 0.0400], [0.95, 0.95, 0.95], eje_x),
            ('Pulsador_Capuchon', 'cyl', [0.0075, 0.0075, 0.0040], [xf + 0.0030, 0.0250, 0.0400], [0.85, 0.08, 0.08], eje_x),
            ('Traba_Push_Open', 'box', [0.0020, 0.0150, 0.0150], [xf + 0.0010, -0.0015, 0.0270], [0.80, 0.80, 0.82], None),
            ('Ficha_Alimentacion_14_20V', 'cyl', [0.0107, 0.0107, 0.0010], [xf + 0.0005, 0.0234, 0.0084], [0.05, 0.05, 0.05], eje_x),
            ('Ficha_Alimentacion_Pin', 'cyl', [0.0020, 0.0020, 0.0015], [xf + 0.0010, 0.0234, 0.0084], [0.75, 0.75, 0.75], eje_x),
            ('Orificio_3mm', 'cyl', [0.0030, 0.0030, 0.0010], [xf + 0.0005, -0.0270, 0.0100], [0.05, 0.05, 0.05], eje_x)):
        h = B.prim(kind, size, pos, col, base, name, ori)
        B.static(h, False)
    # v1.8: dos LED de 5 mm en el CENTRO del extremo redondeado (-X del CAD = FRENTE del LIDAR),
    # donde el CAD tiene los dos agujeros grises: naranja arriba y rojo abajo.
    cx, r_b = 0.005, 0.050
    for name, z, col in (('LED_Naranja', 0.048, [1.0, 0.50, 0.0]), ('LED_Rojo', 0.013, [0.95, 0.05, 0.05])):
        h = B.prim('sph', [0.0055, 0.0055, 0.0055], [cx - r_b - 0.0005, 0.0, z], col, base, name)
        B.static(h, False)

    print('Torreta...')
    jp = B.joint('Junta_Giro', [0, 0, 0.0867], [0, 0, 0], base)
    B.group(load('torreta'), 'Torreta', jp)
    for h in load('torreta_transp'):
        B.group([h], 'Cubierta', jp)

    print('Cabezal...')
    jt = B.joint('Junta_Inclinacion', [0, 0, H_TILT], [0, math.pi / 2, 0], jp)   # eje Z de la junta = +X
    B.group(load('cabezal'), 'Cabezal', jt)
    B.group(load('cabezal_sensor'), 'TFMini_S', jt)
    for name, xo, col in (('TFMini_S_Lente_Emisor', -0.0055, [0.15, 0.2, 0.85]), ('TFMini_S_Lente_Receptor', 0.0055, [0.85, 0.1, 0.1])):
        h = B.prim('cyl', [0.009, 0.009, 0.0006], [xo, LENS_Y - 0.0003, H_TILT], col, jt, name, [math.pi / 2, 0, 0])
        B.static(h, False)

    print('Sensor TFMini-S (rayo)...')
    opts = 1                                       # bit0: manejado explícitamente por el script
    ip = [0, 0, 0, 0, 1, 1, 0, 0]
    fp = [0.0, 12.0, 0.01, 0.01, 0.01, 0.01, 0.0, 0.01, 0.01, 0.0, 0.0, 0.0, 0.004, 0.0, 0.0]
    try:
        sen = sim.createProximitySensor(sim.proximitysensor_ray_subtype, 16, opts, ip, fp)
    except Exception:
        sen = sim.createProximitySensor(20, 16, opts, ip, fp)   # 20 = tipo rayo
    sim.setObjectPosition(sen, -1, [0, LENS_Y, H_TILT])
    sim.setObjectOrientation(sen, -1, [-math.pi / 2, 0, 0])   # eje Z del sensor = +Y (haz)
    B.alias(sen, 'TFMini_S_Rayo')
    sim.setObjectParent(sen, jt, True)
    # v1.8: la torreta se monta girada +90° respecto del CAD para que, con la junta en 0, el láser
    # apunte al frente (-X del CAD, hacia los LED). El eje de giro (Z) no cambia.
    sim.setObjectOrientation(jp, base, [0, 0, math.pi / 2])

    print('Script ESP32 virtual...')
    B.script(base)
    if args.x or args.y or args.yaw:
        sim.setObjectPosition(base, -1, [args.x, args.y, 0])
        sim.setObjectOrientation(base, -1, [0, 0, math.radians(args.yaw)])
    return base


def test_room(sim):
    """Misma habitación que el banco de pruebas mock_coppelia_esp32_v1.0.py."""
    B = Builder(sim)
    room = sim.createDummy(0.01); B.alias(room, 'Habitacion_Prueba')
    x0, x1, y0, y1, z1, e = -2.0, 3.0, -1.5, 2.5, 2.4, 0.05
    walls = [('Pared_X+', [e, y1 - y0, z1], [x1 + e / 2, (y0 + y1) / 2, z1 / 2]),
             ('Pared_X-', [e, y1 - y0, z1], [x0 - e / 2, (y0 + y1) / 2, z1 / 2]),
             ('Pared_Y+', [x1 - x0, e, z1], [(x0 + x1) / 2, y1 + e / 2, z1 / 2]),
             ('Pared_Y-', [x1 - x0, e, z1], [(x0 + x1) / 2, y0 - e / 2, z1 / 2]),
             ('Techo', [x1 - x0, y1 - y0, e], [(x0 + x1) / 2, (y0 + y1) / 2, z1 + e / 2]),
             ('Piso', [x1 - x0, y1 - y0, e], [(x0 + x1) / 2, (y0 + y1) / 2, -e / 2]),
             ('Caja_1', [0.6, 0.6, 0.9], [1.1, 1.5, 0.45]),
             ('Caja_2', [0.6, 0.8, 1.5], [-1.3, -0.2, 0.75])]
    for name, size, pos in walls:
        col = [0.85, 0.82, 0.7] if name.startswith('Caja') else [0.9, 0.9, 0.92]
        h = B.prim('box', size, pos, col, room, name)
        B.static(h, True)
        if name in ('Techo', 'Pared_Y-'):
            B.color(h, col, 0.85)     # casi transparentes para ver el interior
    return room


POZO = dict(x0=-0.30, x1=0.30, y0=0.90, y1=1.50, prof=0.25)   # igual que mock_coppelia_esp32_v1.4.py


def big_room(sim):
    """Escena grande: 10 x 10 m (x, y de -5 a 5 m), paredes de 1,8 m sin techo, LIDAR en el
    centro. Misma geometría básica que mock_coppelia_esp32_v1.3.py --escena grande."""
    B = Builder(sim)
    room = sim.createDummy(0.01); B.alias(room, 'Escena_Grande')
    S, H, e = 5.0, 1.8, 0.10
    pared, piso = [0.93, 0.92, 0.88], [0.62, 0.60, 0.56]
    madera, metal, verde = [0.62, 0.45, 0.30], [0.35, 0.35, 0.38], [0.10, 0.42, 0.15]
    g0, g1 = 1.0, 2.0                       # puerta (hueco) en la pared x = -5 m, y = 1..2 m
    items = [
    ]
    # v1.7: piso de 0,30 m de espesor partido en 4 losas alrededor de un POZO (SIM-006)
    px0, px1, py0, py1, prof, ep = POZO['x0'], POZO['x1'], POZO['y0'], POZO['y1'], POZO['prof'], 0.30
    L = S + e
    items += [
        ('Piso_Oeste', 'box', [px0 + L, 2 * L, ep], [(-L + px0) / 2, 0, -ep / 2], piso, None),
        ('Piso_Este', 'box', [L - px1, 2 * L, ep], [(px1 + L) / 2, 0, -ep / 2], piso, None),
        ('Piso_Sur', 'box', [px1 - px0, py0 + L, ep], [(px0 + px1) / 2, (-L + py0) / 2, -ep / 2], piso, None),
        ('Piso_Norte', 'box', [px1 - px0, L - py1, ep], [(px0 + px1) / 2, (py1 + L) / 2, -ep / 2], piso, None),
        ('Pozo_Fondo', 'box', [px1 - px0, py1 - py0, ep - prof], [(px0 + px1) / 2, (py0 + py1) / 2, -prof - (ep - prof) / 2],
         [0.30, 0.22, 0.18], None),
    ]
    items += [
        ('Pared_X+', 'box', [e, 2 * S + 2 * e, H], [S + e / 2, 0, H / 2], pared, None),
        ('Pared_Y+', 'box', [2 * S, e, H], [0, S + e / 2, H / 2], pared, None),
        ('Pared_Y-', 'box', [2 * S, e, H], [0, -S - e / 2, H / 2], pared, None),
        ('Pared_X-_a', 'box', [e, g0 + S + e, H], [-S - e / 2, (g0 - S - e) / 2, H / 2], pared, None),
        ('Pared_X-_b', 'box', [e, S + e - g1, H], [-S - e / 2, (g1 + S + e) / 2, H / 2], pared, None),
        ('Columna_1', 'cyl', [0.35, 0.35, H], [3.0, -3.0, H / 2], [0.80, 0.80, 0.80], None),
        ('Columna_2', 'cyl', [0.35, 0.35, H], [-3.5, 3.5, H / 2], [0.80, 0.80, 0.80], None),
        ('Mesa_Tapa', 'box', [1.4, 0.8, 0.04], [-2.8, -2.6, 0.73], madera, None),
        ('Silla_Asiento', 'box', [0.45, 0.45, 0.04], [-2.8, -1.85, 0.45], metal, None),
        ('Silla_Respaldo', 'box', [0.45, 0.04, 0.45], [-2.8, -1.64, 0.695], metal, None),
        ('Pino_Tronco', 'cyl', [0.12, 0.12, 0.40], [-1.5, 4.4, 0.20], [0.40, 0.25, 0.12], None),
        ('Pino_Copa_1', 'cone', [0.90, 0.90, 0.60], [-1.5, 4.4, 0.40 + 0.30], verde, None),
        ('Pino_Copa_2', 'cone', [0.70, 0.70, 0.55], [-1.5, 4.4, 0.75 + 0.275], verde, None),
        ('Pino_Copa_3', 'cone', [0.48, 0.48, 0.50], [-1.5, 4.4, 1.10 + 0.25], verde, None),
        ('Pelota', 'sph', [0.40, 0.40, 0.40], [1.8, -2.2, 0.20], [0.90, 0.15, 0.10], None),
        ('Cubo', 'box', [0.50, 0.50, 0.50], [-2.5, 1.2, 0.25], [0.95, 0.75, 0.10], None),
    ]
    for lx in (-3.45, -2.15):
        for ly in (-2.95, -2.25):
            items.append((f'Mesa_Pata_{len(items)}', 'box', [0.05, 0.05, 0.71], [lx, ly, 0.355], madera, None))
    for lx in (-3.0, -2.6):
        for ly in (-2.05, -1.65):
            items.append((f'Silla_Pata_{len(items)}', 'box', [0.03, 0.03, 0.43], [lx, ly, 0.215], metal, None))
    for name, kind, size, pos, col, tr in items:
        h = B.prim(kind, size, pos, col, room, name)
        B.static(h, True)
        if tr is not None:
            B.color(h, col, tr)
    return room


def minipi(sim, escala=1.0):
    """Robot MiniPI (UTN-FRBA) según los fotogramas del video minipi.mp4: carcasa azul con dos
    "ojos" (sonar) al frente, ruedas blancas grandes a los costados, chasis blanco, placa base
    amarilla, PCB verde arriba con batería LiPo y cables. Huella 100 x 100 mm (paper).
    Medidas de detalle ESTIMADAS de las imágenes: alto ~115 mm, ruedas Ø52 x 10 mm, trocha 94 mm."""
    B = Builder(sim)
    k = escala
    azul, blanco, gris, negro = [0.10, 0.22, 0.85], [0.95, 0.95, 0.95], [0.6, 0.6, 0.62], [0.06, 0.06, 0.06]
    base = sim.createDummy(0.01); B.alias(base, 'MiniPI')

    def P(kind, size, pos, col, alias, parent=None, ori=None):
        h = B.prim(kind, [v * k for v in size], [v * k for v in pos], col, parent if parent is not None else base, alias, ori)
        B.static(h, True)
        return h

    RW, YW = 0.026, 0.047                                       # radio de rueda y posición lateral
    P('box', [0.100, 0.078, 0.003], [0, 0, 0.0095], [0.95, 0.80, 0.10], 'MiniPI_Placa_Base')
    P('box', [0.070, 0.070, 0.036], [0, 0, 0.029], blanco, 'MiniPI_Chasis')
    for sy, lado in ((1, 'Izq'), (-1, 'Der')):
        P('cyl', [0.022, 0.022, 0.030], [-0.005, sy * 0.026, RW], [0.85, 0.85, 0.82], f'MiniPI_Motor_{lado}',
          ori=[math.pi / 2, 0, 0])
        j = B.joint(f'MiniPI_Junta_Rueda_{lado}', [0.005 * k, sy * YW * k, RW * k], [math.pi / 2, 0, 0], base)
        P('cyl', [2 * RW, 2 * RW, 0.010], [0.005, sy * YW, RW], blanco, f'MiniPI_Rueda_{lado}', parent=j,
          ori=[math.pi / 2, 0, 0])
        P('cyl', [0.012, 0.012, 0.012], [0.005, sy * YW, RW], gris, f'MiniPI_Cubo_Rueda_{lado}', parent=j,
          ori=[math.pi / 2, 0, 0])
        for i in range(5):                                      # agujeros de los 5 rayos
            a = 2 * math.pi * i / 5
            P('cyl', [0.009, 0.009, 0.011], [0.005 + 0.016 * math.cos(a), sy * YW, RW + 0.016 * math.sin(a)],
              [0.25, 0.25, 0.27], f'MiniPI_Rayo_{lado}_{i + 1}', parent=j, ori=[math.pi / 2, 0, 0])
    P('sph', [0.012, 0.012, 0.012], [-0.040, 0, 0.006], gris, 'MiniPI_Rueda_Loca')
    P('box', [0.100, 0.100, 0.048], [0, 0, 0.072], azul, 'MiniPI_Carcasa')
    for sy, nombre in ((0.016, 'Izq'), (-0.016, 'Der')):        # "ojos": transductores del sonar
        P('cyl', [0.016, 0.016, 0.004], [0.051, sy, 0.080], negro, f'MiniPI_Ojo_{nombre}', ori=[0, math.pi / 2, 0])
        P('cyl', [0.010, 0.010, 0.002], [0.0535, sy, 0.080], [0.75, 0.75, 0.78], f'MiniPI_Ojo_{nombre}_Malla',
          ori=[0, math.pi / 2, 0])
    P('box', [0.002, 0.012, 0.004], [0.0505, 0, 0.064], negro, 'MiniPI_Boca')
    P('cyl', [0.014, 0.014, 0.0015], [0.030, 0.0505, 0.084], [0.20, 0.70, 0.30], 'MiniPI_Numero', ori=[math.pi / 2, 0, 0])
    for i, x in enumerate((-0.020, -0.035)):
        P('cyl', [0.008, 0.008, 0.0015], [x, 0.0505, 0.060], negro, f'MiniPI_Ventilacion_{i + 1}', ori=[math.pi / 2, 0, 0])
    P('box', [0.096, 0.096, 0.0016], [0, 0, 0.0968], [0.10, 0.45, 0.20], 'MiniPI_PCB')
    P('box', [0.055, 0.030, 0.016], [-0.008, 0.005, 0.1056], [0.80, 0.82, 0.85], 'MiniPI_Bateria_LiPo')
    P('box', [0.012, 0.010, 0.008], [0.028, -0.020, 0.1016], [0.85, 0.10, 0.10], 'MiniPI_Conector')
    P('box', [0.012, 0.012, 0.010], [0.030, 0.020, 0.1026], [0.15, 0.40, 0.90], 'MiniPI_Alarma_Bateria')
    P('cyl', [0.004, 0.004, 0.040], [0.020, -0.028, 0.118], [0.85, 0.15, 0.10], 'MiniPI_Cable_Rojo', ori=[0, 0.6, 0.3])
    P('cyl', [0.004, 0.004, 0.040], [0.022, -0.033, 0.116], negro, 'MiniPI_Cable_Negro', ori=[0, 0.5, 0.5])
    code = open(LUA_MINIPI, encoding='utf-8').read()
    if k != 1.0:
        code = code.replace('WHEEL_R    = 0.026', f'WHEEL_R    = {0.026 * k:.4f}').replace(
            'TROCHA     = 0.094', f'TROCHA     = {0.094 * k:.4f}')
    B.script(base, alias='MiniPI_Recorrido', code=code)
    try:
        sim.setModelProperty(base, 0)
    except Exception:
        pass
    sim.setObjectPosition(base, -1, [1.5, 1.0, 0])
    return base


def configurar_simulacion(sim, dt=DT):
    """Paso de simulación de 5 ms y modo tiempo real (necesarios para tiempos realistas, SIM-004)."""
    ok_dt = ok_rt = False
    for fn in (lambda: sim.setFloatProperty(sim.handle_scene, 'timeStep', dt),
               lambda: sim.setFloatParam(sim.floatparam_simulation_time_step, dt)):
        try:
            fn(); ok_dt = True; break
        except Exception:
            pass
    for fn in (lambda: sim.setBoolProperty(sim.handle_scene, 'realtimeSimulation', True),
               lambda: sim.setBoolParam(sim.boolparam_realtime_simulation, True)):
        try:
            fn(); ok_rt = True; break
        except Exception:
            pass
    try:
        dt_real = sim.getSimulationTimeStep()
    except Exception:
        dt_real = None
    log(f'      Paso de simulación: {"OK" if ok_dt else "no se pudo fijar"}'
        f'{f" (dt = {dt_real * 1000:.0f} ms)" if dt_real else ""}; modo tiempo real: {"OK" if ok_rt else "no se pudo fijar"}')
    if not ok_dt or (dt_real and dt_real > dt + 1e-6):
        log('      Fijar a mano: panel de simulación -> "dt" = 5 ms (custom). Ver SIM-004.')


def log(msg):
    print(msg, flush=True)


AYUDA_PUERTO = """
  No hay nada escuchando en {host}:{port}. Revisar:
   1) Que CoppeliaSim esté abierto (no sólo instalado) y sin cuadros de diálogo abiertos.
   2) Que la ZeroMQ Remote API esté activa: en la consola de CoppeliaSim (abajo) al
      arrancar debe aparecer algo como 'ZMQ Remote API server starting (rpcPort=23000...)'.
      Si no aparece: menú Modules/Add-ons -> 'ZMQ remote API server' (o en versiones
      viejas Tools -> ...), o reinstalar CoppeliaSim EDU 4.6 o posterior.
   3) Que no haya otra instancia de CoppeliaSim usando el puerto (cerrar todas y abrir una).
   4) Firewall de Windows: permitir CoppeliaSim en redes privadas.
"""

AYUDA_ZMQ = """
  El puerto {port} está abierto pero CoppeliaSim no respondió en {t:.0f} s. Revisar:
   1) Que no haya un cuadro de diálogo abierto en CoppeliaSim (bloquea la API).
   2) Que la simulación esté DETENIDA o pausada sin errores.
   3) Versión del cliente: pip install -U coppeliasim-zmqremoteapi-client pyzmq cbor2
      (Python 3.14 es muy nuevo; si persiste, probar con un venv de Python 3.12).
   4) Que la versión del cliente coincida con la de CoppeliaSim (Help -> About).
"""


def conectar(host, port, timeout):
    log(f'[1/4] Verificando que CoppeliaSim escuche en {host}:{port} ...')
    try:
        socket.create_connection((host, port), timeout=3).close()
    except OSError as e:
        log(f'ERROR: no se pudo abrir {host}:{port} ({e}).' + AYUDA_PUERTO.format(host=host, port=port))
        sys.exit(1)
    log('      Puerto abierto.')
    log('[2/4] Importando el cliente ZMQ ...')
    try:
        from coppeliasim_zmqremoteapi_client import RemoteAPIClient
        import zmq
        log(f'      pyzmq {zmq.__version__}, Python {sys.version.split()[0]}')
    except ImportError as e:
        log(f'ERROR: falta un paquete ({e}). Ejecutar: pip install coppeliasim-zmqremoteapi-client pyzmq cbor2 numpy')
        sys.exit(1)
    log(f'[3/4] Conectando con la API de CoppeliaSim (timeout {timeout:.0f} s) ...')
    res = {}

    def worker():
        try:
            client = RemoteAPIClient(host, port)
            try:
                sim = client.require('sim')
            except Exception:
                sim = client.getObject('sim')
            res['ver'] = sim.getInt32Param(sim.intparam_program_full_version)
            res['client'], res['sim'] = client, sim
        except Exception as e:
            res['err'] = e
    th = threading.Thread(target=worker, daemon=True)
    th.start(); th.join(timeout)
    if th.is_alive():
        log('ERROR: sin respuesta de CoppeliaSim.' + AYUDA_ZMQ.format(port=port, t=timeout))
        os._exit(2)
    if 'err' in res:
        log(f'ERROR al hablar con CoppeliaSim: {res["err"]!r}' + AYUDA_ZMQ.format(port=port, t=timeout))
        sys.exit(3)
    v = res['ver']
    log(f'      Conectado a CoppeliaSim {v // 1000000}.{v // 10000 % 100}.{v // 100 % 100} (rev {v % 100})')
    return res['client'], res['sim']


def main():
    ap = argparse.ArgumentParser(description='Construye el GIAR LIDAR virtual en CoppeliaSim (v1.8)')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=23000, help='puerto de la ZeroMQ Remote API')
    ap.add_argument('--timeout', type=float, default=15.0, help='segundos de espera de la conexión')
    ap.add_argument('--diagnostico', action='store_true', help='sólo prueba la conexión y sale')
    ap.add_argument('--escena-prueba', action='store_true', help='agrega la habitación de prueba y guarda la escena')
    ap.add_argument('--escena-grande', action='store_true',
                    help='(por defecto) 10 x 10 m, paredes de 1,8 m, objetos y MiniPI en movimiento')
    ap.add_argument('--sin-escena', action='store_true', help='construye sólo el LIDAR')
    ap.add_argument('--escala-minipi', type=float, default=1.0,
                    help='factor de escala del MiniPI (1 = tamaño real 100 x 100 mm)')
    ap.add_argument('--solo-escena', choices=['grande', 'prueba'],
                    help='agrega sólo el entorno a la escena abierta (el LIDAR ya está construido)')
    ap.add_argument('--dt', type=float, default=DT, help='paso de simulación [s] (5 ms recomendado)')
    ap.add_argument('--x', type=float, default=0.0); ap.add_argument('--y', type=float, default=0.0)
    ap.add_argument('--yaw', type=float, default=-90.0,
                    help='rotación del modelo [°]; -90 = frente (LED) hacia +Y del mundo (por defecto)')
    ap.add_argument('--no-guardar', action='store_true')
    args = ap.parse_args()
    if not (args.escena_prueba or args.sin_escena or args.solo_escena):
        args.escena_grande = True              # v1.6: la escena grande es la opción por defecto
    log('GIAR LIDAR virtual - constructor v1.8')
    client, sim = conectar(args.host, args.port, args.timeout)
    if args.diagnostico:
        log('[4/4] Diagnóstico OK: la conexión funciona. Ejecutar sin --diagnostico para construir.')
        return
    if sim.getSimulationState() != sim.simulation_stopped:
        log('      Deteniendo la simulación en curso ...')
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(0.1)
    t0 = time.time()
    configurar_simulacion(sim, args.dt)
    if args.solo_escena:
        args.escena_grande = args.solo_escena == 'grande'
        args.escena_prueba = args.solo_escena == 'prueba'
        try:
            sim.getObject('/GIAR_LIDAR_Virtual')
            log('[4/4] El LIDAR ya está en la escena: se agrega sólo el entorno.')
        except Exception:
            log('[4/4] AVISO: no encontré /GIAR_LIDAR_Virtual en la escena abierta. Se agrega sólo el entorno;'
                ' para el LIDAR, arrastrar models/GIAR_LIDAR_Virtual_v1.4.ttm al origen.')
    else:
        log('[4/4] Construyendo el modelo ...')
        base = build(sim, args)
        if not args.no_guardar:
            os.makedirs(os.path.join(SIMROOT, 'models'), exist_ok=True)
            ttm = os.path.join(SIMROOT, 'models', 'GIAR_LIDAR_Virtual_v1.4.ttm')
            sim.saveModel(base, ttm); log('Modelo guardado: ' + ttm)
    errores = []

    def parte(nombre, fn, *a):
        log(f'{nombre} ...')
        try:
            h = fn(*a)
            n = len(sim.getObjectsInTree(h, sim.handle_all, 0)) if h is not None else 0
            log(f'      {nombre}: {n} objetos')
        except Exception as e:
            errores.append(f'{nombre}: {e!r}')
            log(f'      ERROR en {nombre}: {e!r}')
    if args.escena_prueba:
        parte('Habitación de prueba', test_room, sim)
        nombre_ttt = 'GIAR_LIDAR_Escena_Prueba_v1.3.ttt'
    elif args.escena_grande:
        parte('Escena grande 10 x 10 m', big_room, sim)
        parte(f'Robot MiniPI (escala {args.escala_minipi:g})', minipi, sim, args.escala_minipi)
        nombre_ttt = 'GIAR_LIDAR_Escena_Grande_v1.3.ttt'
    if (args.escena_prueba or args.escena_grande) and not args.no_guardar:
        os.makedirs(os.path.join(SIMROOT, 'scenes'), exist_ok=True)
        ttt = os.path.join(SIMROOT, 'scenes', nombre_ttt)
        sim.saveScene(ttt); log('Escena guardada: ' + ttt)
    if errores:
        log('Hubo errores (copiar estas líneas para el soporte):\n  ' + '\n  '.join(errores))
    log(f'Listo en {time.time() - t0:.1f} s. Inicie la simulación (Play) y conecte el cliente:\n'
        '  python ..\\..\\Python\\giar_lidar_client_v1.4.py --tcp 127.0.0.1:5005 medir')
    if args.escena_grande:
        log('  Barrido del sector del robot (ver SIM-004):\n'
            '  python ..\\..\\Python\\giar_lidar_client_v1.4.py --tcp 127.0.0.1:5005 escanear '
            '--giro -80 -25 0.5 --incl -4 0 0.5 --repetir 5 --salida minipi.ply\n'
            '  En CoppeliaSim aparece el panel "GIAR LIDAR virtual - motores" para mover los motores a mano.')


if __name__ == '__main__':
    main()
