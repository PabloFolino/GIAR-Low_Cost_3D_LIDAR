#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Constructor del modelo para CoppeliaSim EDU
 Archivo : build_giar_lidar_model_v1.3.py     Versión: 1.3   Fecha: 10/12/2026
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
   2) python build_giar_lidar_model_v1.3.py --escena-prueba
      (sólo probar la conexión: python build_giar_lidar_model_v1.3.py --diagnostico)
   3) Se guardan ../models/GIAR_LIDAR_Virtual_v1.0.ttm y ../scenes/GIAR_LIDAR_Escena_Prueba_v1.0.ttt
================================================================================
"""
import argparse, csv, math, os, socket, struct, sys, threading, time
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
SIMROOT = os.path.abspath(os.path.join(HERE, '..'))
MESHES = os.path.join(SIMROOT, 'meshes')
LUA = os.path.join(HERE, 'esp32_virtual_v1.2.lua')
MM = 0.001

H_TILT = 0.138             # eje de inclinación [m]
LENS_Y = 0.0105            # cara del TFMini-S [m]
NEMA_X = 0.0578            # distancia entre centros de la correa [m] (derivado)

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
        t = {'box': 'primitiveshape_cuboid', 'cyl': 'primitiveshape_cylinder'}[kind]
        h = self._try(lambda: s.createPrimitiveShape(getattr(s, t), size, 0),
                      lambda: s.createPureShape(0 if kind == 'box' else 2, 16, size, 0.1, None))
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

    def script(self, base):
        s = self.sim
        code = open(LUA, encoding='utf-8').read()
        try:     # CoppeliaSim >= 4.6: los scripts son objetos
            sh = s.createScript(s.scripttype_simulation, code, 0, 'lua')
            s.setObjectParent(sh, base, True)
            self.alias(sh, 'ESP32_Virtual')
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
            hs.append(B.mesh(os.path.join(MESHES, f), COLORS[link], 0.65 if 'transp' in link else None))
        return hs

    print('Base fija...', flush=True)
    B.group(load('fija'), 'Base_Fija', base)
    for h in load('fija_transp'):
        B.group([h], 'Tapa_Base', base)
    nema = B.prim('box', [0.0423, 0.0423, 0.034], [NEMA_X, 0, 0.048], [0.15, 0.15, 0.15], base, 'NEMA17_42HB34F08AB')
    B.static(nema, False)
    jn = B.joint('Junta_Eje_NEMA17', [NEMA_X, 0, 0.073], [0, 0, 0], base)
    pul = B.prim('cyl', [0.0125, 0.0125, 0.007], [NEMA_X, 0, 0.073], [0.75, 0.75, 0.75], jn, 'Polea_GT2_20T')
    mark = B.prim('box', [0.006, 0.002, 0.0072], [NEMA_X + 0.003, 0, 0.073], [0.9, 0.1, 0.1], pul, 'Marca_Polea')
    for h in (pul, mark):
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
    ap = argparse.ArgumentParser(description='Construye el GIAR LIDAR virtual en CoppeliaSim (v1.3)')
    ap.add_argument('--host', default='127.0.0.1')
    ap.add_argument('--port', type=int, default=23000, help='puerto de la ZeroMQ Remote API')
    ap.add_argument('--timeout', type=float, default=15.0, help='segundos de espera de la conexión')
    ap.add_argument('--diagnostico', action='store_true', help='sólo prueba la conexión y sale')
    ap.add_argument('--escena-prueba', action='store_true', help='agrega la habitación de prueba y guarda la escena')
    ap.add_argument('--x', type=float, default=0.0); ap.add_argument('--y', type=float, default=0.0)
    ap.add_argument('--yaw', type=float, default=0.0, help='rotación del modelo [°]')
    ap.add_argument('--no-guardar', action='store_true')
    args = ap.parse_args()
    log('GIAR LIDAR virtual - constructor v1.3')
    client, sim = conectar(args.host, args.port, args.timeout)
    if args.diagnostico:
        log('[4/4] Diagnóstico OK: la conexión funciona. Ejecutar sin --diagnostico para construir.')
        return
    if sim.getSimulationState() != sim.simulation_stopped:
        log('      Deteniendo la simulación en curso ...')
        sim.stopSimulation()
        while sim.getSimulationState() != sim.simulation_stopped:
            time.sleep(0.1)
    log('[4/4] Construyendo el modelo ...')
    t0 = time.time()
    base = build(sim, args)
    if not args.no_guardar:
        os.makedirs(os.path.join(SIMROOT, 'models'), exist_ok=True)
        ttm = os.path.join(SIMROOT, 'models', 'GIAR_LIDAR_Virtual_v1.0.ttm')
        sim.saveModel(base, ttm); log('Modelo guardado: ' + ttm)
    if args.escena_prueba:
        log('Habitación de prueba ...')
        test_room(sim)
        if not args.no_guardar:
            os.makedirs(os.path.join(SIMROOT, 'scenes'), exist_ok=True)
            ttt = os.path.join(SIMROOT, 'scenes', 'GIAR_LIDAR_Escena_Prueba_v1.0.ttt')
            sim.saveScene(ttt); log('Escena guardada: ' + ttt)
    log(f'Listo en {time.time() - t0:.1f} s. Inicie la simulación (Play) y conecte el cliente:\n'
        '  python ..\\..\\Python\\giar_lidar_client_v1.0.py --tcp 127.0.0.1:5005 medir')


if __name__ == '__main__':
    main()
