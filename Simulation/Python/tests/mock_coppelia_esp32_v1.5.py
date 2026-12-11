#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Banco de pruebas SIN CoppeliaSim
 Archivo : mock_coppelia_esp32_v1.5.py        Versión: 1.5   Fecha: 12/12/2026
 v1.5: usa esp32_virtual_v1.6.lua (Hall en su posición del CAD, inicialización 02/07-09);
       --arranque GIRO INCL fija la posición física al dar Play (para probar la inicialización).
 v1.4: usa esp32_virtual_v1.5.lua (tasa 100 Hz por defecto, tramas de barrido
       embebido DISP 03); la escena grande agrega un POZO en el piso de
       0,6 x 0,6 m y 0,25 m de profundidad centrado en (0, 1,2) m, delante del
       LIDAR (haz en +Y), igual que build_giar_lidar_model_v1.7.py.
 v1.3: usa esp32_virtual_v1.4.lua; escena grande de 10 x 10 m del constructor v1.6
       (paredes de 1,8 m sin techo, columnas, mesa, silla, pino, pelota, cubo, MiniPI).
 v1.2: usa esp32_virtual_v1.4.lua (modelo de tiempos); --perfil; --escena grande
       con el robot MiniPI (caja 100x100x85 mm) recorriendo el rectángulo de la
       escena grande a 0,05 m/s, para probar la detección de objetos en movimiento.
--------------------------------------------------------------------------------
 Ejecuta el MISMO script Lua del ESP32 virtual (esp32_virtual_v1.4.lua) dentro
 de un intérprete Lua (paquete 'lupa'), reemplazando la API de CoppeliaSim por
 una imitación mínima: dos juntas, un rayo que intersecta una habitación de
 prueba (paredes, piso, techo y dos cajas) y un reloj de simulación de 5 ms.
 Sirve para probar el cliente Python y el protocolo sin abrir el simulador.

   pip install lupa
   python mock_coppelia_esp32_v1.5.py [--puerto 5005] [--perfil firmware_optimizado]
                                      [--escena prueba|grande] [--dt 0.005]
================================================================================
"""
import argparse, math, os, socket, time
from lupa import LuaRuntime

HERE = os.path.dirname(os.path.abspath(__file__))
LUA = os.path.join(HERE, '..', '..', 'CoppeliaSim', 'scripts', 'esp32_virtual_v1.6.lua')
H_TILT, LENS = 0.138, 0.0105

# Habitación de prueba: cajas alineadas a los ejes (xmin,xmax,ymin,ymax,zmin,zmax). La sala es "hueca".
ROOM = (-2.0, 3.0, -1.5, 2.5, 0.0, 2.4)
BOXES = [(0.8, 1.4, 1.2, 1.8, 0.0, 0.9), (-1.6, -1.0, -0.6, 0.2, 0.0, 1.5)]
# Escena grande (misma geometría básica que build_giar_lidar_model_v1.4.py --escena-grande)
# Escena grande (build_giar_lidar_model_v1.6.py): 10 x 10 m, paredes de 1,8 m y SIN techo.
# En el mock el "techo" queda a 40 m (fuera del alcance de 12 m = sin blanco). Cilindros,
# conos y esferas se aproximan con cajas.
# v1.4: el interior de la "sala" llega hasta z = -0,25 (fondo del pozo); el piso real
# (z = 0) son cuatro losas de 0,25 m que rodean el pozo.
POZO = (-0.3, 0.3, 0.9, 1.5, -0.25, 0.0)          # xmin,xmax,ymin,ymax,zmin,zmax
ROOM_G = (-50.0, 50.0, -50.0, 50.0, POZO[4], 40.0)   # "afuera": más allá de 12 m = sin blanco
LOSAS = [(-50, POZO[0], -50, 50, POZO[4], 0.0), (POZO[1], 50, -50, 50, POZO[4], 0.0),
         (POZO[0], POZO[1], -50, POZO[2], POZO[4], 0.0), (POZO[0], POZO[1], POZO[3], 50, POZO[4], 0.0)]
PARED_H = 1.8
BOXES_G = [(5.0, 5.1, -5.1, 5.1, 0, PARED_H), (-5.1, 5.1, 5.0, 5.1, 0, PARED_H),
           (-5.1, 5.1, -5.1, -5.0, 0, PARED_H), (-5.1, -5.0, -5.1, 1.0, 0, PARED_H),
           (-5.1, -5.0, 2.0, 5.1, 0, PARED_H),                       # paredes (puerta y = 1..2 en x = -5)
           (2.825, 3.175, -3.175, -2.825, 0, PARED_H),               # columna 1
           (-3.675, -3.325, 3.325, 3.675, 0, PARED_H),               # columna 2
           (-3.5, -2.1, -3.0, -2.2, 0.71, 0.75),                     # tapa de la mesa
           (-3.025, -2.575, -2.075, -1.625, 0.43, 0.47),             # asiento de la silla
           (-3.025, -2.575, -1.66, -1.62, 0.47, 0.92),               # respaldo
           (-1.56, -1.44, 4.34, 4.46, 0, 0.40),                      # tronco del pino
           (-1.85, -1.15, 4.05, 4.75, 0.40, 0.75), (-1.75, -1.25, 4.15, 4.65, 0.75, 1.10),
           (-1.65, -1.35, 4.25, 4.55, 1.10, 1.50),                   # copa del pino (escalonada)
           (1.65, 1.95, -2.35, -2.05, 0.05, 0.35),                   # pelota Ø0,4 (núcleo)
           (-2.75, -2.25, 0.95, 1.45, 0, 0.5)] + LOSAS               # cubo + piso con pozo
WAYPOINTS = [(1.5, 1.0), (3.5, 1.0), (3.5, 2.5), (1.5, 2.5)]
MINIPI = (0.10, 0.10, 0.115)      # ancho, largo, alto [m] (alto estimado del video)


def minipi_pos(t, v=0.05):
    """Posición del MiniPI sobre el rectángulo (giro en el lugar ignorado en el mock)."""
    segs = list(zip(WAYPOINTS, WAYPOINTS[1:] + WAYPOINTS[:1]))
    per = sum(math.dist(a, b) for a, b in segs)
    s = (t * v) % per
    for a, b in segs:
        L = math.dist(a, b)
        if s <= L:
            f = s / L
            return a[0] + (b[0] - a[0]) * f, a[1] + (b[1] - a[1]) * f
        s -= L
    return WAYPOINTS[0]


def ray_box(o, d, b, inside=False):
    tmin, tmax, nrm = -1e18, 1e18, None
    for k in range(3):
        lo, hi = b[2 * k], b[2 * k + 1]
        if abs(d[k]) < 1e-12:
            if o[k] < lo or o[k] > hi:
                return None
            continue
        t1, t2 = (lo - o[k]) / d[k], (hi - o[k]) / d[k]
        n1 = [0, 0, 0]; n1[k] = -1 if t1 < t2 else 1
        if t1 > t2: t1, t2 = t2, t1
        if t1 > tmin: tmin, nrm = t1, list(n1)
        if t2 < tmax: tmax, nfar = t2, [-v for v in n1]
        if tmin > tmax: return None
    if inside:
        return (tmax, nfar) if tmax > 0 else None
    return (tmin, nrm) if tmin > 0 else None


class Sim:
    """Imitación mínima de la API 'sim' de CoppeliaSim usada por el script."""
    handle_world, handle_all, drawing_points, verbosity_scriptinfos = -1, -2, 0, 450
    sceneobject_script = None

    def __init__(self):
        self.t = 0.0; self.dt = 0.005; self.escena = 'prueba'; self.q = {11: 0.0, 12: 0.0, 14: 0.0}; self.last = None; self.points = 0
    def getObject(self, path): return 1
    def getObjectType(self, h): return 0
    def getObjectParent(self, h): return 1
    def getObjectsInTree(self, base, t, o): return lua.table(1, 11, 12, 13, 14)
    def getObjectAlias(self, h, o=0): return {1: b'GIAR_LIDAR_Virtual', 11: b'Junta_Giro', 12: b'Junta_Inclinacion', 13: b'TFMini_S_Rayo', 14: b'Junta_Eje_NEMA17'}[h]
    def setJointPosition(self, h, v): self.q[h] = v
    def getSimulationTime(self): return self.t
    def getSimulationTimeStep(self): return self.dt
    def addLog(self, v, s): print(s.decode('utf-8', 'replace') if isinstance(s, bytes) else s)
    def addDrawingObject(self, *a): return 99
    def addDrawingObjectItem(self, h, p): self.points += 1
    def removeDrawingObject(self, h): pass
    def _pose(self):
        p, t = self.q[11], self.q[12]
        dy, dz = math.cos(t), math.sin(t)
        d = (-dy * math.sin(p), dy * math.cos(p), dz)
        o = (-LENS * dy * math.sin(p), LENS * dy * math.cos(p), H_TILT + LENS * dz)
        return o, d
    def handleProximitySensor(self, h):
        o, d = self._pose()
        room, boxes = (ROOM, BOXES) if self.escena == 'prueba' else (ROOM_G, list(BOXES_G))
        if self.escena == 'grande':
            x, y = minipi_pos(self.t)
            w, l, h = MINIPI
            boxes.append((x - w / 2, x + w / 2, y - l / 2, y + l / 2, 0.0, h))
        best = ray_box(o, d, room, inside=True)
        for b in boxes:
            r = ray_box(o, d, b)
            if r and (best is None or r[0] < best[0]): best = r
        self.last = best if best and best[0] <= 12.0 else None
        return 1 if self.last else 0
    def readProximitySensor(self, h):
        if not self.last:
            return 0, 0, lua.table(0, 0, 0), -1, lua.table(0, 0, 1)
        dist, n = self.last
        o, d = self._pose()
        cos_i = abs(sum(a * b for a, b in zip(n, d)))
        # punto en el marco del sensor (eje Z = haz); normal expresada con componente z = cos incidencia
        return 1, dist, lua.table(0, 0, dist), 50, lua.table(0, math.sqrt(max(0, 1 - cos_i ** 2)), cos_i)
    def getObjectMatrix(self, h, rel): return lua.table(*([0] * 12))
    def multiplyVector(self, m, v): return lua.table(0, 0, 0)


class PySockets:
    """Sockets de Python expuestos con llamadas simples; el envoltorio Lua (LUA_SOCKET)
    les da la forma de LuaSocket (bind/accept/receive/send con ':')."""
    def __init__(self):
        self.objs, self.n = {}, 0
    def _add(self, o):
        self.n += 1; self.objs[self.n] = o; return self.n
    def bind(self, host, port):
        s = socket.socket(); s.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        h = host.decode() if isinstance(host, bytes) else host
        s.bind(('' if h == '*' else h, int(port))); s.listen(4); s.setblocking(False)
        return self._add(s)
    def accept(self, sid):
        try:
            c, _ = self.objs[sid].accept(); c.setblocking(False)
            c.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            return self._add(c)
        except BlockingIOError:
            return None
    def recv(self, cid, n):
        try:
            d = self.objs[cid].recv(int(n))
            return (None, b'closed', b'') if d == b'' else (d, None, None)
        except BlockingIOError:
            return None, b'timeout', b''
        except OSError:
            return None, b'closed', b''
    def send(self, cid, s):
        try:
            self.objs[cid].sendall(s); return len(s), None
        except OSError:
            return None, b'closed'
    def close(self, i):
        try: self.objs.pop(i).close()
        except Exception: pass


LUA_SOCKET = b"""
return function(py)
  local lib = {}
  function lib.bind(h, p)
    local sid = py.bind(h, p)
    local srv = {}
    function srv:settimeout() end
    function srv:close() py.close(sid) end
    function srv:accept()
      local cid = py.accept(sid)
      if not cid then return nil, 'timeout' end
      local c = {}
      function c:settimeout() end
      function c:setoption() end
      function c:receive(n) return py.recv(cid, n) end
      function c:send(s) return py.send(cid, s) end
      function c:close() py.close(cid) end
      return c
    end
    return srv
  end
  return lib
end
"""


def main():
    global lua
    ap = argparse.ArgumentParser()
    ap.add_argument('--puerto', type=int, default=5005)
    ap.add_argument('--instantaneo', action='store_true', help='igual a --perfil ideal')
    ap.add_argument('--perfil', default='firmware_optimizado',
                    choices=['firmware_actual', 'firmware_optimizado', 'ideal'])
    ap.add_argument('--escena', default='prueba', choices=['prueba', 'grande'])
    ap.add_argument('--compat', action='store_true', help='LIDAR_FRAME_COMPAT = true')
    ap.add_argument('--texto', action='store_true', help='DEBUG_TEXT = true')
    ap.add_argument('--sin-extensiones', action='store_true')
    ap.add_argument('--dt', type=float, default=0.005)
    ap.add_argument('--arranque', type=float, nargs=2, metavar=('GIRO', 'INCL'),
                    help='posición física [°] al dar Play (sin inicializar)')
    ap.add_argument('--sin-tiempo-real', action='store_true',
                    help='no espera al reloj de pared (pruebas automáticas rápidas)')
    a = ap.parse_args()
    lua = LuaRuntime(encoding=None, unpack_returned_tuples=True)
    sim = Sim(); sim.dt = a.dt; sim.escena = a.escena
    lua.globals().sim = sim
    lua.execute(open(LUA, encoding='utf-8').read().encode('utf-8'))
    cfg = lua.globals().CFG
    cfg.PORT = a.puerto
    cfg.PERFIL = b'ideal' if a.instantaneo else a.perfil.encode()
    if a.compat: cfg.LIDAR_FRAME_COMPAT = True
    if a.texto: cfg.DEBUG_TEXT = True
    if a.sin_extensiones: cfg.EXTENSIONS = False
    if a.arranque: cfg.ARRANQUE_GIRO_DEG, cfg.ARRANQUE_INCL_DEG = a.arranque
    lua.globals().esp32Init(lua.execute(LUA_SOCKET)(PySockets()))
    step = lua.globals().esp32Step
    print(f'Banco de pruebas activo en el puerto {a.puerto} (dt={a.dt * 1000:.0f} ms, perfil {a.perfil}, '
          f'escena {a.escena}). Ctrl+C para salir.')
    t0 = time.perf_counter()
    try:
        while True:
            step(sim.t)
            sim.t += a.dt
            # tiempo real: el reloj de simulación sigue al reloj de pared (como el modo real-time)
            dly = t0 + sim.t - time.perf_counter()
            if dly > 0 and not a.sin_tiempo_real: time.sleep(dly)
            elif a.sin_tiempo_real and int(sim.t / a.dt) % 50 == 0: time.sleep(0.0005)
    except KeyboardInterrupt:
        lua.globals().esp32Cleanup()


if __name__ == '__main__':
    main()
