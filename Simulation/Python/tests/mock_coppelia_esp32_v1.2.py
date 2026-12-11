#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Banco de pruebas SIN CoppeliaSim
 Archivo : mock_coppelia_esp32_v1.2.py        Versión: 1.2   Fecha: 11/12/2026
 v1.2: usa esp32_virtual_v1.3.lua (modelo de tiempos); --perfil; --escena grande
       con el robot MiniPI (caja 100x100x85 mm) recorriendo el rectángulo de la
       escena grande a 0,05 m/s, para probar la detección de objetos en movimiento.
--------------------------------------------------------------------------------
 Ejecuta el MISMO script Lua del ESP32 virtual (esp32_virtual_v1.3.lua) dentro
 de un intérprete Lua (paquete 'lupa'), reemplazando la API de CoppeliaSim por
 una imitación mínima: dos juntas, un rayo que intersecta una habitación de
 prueba (paredes, piso, techo y dos cajas) y un reloj de simulación de 5 ms.
 Sirve para probar el cliente Python y el protocolo sin abrir el simulador.

   pip install lupa
   python mock_coppelia_esp32_v1.2.py [--puerto 5005] [--perfil firmware_optimizado]
                                      [--escena prueba|grande] [--dt 0.005]
================================================================================
"""
import argparse, math, os, socket, time
from lupa import LuaRuntime

HERE = os.path.dirname(os.path.abspath(__file__))
LUA = os.path.join(HERE, '..', '..', 'CoppeliaSim', 'scripts', 'esp32_virtual_v1.3.lua')
H_TILT, LENS = 0.138, 0.0105

# Habitación de prueba: cajas alineadas a los ejes (xmin,xmax,ymin,ymax,zmin,zmax). La sala es "hueca".
ROOM = (-2.0, 3.0, -1.5, 2.5, 0.0, 2.4)
BOXES = [(0.8, 1.4, 1.2, 1.8, 0.0, 0.9), (-1.6, -1.0, -0.6, 0.2, 0.0, 1.5)]
# Escena grande (misma geometría básica que build_giar_lidar_model_v1.4.py --escena-grande)
ROOM_G = (-4.0, 6.0, -3.0, 5.0, 0.0, 3.0)
BOXES_G = [(-0.2 + 2.5, 0.2 + 2.5, -0.2 - 1.5, 0.2 - 1.5, 0, 3.0),   # columna (cuadrada en el mock)
           (-0.2 - 2.0, 0.2 - 2.0, -0.2 + 3.0, 0.2 + 3.0, 0, 3.0),   # columna
           (-3.6, -2.2, -1.2, -0.4, 0, 0.75),                         # mesa (como bloque)
           (4.4, 5.9, 4.4, 4.9, 0, 1.8)]                              # estantería
WAYPOINTS = [(1.5, 1.0), (3.5, 1.0), (3.5, 2.5), (1.5, 2.5)]
MINIPI = (0.10, 0.10, 0.085)      # ancho, largo, alto [m] (alto ASUMIDO)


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
            if dly > 0: time.sleep(dly)
    except KeyboardInterrupt:
        lua.globals().esp32Cleanup()


if __name__ == '__main__':
    main()
