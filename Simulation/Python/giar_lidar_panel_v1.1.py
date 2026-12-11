#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - PANEL DE CONTROL (externo al simulador)
 Archivo : giar_lidar_panel_v1.1.py           Versión: 1.1   Fecha: 12/12/2026
 v1.1: campos de motores con la unidad después del valor; estilos del gráfico
       (fondo, paleta, color por distancia/altura/intensidad, rango mín/máx
       calibrable, tamaño de punto) y barra de colores.
 Proyecto: GIAR-Low_Cost_3D_LIDAR / Simulation          (ver SIM-007)
--------------------------------------------------------------------------------
 Panel de control en el navegador para probar TODAS las funciones del LIDAR
 tocando botones. Usa la clase GiarLidar de giar_lidar_client_v1.6.py, así que
 habla el mismo protocolo (SIM-003 v1.3) con:
   * el LIDAR VIRTUAL de CoppeliaSim      -> TCP 127.0.0.1:5005
   * el LIDAR REAL por WiFi (IP del ESP32)  -> TCP 192.168.x.y:5005
   * el LIDAR REAL por USB                  -> serie COM5 / /dev/ttyUSB0 (pyserial)
 La conexión se elige en el panel; el resto es igual para los tres.

 Funciones:
   - conexión TCP o serie, modo de 16 bits (firmware/estándar), extensiones
   - LIDAR: medir, muestras por segundo (1..1200), reinicio
   - motores: estado, Hall, mover (grados o pulsos+DIR), ir a un ángulo,
     timeStep, micropasos (1..128), corriente rms
   - inicialización con los Hall: general o por motor; leer, escribir y calibrar
     los offsets
   - barridos: punto a punto desde la PC, embebido en grilla o continuo (buffer o
     en vivo), cono fino y detección de bordes/pozos, con la nube 3D EN VIVO dentro
     del panel (arrastrar = girar, rueda = zoom) y el mapa 2.5D de 'bordes'
   - tramas: catálogo de todos los comandos con su trama de ejemplo, envío en
     hexadecimal y registro de todo lo transmitido y recibido

 Uso:
   python giar_lidar_panel_v1.1.py                 (abre http://127.0.0.1:8050)
   python giar_lidar_panel_v1.1.py --puerto-web 8060 --sin-navegador
 Requiere: numpy y matplotlib (como el cliente); pyserial sólo para USB.
================================================================================
"""
import argparse, base64, contextlib, importlib.util, io, json, math, os, sys, threading, time, traceback, types
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

HERE = os.path.dirname(os.path.abspath(__file__))
_spec = importlib.util.spec_from_file_location('giar_cliente', os.path.join(HERE, 'giar_lidar_client_v1.6.py'))
C = importlib.util.module_from_spec(_spec); _spec.loader.exec_module(C)
NEMA17, MICRO = C.NEMA17, C.MICROMOTOR
SALIDAS = os.path.join(HERE, 'panel_salidas')

# ----------------------------------------------------------------------------- catálogo de tramas
def _fr(*b):
    t = [0x59, 0x59, len(b) + 4] + list(b)
    return ' '.join(f'{x:02X}' for x in t + [sum(t) & 0xFF])


CATALOGO = [
    ('LIDAR', 'Medición simple', _fr(1, 1), '59 59 0C 01 01 DL DH IL IH TL TH CHK (FF FF = -1 sin blanco; °C = T/8-256)'),
    ('LIDAR', 'Reinicio del TFMini-S (vuelve a 100 Hz)', _fr(1, 2), 'ninguna'),
    ('LIDAR', 'Muestras por segundo = 100 Hz', _fr(1, 3, 0x64, 0x00), 'eco del valor vigente'),
    ('LIDAR', 'Muestras por segundo = 1000 Hz (modo firmware)', _fr(1, 3, 0xEB, 0x03), 'eco 59 59 08 01 03 E8 03 ..'),
    ('LIDAR', 'Consultar la tasa vigente (0 Hz se rechaza)', _fr(1, 3, 0, 0), 'eco del valor vigente'),
    ('Motores', 'Estado del NEMA17 (giro)', _fr(2, 1, 0), '59 59 17 02 01 M DIR µP TS RMS PULSOS(4) ÁNGULO(4) OCUP HALL CHK'),
    ('Motores', 'Estado del micromotor (inclinación)', _fr(2, 1, 1), 'ídem'),
    ('Motores', 'timeStep del NEMA17 = 200 µs', _fr(2, 2, 0, 0xC8, 0x00), 'ninguna'),
    ('Motores', '16 micropasos en el micromotor', _fr(2, 4, 1, 0x10), 'ninguna'),
    ('Motores', 'Corriente del NEMA17 = 400 mA (modo firmware)', _fr(2, 5, 0, 0x91, 0x01), 'ninguna'),
    ('Motores', 'NEMA17: 3200 pulsos DIR 00 (+57,6°)', _fr(2, 6, 0, 0, 0x8C, 0x0C), '59 59 0E 02 06 M DIR PL PH ÁNGULO(4) CHK'),
    ('Motores', 'Micromotor: 3778 pulsos DIR 01 (sube 36°)', _fr(2, 6, 1, 1, 0xD0, 0x0E), 'fin de movimiento'),
    ('Inicialización', 'Leer los dos offsets', _fr(2, 7, 0xFF), '59 59 0E 02 07 M DIR µP OFFSET(4) REF CHK (x2)'),
    ('Inicialización', 'Escribir offset de giro: 4889 pulsos, búsqueda DIR 01', _fr(2, 8, 0, 1, 0x19, 0x13, 0, 0), 'relectura 02/07'),
    ('Inicialización', 'Escribir offset de inclinación: 1890 pulsos, DIR 01', _fr(2, 8, 1, 1, 0x62, 0x07, 0, 0), 'relectura 02/07'),
    ('Inicialización', 'Inicializar giro', _fr(2, 9, 0), '59 59 10 02 09 M ERR PULSOS(4) ÁNGULO(4) CHK'),
    ('Inicialización', 'Inicializar inclinación', _fr(2, 9, 1), 'ídem'),
    ('Inicialización', 'Inicialización general', _fr(2, 9, 0xFF), 'una respuesta por motor'),
    ('Hall', 'Hall de giro (00 imán, 01 libre)', _fr(4, 1), '59 59 07 04 01 S CHK'),
    ('Hall', 'Hall de inclinación', _fr(5, 1), '59 59 07 05 01 S CHK'),
    ('Barrido', 'Rango de giro -60..60 cada 1°', _fr(3, 1, 0x90, 0xE8, 0x70, 0x17, 0x64, 0), 'ninguna'),
    ('Barrido', 'Rango de inclinación -15..-3 cada 1,5°', _fr(3, 2, 0x24, 0xFA, 0xD4, 0xFE, 0x96, 0), 'ninguna'),
    ('Barrido', 'Iniciar continuo, en vivo, formato 2', _fr(3, 3, 1, 1, 2, 0, 0), 'ACK 59 59 0E 03 03 ERR TOTAL(4) FMT EST(2) CHK + bloques + FIN'),
    ('Barrido', 'Iniciar grilla, al buffer, formato 0', _fr(3, 3, 0, 0, 0, 0, 0), 'ACK'),
    ('Barrido', 'Estado del barrido', _fr(3, 4), '59 59 11 03 04 FASE HECHOS(4) TOTAL(4) BLOQUES(2) CHK'),
    ('Barrido', 'Pedir el bloque 0', _fr(3, 5, 0, 0), '59 59 LONG 03 05 BLK(2) IDX0(4) N FMT DATOS CHK'),
    ('Barrido', 'Abortar', _fr(3, 6), 'estado + FIN'),
    ('Barrido', 'Cono: centro 0°/-7°, radio 5°, paso 0,25°, vivo y continuo', _fr(3, 7, 0, 0, 0x44, 0xFD, 0xF4, 0x01, 0x19, 0, 0x81), 'ACK + bloques + FIN'),
]

# ----------------------------------------------------------------------------- estado del servidor
class Registro:
    """Registro circular de TX/RX y mensajes para el panel."""
    def __init__(self, n=3000):
        self.n, self.items, self.base, self.lk = n, [], 0, threading.Lock()

    def add(self, tipo, txt):
        with self.lk:
            self.items.append((time.strftime('%H:%M:%S'), tipo, txt))
            if len(self.items) > self.n:
                d = len(self.items) - self.n
                del self.items[:d]; self.base += d

    def desde(self, k):
        with self.lk:
            i = max(0, k - self.base)
            return self.base + len(self.items), self.items[i:]


class Salida(io.TextIOBase):
    """Redirige los print() del cliente al registro del panel."""
    def __init__(self, reg):
        self.reg, self.buf = reg, ''

    def write(self, s):
        self.buf += s
        while '\n' in self.buf:
            line, self.buf = self.buf.split('\n', 1)
            if line.strip():
                self.reg.add('INFO', line)
        return len(s)


class TransporteRegistrado:
    """Envuelve el transporte (TCP o serie) para registrar lo que se transmite."""
    def __init__(self, t, reg):
        self.t, self.reg = t, reg

    def write(self, data):
        self.reg.add('TX', ' '.join(f'{b:02X}' for b in data))
        self.t.write(data)

    def read(self):
        return self.t.read()

    def close(self):
        self.t.close()


class LidarPanel(C.GiarLidar):
    def __init__(self, transport, reg, **kw):
        super().__init__(transport, **kw)
        self.reg = reg

    def send(self, body):
        self.t.write(self.frame(body))

    def _got(self, f, compat=False):
        self.reg.add('RX', ' '.join(f'{b:02X}' for b in f) + ('  (compat)' if compat else ''))
        self.frames.append(f)

    def _text(self, b):
        if b:
            self.reg.add('ESP32', b.decode('latin-1', 'replace').strip()[:300])


class Servidor:
    def __init__(self):
        self.reg = Registro()
        self.L = None
        self.lk = threading.Lock()           # un comando por vez sobre el LIDAR
        self.desc = ''
        self.job = None
        self.pts = []                        # nube actual [x, y, z, intensidad]
        self.pts_lk = threading.Lock()
        self.mapa_png = None
        self.stop = False
        os.makedirs(SALIDAS, exist_ok=True)

    # --- utilidades
    def _lidar(self):
        if self.L is None:
            raise RuntimeError('No hay conexión con el LIDAR')
        return self.L

    def _con_lock(self, fn):
        if not self.lk.acquire(timeout=0.2):
            raise RuntimeError('El LIDAR está ocupado (hay un barrido o una inicialización en curso)')
        try:
            with contextlib.redirect_stdout(Salida(self.reg)):
                return fn()
        finally:
            self.lk.release()

    # --- conexión
    def conectar(self, p):
        self.desconectar({})
        if p.get('tipo') == 'serial':
            tr = C.SerialTransport(p['com'], int(p.get('baud', 115200)))
            self.desc = f"USB {p['com']} a {p.get('baud', 115200)} bps"
        else:
            tr = C.TcpTransport(p.get('host', '127.0.0.1'), int(p.get('puerto', 5005)))
            self.desc = f"TCP {p.get('host')}:{p.get('puerto')}"
        L = LidarPanel(TransporteRegistrado(tr, self.reg), self.reg, modo=p.get('modo', 'firmware'),
                       extensiones=bool(p.get('extensiones', True)))
        L.flush()
        self.L = L
        self.reg.add('INFO', f'Conectado: {self.desc}')
        with contextlib.redirect_stdout(Salida(self.reg)):
            L.sincronizar()
        return self.estado({})

    def desconectar(self, p):
        if self.L is not None:
            try:
                self.L.t.close()
            except Exception:
                pass
            self.reg.add('INFO', 'Desconectado')
        self.L = None
        return {'conectado': False}

    def puertos(self, p):
        try:
            from serial.tools import list_ports
            return {'puertos': [f'{q.device}' for q in list_ports.comports()]}
        except Exception as e:
            return {'puertos': [], 'aviso': f'pyserial no disponible ({e})'}

    def sesion(self, p):
        """Estado de la sesión sin tocar el LIDAR (lo usa la página al recargarse)."""
        return {'conectado': self.L is not None, 'conexion': self.desc if self.L is not None else ''}

    # --- estado general
    def estado(self, p):
        L = self._lidar()

        def f():
            out = {'conectado': True, 'conexion': self.desc, 'motores': {}}
            for m, nom in ((NEMA17, 'giro'), (MICRO, 'incl')):
                e = L.estado(m) if L.ext else None
                if e:
                    L.ang[m], L.micro[m], L.ts[m] = e['grados'], e['micropasos'], e['time_step_us']
                out['motores'][nom] = e
            if L.ext:
                out['offsets'] = {('giro' if o['motor'] == NEMA17 else 'incl'): o for o in L.leer_offset(0xFF)}
            out['tasa_hz'] = getattr(L, 'tasa', None)
            return out
        return self._con_lock(f)

    # --- LIDAR
    def medir(self, p):
        L = self._lidar()
        r = self._con_lock(lambda: L.medir())
        if r is None:
            return {'respuesta': False}
        d, s, t = r
        return {'respuesta': True, 'distancia_cm': d, 'intensidad': s, 'temperatura_c': t}

    def muestras(self, p):
        L = self._lidar()
        return {'tasa_hz': self._con_lock(lambda: L.muestras_por_segundo(int(p['hz'])))}

    def reset_lidar(self, p):
        L = self._lidar()
        self._con_lock(lambda: (L.reset_lidar(), time.sleep(1.1)))
        return {'ok': True}

    # --- motores
    @staticmethod
    def _m(p):
        return NEMA17 if p.get('motor') in ('giro', 0, '0') else MICRO

    def mover(self, p):
        L, m = self._lidar(), self._m(p)
        if p.get('pulsos') not in (None, ''):
            a = self._con_lock(lambda: L.mover(m, int(p.get('dir', 0)), int(p['pulsos'])))
        elif p.get('absoluto'):
            a = self._con_lock(lambda: L.ir_a(m, float(p['grados'])))
        else:
            a = self._con_lock(lambda: L.mover_grados(m, float(p['grados'])))
        return {'grados': a}

    def config(self, p):
        L, m = self._lidar(), self._m(p)

        def f():
            if p.get('timestep') not in (None, ''):
                L.time_step(m, int(p['timestep']))
            if p.get('micropasos') not in (None, ''):
                L.micropasos(m, int(p['micropasos']))
            if p.get('rms') not in (None, ''):
                L.corriente(m, int(p['rms']))
            time.sleep(0.05)
            return L.estado(m) if L.ext else {}
        return {'estado': self._con_lock(f)}

    def hall(self, p):
        L, m = self._lidar(), self._m(p)
        return {'hall': self._con_lock(lambda: L.hall(C.DEV_HALL_GIRO if m == NEMA17 else C.DEV_HALL_INCL))}

    # --- inicialización
    def offset_leer(self, p):
        L = self._lidar()
        return {'offsets': self._con_lock(lambda: L.leer_offset(0xFF))}

    def offset_escribir(self, p):
        L, m = self._lidar(), self._m(p)
        return {'offset': self._con_lock(lambda: L.escribir_offset(m, int(p['pulsos']), int(p.get('dir', 1))))}

    def offset_calibrar(self, p):
        """La posición ACTUAL pasa a ser el frente/horizontal: mide los pulsos hasta el borde del Hall."""
        L, m = self._lidar(), self._m(p)

        def f():
            e0 = L.estado(m)
            L.escribir_offset(m, 0, int(p.get('dir', 1)))
            r = L.inicializar(m)[0]
            n = round(abs(r['grados'] - e0['grados']) / L.deg_per_pulse(m))
            L.mover_grados(m, e0['grados'] - L.estado(m)['grados'])
            return L.escribir_offset(m, n, int(p.get('dir', 1)))
        return {'offset': self._con_lock(f)}

    def inicializar(self, p):
        L = self._lidar()
        m = {'giro': NEMA17, 'incl': MICRO}.get(p.get('motor'), 0xFF)
        r = self._con_lock(lambda: L.inicializar(m))
        with self.lk:
            L.sincronizar()
        return {'resultado': r}

    # --- tramas crudas
    def raw(self, p):
        L = self._lidar()
        data = bytes(int(x, 16) for x in p['hex'].split())

        def f():
            L._pump(); L.frames.clear()
            L.t.write(data)
            t0 = time.time()
            while time.time() - t0 < float(p.get('espera', 0.5)):
                L._pump(); time.sleep(0.02)
            out = [' '.join(f'{b:02X}' for b in fr) for fr in L.frames]
            L.frames.clear()
            return out
        return {'respuestas': self._con_lock(f)}

    def comandos(self, p):
        return {'comandos': [dict(grupo=g, nombre=n, trama=t, respuesta=r) for g, n, t, r in CATALOGO]}

    def log(self, p):
        k, items = self.reg.desde(int(p.get('desde', 0)))
        return {'siguiente': k, 'items': items}

    # --- barridos (en segundo plano)
    def _agregar(self, x, y, z, s=0):
        with self.pts_lk:
            self.pts.append((round(x, 4), round(y, 4), round(z, 4), int(s)))

    def barrido(self, p):
        L = self._lidar()
        if self.job and self.job['estado'] == 'midiendo':
            raise RuntimeError('Ya hay un barrido en curso')
        if not self.lk.acquire(timeout=0.2):
            raise RuntimeError('El LIDAR está ocupado')
        with self.pts_lk:
            self.pts = []
        self.mapa_png, self.stop = None, False
        self.job = dict(estado='midiendo', tipo=p.get('tipo'), info='iniciando', t0=time.time(), archivos=[], error=None)
        threading.Thread(target=self._trabajo, args=(L, p), daemon=True).start()
        return {'ok': True}

    def _trabajo(self, L, p):
        srv = self

        class Vista:                                         # recibe los puntos del cliente
            def reset(self, titulo): pass
            def agregar(self, q, info=''):
                if srv.stop:
                    raise KeyboardInterrupt
                srv._agregar(q[0], q[1], q[2])
                srv.job['info'] = info
            def dibujar(self, info=''): pass
            def mantener(self): pass

        tipo = p.get('tipo', 'continuo')
        nombre = os.path.join(SALIDAS, f"{tipo}_{time.strftime('%Y%m%d_%H%M%S')}.ply")
        g = [float(p.get('giro_ini', -90)), float(p.get('giro_fin', 90)), float(p.get('giro_paso', 1))]
        i = [float(p.get('incl_ini', -15)), float(p.get('incl_fin', 15)), float(p.get('incl_paso', 3))]
        try:
            with contextlib.redirect_stdout(Salida(self.reg)):
                if p.get('muestras') not in (None, '') and tipo != 'escanear':
                    L.muestras_por_segundo(int(p['muestras']))
                if tipo == 'escanear':
                    C.escanear(L, g, i, nombre, mostrar=False, vivo=False, encadenar=True, vista=Vista())
                    self.job['archivos'] = [nombre, nombre[:-4] + '.csv']
                elif tipo in ('grilla', 'continuo'):
                    a = types.SimpleNamespace(muestras=None, timestep=None, giro=g, incl=i, modo=tipo,
                                              envio=p.get('envio', 'vivo'), fmt=int(p.get('fmt', 0 if tipo == 'grilla' else 2)),
                                              vel=float(p.get('vel', 0) or 0), salida=nombre)
                    M, fin = C.barrido_embebido(L, a, Vista())
                    self._cargar_muestras(M)
                    C.guardar_muestras(M, nombre)
                    self.job['archivos'] = [nombre, nombre[:-4] + '.csv']
                elif tipo == 'cono':
                    M, fin = C.barrido_cono(L, float(p.get('centro_giro', 0)), float(p.get('centro_incl', -7)),
                                            float(p.get('radio', 5)), float(p.get('paso', 0.25)),
                                            p.get('envio', 'vivo') == 'vivo', Vista(), continuo=p.get('cono_modo', 'continuo') == 'continuo')
                    self._cargar_muestras(M)
                    C.guardar_muestras(M, nombre)
                    self.job['archivos'] = [nombre, nombre[:-4] + '.csv']
                elif tipo == 'bordes':
                    a = types.SimpleNamespace(giro=g, incl=i, vel=float(p.get('vel', 0) or 0),
                                              muestras=int(p.get('muestras') or 1000), paso_fino=float(p.get('paso', 0.3)),
                                              max_roi=3, altura=float(p.get('altura', C.H_TILT)), alcance=4.0,
                                              salida=nombre, png=nombre[:-4] + '_mapa.png')
                    self.job['info'] = 'barrido grueso + análisis + conos finos...'
                    C.bordes(L, a)
                    P = C._percepcion()
                    S = P.cargar_csv(nombre[:-4] + '.csv')
                    import numpy as np
                    ok = (S['dist_cm'] > 0) & (S['dist_cm'] != 0xFFFF) & (S['intensidad'] > 0)
                    X = P.xyz(S['giro'][ok], S['incl'][ok], S['dist_cm'][ok] / 100.0, a.altura)
                    with self.pts_lk:
                        self.pts = [(round(float(q[0]), 4), round(float(q[1]), 4), round(float(q[2]), 4), 0) for q in X]
                    with open(a.png, 'rb') as fh:
                        self.mapa_png = base64.b64encode(fh.read()).decode()
                    self.job['archivos'] = [nombre, nombre[:-4] + '.csv', a.png, nombre[:-4] + '_mapa.json']
                    try:
                        self.job['regiones'] = json.load(open(nombre[:-4] + '_mapa.json', encoding='utf-8'))['regiones']
                    except Exception:
                        pass
                L.sincronizar()
            self.job['estado'] = 'abortado' if self.stop else 'terminado'
        except KeyboardInterrupt:
            self.job['estado'] = 'abortado'
        except Exception as e:
            self.job['estado'], self.job['error'] = 'error', f'{e}'
            self.reg.add('ERROR', traceback.format_exc()[-600:])
        finally:
            self.job['t'] = round(time.time() - self.job['t0'], 2)
            self.lk.release()

    def _cargar_muestras(self, M):
        """Reemplaza los puntos en vivo por la nube completa (incluye los de modo buffer)."""
        pts = []
        for g, i, d, s in M:
            if d not in (0, 0xFFFF) and s > 0:
                x, y, z = C.punto_xyz(g, i, d / 100.0)
                pts.append((round(x, 4), round(y, 4), round(z, 4), int(s)))
        with self.pts_lk:
            self.pts = pts

    def abortar(self, p):
        self.stop = True
        if self.L is not None and self.job and self.job['estado'] == 'midiendo':
            self.L.t.write(self.L.frame([C.DEV_BARRIDO, 0x06]))     # el ESP32 corta y manda el FIN
        return {'ok': True}

    def trabajo(self, p):
        k = int(p.get('desde', 0))
        with self.pts_lk:
            n = len(self.pts)
            nuevos = self.pts[k:k + 40000] if k <= n else self.pts
            reinicio = k > n
        j = dict(self.job or {})
        j['t'] = round(time.time() - j['t0'], 1) if j.get('estado') == 'midiendo' else j.get('t')
        j.pop('t0', None)
        return {'trabajo': j, 'total': n, 'desde': 0 if reinicio else k, 'puntos': nuevos,
                'mapa_png': self.mapa_png if p.get('mapa') else None}


# ----------------------------------------------------------------------------- HTTP
SRV = Servidor()
ACCIONES = {n: getattr(SRV, n) for n in ('sesion', 'conectar', 'desconectar', 'puertos', 'estado', 'medir', 'muestras', 'reset_lidar',
                                         'mover', 'config', 'hall', 'offset_leer', 'offset_escribir', 'offset_calibrar',
                                         'inicializar', 'raw', 'comandos', 'log', 'barrido', 'abortar', 'trabajo')}


class Handler(BaseHTTPRequestHandler):
    def log_message(self, *a):
        pass

    def _json(self, obj, code=200):
        b = json.dumps(obj, ensure_ascii=False).encode('utf-8')
        self.send_response(code)
        self.send_header('Content-Type', 'application/json; charset=utf-8')
        self.send_header('Content-Length', str(len(b)))
        self.end_headers(); self.wfile.write(b)

    def do_GET(self):
        if self.path in ('/', '/index.html'):
            b = PAGINA.encode('utf-8')
            self.send_response(200)
            self.send_header('Content-Type', 'text/html; charset=utf-8')
            self.send_header('Content-Length', str(len(b)))
            self.end_headers(); self.wfile.write(b)
        else:
            self.send_error(404)

    def do_POST(self):
        nombre = self.path.rsplit('/', 1)[-1]
        n = int(self.headers.get('Content-Length', 0) or 0)
        try:
            p = json.loads(self.rfile.read(n) or b'{}')
            if nombre not in ACCIONES:
                return self._json({'error': f'acción desconocida: {nombre}'}, 404)
            r = ACCIONES[nombre](p)
            self._json(r if isinstance(r, dict) else {'resultado': r})
        except Exception as e:
            if nombre not in ('trabajo', 'log'):
                SRV.reg.add('ERROR', f'{nombre}: {e}')
            self._json({'error': str(e)}, 400)


def main():
    ap = argparse.ArgumentParser(description='Panel de control del GIAR LIDAR (virtual o real)')
    ap.add_argument('--puerto-web', type=int, default=8050)
    ap.add_argument('--sin-navegador', action='store_true')
    a = ap.parse_args()
    httpd = ThreadingHTTPServer(('127.0.0.1', a.puerto_web), Handler)
    url = f'http://127.0.0.1:{a.puerto_web}/'
    print(f'Panel de control GIAR LIDAR en {url}  (Ctrl+C para salir)')
    if not a.sin_navegador:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever()
    except KeyboardInterrupt:
        SRV.desconectar({})


PAGINA = r'''<!DOCTYPE html>
<html lang="es"><head><meta charset="utf-8"><title>GIAR LIDAR - Panel de control</title>
<style>
:root{--az:#16325c;--az2:#2b5ea7;--gr:#f3f5f8;--bd:#d0d7e2;--ok:#1b8a3a;--err:#c0392b;--nar:#e67e22}
*{box-sizing:border-box}body{margin:0;font-family:Segoe UI,Arial,sans-serif;font-size:13px;background:var(--gr);color:#1d2733}
header{background:var(--az);color:#fff;padding:8px 14px;display:flex;align-items:center;gap:14px}
header h1{font-size:17px;margin:0;font-weight:600}#con_estado{margin-left:auto;font-size:12px;padding:3px 9px;border-radius:10px;background:#7a8696}
#con_estado.on{background:var(--ok)}
main{display:grid;grid-template-columns:350px 1fr 380px;gap:10px;padding:10px;height:calc(100vh - 44px)}
.col{overflow-y:auto;display:flex;flex-direction:column;gap:10px}
.card{background:#fff;border:1px solid var(--bd);border-radius:6px;padding:9px 11px}
.card h2{font-size:13px;margin:0 0 7px;color:var(--az);text-transform:uppercase;letter-spacing:.04em}
.fila{display:flex;gap:6px;align-items:center;margin:4px 0;flex-wrap:wrap}
label{color:#4a5666}input,select{font:inherit;padding:3px 5px;border:1px solid var(--bd);border-radius:4px}
input[type=number]{width:72px}input.w{width:120px}
button{font:inherit;padding:4px 9px;border:1px solid var(--az2);background:#fff;color:var(--az2);border-radius:4px;cursor:pointer}
button:hover{background:#eaf1fb}button.p{background:var(--az2);color:#fff}button.p:hover{background:var(--az)}
button.r{border-color:var(--err);color:var(--err)}button:disabled{opacity:.45;cursor:default}
.kv{display:grid;grid-template-columns:auto 1fr;gap:1px 8px;font-size:12px}.kv b{font-weight:600;color:#000}
.motor{border-top:1px dashed var(--bd);padding-top:6px;margin-top:6px}
.tag{display:inline-block;padding:1px 6px;border-radius:8px;font-size:11px;background:#e3e8ef}.tag.on{background:#d4f2dc;color:var(--ok)}.tag.mag{background:#ffe7cf;color:#b35900}
#vista{position:relative;background:#0f1722;border-radius:6px;overflow:hidden;min-height:300px;flex:1}
#cv{width:100%;height:100%;display:block;cursor:grab}
#vista .bar{position:absolute;top:6px;left:6px;right:6px;display:flex;flex-wrap:wrap;gap:5px;z-index:3}#vista .bar button{background:#1f2c3d;color:#cfe0f5;border-color:#3b506b;font-size:12px}
#vista .inf{position:absolute;bottom:6px;left:8px;color:#9fb3c8;font-size:12px}
#estilo{position:absolute;top:44px;right:6px;width:178px;z-index:2;background:rgba(20,30,44,.82);color:#dbe6f3;border:1px solid #3b506b;border-radius:6px;font-size:11.5px;padding:4px 6px}
#estilo.claro{background:rgba(255,255,255,.9);color:#16325c;border-color:#c3cfdf}
#estilo .tit{cursor:pointer;font-weight:600}#estilo.min{width:auto}#estilo.min .cuerpo{display:none}
#estilo .g{margin-top:5px;opacity:.85}#estilo .bt{display:flex;flex-wrap:wrap;gap:3px;margin-top:2px}
#estilo button{font-size:11px;padding:2px 6px;background:transparent;color:inherit;border-color:#5a7393}#estilo button.sel{background:#2b5ea7;color:#fff;border-color:#2b5ea7}
#estilo input[type=number]{width:72px;font-size:11px;padding:2px 4px}#estilo input[type=range]{width:100%}
#mapa{display:none;position:absolute;inset:0;z-index:1;background:#fff;overflow:auto;text-align:center}#mapa img{max-width:100%}
.centro{display:flex;flex-direction:column;gap:10px;min-height:0}
#log{font-family:Consolas,monospace;font-size:11.5px;height:230px;overflow-y:auto;background:#0f1722;color:#cfe0f5;border-radius:4px;padding:5px}
#log .TX{color:#7fc4ff}#log .RX{color:#8ee59a}#log .ERROR{color:#ff8a80}#log .INFO{color:#e6e6e6}#log .ESP32{color:#c9a7ff}
#res{font-family:Consolas,monospace;font-size:12px;white-space:pre-wrap;background:#f7f9fc;border:1px solid var(--bd);border-radius:4px;padding:5px;min-height:38px;max-height:150px;overflow:auto}
.prog{height:6px;background:#e3e8ef;border-radius:3px;overflow:hidden}.prog div{height:100%;width:0;background:var(--az2)}
small{color:#6b7787}
</style></head><body>
<header><h1>GIAR Low Cost 3D LIDAR · Panel de control</h1><span id="con_txt" style="font-size:12px;opacity:.85"></span><span id="con_estado">desconectado</span></header>
<main>
<div class="col">
 <div class="card"><h2>Conexión</h2>
  <div class="fila"><label><input type="radio" name="tipo" value="tcp" checked> TCP (simulador o LIDAR por WiFi)</label></div>
  <div class="fila"><label>IP</label><input id="host" class="w" value="127.0.0.1"><label>puerto</label><input id="puerto" type="number" value="5005"></div>
  <div class="fila"><label><input type="radio" name="tipo" value="serial"> USB (serie)</label><select id="com"></select><button onclick="puertos()">↻</button><label>bps</label><input id="baud" type="number" value="115200" style="width:80px"></div>
  <div class="fila"><label>16 bits</label><select id="modo"><option value="firmware">firmware (HH·255+LL)</option><option value="estandar">estándar (HH·256+LL)</option></select>
   <label><input type="checkbox" id="ext" checked> extensiones</label></div>
  <div class="fila"><button class="p" onclick="conectar()">Conectar</button><button onclick="api('desconectar').then(()=>conectado(false))">Desconectar</button><button onclick="estado()">Actualizar estado</button></div>
 </div>
 <div class="card"><h2>TFMini-S</h2>
  <div class="fila"><button class="p" onclick="medir()">Medir</button><span id="medida">-</span></div>
  <div class="fila"><label>Muestras/s</label><input id="hz" type="number" value="100" min="1" max="1200"><button onclick="tasa()">Aplicar</button><button onclick="cmd('reset_lidar',{}, 'Reinicio: vuelve a 100 Hz')">Reiniciar</button></div>
  <small>1..1000 Hz estable, hasta 1200 posible; 0 o más de 1200 se rechazan.</small>
 </div>
 <div class="card"><h2>Motores</h2><div id="motores"></div></div>
 <div class="card"><h2>Inicialización (Hall + offset)</h2>
  <div class="fila"><button class="p" onclick="inic('ambos')">Inicializar general</button><button onclick="inic('giro')">Sólo giro</button><button onclick="inic('incl')">Sólo inclinación</button></div>
  <div id="offsets"></div>
  <small>Offset = pulsos (con los micropasos vigentes) desde el borde del Hall hasta el frente / la horizontal. "Calibrar" toma la posición actual como 0°.</small>
 </div>
</div>
<div class="centro">
 <div id="vista"><canvas id="cv"></canvas>
  <div class="bar"><button onclick="vistaCam(0.6,0.5)">3D</button><button onclick="vistaCam(0,1.5707)">Superior</button><button onclick="vistaCam(0,0.02)">Frente</button><button onclick="vistaCam(1.5707,0.02)">Lateral</button><button id="bmapa" onclick="mapa()" disabled>Mapa 2.5D</button><button onclick="limpiar()">Limpiar</button></div>
  <div class="inf" id="inf">arrastrar = girar · rueda = zoom · doble clic = centrar</div>
  <div id="mapa"><img id="mapaimg"></div>
  <div id="estilo"><div class="tit" onclick="$('estilo').classList.toggle('min')">Estilo ▾</div>
   <div class="cuerpo">
    <div class="g">Fondo</div><div class="bt"><button onclick="est({fondo:'oscuro'})">Oscuro</button><button onclick="est({fondo:'gris'})">Gris</button><button onclick="est({fondo:'claro'})">Claro</button></div>
    <div class="g">Paleta</div><div class="bt"><button onclick="est({pal:'turbo'})">Turbo</button><button onclick="est({pal:'arcoiris'})">Arcoíris</button><button onclick="est({pal:'calor'})">Calor</button><button onclick="est({pal:'viridis'})">Viridis</button><button onclick="est({pal:'grises'})">Grises</button></div>
    <div class="g">Color por</div><div class="bt"><button onclick="est({por:'dist'})">Distancia</button><button onclick="est({por:'z'})">Altura</button><button onclick="est({por:'int'})">Intensidad</button></div>
    <div class="g">Rango <span id="runid"></span></div>
    <div class="bt"><input id="rmin" type="number" step="0.1" title="mínimo: color del comienzo de la paleta" onchange="est({auto:false,min:+this.value})"><input id="rmax" type="number" step="0.1" title="máximo: color del final de la paleta" onchange="est({auto:false,max:+this.value})"></div>
    <div class="bt"><button id="bauto" onclick="est({auto:true})">Auto</button><button onclick="est({invertir:!E.invertir})">Invertir</button></div>
    <div class="g">Punto <span id="tpunto"></span></div><input id="spunto" type="range" min="0.5" max="5" step="0.5" oninput="est({punto:+this.value})">
   </div></div>
 </div>
 <div class="card"><h2>Barridos</h2>
  <div class="fila"><label>Tipo</label><select id="btipo" onchange="tipoBarrido()">
    <option value="continuo">Embebido continuo (mide al vuelo)</option><option value="grilla">Embebido en grilla (para y mide)</option>
    <option value="cono">Cono fino</option><option value="bordes">Bordes y pozos (+ mapa 2.5D)</option><option value="escanear">Punto a punto desde la PC</option></select>
   <label>Hz</label><input id="bhz" type="number" value="1000" min="1" max="1200">
   <span id="benvio"><label>envío</label><select id="envio"><option value="vivo">en vivo</option><option value="buffer">buffer + bloques</option></select></span>
   <span id="bfmt"><label>formato</label><select id="fmt"><option value="0">0: D+I</option><option value="1">1: D</option><option value="2">2: ángulos+D+I</option></select></span>
  </div>
  <div class="fila" id="brango"><label>Giro [°]</label><input id="gi" type="number" value="-90"><input id="gf" type="number" value="90"><input id="gp" type="number" value="1" step="0.1">
   <label>Incl. [°]</label><input id="ii" type="number" value="-14"><input id="if" type="number" value="10"><input id="ip" type="number" value="2" step="0.1">
   <span id="bvel"><label>vel [°/s]</label><input id="vel" type="number" value="0"></span></div>
  <div class="fila" id="bcono" style="display:none"><label>Centro giro [°]</label><input id="cg" type="number" value="0"><label>incl. [°]</label><input id="ci" type="number" value="-8">
   <label>radio [°]</label><input id="cr" type="number" value="6" step="0.5"><label>paso [°]</label><input id="cp" type="number" value="0.25" step="0.05">
   <select id="cmodo"><option value="continuo">continuo</option><option value="grilla">grilla</option></select>
   <small id="crinfo"></small></div>
  <div class="fila"><button class="p" id="bini" onclick="barrer()">Iniciar barrido</button><button class="r" onclick="api('abortar')">Abortar</button><span id="binfo"></span></div>
  <div class="prog"><div id="bprog"></div></div>
 </div>
</div>
<div class="col">
 <div class="card"><h2>Tramas del protocolo</h2>
  <div class="fila"><select id="cat" style="width:100%" onchange="elegir()"></select></div>
  <div class="fila"><input id="hex" style="width:100%;font-family:Consolas,monospace" placeholder="59 59 06 01 01 BA"></div>
  <div class="fila"><label>espera [s]</label><input id="esp" type="number" value="0.5" step="0.5"><button class="p" onclick="enviarRaw()">Enviar</button><button onclick="chkHex()">Calcular CHK</button></div>
  <div class="fila"><small id="catres"></small></div>
  <div id="res"></div>
 </div>
 <div class="card" style="flex:1;display:flex;flex-direction:column"><h2>Registro TX / RX</h2>
  <div class="fila"><label><input type="checkbox" id="ltx" checked> TX</label><label><input type="checkbox" id="lrx" checked> RX</label><label><input type="checkbox" id="linfo" checked> mensajes</label><button onclick="document.getElementById('log').innerHTML=''">Borrar</button></div>
  <div id="log" style="flex:1"></div>
 </div>
</div>
</main>
<script>
const $=id=>document.getElementById(id);
async function api(a,p={}){const r=await fetch('/api/'+a,{method:'POST',body:JSON.stringify(p)});const j=await r.json();if(j.error){res('⚠ '+j.error);throw j.error}return j}
function res(t){$('res').textContent=typeof t==='string'?t:JSON.stringify(t,null,1)}
function cmd(a,p,msg){return api(a,p).then(j=>{res(msg||j);return j})}
function conectado(on,txt){$('con_estado').textContent=on?'conectado':'desconectado';$('con_estado').className=on?'on':'';$('con_txt').textContent=on?txt:''}
async function puertos(){const j=await api('puertos');$('com').innerHTML=j.puertos.map(p=>`<option>${p}</option>`).join('')||'<option value="">(sin puertos)</option>';if(j.aviso)res(j.aviso)}
async function conectar(){const tipo=document.querySelector('input[name=tipo]:checked').value;
 const j=await api('conectar',{tipo,host:$('host').value,puerto:+$('puerto').value,com:$('com').value,baud:+$('baud').value,modo:$('modo').value,extensiones:$('ext').checked});
 conectado(true,j.conexion);pintarEstado(j);res('Conectado: '+j.conexion)}
// ---- motores
const MOT=[['giro','Giro (NEMA17)'],['incl','Inclinación (micromotor)']];
$('motores').innerHTML=MOT.map(([m,t])=>`<div class="motor"><b>${t}</b> <span id="hall_${m}" class="tag">Hall ?</span>
 <div class="kv" id="est_${m}"></div>
 <div class="fila"><input id="deg_${m}" type="number" value="5" step="0.5"><label>°</label>
  <button onclick="mov('${m}',-1)">−</button><button onclick="mov('${m}',1)">+</button><button onclick="irA('${m}')">Ir a</button><button onclick="irA('${m}',0)">0°</button><button onclick="hall('${m}')">Hall</button></div>
 <div class="fila"><label>pulsos</label><input id="pul_${m}" type="number" value="3200"><label>DIR</label><select id="dir_${m}"><option value="0">00</option><option value="1">01</option></select><button onclick="pulsos('${m}')">Mover</button></div>
 <div class="fila"><label>timeStep</label><input id="ts_${m}" type="number" value="100" style="width:64px"><label>µs</label>
  <label style="margin-left:8px">micropasos</label><select id="up_${m}">${[1,2,4,8,16,32,64,128].map(u=>`<option ${u==16?'selected':''}>${u}</option>`).join('')}</select></div>
 <div class="fila"><label>corriente</label><input id="rms_${m}" type="number" value="400" style="width:64px"><label>mA</label>
  <button class="p" style="margin-left:auto" onclick="cfg('${m}')">Aplicar</button></div></div>`).join('');
$('offsets').innerHTML=MOT.map(([m,t])=>`<div class="motor"><b>${t.split(' ')[0]}</b> <span id="ref_${m}" class="tag">sin inicializar</span>
 <div class="fila"><label>offset</label><input id="off_${m}" type="number" style="width:90px"><label>pulsos · búsqueda DIR</label><select id="odir_${m}"><option value="1">01</option><option value="0">00</option></select></div>
 <div class="fila"><button onclick="offLeer()">Leer</button><button class="p" onclick="offEscr('${m}')">Cargar</button><button onclick="offCal('${m}')">Calibrar aquí</button><small id="offg_${m}"></small></div></div>`).join('');
function pintarEstado(j){for(const [m] of MOT){const e=j.motores&&j.motores[m];if(e){
 $('est_'+m).innerHTML=`<span>ángulo</span><b>${e.grados.toFixed(3)}°</b><span>pulsos</span><b>${e.pulsos}</b><span>micropasos</span><b>${e.micropasos}</b><span>timeStep</span><b>${e.time_step_us} µs</b><span>corriente</span><b>${e.rms_mA} mA</b><span>última DIR · ocupado</span><b>${String(e.ultima_dir).padStart(2,'0')} · ${e.ocupado?'sí':'no'}</b>`;
 setHall(m,e.hall);$('ts_'+m).value=e.time_step_us;$('up_'+m).value=e.micropasos;$('rms_'+m).value=e.rms_mA}}
 if(j.offsets)pintarOff(Object.values(j.offsets));if(j.tasa_hz)$('hz').value=j.tasa_hz}
function setHall(m,h){const s=$('hall_'+m);s.textContent=h===0?'Hall 00 · imán':'Hall 01 · libre';s.className='tag'+(h===0?' mag':'')}
function pintarOff(l){for(const o of l){const m=o.motor===0?'giro':'incl';$('off_'+m).value=o.offset_pulsos;$('odir_'+m).value=o.dir_busqueda;
 $('ref_'+m).textContent=o.inicializado?'inicializado':'sin inicializar';$('ref_'+m).className='tag'+(o.inicializado?' on':'');
 const dpp=(m==='giro'?1.8/6.25:18/118.067)/o.micropasos;$('offg_'+m).textContent=`= ${(o.offset_pulsos*dpp).toFixed(3)}° (${o.micropasos} µP)`}}
async function estado(){const j=await api('estado');pintarEstado(j);res(j)}
async function mov(m,s){const j=await api('mover',{motor:m,grados:s*+$('deg_'+m).value});res(`${m}: ${j.grados.toFixed(3)}°`);estado()}
async function irA(m,v){const j=await api('mover',{motor:m,grados:v===undefined?+$('deg_'+m).value:v,absoluto:true});res(`${m}: ${j.grados.toFixed(3)}°`);estado()}
async function pulsos(m){const j=await api('mover',{motor:m,pulsos:+$('pul_'+m).value,dir:+$('dir_'+m).value});res(`${m}: ${j.grados.toFixed(3)}°`);estado()}
async function cfg(m){const j=await api('config',{motor:m,timestep:$('ts_'+m).value,micropasos:$('up_'+m).value,rms:$('rms_'+m).value});res(j.estado);estado()}
async function hall(m){const j=await api('hall',{motor:m});setHall(m,j.hall);res(`Hall ${m}: ${j.hall===0?'00 imán detectado':'01 libre'}`)}
async function medir(){const j=await api('medir');$('medida').innerHTML=!j.respuesta?'sin respuesta':(j.distancia_cm===null?'<b>-1 (sin blanco)</b>':`<b>${j.distancia_cm} cm</b>`)+(j.respuesta?` · int. ${j.intensidad} · ${j.temperatura_c.toFixed(1)} °C`:'')}
async function tasa(){const j=await api('muestras',{hz:+$('hz').value});res('Muestras por segundo vigentes: '+j.tasa_hz+' Hz')}
async function inic(m){res('Inicializando '+m+'...');const j=await api('inicializar',{motor:m});
 res(j.resultado.map(r=>`${r.motor===0?'giro':'inclinación'}: ${r.error===0?'OK':r.error===1?'NO SE ENCONTRÓ EL HALL':r.error===2?'OCUPADO':'sin respuesta'} · ${r.pulsos_busqueda} pulsos de búsqueda · ángulo final ${r.grados!==undefined?r.grados.toFixed(3):'?'}°`).join('\n'));estado()}
async function offLeer(){const j=await api('offset_leer');pintarOff(j.offsets);res(j.offsets)}
async function offEscr(m){const j=await api('offset_escribir',{motor:m,pulsos:+$('off_'+m).value,dir:+$('odir_'+m).value});pintarOff([j.offset]);res(j.offset)}
async function offCal(m){if(!confirm('¿Tomar la posición ACTUAL de '+m+' como 0° y guardar el offset?'))return;const j=await api('offset_calibrar',{motor:m,dir:+$('odir_'+m).value});pintarOff([j.offset]);res(j.offset);estado()}
// ---- tramas
let CAT=[];api('comandos').then(j=>{CAT=j.comandos;$('cat').innerHTML='<option value="">— elegir un comando —</option>'+CAT.map((c,i)=>`<option value="${i}">${c.grupo}: ${c.nombre}</option>`).join('')});
function elegir(){const c=CAT[$('cat').value];if(!c)return;$('hex').value=c.trama;$('catres').textContent='Respuesta: '+c.respuesta;if(c.nombre.startsWith('Inicializar')||c.nombre.startsWith('Inicialización'))$('esp').value=20}
function chkHex(){// acepta la trama con o sin CHK: recalcula LONG (= bytes totales con CHK) y el CHK (suma mod 256)
 const b=$('hex').value.trim().split(/[\s,]+/).filter(x=>x).map(x=>parseInt(x,16));if(b.length<4||b.some(isNaN)){res('Escribí la trama en hexadecimal: 59 59 LONG DISP CMD [DATOS]');return}
 const t=(b.length===b[2])?b.slice(0,-1):b.slice();t[2]=t.length+1;const c=t.reduce((a,x)=>a+x,0)&255;
 $('hex').value=t.concat([c]).map(x=>x.toString(16).toUpperCase().padStart(2,'0')).join(' ');res('LONG = '+t[2]+' · CHK = '+c.toString(16).toUpperCase().padStart(2,'0'))}
async function enviarRaw(){const j=await api('raw',{hex:$('hex').value,espera:+$('esp').value});res(j.respuestas.length?j.respuestas.join('\n'):'(sin respuesta binaria)')}
// ---- registro
let logK=0;async function logPoll(){try{const j=await api('log',{desde:logK});logK=j.siguiente;const L=$('log');const abajo=L.scrollTop+L.clientHeight>=L.scrollHeight-5;
 for(const [t,tipo,txt] of j.items){if((tipo==='TX'&&!$('ltx').checked)||(tipo==='RX'&&!$('lrx').checked)||((tipo==='INFO'||tipo==='ESP32')&&!$('linfo').checked))continue;
  const d=document.createElement('div');d.className=tipo;d.textContent=`${t} ${tipo.padEnd(5)} ${txt}`;L.appendChild(d)}
 while(L.childNodes.length>2500)L.removeChild(L.firstChild);if(abajo)L.scrollTop=L.scrollHeight}catch(e){}setTimeout(logPoll,400)}logPoll();
// ---- barridos
function tipoBarrido(){const t=$('btipo').value;$('bcono').style.display=t==='cono'?'':'none';$('brango').style.display=t==='cono'?'none':'';
 $('benvio').style.display=(t==='bordes'||t==='escanear')?'none':'';$('bfmt').style.display=t==='grilla'?'':'none';$('bvel').style.display=(t==='continuo'||t==='bordes')?'':'none';
 if(t==='bordes'){$('gi').value=-60;$('gf').value=60;$('gp').value=1;$('ii').value=-15;$('if').value=-3;$('ip').value=1.5}
 if(t==='escanear'){$('gi').value=-60;$('gf').value=60;$('gp').value=2;$('ii').value=-12;$('if').value=12;$('ip').value=4}}
function crinfo(){const r=+$('cr').value*Math.PI/180,p=+$('cp').value*Math.PI/180;$('crinfo').textContent=`radio y paso en GRADOS: a 1 m cubre ${(100*Math.tan(r)).toFixed(1)} cm de radio, puntos cada ${(1000*Math.tan(p)).toFixed(1)} mm`}
$('cr').oninput=$('cp').oninput=crinfo;crinfo();
let ptsK=0,timerB=null;
async function barrer(){limpiar();const t=$('btipo').value;$('binfo').textContent='iniciando...';
 try{await api('barrido',{tipo:t,muestras:$('bhz').value,envio:$('envio').value,fmt:$('fmt').value,vel:$('vel').value,giro_ini:$('gi').value,giro_fin:$('gf').value,giro_paso:$('gp').value,
  incl_ini:$('ii').value,incl_fin:$('if').value,incl_paso:$('ip').value,centro_giro:$('cg').value,centro_incl:$('ci').value,radio:$('cr').value,paso:t==='bordes'?0.3:$('cp').value,cono_modo:$('cmodo').value})}
 catch(e){$('binfo').innerHTML='<b style="color:var(--err)">⚠ '+e+(String(e).includes('conexión')?' · tocá Conectar en la tarjeta Conexión':'')+'</b>';return}
 $('bini').disabled=true;$('bmapa').disabled=true;poll()}
async function poll(){const j=await api('trabajo',{desde:ptsK,mapa:true}).catch(()=>null);if(!j){timerB=setTimeout(poll,500);return}
 if(j.desde===0&&ptsK>j.total){P=[];ptsK=0}for(const q of j.puntos)P.push(q);ptsK=j.desde+j.puntos.length;
 const w=j.trabajo;$('binfo').textContent=`${w.estado} · ${w.t||0} s · ${P.length} puntos ${w.info?'· '+w.info:''}`;$('bprog').style.width=(w.estado==='midiendo'?50+40*Math.sin(Date.now()/600):100)+'%';
 dibujar();if(w.estado==='midiendo'){timerB=setTimeout(poll,350)}else{$('bini').disabled=false;
  if(ptsK<j.total){timerB=setTimeout(poll,100);return}
  if(j.mapa_png){$('mapaimg').src='data:image/png;base64,'+j.mapa_png;$('bmapa').disabled=false}
  res(`Barrido ${w.estado} en ${w.t} s: ${P.length} puntos.`+(w.error?'\nError: '+w.error:'')+(w.archivos&&w.archivos.length?'\nArchivos:\n'+w.archivos.join('\n'):'')+(w.regiones?'\nRegiones: '+w.regiones.map(r=>`${r.tipo} a ${r.distancia} m`).join(', '):''));estado()}}
function mapa(){const m=$('mapa');m.style.display=m.style.display==='block'?'none':'block'}
// ---- vista 3D propia (canvas)
let P=[],cam={yaw:0.6,pit:0.5,zoom:1,cx:0,cy:0};const cv=$('cv'),ctx=cv.getContext('2d');
function limpiar(){P=[];ptsK=0;$('mapa').style.display='none';dibujar()}
function vistaCam(y,p){cam.yaw=y;cam.pit=p;dibujar()}
// ---- estilo del gráfico (se guarda en el navegador)
const PAL={turbo:[[48,18,59],[70,107,227],[40,187,236],[49,242,153],[162,252,60],[237,208,58],[251,128,34],[210,48,5],[122,4,3]],
 arcoiris:[[0,0,160],[0,60,255],[0,220,255],[60,255,120],[255,255,0],[255,130,0],[230,0,0]],
 calor:[[60,10,90],[120,28,110],[180,50,90],[225,90,55],[248,150,30],[250,210,60],[252,255,170]],
 viridis:[[68,1,84],[59,82,139],[33,145,140],[94,201,98],[253,231,37]],grises:[[45,45,45],[235,235,235]]};
const FONDO={oscuro:{bg:'#0f1722',gr:'#2c3e55',tx:'#9fb3c8'},gris:{bg:'#5b6675',gr:'#7d8898',tx:'#f0f3f7'},claro:{bg:'#ffffff',gr:'#d5dce6',tx:'#3a4a60'}};
const UNI={dist:'m',z:'m',int:''},NOMV={dist:'distancia al LIDAR',z:'altura',int:'intensidad'};
let E=Object.assign({fondo:'oscuro',pal:'turbo',por:'dist',auto:true,min:0,max:5,punto:2,invertir:false},JSON.parse(localStorage.getItem('giarEstilo')||'{}'));
let LUT=[];function lut(){const s=PAL[E.pal]||PAL.turbo;LUT=[];for(let k=0;k<256;k++){let t=k/255;if(E.invertir)t=1-t;const u=t*(s.length-1),i=Math.min(s.length-2,Math.floor(u)),f=u-i;
 LUT.push(`rgb(${s[i].map((v,j)=>Math.round(v+(s[i+1][j]-v)*f)).join(',')})`)}}
function valor(q){return E.por==='z'?q[2]:E.por==='int'?q[3]:Math.hypot(q[0],q[1],q[2]-0.138)}
let claveR='';function rangoAuto(){if(!P.length)return;const c=P.length+E.por;if(c===claveR)return;claveR=c;const v=new Float32Array(P.length);for(let k=0;k<P.length;k++)v[k]=valor(P[k]);v.sort();
 const a=v[Math.floor(0.02*(v.length-1))],b=v[Math.floor(0.98*(v.length-1))];E.min=+a.toFixed(E.por==='int'?0:2);E.max=+(b>a?b:a+1).toFixed(E.por==='int'?0:2)}
function est(c){Object.assign(E,c);if('por' in c)E.auto=true;claveR='';localStorage.setItem('giarEstilo',JSON.stringify(E));lut();dibujar()}
function pintarEstilo(){const F=FONDO[E.fondo];$('vista').style.background=F.bg;$('estilo').className=($('estilo').classList.contains('min')?'min ':'')+(E.fondo==='claro'?'claro':'');
 for(const b of document.querySelectorAll('#estilo button')){const o=b.getAttribute('onclick');b.classList.toggle('sel',o.includes(`'${E.fondo}'`)||o.includes(`'${E.pal}'`)||o.includes(`por:'${E.por}'`)||(o.includes('auto:true')&&E.auto)||(o.includes('invertir')&&E.invertir))}
 $('rmin').value=E.min;$('rmax').value=E.max;$('runid').textContent=`(${NOMV[E.por]}${UNI[E.por]?' en '+UNI[E.por]:''})`;$('spunto').value=E.punto;$('tpunto').textContent=E.punto+' px';$('inf').style.color=F.tx}
function barraColor(W,H,F){const x=W-34,y0=H-230,h=150;for(let k=0;k<h;k++){ctx.fillStyle=LUT[Math.round(255*(1-k/(h-1)))];ctx.fillRect(x,y0+k,14,1)}
 ctx.strokeStyle=F.tx;ctx.strokeRect(x-0.5,y0-0.5,15,h+1);ctx.fillStyle=F.tx;ctx.textAlign='right';const u=UNI[E.por];
 for(let k=0;k<=4;k++){const v=E.max-(E.max-E.min)*k/4;ctx.fillText((E.por==='int'?Math.round(v):v.toFixed(2))+(k===0&&u?' '+u:''),x-4,y0+h*k/4+4)}ctx.textAlign='left'}
function dibujar(){const W=cv.width=cv.clientWidth,H=cv.height=cv.clientHeight,F=FONDO[E.fondo]||FONDO.oscuro;if(!LUT.length)lut();if(E.auto)rangoAuto();pintarEstilo();ctx.fillStyle=F.bg;ctx.fillRect(0,0,W,H);ctx.font='11px sans-serif';
 let R=1;for(const q of P){const r=Math.max(Math.abs(q[0]),Math.abs(q[1]));if(r>R)R=r}R=Math.min(R,12);const sc=0.42*Math.min(W,H)/R*cam.zoom;
 const cy=Math.cos(cam.yaw),sy=Math.sin(cam.yaw),cp=Math.cos(cam.pit),sp=Math.sin(cam.pit);
 const pr=(x,y,z)=>{const xr=x*cy-y*sy,yr=x*sy+y*cy;return[W/2+cam.cx+xr*sc,H/2+cam.cy-(z*cp+yr*sp)*sc,yr*cp-z*sp]};
 ctx.strokeStyle=F.gr;ctx.lineWidth=1;for(let r=1;r<=Math.ceil(R);r++){ctx.beginPath();for(let a=0;a<=64;a++){const t=a/64*2*Math.PI,[u,v]=pr(r*Math.cos(t),r*Math.sin(t),0);a?ctx.lineTo(u,v):ctx.moveTo(u,v)}ctx.stroke()}
 const ax=[[1,0,0,'#e05555','X'],[0,1,0,'#55c055','Y adelante'],[0,0,1,'#5599ff','Z']];const o=pr(0,0,0);for(const [x,y,z,c,n] of ax){const e=pr(x*R*0.25,y*R*0.25,z*R*0.25);ctx.strokeStyle=c;ctx.beginPath();ctx.moveTo(o[0],o[1]);ctx.lineTo(e[0],e[1]);ctx.stroke();ctx.fillStyle=c;ctx.fillText(n,e[0]+3,e[1])}
 const d=(E.max-E.min)||1;const L=P.map(q=>{const p=pr(q[0],q[1],q[2]);return[p[0],p[1],p[2],Math.max(0,Math.min(255,Math.round(255*(valor(q)-E.min)/d)))]});L.sort((a,b)=>b[2]-a[2]);
 const ps=E.punto*Math.max(0.6,Math.min(2,Math.sqrt(cam.zoom)));
 for(const p of L){ctx.fillStyle=LUT[p[3]];ctx.fillRect(p[0]-ps/2,p[1]-ps/2,ps,ps)}
 if(P.length)barraColor(W,H,F);
 const l=pr(0,0,0.138);ctx.fillStyle='#ff4040';ctx.beginPath();ctx.arc(l[0],l[1],4,0,7);ctx.fill();$('inf').textContent=`${P.length} puntos · arrastrar = girar · rueda = zoom · clic derecho = mover · doble clic = centrar`}
let drag=null;cv.onmousedown=e=>{drag=[e.clientX,e.clientY,e.button]};window.onmouseup=()=>drag=null;cv.oncontextmenu=e=>e.preventDefault();
window.onmousemove=e=>{if(!drag)return;const dx=e.clientX-drag[0],dy=e.clientY-drag[1];drag[0]=e.clientX;drag[1]=e.clientY;
 if(drag[2]===2){cam.cx+=dx;cam.cy+=dy}else{cam.yaw+=dx*0.01;cam.pit=Math.max(-0.2,Math.min(1.5707,cam.pit+dy*0.01))}dibujar()};
cv.onwheel=e=>{e.preventDefault();cam.zoom*=e.deltaY<0?1.15:1/1.15;dibujar()};cv.ondblclick=()=>{cam={yaw:0.6,pit:0.5,zoom:1,cx:0,cy:0};dibujar()};
window.onresize=dibujar;tipoBarrido();puertos();dibujar();
// al recargar la página se recupera la sesión, el estado y la última nube
api('sesion').then(j=>{if(j.conectado){conectado(true,j.conexion);estado().catch(()=>{})}});
api('trabajo',{desde:0}).then(j=>{if(j.trabajo&&j.trabajo.estado){poll()}}).catch(()=>{});
</script></body></html>
'''

if __name__ == '__main__':
    main()
