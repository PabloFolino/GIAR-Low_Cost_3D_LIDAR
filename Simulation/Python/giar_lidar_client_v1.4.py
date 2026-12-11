#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Cliente Python externo
 Archivo : giar_lidar_client_v1.4.py           Versión: 1.4   Fecha: 11/12/2026
--------------------------------------------------------------------------------
 Se comunica con el LIDAR usando el protocolo del firmware (Software/src/main.cpp):
   * LIDAR VIRTUAL (CoppeliaSim): por TCP  ->  --tcp 127.0.0.1:5005
   * LIDAR REAL (ESP32)        : por USB   ->  --serial COM5   (requiere pyserial)
 La misma clase GiarLidar sirve para ambos: sólo cambia el transporte.

 Subcomandos:
   medir      una medición simple del TFMini-S
   mover      mueve un motor (pulsos) o a un ángulo (grados)
   estado     estado de un motor (extensión v1.0)
   hall       lee un sensor Hall (extensión v1.0)
   config     timeStep / micropasos / corriente rms / muestras por segundo
   raw        envía bytes en hexadecimal y muestra la respuesta
   escanear   barrido 3D, guarda la nube (.ply/.csv) y la muestra en 3D
   ver        muestra una nube guardada
   consola    modo interactivo

 Ejemplos:
   python giar_lidar_client_v1.4.py --tcp 127.0.0.1:5005 medir
   python giar_lidar_client_v1.4.py --tcp 127.0.0.1:5005 mover --motor giro --grados 90
   python giar_lidar_client_v1.4.py --tcp 127.0.0.1:5005 escanear --giro -180 180 2 --incl -30 45 3
   python giar_lidar_client_v1.4.py --serial COM5 --sin-extensiones medir
   python giar_lidar_client_v1.4.py --tcp 127.0.0.1:5005 escanear --giro -80 -25 0.5 --incl -4 0 0.5 --repetir 5
================================================================================
"""
import argparse, math, os, socket, sys, time, csv
import numpy as np

# ------------------------------------------------------------------ CONSTANTES
NEMA17, MICROMOTOR = 0, 1
HORARIO, ANTIHORARIO = 0, 1
DEV_LIDAR, DEV_MOTOR, DEV_HALL_GIRO, DEV_HALL_INCL = 0x01, 0x02, 0x04, 0x05
STEP_DEG = {NEMA17: 1.8, MICROMOTOR: 18.0}          # paso completo del motor
RATIO = {NEMA17: 125 / 20, MICROMOTOR: 118.067}     # transmisión / reductor
SIGN_HORARIO = {NEMA17: +1, MICROMOTOR: -1}         # igual que CFG.*_SIGN_HORARIO del emulador
# v1.4: la nube 3D se dibuja EN VIVO mientras se escanea (por defecto; --sin-vivo lo desactiva)
#       y la ventana queda abierta al terminar; con --repetir se reutiliza la misma ventana.
# v1.3: mide la velocidad de adquisición (columna t_s en el CSV, resumen pts/s, ETA real),
#       descarta mediciones inválidas (0 cm / intensidad 0 = timeout del TFMini-S) y
#       encadena "mover giro + medir" sin esperar la respuesta intermedia (--sin-encadenar
#       para desactivarlo); la FIFO de 15 comandos del firmware lo permite.
# v1.2: el sentido se autodetecta con la trama de fin de movimiento (modelo viejo o nuevo)
#       y el escaneo muestra progreso, estimación de tiempo y guarda lo medido si se corta con Ctrl+C.
# v1.1: DIR=0 del giro = hacia el lado opuesto al NEMA17 (confirmado 10/12/2026)
TILT_LIM = (-15.0, 75.0)                            # recorrido actual del micromotor (~90°)
H_TILT = 0.138        # m, altura del eje de inclinación sobre el piso
LENS_OFFSET = 0.0105  # m, cara del TFMini-S respecto del eje de inclinación (dirección del haz)
MAX_PULSES_CMD = 65000


def checksum(b):
    return sum(b) & 0xFF


class FrameError(Exception):
    pass


# ------------------------------------------------------------------ TRANSPORTES
class TcpTransport:
    def __init__(self, host, port, timeout=5.0):
        self.s = socket.create_connection((host, port), timeout=timeout)
        self.s.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.s.settimeout(0.05)

    def write(self, data):
        self.s.sendall(bytes(data))

    def read(self):
        try:
            d = self.s.recv(4096)
            if d == b'':
                raise ConnectionError('El LIDAR virtual cerró la conexión')
            return d
        except socket.timeout:
            return b''

    def close(self):
        self.s.close()


class SerialTransport:
    def __init__(self, port, baud=115200):
        import serial  # pip install pyserial
        self.s = serial.Serial(port, baud, timeout=0.05)
        time.sleep(2.0)            # el ESP32 se reinicia al abrir el puerto
        self.s.reset_input_buffer()

    def write(self, data):
        self.s.write(bytes(data))

    def read(self):
        return self.s.read(self.s.in_waiting or 1)

    def close(self):
        self.s.close()


# ------------------------------------------------------------------ PROTOCOLO
class GiarLidar:
    """Protocolo del ESP32 del GIAR LIDAR (real o virtual)."""

    def __init__(self, transport, modo='firmware', extensiones=True, verbose=False, eco_texto=False):
        self.t = transport
        self.modo = modo                # 'firmware' (HH*255+LL) o 'estandar' (HH*256+LL)
        self.ext = extensiones
        self.verbose = verbose
        self.eco_texto = eco_texto
        self.buf = bytearray()
        self.texto = bytearray()
        self.frames = []
        self.micro = {NEMA17: 16, MICROMOTOR: 16}
        self.ts = {NEMA17: 100, MICROMOTOR: 100}
        self.ang = {NEMA17: 0.0, MICROMOTOR: 0.0}   # ángulo estimado por el cliente [°]
        self.pendiente = {}                          # movimientos sin esperar: motor -> ángulo previo

    # --- codificación de 16 bits (H-01)
    def enc16(self, v):
        v = int(v)
        if self.modo == 'estandar':
            if not 0 <= v <= 0xFFFF:
                raise ValueError('valor fuera de rango 0..65535')
            return [v & 0xFF, (v >> 8) & 0xFF]
        if not 0 <= v <= 255 * 255 + 254:
            raise ValueError('valor fuera de rango 0..65279 (modo firmware)')
        hh = v // 255
        return [v - 255 * hh, hh]

    @staticmethod
    def frame(body):
        t = [0x59, 0x59, len(body) + 4] + list(body)
        return bytes(t + [checksum(t)])

    def send(self, body):
        f = self.frame(body)
        if self.verbose:
            print('TX:', f.hex(' ').upper())
        self.t.write(f)

    # --- recepción con resincronización (H-08) y trama compatible (H-02)
    def _pump(self):
        d = self.t.read()
        if d:
            self.buf += d
        while True:
            i = self.buf.find(b'\x59\x59')
            if i < 0:
                keep = 1 if self.buf.endswith(b'\x59') else 0
                self._text(self.buf[:len(self.buf) - keep])
                del self.buf[:len(self.buf) - keep]
                return
            if i > 0:
                self._text(self.buf[:i])
                del self.buf[:i]
            if len(self.buf) < 5:
                return
            ln, dev, cmd = self.buf[2], self.buf[3], self.buf[4]
            if ln == 0x0B and dev == 0x01 and cmd == 0x01:      # firmware actual: 11 bytes sin CHK
                if len(self.buf) < 11:
                    return
                f = bytes(self.buf[:11]); del self.buf[:11]
                self._got(f, compat=True)
                continue
            if ln < 5 or ln > 64:
                del self.buf[:1]; continue
            if len(self.buf) < ln:
                return
            f = bytes(self.buf[:ln])
            if checksum(f[:-1]) != f[-1]:
                del self.buf[:1]; continue
            del self.buf[:ln]
            self._got(f)

    def _text(self, b):
        if not b:
            return
        self.texto += b
        while b'\n' in self.texto:
            line, _, rest = self.texto.partition(b'\n')
            self.texto = bytearray(rest)
            if self.eco_texto:
                print('[ESP32]', line.decode('latin-1').rstrip())

    def _got(self, f, compat=False):
        if self.verbose:
            print('RX:', f.hex(' ').upper(), '(compat)' if compat else '')
        self.frames.append(f)

    def wait(self, dev, cmd, timeout=3.0, pred=None):
        t0 = time.time()
        while True:
            for k, f in enumerate(self.frames):          # v1.3: mira primero lo ya recibido
                if f[3] == dev and f[4] == cmd and (pred is None or pred(f)):
                    return self.frames.pop(k)
            if time.time() - t0 >= timeout:
                return None
            self._pump()

    def flush(self):
        self._pump(); self.frames.clear()

    # --- LIDAR
    def medir(self, timeout=5.0):
        """Devuelve (distancia_cm, intensidad, temperatura_C) o None si no hubo respuesta.
        distancia_cm = None si el TFMini-S no detecta blanco (0xFFFF)."""
        self.send([DEV_LIDAR, 0x01])
        f = self.wait(DEV_LIDAR, 0x01, timeout)
        if f is None:
            return None
        d = f[5] | f[6] << 8
        s = f[7] | f[8] << 8
        t = f[9] | f[10] << 8
        return (None if d == 0xFFFF else d), s, t / 8.0 - 256

    def reset_lidar(self):
        self.send([DEV_LIDAR, 0x02])

    def muestras_por_segundo(self, n):
        self.send([DEV_LIDAR, 0x03] + self.enc16(n))
        return self.wait(DEV_LIDAR, 0x03)

    # --- MOTORES
    def deg_per_pulse(self, m):
        return STEP_DEG[m] / self.micro[m] / RATIO[m]

    def time_step(self, m, us):
        self.send([DEV_MOTOR, 0x02, m] + self.enc16(us)); self.ts[m] = min(int(us), 1000)

    def micropasos(self, m, u):
        self.send([DEV_MOTOR, 0x04, m, int(u)]); self.micro[m] = int(u)

    def corriente(self, m, ma):
        self.send([DEV_MOTOR, 0x05, m] + self.enc16(ma))

    def mover(self, m, direccion, pulsos, esperar=True):
        pulsos = int(pulsos)
        if pulsos <= 0:
            return self.ang[m]
        self.send([DEV_MOTOR, 0x06, m, direccion] + self.enc16(pulsos))
        sign = SIGN_HORARIO[m] * (1 if direccion == HORARIO else -1)
        a_prev = self.ang[m]
        self.ang[m] += sign * pulsos * self.deg_per_pulse(m)
        if esperar:
            dur = pulsos * 2 * self.ts[m] * 1e-6
            if self.ext:
                f = self.wait(DEV_MOTOR, 0x06, timeout=dur * 3 + 5.0, pred=lambda f: f[5] == m)
                if f is not None:
                    return self._fin_movimiento(f, m, a_prev)
                print('Aviso: no llegó el fin de movimiento (¿extensiones desactivadas?)')
            else:
                time.sleep(dur + 2.2)   # firmware real: pasosMotor bloquea + delay(2000) del loop
        else:
            self.pendiente.setdefault(m, a_prev)
        return self.ang[m]

    def _fin_movimiento(self, f, m, a_prev):
        a = int.from_bytes(f[9:13], 'little', signed=True) / 1000.0
        esperado = self.ang[m] - a_prev
        real = a - a_prev
        if abs(esperado) > 1e-6 and esperado * real < 0:
            SIGN_HORARIO[m] = -SIGN_HORARIO[m]
            print(f'Aviso: el sentido de DIR del motor {m} es el opuesto al configurado; '
                  f'se ajustó SIGN_HORARIO[{m}] = {SIGN_HORARIO[m]:+d}')
        elif abs(real - esperado) > 0.5 * abs(esperado) + 0.01:
            print(f'Aviso: el motor {m} se movió {real:+.2f}° y se pidió {esperado:+.2f}° (pérdida de pasos por '
                  f'timeStep chico, límite de recorrido o posición no sincronizada)')
        self.ang[m] = a
        return a

    def recoger_fin(self, m, timeout=0.5):
        """Consume el aviso de fin de movimiento de un mover(..., esperar=False) anterior."""
        if m not in self.pendiente:
            return self.ang[m]
        a_prev = self.pendiente.pop(m)
        if self.ext:
            f = self.wait(DEV_MOTOR, 0x06, timeout=timeout, pred=lambda f: f[5] == m)
            if f is not None:
                return self._fin_movimiento(f, m, a_prev)
        return self.ang[m]

    def mover_grados(self, m, grados, esperar=True):
        """Mueve el eje 'grados' (relativo). Divide en comandos de hasta 65000 pulsos."""
        n = round(abs(grados) / self.deg_per_pulse(m))
        positivo = grados > 0
        # ángulo positivo = antihorario (convención de los ejes del modelo)
        direccion = ANTIHORARIO if (positivo == (SIGN_HORARIO[m] < 0)) else HORARIO
        while n > 0:
            k = min(n, MAX_PULSES_CMD)
            self.mover(m, direccion, k, esperar)
            n -= k
        return self.ang[m]

    def ir_a(self, m, grados, esperar=True):
        if m == MICROMOTOR and TILT_LIM:
            grados = min(max(grados, TILT_LIM[0]), TILT_LIM[1])
        return self.mover_grados(m, grados - self.ang[m], esperar)

    def estado(self, m):
        """EXTENSIÓN v1.0 -> dict con la configuración y posición del motor."""
        self.send([DEV_MOTOR, 0x01, m])
        f = self.wait(DEV_MOTOR, 0x01, pred=lambda f: f[5] == m)
        if f is None:
            return None
        return dict(motor=f[5], ultima_dir=f[6], micropasos=f[7], time_step_us=f[8] | f[9] << 8,
                    rms_mA=f[10] | f[11] << 8,
                    pulsos=int.from_bytes(f[12:16], 'little', signed=True),
                    grados=int.from_bytes(f[16:20], 'little', signed=True) / 1000.0,
                    ocupado=bool(f[20]), hall=f[21])

    def hall(self, dev):
        """EXTENSIÓN v1.0 -> 0 = imán detectado (A3144 activo bajo), 1 = libre."""
        self.send([dev, 0x01])
        f = self.wait(dev, 0x01)
        return None if f is None else f[5]

    def sincronizar(self):
        """Lee la posición real de ambos ejes (si hay extensiones)."""
        if not self.ext:
            return
        for m in (NEMA17, MICROMOTOR):
            e = self.estado(m)
            if e:
                self.ang[m] = e['grados']; self.micro[m] = e['micropasos']; self.ts[m] = e['time_step_us']


# ------------------------------------------------------------------ GEOMETRÍA
def punto_xyz(giro_deg, incl_deg, dist_m):
    """Convierte (giro, inclinación, distancia) en XYZ del marco del LIDAR
    (origen en el piso, sobre el eje de giro; Z arriba; haz en +Y con ejes en 0)."""
    p, t = math.radians(giro_deg), math.radians(incl_deg)
    r = LENS_OFFSET + dist_m                       # a lo largo del haz desde el eje de inclinación
    y_l, z_l = r * math.cos(t), r * math.sin(t)    # rotación sobre X (inclinación)
    x = -y_l * math.sin(p)                         # rotación sobre Z (giro)
    y = y_l * math.cos(p)
    return x, y, H_TILT + z_l


def frange(a, b, paso):
    n = int(math.floor((b - a) / paso + 1e-9))
    return [a + i * paso for i in range(n + 1)]


class VistaEnVivo:
    """Nube 3D que se actualiza mientras llegan los puntos (matplotlib, cada ~0,3 s)."""
    def __init__(self, titulo='GIAR LIDAR - nube en vivo'):
        import matplotlib
        import matplotlib.pyplot as plt
        if matplotlib.get_backend().lower() in ('agg', 'pdf', 'svg', 'template'):
            raise RuntimeError('matplotlib sin ventana (backend no interactivo)')
        self.plt = plt
        plt.ion()
        self.fig = plt.figure(titulo, figsize=(10, 8))
        self.ax = self.fig.add_subplot(projection='3d')
        self.reset('')

    def reset(self, titulo):
        self.ax.cla()
        self.ax.set_xlabel('X [m]'); self.ax.set_ylabel('Y [m]'); self.ax.set_zlabel('Z [m]')
        self.ax.scatter([0], [0], [H_TILT], c='red', s=40, marker='^')
        # una sola colección que se actualiza (redibujar es más barato que agregar colecciones)
        self.sc = self.ax.scatter([0], [0], [0], c=[0], cmap='viridis', vmin=0.0, vmax=2.0, s=2,
                                  depthshade=False)
        self.xs, self.ys, self.zs = [], [], []
        self.n_nuevos, self.t_ult, self.intervalo = 0, 0.0, 0.3
        self.titulo = titulo
        self.lim = [0.5, 0.5]

    def agregar(self, p, info=''):
        self.xs.append(p[0]); self.ys.append(p[1]); self.zs.append(p[2]); self.n_nuevos += 1
        if time.time() - self.t_ult > self.intervalo:
            self.dibujar(info)

    def dibujar(self, info=''):
        t = time.time()
        if self.n_nuevos and self.xs:
            self.sc._offsets3d = (self.xs, self.ys, self.zs)
            self.sc.set_array(np.asarray(self.zs))
            self.n_nuevos = 0
            r = max(self.lim[0], max(map(abs, self.xs[-500:])), max(map(abs, self.ys[-500:])))
            h = max(self.lim[1], max(self.zs[-500:]))
            if r > self.lim[0] or h > self.lim[1]:
                self.lim = [r, h]
                self.ax.set_xlim(-r, r); self.ax.set_ylim(-r, r); self.ax.set_zlim(0, h)
                try:
                    self.ax.set_box_aspect((2 * r, 2 * r, h))
                except Exception:
                    pass
        self.ax.set_title(f'{self.titulo}  {len(self.xs)} puntos  {info}')
        self.plt.pause(0.001)
        # si dibujar tarda, se dibuja menos seguido para no frenar la adquisición (< ~10 % del tiempo)
        self.t_ult = time.time()
        self.intervalo = max(0.3, 10 * (self.t_ult - t))

    def mantener(self):
        self.dibujar('(terminado)')
        self.plt.ioff()
        self.plt.show()


def escanear(L, giro, incl, salida, mostrar=True, vivo=False, encadenar=True, vista=None):
    g0, g1, gp = giro
    i0, i1, ip = incl
    giros, incls = frange(g0, g1, gp), frange(i0, i1, ip)
    total = len(giros) * len(incls)
    encadenar = encadenar and L.ext
    print(f'Escaneo: {len(giros)} x {len(incls)} = {total} puntos '
          f'({"mover+medir encadenados" if encadenar else "mover, esperar y medir"})')
    pts = []
    t0 = time.time()
    if vivo and vista is None:
        try:
            vista = VistaEnVivo()
        except Exception as e:
            print(f'Aviso: no se puede mostrar la nube en vivo ({e}); se mostrará al final.')
    if vista is not None:
        vista.reset(os.path.basename(salida))
    # estimación a priori: movimiento del giro + ~3 ms de UART/TFMini por punto (firmware sin delays)
    t_mov = abs(gp) / L.deg_per_pulse(NEMA17) * 2 * L.ts[NEMA17] * 1e-6
    est = total * ((t_mov + 0.003) if L.ext else 4.0)
    print(f'Tiempo estimado (equipo real con firmware optimizado): ~{est / 60:.1f} min; '
          f'se recalcula con la velocidad medida. Ctrl+C corta y guarda lo medido.')
    n = invalidas = 0
    try:
        for k, inc in enumerate(incls):
            L.ir_a(MICROMOTOR, inc)
            fila = giros if k % 2 == 0 else list(reversed(giros))   # recorrido en serpentina
            for g in fila:
                if encadenar:
                    L.ir_a(NEMA17, g, esperar=False)
                    r = L.medir()
                    L.recoger_fin(NEMA17)
                else:
                    L.ir_a(NEMA17, g)
                    r = L.medir()
                n += 1
                if n % max(1, total // 20) == 0:
                    dt = time.time() - t0
                    vel = n / dt if dt > 0 else 0
                    eta = (total - n) / vel if vel > 0 else 0
                    print(f'  {100 * n / total:5.1f}%  ({n}/{total})  giro={L.ang[NEMA17]:+.1f}°  '
                          f'incl={L.ang[MICROMOTOR]:+.1f}°  puntos={len(pts)}  t={dt:.0f}s  '
                          f'{vel:.1f} med/s  faltan ~{eta / 60:.1f} min', flush=True)
                if r is None:
                    print('Sin respuesta del LIDAR'); invalidas += 1; continue
                d, s, _ = r
                if d is None or d == 0 or s == 0:          # sin blanco o timeout del TFMini-S
                    invalidas += 1; continue
                x, y, z = punto_xyz(L.ang[NEMA17], L.ang[MICROMOTOR], d / 100.0)
                pts.append((x, y, z, L.ang[NEMA17], L.ang[MICROMOTOR], d, s, time.time() - t0))
                if vista is not None:
                    dt = time.time() - t0
                    vista.agregar(pts[-1], f'({100 * n / total:.0f} %, {n / dt if dt > 0 else 0:.1f} med/s)')
    except KeyboardInterrupt:
        print(f'\nEscaneo interrumpido: se guardan los {len(pts)} puntos medidos.')
    dt = time.time() - t0
    if n:
        print(f'Velocidad de adquisición: {n} mediciones en {dt:.1f} s = {n / dt:.2f} med/s '
              f'({1000 * dt / n:.1f} ms por punto); válidas {len(pts)}, sin blanco/inválidas {invalidas}')
    guardar(pts, salida)
    if vista is not None:
        vista.dibujar('(terminado)')
        if mostrar:
            vista.mantener()
    elif mostrar:
        mostrar_nube(pts, titulo=os.path.basename(salida))
    return pts


def guardar(pts, salida):
    base, ext = os.path.splitext(salida)
    with open(base + '.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f, delimiter=';')
        w.writerow(['x_m', 'y_m', 'z_m', 'giro_deg', 'inclinacion_deg', 'distancia_cm', 'intensidad', 't_s'])
        for p in pts:
            w.writerow([f'{p[0]:.4f}', f'{p[1]:.4f}', f'{p[2]:.4f}', f'{p[3]:.4f}', f'{p[4]:.4f}', p[5], p[6],
                        f'{p[7]:.3f}' if len(p) > 7 else ''])
    with open(base + '.ply', 'w', encoding='utf-8') as f:
        f.write('ply\nformat ascii 1.0\ncomment GIAR Low Cost 3D LIDAR\n')
        f.write(f'element vertex {len(pts)}\nproperty float x\nproperty float y\nproperty float z\n'
                'property ushort intensity\nend_header\n')
        for p in pts:
            f.write(f'{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {min(p[6], 65535)}\n')
    print(f'Nube guardada: {base}.ply y {base}.csv ({len(pts)} puntos)')


def leer_nube(path):
    pts = []
    if path.lower().endswith('.csv'):
        with open(path, encoding='utf-8') as f:
            r = csv.reader(f, delimiter=';'); next(r)
            for row in r:
                pts.append(tuple(float(v) if v else 0.0 for v in row))
    else:
        with open(path, encoding='utf-8') as f:
            n = 0
            for line in f:
                if line.startswith('element vertex'):
                    n = int(line.split()[2])
                if line.strip() == 'end_header':
                    break
            for _ in range(n):
                v = f.readline().split()
                pts.append((float(v[0]), float(v[1]), float(v[2]), 0, 0, 0, float(v[3]) if len(v) > 3 else 0))
    return pts


def _scatter(ax, pts):
    xs, ys, zs = [p[0] for p in pts], [p[1] for p in pts], [p[2] for p in pts]
    ax.scatter(xs, ys, zs, c=zs, cmap='viridis', s=2)
    ax.scatter([0], [0], [H_TILT], c='red', s=40, marker='^')
    ax.set_xlabel('X [m]'); ax.set_ylabel('Y [m]'); ax.set_zlabel('Z [m]')
    rng = max(max(map(abs, xs + [0.1])), max(map(abs, ys + [0.1])), max(zs + [0.1]))
    ax.set_xlim(-rng, rng); ax.set_ylim(-rng, rng); ax.set_zlim(0, max(zs + [0.5]))
    try:
        ax.set_box_aspect((2 * rng, 2 * rng, max(zs + [0.5])))
    except Exception:
        pass


def mostrar_nube(pts, titulo='Nube de puntos', archivo_png=None):
    if not pts:
        print('No hay puntos para mostrar'); return
    try:
        import open3d as o3d   # opcional
        if archivo_png is None:
            pc = o3d.geometry.PointCloud()
            pc.points = o3d.utility.Vector3dVector([p[:3] for p in pts])
            o3d.visualization.draw_geometries([pc], window_name=titulo)
            return
    except ImportError:
        pass
    import matplotlib
    if archivo_png:
        matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig = plt.figure(figsize=(10, 8))
    ax = fig.add_subplot(projection='3d')
    _scatter(ax, pts)
    ax.set_title(f'GIAR LIDAR - {titulo} ({len(pts)} puntos)')
    if archivo_png:
        fig.savefig(archivo_png, dpi=90); print('Imagen:', archivo_png)
    else:
        plt.show()


# ------------------------------------------------------------------ LÍNEA DE COMANDOS
def motor_arg(s):
    s = s.lower()
    if s in ('0', 'giro', 'nema17', 'pan'):
        return NEMA17
    if s in ('1', 'incl', 'inclinacion', 'micromotor', 'tilt'):
        return MICROMOTOR
    raise argparse.ArgumentTypeError('motor: giro|0 o incl|1')


def conectar(a):
    if a.tcp:
        host, _, port = a.tcp.partition(':')
        tr = TcpTransport(host or '127.0.0.1', int(port or 5005))
    elif a.serial:
        tr = SerialTransport(a.serial, a.baud)
    else:
        sys.exit('Indique --tcp HOST:PUERTO (LIDAR virtual) o --serial PUERTO (LIDAR real)')
    L = GiarLidar(tr, modo=a.modo, extensiones=not a.sin_extensiones, verbose=a.verbose, eco_texto=a.texto)
    L.flush()
    L.sincronizar()
    return L


def consola(L):
    ayuda = ('Comandos: med | mov <giro|incl> <grados> | ir <giro|incl> <grados> | pul <giro|incl> <dir 0/1> <pulsos>\n'
             '          est <giro|incl> | hall <giro|incl> | ts <motor> <us> | up <motor> <micropasos>\n'
             '          rms <motor> <mA> | raw <hex...> | pos | salir')
    print(ayuda)
    while True:
        try:
            c = input('lidar> ').split()
        except EOFError:
            break
        if not c:
            continue
        try:
            k = c[0].lower()
            if k in ('salir', 'exit', 'q'):
                break
            elif k == 'med':
                print(L.medir())
            elif k == 'mov':
                print(f'{L.mover_grados(motor_arg(c[1]), float(c[2])):.3f}°')
            elif k == 'ir':
                print(f'{L.ir_a(motor_arg(c[1]), float(c[2])):.3f}°')
            elif k == 'pul':
                print(f'{L.mover(motor_arg(c[1]), int(c[2]), int(c[3])):.3f}°')
            elif k == 'est':
                print(L.estado(motor_arg(c[1])))
            elif k == 'hall':
                print(L.hall(DEV_HALL_GIRO if motor_arg(c[1]) == NEMA17 else DEV_HALL_INCL))
            elif k == 'ts':
                L.time_step(motor_arg(c[1]), int(c[2]))
            elif k == 'up':
                L.micropasos(motor_arg(c[1]), int(c[2]))
            elif k == 'rms':
                L.corriente(motor_arg(c[1]), int(c[2]))
            elif k == 'raw':
                L.t.write(bytes(int(x, 16) for x in c[1:])); time.sleep(0.3); L._pump()
                for f in L.frames:
                    print('RX:', f.hex(' ').upper())
                L.frames.clear()
            elif k == 'pos':
                print(f'giro={L.ang[NEMA17]:.3f}°  inclinación={L.ang[MICROMOTOR]:.3f}°')
            else:
                print(ayuda)
        except Exception as e:
            print('Error:', e)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Cliente del GIAR Low Cost 3D LIDAR (real o virtual) v1.2')
    ap.add_argument('--tcp', help='HOST:PUERTO del LIDAR virtual (CoppeliaSim), p.ej. 127.0.0.1:5005')
    ap.add_argument('--serial', help='Puerto serie del LIDAR real, p.ej. COM5 o /dev/ttyUSB0')
    ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--modo', choices=['firmware', 'estandar'], default='firmware',
                    help='codificación de 16 bits: firmware = HH*255+LL (main.cpp actual)')
    ap.add_argument('--sin-extensiones', action='store_true', help='no usar tramas de extensión v1.2')
    ap.add_argument('-v', '--verbose', action='store_true', help='muestra las tramas TX/RX en hexadecimal')
    ap.add_argument('--texto', action='store_true', help='muestra el texto de depuración del ESP32')
    sp = ap.add_subparsers(dest='cmd', required=True)
    sp.add_parser('medir')
    p = sp.add_parser('mover'); p.add_argument('--motor', type=motor_arg, required=True)
    g = p.add_mutually_exclusive_group(required=True)
    g.add_argument('--grados', type=float, help='movimiento relativo en grados (+ = antihorario)')
    g.add_argument('--pulsos', type=int, help='cantidad de pulsos (con --dir)')
    p.add_argument('--dir', type=int, default=0, choices=[0, 1], help='0 = HORARIO, 1 = ANTIHORARIO')
    p = sp.add_parser('estado'); p.add_argument('--motor', type=motor_arg, required=True)
    p = sp.add_parser('hall'); p.add_argument('--motor', type=motor_arg, required=True)
    p = sp.add_parser('config'); p.add_argument('--motor', type=motor_arg)
    p.add_argument('--timestep', type=int); p.add_argument('--micropasos', type=int)
    p.add_argument('--rms', type=int); p.add_argument('--muestras', type=int)
    p = sp.add_parser('raw'); p.add_argument('bytes', nargs='+', help='p.ej. 59 59 06 01 01 BA')
    p = sp.add_parser('escanear')
    p.add_argument('--giro', type=float, nargs=3, default=[-180, 178, 2], metavar=('INI', 'FIN', 'PASO'))
    p.add_argument('--incl', type=float, nargs=3, default=[-15, 75, 3], metavar=('INI', 'FIN', 'PASO'))
    p.add_argument('--salida', default='nube_giar_lidar.ply')
    p.add_argument('--timestep', type=int, help='timeStep [µs] para ambos motores antes de escanear')
    p.add_argument('--no-mostrar', action='store_true')
    p.add_argument('--vivo', action='store_true', help='(por defecto desde v1.4) nube en vivo')
    p.add_argument('--sin-vivo', action='store_true', help='no dibuja mientras escanea; muestra al final')
    p.add_argument('--png', help='guarda una imagen de la nube en lugar de abrir una ventana')
    p.add_argument('--volver', action='store_true', help='vuelve a 0°/0° al terminar')
    p.add_argument('--repetir', type=int, default=1,
                   help='repite el barrido N veces (salida_001.ply, ...), p.ej. para seguir un objeto que se mueve')
    p.add_argument('--sin-encadenar', action='store_true',
                   help='espera el fin de cada movimiento antes de pedir la medición (como v1.2)')
    p = sp.add_parser('ver'); p.add_argument('archivo'); p.add_argument('--png')
    sp.add_parser('consola')
    a = ap.parse_args(argv)

    if a.cmd == 'ver':
        mostrar_nube(leer_nube(a.archivo), os.path.basename(a.archivo), a.png); return
    L = conectar(a)
    try:
        if a.cmd == 'medir':
            r = L.medir()
            if r is None:
                print('Sin respuesta')
            else:
                d, s, t = r
                print(f'Distancia: {"sin blanco" if d is None else f"{d} cm"}  Intensidad: {s}  Temperatura: {t:.1f} °C')
        elif a.cmd == 'mover':
            if a.grados is not None:
                ang = L.mover_grados(a.motor, a.grados)
            else:
                ang = L.mover(a.motor, a.dir, a.pulsos)
            print(f'Ángulo del eje: {ang:.3f}°')
        elif a.cmd == 'estado':
            print(L.estado(a.motor))
        elif a.cmd == 'hall':
            v = L.hall(DEV_HALL_GIRO if a.motor == NEMA17 else DEV_HALL_INCL)
            print('Sin respuesta' if v is None else ('IMÁN DETECTADO (0)' if v == 0 else 'libre (1)'))
        elif a.cmd == 'config':
            if a.muestras is not None:
                print('Eco:', L.muestras_por_segundo(a.muestras))
            for m in ([a.motor] if a.motor is not None else []):
                if a.timestep is not None: L.time_step(m, a.timestep)
                if a.micropasos is not None: L.micropasos(m, a.micropasos)
                if a.rms is not None: L.corriente(m, a.rms)
            time.sleep(0.2)
            if a.motor is not None and L.ext:
                print(L.estado(a.motor))
        elif a.cmd == 'raw':
            L.t.write(bytes(int(x, 16) for x in a.bytes)); time.sleep(0.5); L._pump()
            for f in L.frames:
                print('RX:', f.hex(' ').upper())
            if not L.frames:
                print('(sin respuesta binaria)')
        elif a.cmd == 'escanear':
            if a.timestep:
                for m in (NEMA17, MICROMOTOR):
                    L.time_step(m, a.timestep)
            vivo = not a.sin_vivo and not a.png
            vista = None
            if vivo:
                try:
                    vista = VistaEnVivo()
                except Exception as e:
                    print(f'Aviso: no se puede mostrar la nube en vivo ({e}); se mostrará al final.')
            for rep in range(max(1, a.repetir)):
                salida = a.salida
                if a.repetir > 1:
                    b, e = os.path.splitext(a.salida)
                    salida = f'{b}_{rep + 1:03d}{e}'
                    print(f'--- Barrido {rep + 1}/{a.repetir} -> {salida}')
                ultimo = rep == max(1, a.repetir) - 1
                pts = escanear(L, a.giro, a.incl, salida,
                               mostrar=ultimo and not a.no_mostrar and not a.png and vista is None, vivo=False,
                               encadenar=not a.sin_encadenar, vista=vista)
                if a.png and ultimo:
                    mostrar_nube(pts, os.path.basename(salida), a.png)
            if a.volver:
                L.ir_a(MICROMOTOR, 0); L.ir_a(NEMA17, 0)
            if vista is not None and not a.no_mostrar:
                vista.mantener()               # la ventana queda abierta hasta cerrarla
        elif a.cmd == 'consola':
            consola(L)
    finally:
        L.t.close()


if __name__ == '__main__':
    main()
