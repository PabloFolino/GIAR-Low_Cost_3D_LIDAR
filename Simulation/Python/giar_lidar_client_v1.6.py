#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Cliente Python externo
 Archivo : giar_lidar_client_v1.6.py           Versión: 1.6   Fecha: 12/12/2026
--------------------------------------------------------------------------------
 Se comunica con el LIDAR usando el protocolo del firmware (Software/src/main.cpp):
   * LIDAR VIRTUAL (CoppeliaSim): por TCP  ->  --tcp 127.0.0.1:5005
   * LIDAR REAL (ESP32)        : por USB   ->  --serial COM5   (requiere pyserial)
 La misma clase GiarLidar sirve para ambos: sólo cambia el transporte.

 Subcomandos:
   medir      una medición simple del TFMini-S (distancia, intensidad, temperatura)
   mover      mueve un motor (pulsos con DIR) o a un ángulo relativo (grados)
   estado     estado de un motor: micropasos, timeStep, corriente, posición, Hall
   hall       lee un sensor Hall: 00 = imán detectado, 01 = libre (ventana ±2°)
   config     timeStep / micropasos / corriente rms / muestras por segundo
   raw        envía bytes en hexadecimal y muestra la respuesta
   escanear   barrido 3D punto a punto desde la PC, guarda la nube y la muestra
   ver        muestra una nube guardada
   consola    modo interactivo
   barrido    barrido EMBEBIDO en el ESP32 (DISP 03): grilla o continuo, por bloques o en vivo
   cono       barrido fino en un cono (centro giro/incl + radio angular)
   bordes     barrido rápido + detección de bordes/pozos + conos finos + mapa 2.5D
   mapa       procesa una nube guardada (mapa 2.5D, pozos, transitabilidad difusa)
   home       (v1.6) INICIALIZA un motor o los dos: busca el Hall y vuelve el offset
   offset     (v1.6) lee o escribe el offset de inicialización (pulsos) de cada motor

 Unidades: ángulos en GRADOS (giro + = antihorario visto desde arriba; inclinación + =
 haz hacia arriba). 0/0 = láser hacia adelante (hacia los LED) y paralelo al piso.
 En 'cono', --radio es un ÁNGULO en grados: el ángulo entre el haz central y el borde
 del cono (no pasos ni cm). A una distancia d cubre un círculo de radio d·tan(radio):
 6° a 1,3 m = 13,7 cm. --paso también es en grados (separación entre haces).
 En 'barrido', --giro y --incl aceptan INI FIN o INI FIN PASO (grados).

 Ejemplos (LIDAR virtual por TCP; para el real: --serial COM5 en lugar de --tcp):
   Medir y leer sensores
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 medir
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 hall --motor giro
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 hall --motor incl
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 estado --motor giro
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 -v raw 59 59 06 04 01 BD     (Hall de giro, trama cruda; 05 = Hall de inclinación)
   Inicialización (Hall + offset)
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 home                    (general: incl. y luego giro)
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 home --motor giro
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 home --motor incl
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 -v raw --espera 20 59 59 07 02 09 FF C3  (general, trama cruda)
   Offsets de inicialización (pulsos con los micropasos vigentes)
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 offset                  (lee los dos)
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 offset --motor giro --pulsos 4889 --dir-busqueda 1
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 offset --motor incl --pulsos 1890 --dir-busqueda 1
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 offset --motor giro --calibrar  (toma la posición actual como frente)
   Mover y configurar
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 mover --motor giro --grados 90
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 mover --motor incl --pulsos 3778 --dir 1
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 config --motor giro --timestep 200 --micropasos 16 --rms 400
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 config --muestras 1000
   Barridos
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 escanear --giro -180 180 2 --incl -15 45 3
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 barrido --modo continuo --giro -60 60 --incl -14 10 2 --muestras 1000
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 barrido --modo grilla --envio buffer --giro -30 30 2 --incl -10 0 5
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 cono --centro 0 -8 --radio 6 --paso 0.25
     python giar_lidar_client_v1.6.py --tcp 127.0.0.1:5005 bordes --png bordes.png
     python giar_lidar_client_v1.6.py mapa bordes_giar_lidar.csv --png mapa.png
================================================================================
"""
import argparse, math, os, socket, sys, time, csv
import numpy as np

# ------------------------------------------------------------------ CONSTANTES
NEMA17, MICROMOTOR = 0, 1
HORARIO, ANTIHORARIO = 0, 1
DEV_LIDAR, DEV_MOTOR, DEV_BARRIDO, DEV_HALL_GIRO, DEV_HALL_INCL = 0x01, 0x02, 0x03, 0x04, 0x05
TASA_MIN, TASA_ESTABLE, TASA_MAX = 1, 1000, 1200        # Hz del TFMini-S (100 por defecto)
STEP_DEG = {NEMA17: 1.8, MICROMOTOR: 18.0}          # paso completo del motor
RATIO = {NEMA17: 125 / 20, MICROMOTOR: 118.067}     # transmisión / reductor
SIGN_HORARIO = {NEMA17: +1, MICROMOTOR: -1}         # igual que CFG.*_SIGN_HORARIO del emulador
# v1.6: inicialización con los Hall (02/09) y offsets en memoria (02/07 leer, 02/08 escribir),
#       subcomandos home y offset; --giro/--incl de barrido aceptan INI FIN [PASO]; radio del
#       cono documentado como ángulo en grados.
# v1.5: tramas de la EXTENSIÓN v2.0 (barrido embebido, DISP 03; ver SIM-003 v1.2 y SIM-006),
#       subcomandos barrido / cono / bordes / mapa, muestras por segundo validadas (1..1200),
#       tramas de hasta 255 bytes (bloques de datos), CSV con TODAS las muestras (sin retorno = 65535).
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
            if ln < 5:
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
        """Configura el TFMini-S (100 Hz por defecto). 1..1000 estable, hasta 1200 posible, más no.
        Devuelve el valor vigente según el eco (o None si no hubo eco)."""
        n = int(n)
        if not TASA_MIN <= n <= TASA_MAX:
            raise ValueError(f'muestras por segundo fuera de rango {TASA_MIN}..{TASA_MAX} (no viable)')
        if n > TASA_ESTABLE:
            print(f'Aviso: {n} Hz supera los {TASA_ESTABLE} Hz estables del TFMini-S')
        v = self.enc16(n)
        self.send([DEV_LIDAR, 0x03] + v)
        f = self.wait(DEV_LIDAR, 0x03)
        if f is None:
            return None
        self.tasa = f[5] | f[6] << 8
        return self.tasa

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

    # --- INICIALIZACIÓN (EXTENSIÓN v3.0): Hall + offset en memoria del ESP32
    @staticmethod
    def _home_dict(f):
        return dict(motor=f[5], dir_busqueda=f[6], micropasos=f[7], offset_pulsos=int.from_bytes(f[8:12], 'little'),
                    inicializado=bool(f[12]))

    def leer_offset(self, m=0xFF):
        """02/07: offset de inicialización de un motor (00, 01) o de los dos (FF)."""
        self.send([DEV_MOTOR, 0x07, m])
        out = []
        for mm in ((MICROMOTOR, NEMA17) if m == 0xFF else (m,)):
            f = self.wait(DEV_MOTOR, 0x07, pred=lambda f, mm=mm: f[5] == mm)
            if f is not None:
                out.append(self._home_dict(f))
        return out

    def escribir_offset(self, m, pulsos, dir_busqueda=1):
        """02/08: guarda el offset (pulsos con los micropasos vigentes) y el sentido de búsqueda."""
        p = int(pulsos)
        if not 0 <= p < 2 ** 32:
            raise ValueError('pulsos fuera de rango')
        self.send([DEV_MOTOR, 0x08, m, 1 if dir_busqueda else 0] + list(p.to_bytes(4, 'little')))
        f = self.wait(DEV_MOTOR, 0x07, pred=lambda f: f[5] == m)
        return None if f is None else self._home_dict(f)

    def inicializar(self, m=0xFF, timeout=60.0):
        """02/09: rutina de inicialización en el ESP32. m = 00 giro, 01 inclinación, FF general.
        Devuelve una lista de dict(motor, error, pulsos_busqueda, grados) (error 0 ok, 1 sin Hall, 2 ocupado)."""
        self.send([DEV_MOTOR, 0x09, m])
        out = []
        for mm in ((MICROMOTOR, NEMA17) if m == 0xFF else (m,)):
            f = self.wait(DEV_MOTOR, 0x09, timeout, pred=lambda f, mm=mm: f[5] == mm)
            if f is None:
                out.append(dict(motor=mm, error=None)); continue
            r = dict(motor=f[5], error=f[6], pulsos_busqueda=int.from_bytes(f[7:11], 'little'),
                     grados=int.from_bytes(f[11:15], 'little', signed=True) / 1000.0)
            self.ang[mm] = r['grados']
            out.append(r)
        return out

    def sincronizar(self):
        """Lee la posición real de ambos ejes (si hay extensiones)."""
        if not self.ext:
            return
        for m in (NEMA17, MICROMOTOR):
            e = self.estado(m)
            if e:
                self.ang[m] = e['grados']; self.micro[m] = e['micropasos']; self.ts[m] = e['time_step_us']

    # --- BARRIDO EMBEBIDO (EXTENSIÓN v2.0, DISP 03). Valores de 16 bits SIEMPRE ×256 (LSB primero),
    #     ángulos en centésimas de grado (int16 con signo), contadores de 32 bits LSB primero.
    @staticmethod
    def _i16(v):
        v = int(round(v))
        if not -32768 <= v <= 32767:
            raise ValueError('valor fuera de int16')
        v &= 0xFFFF
        return [v & 0xFF, v >> 8]

    @staticmethod
    def _u16(v):
        v = int(round(v))
        if not 0 <= v <= 0xFFFF:
            raise ValueError('valor fuera de uint16')
        return [v & 0xFF, v >> 8]

    def barrido_rango(self, m, ini, fin, paso):
        """03/01 (giro) o 03/02 (inclinación): INI, FIN [°] y PASO [°] (centésimas en la trama)."""
        self.send([DEV_BARRIDO, 0x01 if m == NEMA17 else 0x02] +
                  self._i16(ini * 100) + self._i16(fin * 100) + self._u16(paso * 100))
        self.rango = getattr(self, 'rango', {})
        self.rango[m] = (round(ini * 100) / 100, round(fin * 100) / 100, round(paso * 100) / 100)

    def _ack(self, timeout=3.0):
        f = self.wait(DEV_BARRIDO, 0x03, timeout)
        if f is None:
            return None
        err = f[5]
        return dict(error=err, total=int.from_bytes(f[6:10], 'little'), fmt=f[10],
                    estimado_s=f[11] | f[12] << 8,
                    texto=['ok', 'configuración', 'buffer insuficiente', 'ocupado', 'pérdida de pasos'][err]
                    if err < 5 else str(err))

    def barrido_iniciar(self, modo=0, vivo=False, fmt=0, vel=0.0):
        """03/03: MODO (0 grilla, 1 continuo), ENVÍO (0 buffer, 1 vivo), FMT (0 D+I, 1 D, 2 ángulos+D+I),
        VEL [°/s] del giro en modo continuo (0 = la del timeStep)."""
        self.send([DEV_BARRIDO, 0x03, modo, 1 if vivo else 0, fmt] + self._u16(vel * 100))
        a = self._ack()
        if a:
            a.update(modo=modo, vivo=vivo)
        self.barr = a
        return a

    def barrido_cono(self, cg, ci, radio, paso, vivo=False, continuo=True):
        """03/07: cono de dirección central (cg, ci) [°], radio angular y paso [°]. Siempre FMT 2.
        OPC bit 7 = envío en vivo; bit 0 = continuo (filas medidas al vuelo; si no, para y mide)."""
        self.send([DEV_BARRIDO, 0x07] + self._i16(cg * 100) + self._i16(ci * 100) + self._u16(radio * 100) +
                  self._u16(paso * 100) + [(0x80 if vivo else 0x00) | (0x01 if continuo else 0x00)])
        a = self._ack()
        if a:
            a.update(modo=2, vivo=vivo)
        self.barr = a
        return a

    def barrido_estado(self, timeout=2.0):
        self.send([DEV_BARRIDO, 0x04])
        f = self.wait(DEV_BARRIDO, 0x04, timeout)
        if f is None:
            return None
        return dict(fase=f[5], hechos=int.from_bytes(f[6:10], 'little'), total=int.from_bytes(f[10:14], 'little'),
                    bloques=f[14] | f[15] << 8)

    def barrido_abortar(self):
        self.send([DEV_BARRIDO, 0x06])
        return self.wait(DEV_BARRIDO, 0x04)

    @staticmethod
    def decodificar_bloque(f):
        """03/05 -> (bloque, idx0, fmt, lista de tuplas). fmt 0: (d, i); 1: (d,); 2: (giro, incl, d, i)."""
        blk, idx0, n, fmt = f[5] | f[6] << 8, int.from_bytes(f[7:11], 'little'), f[11], f[12]
        p, out = 13, []
        for _ in range(n):
            if fmt == 2:
                g = int.from_bytes(f[p:p + 2], 'little', signed=True) / 100
                i = int.from_bytes(f[p + 2:p + 4], 'little', signed=True) / 100
                d, s = f[p + 4] | f[p + 5] << 8, f[p + 6] | f[p + 7] << 8
                out.append((g, i, d, s)); p += 8
            elif fmt == 0:
                out.append((f[p] | f[p + 1] << 8, f[p + 2] | f[p + 3] << 8)); p += 4
            else:
                out.append((f[p] | f[p + 1] << 8,)); p += 2
        return blk, idx0, fmt, out

    def objetivos_grilla(self):
        """Reproduce el orden de la grilla del ESP32 (serpentina, ángulos cuantizados a pulsos)
        para asignar ángulos a los formatos 0 y 1, que no los transmiten."""
        G, I = self.rango[NEMA17], self.rango[MICROMOTOR]
        I = (max(I[0], TILT_LIM[0]), min(I[1], TILT_LIM[1]), I[2])
        nI = math.floor((I[1] - I[0]) / I[2] + 1e-9)
        nG = math.floor((G[1] - G[0]) / G[2] + 1e-9)
        q = lambda m, a: math.floor(a / self.deg_per_pulse(m) + 0.5) * self.deg_per_pulse(m)
        T = []
        for r in range(nI + 1):
            inc = I[0] + r * I[2]
            for k in range(nG + 1):
                kk = k if r % 2 == 0 else nG - k
                T.append((q(NEMA17, G[0] + kk * G[2]), q(MICROMOTOR, inc)))
        return T

    def barrido_recibir(self, al_llegar=None, timeout=None, lote=8):
        """Junta los resultados del barrido en curso. En vivo: escucha los bloques 03/05 hasta el
        FIN 03/08. Por buffer: consulta el estado hasta que termina y pide los bloques de a 'lote'
        (la FIFO del firmware admite 15 comandos). al_llegar(lista de (giro, incl, d, i)) se llama
        con cada bloque. Devuelve (muestras, fin) con fin = dict(total, validos, t_ms)."""
        a = self.barr
        if not a or a['error'] != 0:
            raise RuntimeError(f'el barrido no se inició: {a}')
        fmt = a['fmt']
        T = self.objetivos_grilla() if fmt != 2 else None
        res, fin = {}, None
        lim = time.time() + (timeout or (a['estimado_s'] * 3 + 20))

        def tomar(f):
            blk, idx0, ff, out = self.decodificar_bloque(f)
            nuevos = []
            for k, v in enumerate(out):
                j = idx0 + k
                if j in res:
                    continue
                if ff == 2:
                    t = v
                else:
                    g, i = T[j] if j < len(T) else (float('nan'), float('nan'))
                    t = (g, i, v[0], v[1] if ff == 0 else 1)
                res[j] = t; nuevos.append(t)
            if nuevos and al_llegar:
                al_llegar(nuevos)

        def fin_de(f):
            return dict(total=int.from_bytes(f[5:9], 'little'), validos=int.from_bytes(f[9:13], 'little'),
                        t_ms=int.from_bytes(f[13:17], 'little'))

        ult = 0.0
        while time.time() < lim:
            self._pump()
            resto = []
            for f in self.frames:
                if f[3] == DEV_BARRIDO and f[4] == 0x05:
                    tomar(f)
                elif f[3] == DEV_BARRIDO and f[4] == 0x08:
                    fin = fin_de(f)
                else:
                    resto.append(f)
            self.frames = resto
            if fin is not None:
                break
            if not a['vivo'] and time.time() - ult > 0.5:      # progreso por buffer
                ult = time.time()
                e = self.barrido_estado()
                if e and e['fase'] in (2, 3):
                    continue
            time.sleep(0.002)
        if fin is None:
            print('Aviso: no llegó el FIN del barrido (timeout)')
            return [res[k] for k in sorted(res)], None
        if len(res) < fin['total']:                             # faltan bloques: se piden
            N = 240 // {0: 4, 1: 2, 2: 8}[fmt]
            faltan = sorted({j // N for j in range(fin['total']) if j not in res})
            for k in range(0, len(faltan), lote):
                grupo = faltan[k:k + lote]
                for b in grupo:
                    self.send([DEV_BARRIDO, 0x05] + self._u16(b))
                for _ in grupo:
                    f = self.wait(DEV_BARRIDO, 0x05, timeout=3.0)
                    if f is None:
                        print('Aviso: falta un bloque'); break
                    tomar(f)
        # posición final de los ejes
        self.sincronizar()
        return [res[k] for k in sorted(res)], fin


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
                self.ax.set_xlim(-r, r); self.ax.set_ylim(-r, r); self.ax.set_zlim(min(0, min(self.zs)), h)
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


# ------------------------------------------------------------------ BARRIDO EMBEBIDO (v1.5)
def _percepcion():
    """Carga giar_percepcion_v1.0.py (mismo directorio; el punto del nombre impide 'import')."""
    import importlib.util
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), 'giar_percepcion_v1.0.py')
    spec = importlib.util.spec_from_file_location('giar_percepcion', path)
    mod = importlib.util.module_from_spec(spec); spec.loader.exec_module(mod)
    return mod


def guardar_muestras(M, salida, t_total=None):
    """M = lista de (giro, incl, d_cm, intensidad). CSV con TODAS las muestras (sin retorno:
    distancia 65535 o intensidad 0, XYZ vacío) para el análisis de pozos; PLY sólo válidas."""
    base, _ = os.path.splitext(salida)
    pts = []
    with open(base + '.csv', 'w', newline='', encoding='utf-8') as f:
        w = csv.writer(f, delimiter=';')
        w.writerow(['x_m', 'y_m', 'z_m', 'giro_deg', 'inclinacion_deg', 'distancia_cm', 'intensidad', 't_s'])
        for g, i, d, s in M:
            if d not in (0, 0xFFFF) and s > 0:
                x, y, z = punto_xyz(g, i, d / 100.0)
                pts.append((x, y, z, g, i, d, s))
                w.writerow([f'{x:.4f}', f'{y:.4f}', f'{z:.4f}', f'{g:.4f}', f'{i:.4f}', d, s, ''])
            else:
                w.writerow(['', '', '', f'{g:.4f}', f'{i:.4f}', d, s, ''])
    with open(base + '.ply', 'w', encoding='utf-8') as f:
        f.write('ply\nformat ascii 1.0\ncomment GIAR Low Cost 3D LIDAR - barrido embebido\n')
        f.write(f'element vertex {len(pts)}\nproperty float x\nproperty float y\nproperty float z\n'
                'property ushort intensity\nend_header\n')
        for p in pts:
            f.write(f'{p[0]:.4f} {p[1]:.4f} {p[2]:.4f} {min(p[6], 65535)}\n')
    print(f'Nube guardada: {base}.ply ({len(pts)} puntos válidos) y {base}.csv ({len(M)} muestras)')
    return pts


def _vista(a):
    if getattr(a, 'sin_vivo', False) or getattr(a, 'png', None):
        return None
    try:
        return VistaEnVivo()
    except Exception as e:
        print(f'Aviso: no se puede mostrar la nube en vivo ({e}); se mostrará al final.')
        return None


def _al_llegar(vista, cont):
    def f(nuevos):
        cont[0] += len(nuevos)
        if vista is None:
            return
        for g, i, d, s in nuevos:
            if d not in (0, 0xFFFF) and s > 0:
                x, y, z = punto_xyz(g, i, d / 100.0)
                vista.agregar((x, y, z), f'({cont[0]} muestras)')
    return f


def _informe(M, fin, t_pc):
    val = sum(1 for g, i, d, s in M if d not in (0, 0xFFFF) and s > 0)
    if fin:
        ts = fin['t_ms'] / 1000
        print(f'Barrido embebido: {fin["total"]} muestras ({fin["validos"]} válidas) en {ts:.2f} s del equipo '
              f'= {fin["total"] / max(ts, 1e-6):.0f} med/s; en la PC {t_pc:.2f} s (incluye la descarga)')
    print(f'Recibidas {len(M)} muestras, {val} válidas, {len(M) - val} sin retorno (-1 / 0xFFFF)')


def barrido_embebido(L, a, vista=None):
    if a.muestras:
        print('Muestras por segundo del TFMini-S:', L.muestras_por_segundo(a.muestras), 'Hz')
    if a.timestep:
        for m in (NEMA17, MICROMOTOR):
            L.time_step(m, a.timestep)
    L.barrido_rango(NEMA17, *a.giro)
    L.barrido_rango(MICROMOTOR, *a.incl)
    modo = 1 if a.modo == 'continuo' else 0
    ack = L.barrido_iniciar(modo, a.envio == 'vivo', a.fmt, a.vel)
    if not ack or ack['error']:
        sys.exit(f'El ESP32 rechazó el barrido: {ack}')
    print(f'Barrido aceptado: {ack["total"]} puntos, formato {ack["fmt"]}, ~{ack["estimado_s"]} s, '
          f'envío {"en vivo" if a.envio == "vivo" else "por bloques desde el buffer"}')
    if vista is not None:
        vista.reset(os.path.basename(a.salida))
    t0 = time.time(); cont = [0]
    try:
        M, fin = L.barrido_recibir(_al_llegar(vista, cont))
    except KeyboardInterrupt:
        print('Interrumpido: se aborta el barrido'); L.barrido_abortar(); M, fin = L.barrido_recibir()
    _informe(M, fin, time.time() - t0)
    return M, fin


def barrido_cono(L, cg, ci, radio, paso, vivo=False, vista=None, al_llegar=None, continuo=True):
    ack = L.barrido_cono(cg, ci, radio, paso, vivo, continuo)
    if not ack or ack['error']:
        print(f'Cono rechazado: {ack}'); return [], None
    print(f'Cono giro={cg:+.2f}° incl={ci:+.2f}° radio={radio:.2f}° paso={paso:.2f}°: {ack["total"]} puntos, '
          f'~{ack["estimado_s"]} s')
    t0 = time.time(); cont = [0]
    M, fin = L.barrido_recibir(al_llegar or _al_llegar(vista, cont))
    _informe(M, fin, time.time() - t0)
    return M, fin


def bordes(L, a):
    """1) barrido continuo rápido hacia el piso  2) bordes/pozos  3) conos finos sobre cada
    región de riesgo  4) mapa 2.5D + transitabilidad + JSON con regiones y cajas de escena."""
    P = _percepcion()
    t0 = time.time()
    if a.muestras:
        L.muestras_por_segundo(a.muestras)
    L.barrido_rango(NEMA17, *a.giro); L.barrido_rango(MICROMOTOR, *a.incl)
    ack = L.barrido_iniciar(1, True, 2, a.vel)
    if not ack or ack['error']:
        sys.exit(f'El ESP32 rechazó el barrido grueso: {ack}')
    print(f'1) Barrido grueso continuo: ~{ack["total"]} puntos')
    M, fin = L.barrido_recibir()
    _informe(M, fin, time.time() - t0)
    t1 = time.time()
    S = P.muestras(*zip(*M)) if M else None
    A = P.analizar_muestras(S, altura=a.altura)
    regs = P.regiones_riesgo(A, alcance=a.alcance)
    print(f'2) Análisis: {int(A["borde"].sum())} bordes, {len(regs)} regiones de riesgo ({1000 * (time.time() - t1):.0f} ms)')
    for r in regs:
        print(f"     {r['tipo']:17s} a {r['distancia']:.2f} m  centro {r['centro']}  n={r['n']}")
    finos = []
    for r in [r for r in regs if r['tipo'] != 'borde'][:a.max_roi]:
        roi = P.roi_para(r, paso=a.paso_fino)
        roi['centro_incl'] = max(TILT_LIM[0] + 0.1, roi['centro_incl'])
        print(f"3) Cono fino sobre {r['tipo']} a {r['distancia']:.2f} m:")
        Mf, _ = barrido_cono(L, roi['centro_giro'], roi['centro_incl'], roi['radio'], roi['paso'], vivo=True)
        r['roi'] = roi; finos += Mf
    todo = M + finos
    t_total = time.time() - t0
    base = os.path.splitext(a.salida)[0]
    guardar_muestras(todo, base + '.ply')
    S2 = P.muestras(*zip(*todo))
    _, Mp, T, regs2, cajas, res = P.procesar(S2, a.png or base + '_mapa.png', base + '_mapa.json',
                                             altura=a.altura, titulo=f'bordes: {len(todo)} muestras en {t_total:.1f} s',
                                             extra=dict(tiempo_total_s=round(t_total, 2), regiones_barrido_grueso=regs))
    print(f'4) Mapa 2.5D: {res["mapa"]["celdas"]}; {len(regs2)} regiones tras los conos finos; '
          f'{len(cajas)} cajas de escena -> {base}_mapa.json / {a.png or base + "_mapa.png"}')
    print(f'Tiempo total de detección: {t_total:.1f} s')
    return regs2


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
             '          rms <motor> <mA> | home [giro|incl] | off [giro|incl] [pulsos dir] | raw <hex...> | pos | salir')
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
            elif k == 'home':
                print(L.inicializar(motor_arg(c[1]) if len(c) > 1 else 0xFF))
            elif k == 'off':
                if len(c) >= 4:
                    print(L.escribir_offset(motor_arg(c[1]), int(c[2]), int(c[3])))
                else:
                    print(L.leer_offset(motor_arg(c[1]) if len(c) > 1 else 0xFF))
            elif k == 'pos':
                print(f'giro={L.ang[NEMA17]:.3f}°  inclinación={L.ang[MICROMOTOR]:.3f}°')
            else:
                print(ayuda)
        except Exception as e:
            print('Error:', e)


def main(argv=None):
    ap = argparse.ArgumentParser(description='Cliente del GIAR Low Cost 3D LIDAR (real o virtual) v1.6',
                                 epilog=__doc__.split('Subcomandos:')[1].split('=====')[0],
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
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
    p.add_argument('--espera', type=float, default=0.5, help='segundos que escucha la respuesta (inicialización: 20)')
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
    p = sp.add_parser('barrido', help='barrido embebido en el ESP32 (DISP 03)')
    p.add_argument('--giro', type=float, nargs='+', default=[-90, 90, 1], metavar='GRADOS',
                   help='grados; PASO por defecto 1° (en modo continuo el giro se muestrea a la tasa del TFMini-S)')
    p.add_argument('--incl', type=float, nargs='+', default=[-15, 30, 3], metavar='GRADOS',
                   help='grados; PASO por defecto 2° (en modo continuo separa las filas)')
    p.add_argument('--modo', choices=['grilla', 'continuo'], default='continuo')
    p.add_argument('--envio', choices=['buffer', 'vivo'], default='vivo')
    p.add_argument('--fmt', type=int, choices=[0, 1, 2], default=0,
                   help='0 = distancia+intensidad, 1 = distancia, 2 = ángulos+distancia+intensidad (continuo: 2)')
    p.add_argument('--vel', type=float, default=0, help='°/s del giro en modo continuo (0 = la del timeStep)')
    p.add_argument('--muestras', type=int, help='Hz del TFMini-S (1..1200; 100 por defecto)')
    p.add_argument('--timestep', type=int, help='timeStep [µs] de ambos motores')
    p.add_argument('--salida', default='barrido_giar_lidar.ply')
    p.add_argument('--png'); p.add_argument('--sin-vivo', action='store_true'); p.add_argument('--no-mostrar', action='store_true')
    p = sp.add_parser('cono', help='barrido fino en un cono (ROI)')
    p.add_argument('--centro', type=float, nargs=2, required=True, metavar=('GIRO', 'INCL'))
    p.add_argument('--radio', type=float, default=5.0,
                   help='radio ANGULAR del cono en grados (ángulo entre el haz central y el borde); '
                        'a la distancia d cubre un círculo de radio d·tan(radio)')
    p.add_argument('--paso', type=float, default=0.25, help='separación entre haces en grados')
    p.add_argument('--envio', choices=['buffer', 'vivo'], default='vivo')
    p.add_argument('--muestras', type=int)
    p.add_argument('--grilla', action='store_true', help='para y mide en cada punto (más lento, ángulo exacto)')
    p.add_argument('--salida', default='cono_giar_lidar.ply')
    p.add_argument('--png'); p.add_argument('--sin-vivo', action='store_true'); p.add_argument('--no-mostrar', action='store_true')
    p = sp.add_parser('bordes', help='detección rápida de bordes y pozos (grueso continuo + conos finos)')
    p.add_argument('--giro', type=float, nargs='+', default=[-60, 60, 1], metavar='GRADOS')
    p.add_argument('--incl', type=float, nargs='+', default=[-15, -3, 1.5], metavar='GRADOS')
    p.add_argument('--vel', type=float, default=0); p.add_argument('--muestras', type=int, default=1000)
    p.add_argument('--paso-fino', type=float, default=0.3); p.add_argument('--max-roi', type=int, default=3)
    p.add_argument('--altura', type=float, default=H_TILT, help='altura del eje de inclinación sobre el piso [m]')
    p.add_argument('--alcance', type=float, default=4.0, help='distancia de interés para pozos [m]')
    p.add_argument('--salida', default='bordes_giar_lidar.ply'); p.add_argument('--png')
    p = sp.add_parser('mapa', help='mapa 2.5D, pozos y transitabilidad de una nube guardada (CSV)')
    p.add_argument('archivo'); p.add_argument('--png'); p.add_argument('--json')
    p.add_argument('--altura', type=float, default=H_TILT)
    p = sp.add_parser('home', help='inicializa con los Hall: general (por defecto) o un motor')
    p.add_argument('--motor', default='ambos', help='giro | incl | ambos')
    p = sp.add_parser('offset', help='lee (sin opciones) o escribe el offset de inicialización')
    p.add_argument('--motor', default='ambos', help='giro | incl | ambos (sólo para leer)')
    p.add_argument('--pulsos', type=int, help='pulsos desde el borde del Hall hasta el frente/horizontal')
    p.add_argument('--dir-busqueda', type=int, choices=[0, 1], default=1, help='DIR con que se busca el Hall')
    p.add_argument('--calibrar', action='store_true',
                   help='calcula el offset para que la posición ACTUAL quede como 0° (mide los pulsos hasta el Hall)')
    a = ap.parse_args(argv)
    for k, pdef in (('giro', 1.0), ('incl', 2.0)):            # INI FIN [PASO]
        v = getattr(a, k, None)
        if isinstance(v, list):
            if len(v) == 2:
                v = v + [pdef]
            if len(v) != 3:
                ap.error(f'--{k} espera INI FIN o INI FIN PASO (grados)')
            setattr(a, k, v)

    if a.cmd == 'ver':
        mostrar_nube(leer_nube(a.archivo), os.path.basename(a.archivo), a.png); return
    if a.cmd == 'mapa':
        P = _percepcion()
        base = os.path.splitext(a.archivo)[0]
        _, Mp, T, regs, cajas, res = P.procesar(P.cargar_csv(a.archivo), a.png or base + '_mapa.png',
                                                a.json or base + '_mapa.json', altura=a.altura,
                                                titulo=os.path.basename(a.archivo))
        print(f'Mapa: {res["mapa"]["celdas"]}; {len(regs)} regiones; {len(cajas)} cajas -> {a.json or base + "_mapa.json"}')
        for r in regs[:10]:
            print(f"  {r['tipo']:17s} a {r['distancia']:.2f} m  centro {r['centro']}  n={r['n']}")
        return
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
            L.t.write(bytes(int(x, 16) for x in a.bytes))
            t0 = time.time()
            while time.time() - t0 < a.espera:
                L._pump(); time.sleep(0.02)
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
        elif a.cmd in ('barrido', 'cono'):
            vista = _vista(a)
            if a.cmd == 'barrido':
                M, fin = barrido_embebido(L, a, vista)
            else:
                if a.muestras:
                    L.muestras_por_segundo(a.muestras)
                if vista is not None:
                    vista.reset(os.path.basename(a.salida))
                M, fin = barrido_cono(L, a.centro[0], a.centro[1], a.radio, a.paso, a.envio == 'vivo', vista,
                                      continuo=not a.grilla)
            pts = guardar_muestras(M, a.salida)
            if a.png:
                mostrar_nube(pts, os.path.basename(a.salida), a.png)
            elif vista is not None and not a.no_mostrar:
                vista.mantener()
            elif not a.no_mostrar:
                mostrar_nube(pts, os.path.basename(a.salida))
        elif a.cmd == 'bordes':
            bordes(L, a)
        elif a.cmd == 'home':
            m = 0xFF if a.motor.lower() in ('ambos', 'ff', 'general') else motor_arg(a.motor)
            print('Inicializando (busca el Hall y vuelve el offset)...')
            for r in L.inicializar(m):
                nom = 'giro' if r['motor'] == NEMA17 else 'inclinación'
                if r['error'] is None:
                    print(f'  {nom}: sin respuesta')
                else:
                    print(f"  {nom}: {['OK', 'NO SE ENCONTRÓ EL HALL', 'OCUPADO (barrido en curso)'][r['error']]}, "
                          f"{r['pulsos_busqueda']} pulsos de búsqueda, ángulo final {r['grados']:+.3f}°")
        elif a.cmd == 'offset':
            m = 0xFF if a.motor.lower() in ('ambos', 'ff') else motor_arg(a.motor)
            if a.calibrar:
                if m == 0xFF:
                    sys.exit('--calibrar requiere --motor giro o incl')
                # mide cuántos pulsos hay desde la posición actual hasta el borde del Hall
                e0 = L.estado(m)
                o = L.leer_offset(m)[0]
                L.escribir_offset(m, 0, a.dir_busqueda)           # offset 0: queda sobre el borde del Hall
                r = L.inicializar(m)[0]
                n = round(abs(r['grados'] - e0['grados']) / L.deg_per_pulse(m))
                L.mover_grados(m, e0['grados'] - L.estado(m)['grados'])
                print('Offset calibrado:', L.escribir_offset(m, n, a.dir_busqueda), f'(antes {o["offset_pulsos"]})')
            elif a.pulsos is not None:
                if m == 0xFF:
                    sys.exit('Para escribir indique --motor giro o incl')
                print(L.escribir_offset(m, a.pulsos, a.dir_busqueda))
            else:
                for o in L.leer_offset(m):
                    nom = 'giro' if o['motor'] == NEMA17 else 'inclinación'
                    print(f"  {nom}: offset {o['offset_pulsos']} pulsos ({o['micropasos']} µP = "
                          f"{o['offset_pulsos'] * STEP_DEG[o['motor']] / o['micropasos'] / RATIO[o['motor']]:.3f}°), "
                          f"búsqueda con DIR {o['dir_busqueda']:02d}, inicializado: {'sí' if o['inicializado'] else 'no'}")
    finally:
        L.t.close()


if __name__ == '__main__':
    main()
