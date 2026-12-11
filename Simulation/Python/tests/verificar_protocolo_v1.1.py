#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Verificación del protocolo y de las convenciones
 Archivo : verificar_protocolo_v1.1.py        Versión: 1.1   Fecha: 12/12/2026
 v1.1: Hall en su posición del CAD (giro -90°, inclinación +20°), inicialización y offsets
       (02/07, 02/08, 02/09, SIM-003 v1.3 §4.3); arranca el banco en una posición cualquiera.
 Proyecto: GIAR-Low_Cost_3D_LIDAR / Simulation   (SIM-003 v1.2 §2-§7, SIM-006)
--------------------------------------------------------------------------------
 Recorre, contra el LIDAR virtual (o el real), todas las tramas de ejemplo del
 documento de protocolo y las convenciones geométricas, y escribe un informe
 PASA / FALLA en Markdown:

   §2  formato 59 59 LONG DISP CMD DATOS CHK (checksum de todos los ejemplos)
   §3  LIDAR: medición simple (12 bytes, temperatura cruda T/8-256), reinicio
       (vuelve a 100 Hz), muestras por segundo 1..1200 (rechaza 0 y >1200),
       -1 (0xFFFF) sin blanco / más de 12 m
   §4  drivers: timeStep, micropasos 1..128, corriente máxima (600 mA),
       DIR 00/01, trama de estado (4.1) y de fin de movimiento (4.2)
   §5  sensores Hall: 00 = imán detectado, 01 = libre, ventana ±2°
   §6  convenciones: 0/0 = láser hacia +Y (adelante), giro + (DIR 0) hacia -X,
       grados por pulso con 16 micropasos (0,018° y 0,009529°)
   §7  extensión v2.0: barrido embebido (rango, iniciar, estado, bloques, FIN,
       cono, abortar, ocupado)

   Sin argumentos lanza el banco de pruebas (mock_coppelia_esp32_v1.5.py, escena
   grande) en el puerto 5150. Con --tcp HOST:PUERTO usa un CoppeliaSim abierto con
   la escena grande v1.2 (o --serial COM5 para el equipo real con firmware v2.0).

   python verificar_protocolo_v1.0.py [--tcp 127.0.0.1:5005] [--informe archivo.md]
================================================================================
"""
import argparse, datetime, importlib.util, math, os, subprocess, sys, time

HERE = os.path.dirname(os.path.abspath(__file__))
CLIENTE = os.path.join(HERE, '..', 'giar_lidar_client_v1.6.py')
MOCK = os.path.join(HERE, 'mock_coppelia_esp32_v1.5.py')

spec = importlib.util.spec_from_file_location('cliente', CLIENTE)
C = importlib.util.module_from_spec(spec); spec.loader.exec_module(C)
NEMA17, MICRO = C.NEMA17, C.MICROMOTOR

R = []          # (sección, prueba, ok, detalle)


def chk(sec, nombre, ok, det=''):
    R.append((sec, nombre, bool(ok), det))
    print(f'  [{"PASA" if ok else "FALLA"}] {sec} {nombre}  {det}')
    return ok


def hx(f):
    return ' '.join(f'{b:02X}' for b in f) if f else '(nada)'


EJEMPLOS_DOC = [     # tramas tal cual figuran en SIM-003 (§3 y §4), en hexadecimal
    '59 59 06 01 01 BA', '59 59 06 01 02 BB', '59 59 08 01 03 64 00 22', '59 59 0C 01 01 FE 00 B0 13 C8 08 51',
    '59 59 09 02 02 00 C8 00 87', '59 59 08 02 04 01 10 D1', '59 59 09 02 05 00 91 01 54',
    '59 59 0A 02 06 00 00 8C 0C 5C', '59 59 0A 02 06 00 01 6E 4E 81', '59 59 0A 02 06 01 01 D0 0E A4',
    '59 59 06 04 01 BD', '59 59 06 05 01 BE']


def raw(L, hexs, dev, cmd, timeout=3.0, pred=None):
    L.t.write(bytes(int(x, 16) for x in hexs.split()))
    return L.wait(dev, cmd, timeout, pred)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('--tcp'); ap.add_argument('--serial'); ap.add_argument('--baud', type=int, default=115200)
    ap.add_argument('--informe', default=None)
    a = ap.parse_args()
    proc = None
    if not a.tcp and not a.serial:
        proc = subprocess.Popen([sys.executable, MOCK, '--puerto', '5150', '--escena', 'grande', '--arranque', '135', '30',
                                 '--perfil', 'firmware_optimizado'], stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
        time.sleep(2.0)
        a.tcp = '127.0.0.1:5150'
    try:
        if a.tcp:
            h, _, p = a.tcp.partition(':')
            for intento in range(20):                       # espera a que el banco abra el puerto
                try:
                    tr = C.TcpTransport(h, int(p)); break
                except OSError:
                    time.sleep(0.5)
            else:
                sys.exit(f'No se pudo conectar a {a.tcp} (banco: {proc and proc.poll()})')
        else:
            tr = C.SerialTransport(a.serial, a.baud)
        L = C.GiarLidar(tr, modo='firmware', extensiones=True)
        L.flush(); L.sincronizar()
        ejecutar(L)
    finally:
        if proc:
            proc.terminate()
    informe(a.informe or os.path.join(HERE, f'verificacion_protocolo_{datetime.date.today():%Y%m%d}.md'))


def ejecutar(L):
    print('§2 Formato de trama')
    malos = [e for e in EJEMPLOS_DOC if sum(int(x, 16) for x in e.split()[:-1]) & 0xFF != int(e.split()[-1], 16)]
    chk('§2', f'checksum de los {len(EJEMPLOS_DOC)} ejemplos del documento', not malos, ', '.join(malos))
    f = bytes.fromhex('59590C0101FE00B013C80851')
    chk('§3.1', 'ejemplo 254 cm / 5040 / 25 °C', (f[5] | f[6] << 8, f[7] | f[8] << 8, (f[9] | f[10] << 8) / 8 - 256) == (254, 5040, 25.0))

    print('§4.3 Inicialización (Hall + offset)')
    e0 = L.estado(NEMA17)['grados'], L.estado(MICRO)['grados']
    offs = L.leer_offset(0xFF)
    chk('§4.3', '02/07 FF: lee los dos offsets (inclinación y giro)', len(offs) == 2 and not any(o['inicializado'] for o in offs),
        str(offs))
    f = raw(L, '59 59 07 02 09 FF C3', 2, 9, timeout=40, pred=lambda f: f[5] == 1)
    g = L.wait(2, 9, 40, pred=lambda f: f[5] == 0)
    ok = f is not None and g is not None and f[2] == 0x10 and f[6] == 0 and g[6] == 0
    chk('§4.3', f'02/09 FF general desde giro {e0[0]:.0f}°, incl. {e0[1]:.0f}°: dos respuestas de 16 bytes sin error', ok,
        f'{hx(f)} / {hx(g)}')
    L.sincronizar()
    chk('§4.3', 'después de inicializar: giro 0° (hacia los LED) e inclinación 0° (horizontal) ±0,02°',
        abs(L.ang[NEMA17]) < 0.02 and abs(L.ang[MICRO]) < 0.02, f'{L.ang[NEMA17]:+.4f}° / {L.ang[MICRO]:+.4f}°')
    chk('§4.3', 'offsets: inicializado = 1', all(o['inicializado'] for o in L.leer_offset(0xFF)))
    o = L.leer_offset(MICRO)[0]
    w = L.escribir_offset(MICRO, o['offset_pulsos'] + 105, 1)
    chk('§4.3', '02/08 escribe el offset y devuelve la lectura', w and w['offset_pulsos'] == o['offset_pulsos'] + 105, str(w))
    r = L.inicializar(MICRO)[0]
    chk('§4.3', '02/09 01 con offset +105 pulsos: termina 1,0° más abajo', abs(r['grados'] + 105 * 18 / 16 / 118.067) < 0.02, str(r))
    L.escribir_offset(MICRO, o['offset_pulsos'], 1)
    r = L.inicializar(MICRO)[0]
    chk('§4.3', '02/09 01 con el offset original: vuelve a 0°', abs(r['grados']) < 0.02, str(r))
    L.ir_a(NEMA17, 37)
    r = L.inicializar(NEMA17)[0]
    chk('§4.3', '02/09 00 desde +37°: giro a 0°', r['error'] == 0 and abs(r['grados']) < 0.02, str(r))
    L.sincronizar()

    print('§3 LIDAR (TFMini-S)')
    L.ir_a(MICRO, 0); L.ir_a(NEMA17, 0)
    f = raw(L, '59 59 06 01 01 BA', 1, 1)
    ok = f is not None and len(f) == 12 and f[2] == 0x0C and sum(f[:-1]) & 0xFF == f[-1]
    chk('§3.1', 'medición simple: 12 bytes, LONG 0C, CHK', ok, hx(f))
    if f:
        d, s, t = f[5] | f[6] << 8, f[7] | f[8] << 8, f[9] | f[10] << 8
        chk('§3.1', 'temperatura cruda T/8-256', -20 <= t / 8 - 256 <= 70, f'T={t} -> {t / 8 - 256:.1f} °C')
        chk('§6', '0/0 = láser hacia +Y: pared y = +5 m', 470 <= d <= 515, f'{d} cm, intensidad {s}')
    for v, esp in ((100, 100), (1000, 1000), (1200, 1200)):
        chk('§3.3', f'muestras por segundo {v} Hz aceptado', L.muestras_por_segundo(v) == esp)
    for v in (0, 1300, 2000):
        f = raw(L, ' '.join(f'{b:02X}' for b in L.frame([1, 3] + L.enc16(v))), 1, 3)
        e = f[5] | f[6] << 8 if f else None
        chk('§3.3', f'{v} Hz rechazado (el eco conserva el valor vigente)', e == 1200, f'eco {e}')
    raw(L, '59 59 06 01 02 BB', 1, 2, timeout=1.3)
    f = raw(L, ' '.join(f'{b:02X}' for b in L.frame([1, 3, 0, 0])), 1, 3)
    chk('§3.2', 'reinicio: vuelve a 100 Hz', f is not None and (f[5] | f[6] << 8) == 100, hx(f))
    L.ir_a(MICRO, 30)
    r = L.medir()
    chk('§3.4', 'sin blanco (más de 12 m / cielo abierto) = -1 (0xFFFF)', r is not None and r[0] is None and r[1] == 0,
        f'{r}')
    L.ir_a(MICRO, 0)

    print('§4 Drivers')
    raw(L, '59 59 09 02 02 00 C8 00 87', 0, 0, timeout=0.05); L.ts[NEMA17] = 200
    raw(L, '59 59 08 02 04 01 10 D1', 0, 0, timeout=0.05)
    raw(L, '59 59 09 02 05 00 91 01 54', 0, 0, timeout=0.05)
    e = L.estado(NEMA17)
    chk('§4.1', 'estado NEMA17: timeStep 200 µs, 400 mA', e and e['time_step_us'] == 200 and e['rms_mA'] == 400, str(e))
    f = raw(L, hx(L.frame([2, 1, 0])), 2, 1)
    chk('§4.1', 'trama de estado: LONG 0x17 (23 bytes) + CHK', f is not None and len(f) == 23 and f[2] == 0x17 and sum(f[:-1]) & 0xFF == f[-1], hx(f))
    for u in (1, 2, 4, 8, 16, 32, 64, 128):
        L.micropasos(MICRO, u)
    e1 = L.estado(MICRO)
    L.send([2, 4, MICRO, 3]); e2 = L.estado(MICRO)
    chk('§4', 'micropasos 1..128 (potencias de 2); 3 se rechaza', e1['micropasos'] == 128 and e2['micropasos'] == 128,
        f'{e1["micropasos"]} / {e2["micropasos"]}')
    L.micropasos(MICRO, 16)
    L.corriente(MICRO, 900); e = L.estado(MICRO)
    chk('§4', 'corriente máxima limitada a 600 mA', e['rms_mA'] == 600, f'{e["rms_mA"]} mA')
    L.corriente(MICRO, 400)
    L.time_step(NEMA17, 100)
    a0 = L.estado(NEMA17)['grados']
    f = raw(L, '59 59 0A 02 06 00 00 8C 0C 5C', 2, 6, timeout=10, pred=lambda f: f[5] == 0)
    chk('§4.2', 'fin de movimiento: LONG 0x0E', f is not None and f[2] == 0x0E and len(f) == 14, hx(f))
    e = L.estado(NEMA17)
    dg = e['grados'] - a0
    chk('§6', 'DIR 00 + 3200 pulsos = +57,6° (hacia -X, lado opuesto al NEMA17)', abs(dg - 57.6) < 0.01, f'{dg:+.3f}°')
    chk('§6', 'NEMA17 con 16 µP: 0,018°/pulso', abs(dg / 3200 - 0.018) < 1e-6, f'{dg / 3200:.6f}')
    raw(L, '59 59 0A 02 06 00 01 8C 0C 5D', 2, 6, timeout=10, pred=lambda f: f[5] == 0)
    chk('§4', 'DIR 01 vuelve (sentido contrario)', abs(L.estado(NEMA17)['grados'] - a0) < 0.01)
    b0 = L.estado(MICRO)['grados']
    raw(L, '59 59 0A 02 06 01 01 D0 0E A4', 2, 6, timeout=10, pred=lambda f: f[5] == 1)
    db = L.estado(MICRO)['grados'] - b0
    chk('§6', 'micromotor DIR 01 + 3778 pulsos = haz sube 36,0°', abs(db - 36.0) < 0.05, f'{db:+.3f}°')
    chk('§6', 'micromotor con 16 µP: 0,009529°/pulso', abs(db / 3778 - 18 / 16 / 118.067) < 1e-6, f'{db / 3778:.6f}')
    L.sincronizar(); L.ir_a(MICRO, 0)
    L.ir_a(NEMA17, 45)
    r = L.medir()
    chk('§6', 'giro +45° apunta a la columna 2 en (-3,5; 3,5)', r and r[0] and 440 <= r[0] <= 490, f'{r}')
    L.ir_a(NEMA17, -45)
    r = L.medir()
    chk('§6', 'giro -45° apunta a la esquina (5; 5) a ~7 m', r and r[0] and 680 <= r[0] <= 720, f'{r}')

    print('§5 Sensores Hall')
    for ang, esp in ((0, 1), (-90, 0), (-88.5, 0), (-91.9, 0), (-87.5, 1), (-80, 1)):
        L.ir_a(NEMA17, ang)
        v = L.hall(C.DEV_HALL_GIRO)
        chk('§5', f'Hall de giro a {ang:+.1f}° = {esp:02d}', v == esp, f'leído {v}')
    for ang, esp in ((0, 1), (20, 0), (18.5, 0), (21.9, 0), (17.5, 1)):
        L.ir_a(MICRO, ang)
        v = L.hall(C.DEV_HALL_INCL)
        chk('§5', f'Hall de inclinación a {ang:+.1f}° = {esp:02d}', v == esp, f'leído {v}')
    L.ir_a(MICRO, 0); L.ir_a(NEMA17, 0)

    print('§7 Extensión v2.0: barrido embebido')
    L.muestras_por_segundo(1000)
    L.barrido_rango(NEMA17, -10, 10, 2); L.barrido_rango(MICRO, -5, 0, 5)
    ack = L.barrido_iniciar(0, False, 0, 0)
    chk('§7.3', 'INICIAR grilla 11 x 2 = 22 puntos, formato 0', ack and ack['error'] == 0 and ack['total'] == 22, str(ack))
    L.send([3, 3, 0, 0, 0, 0, 0]); a2 = L._ack()
    chk('§7.3', 'segundo INICIAR durante el barrido = error 3 (ocupado)', a2 and a2['error'] == 3, str(a2))
    M, fin = L.barrido_recibir()
    chk('§7.5', 'bloques por buffer: 22 muestras con ángulos reconstruidos', len(M) == 22 and fin and fin['total'] == 22,
        f'{len(M)} muestras, FIN {fin}')
    if M:
        chk('§7.5', 'orden serpentina (fila 2 de +10° a -10°)', abs(M[11][0] - 10) < 0.02 and abs(M[-1][0] + 10) < 0.02,
            f'{M[11][:2]} ... {M[-1][:2]}')
    e = L.barrido_estado()
    chk('§7.4', 'ESTADO: fase 2 (terminado), 22/22, 1 bloque', e == dict(fase=2, hechos=22, total=22, bloques=1), str(e))
    L.barrido_rango(NEMA17, -30, 30, 1); L.barrido_rango(MICRO, -10, 10, 5)
    L.barrido_iniciar(1, True, 2, 0)
    M, fin = L.barrido_recibir()
    ok = fin and len(M) == fin['total'] and fin['t_ms'] > 0
    chk('§7.3', 'continuo en vivo (formato 2) a 1000 Hz', ok, f'{len(M)} muestras en {fin and fin["t_ms"]} ms '
        f'= {len(M) / max(1, fin["t_ms"]) * 1000 if fin else 0:.0f} med/s')
    ack = L.barrido_cono(0, -5, 4, 0.5, vivo=True, continuo=True)
    M, fin = L.barrido_recibir()
    ang = max((math.degrees(math.acos(max(-1, min(1, sum(u * v for u, v in zip(_dir(g, i), _dir(0, -5))))))) for g, i, *_ in M),
              default=99)
    chk('§7.7', 'CONO continuo: todas las muestras dentro de 4° del centro', M and ang <= 4.3, f'{len(M)} muestras, máx {ang:.2f}°')
    L.barrido_rango(NEMA17, -90, 90, 0.5); L.barrido_rango(MICRO, -15, 15, 0.5)
    L.barrido_iniciar(0, False, 2, 0); time.sleep(0.5)
    e = L.barrido_abortar()
    M, fin = L.barrido_recibir(timeout=5)
    chk('§7.6', 'ABORTAR: fase 3 y FIN con lo medido', fin is not None and L.barrido_estado()['fase'] == 3, f'{fin}')
    L.barrido_rango(NEMA17, -180, 180, 0.05); L.barrido_rango(MICRO, -15, 75, 0.5)
    a3 = L.barrido_iniciar(0, False, 2, 0)
    chk('§7.3', 'buffer insuficiente (1,3 M puntos x 8 B) = error 2', a3 and a3['error'] == 2, str(a3))
    L.muestras_por_segundo(100)


def _dir(g, i):
    g, i = math.radians(g), math.radians(i)
    return (-math.cos(i) * math.sin(g), math.cos(i) * math.cos(g), math.sin(i))


def informe(path):
    n_ok = sum(1 for r in R if r[2])
    with open(path, 'w', encoding='utf-8') as f:
        f.write(f'# Verificación del protocolo GIAR LIDAR ({datetime.datetime.now():%d/%m/%Y %H:%M})\n\n')
        f.write(f'Resultado: **{n_ok} de {len(R)} pruebas PASAN**\n\n| Sección | Prueba | Resultado | Detalle |\n|---|---|---|---|\n')
        for s, n, ok, d in R:
            f.write(f'| {s} | {n} | {"PASA" if ok else "**FALLA**"} | {d.replace("|", "/")} |\n')
    print(f'\n{n_ok} de {len(R)} pruebas PASAN. Informe: {path}')


if __name__ == '__main__':
    main()
