#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Percepción: bordes, pozos, mapa 2.5D y transitabilidad
 Archivo : giar_percepcion_v1.0.py            Versión: 1.0   Fecha: 12/12/2026
 Proyecto: GIAR-Low_Cost_3D_LIDAR / Simulation          (ver SIM-006)
--------------------------------------------------------------------------------
 Procesa la nube de puntos del LIDAR (real o virtual) para un robot móvil:

   1. geometría   (giro, inclinación, distancia) -> XYZ del marco del LIDAR
   2. bordes      saltos de distancia a lo largo de cada fila del barrido y
                  comparación con el MODELO DE PISO (distancia esperada si el
                  haz pega en el piso): más lejos = POZO, más cerca = OBSTÁCULO,
                  sin retorno donde debería haber piso = POSIBLE POZO / ESCALÓN
   3. regiones    agrupa los puntos de riesgo (celdas de 10 cm + componentes
                  conexas) y propone conos de barrido fino (ROI) para cada una
   4. mapa 2.5D   grilla de alturas (mín / máx / cantidad por celda) y clases
                  libre / obstáculo / pozo / desconocido
   5. difuso      transitabilidad 0..1 con lógica difusa (escalón, rugosidad,
                  confianza) - base para la navegación o para entrenar una red
   6. escena      cajas equivalentes para reconstruir el ambiente en CoppeliaSim
                  (reconstruir_escena_v1.0.py)

 Sólo usa numpy (matplotlib para las figuras). Se puede usar como módulo
 (lo usa giar_lidar_client_v1.5.py: subcomandos 'bordes' y 'mapa') o solo:

   python giar_percepcion_v1.0.py nube.csv --png mapa.png --json mapa.json
================================================================================
"""
import argparse, csv, json, math, os
import numpy as np

H_TILT = 0.138        # m, eje de inclinación sobre el apoyo del LIDAR
LENS_OFFSET = 0.0105  # m, cara del TFMini-S desde el eje de inclinación
D_MIN, D_MAX = 0.10, 12.0

# Umbrales (SIM-006 §5). Ajustables por argumento.
UMBRAL_Z = 0.03       # m, |z| <= umbral = piso
SALTO_ABS = 0.15      # m, salto de distancia mínimo entre puntos vecinos de una fila
SALTO_REL = 0.06      # fracción de la distancia
CELDA_REGION = 0.10   # m, celda para agrupar puntos de riesgo


# ----------------------------------------------------------------------------- geometría
def xyz(giro_deg, incl_deg, dist_m, altura=H_TILT):
    """Vectorizado. Marco del LIDAR: origen en el apoyo, sobre el eje de giro; Z arriba;
    haz en +Y con giro = inclinación = 0; giro positivo hacia -X (antihorario visto desde arriba)."""
    p, t = np.radians(giro_deg), np.radians(incl_deg)
    r = LENS_OFFSET + np.asarray(dist_m, dtype=float)
    yl, zl = r * np.cos(t), r * np.sin(t)
    return np.stack([-yl * np.sin(p), yl * np.cos(p), altura + zl], axis=-1)


def dist_piso_esperada(incl_deg, altura=H_TILT):
    """Distancia (desde la cara del sensor) a la que el haz debería tocar el piso plano z = 0.
    inf si el haz no baja."""
    s = -np.sin(np.radians(incl_deg))
    with np.errstate(divide='ignore'):
        d = np.where(s > 1e-6, altura / np.maximum(s, 1e-9) - LENS_OFFSET, np.inf)
    return d


def direccion(x, y, z, altura=H_TILT):
    """(giro, inclinación) en grados que apuntan el haz al punto (x, y, z)."""
    h = math.hypot(x, y)
    giro = math.degrees(math.atan2(-x, y))
    incl = math.degrees(math.atan2(z - altura, h))
    return giro, incl


# ----------------------------------------------------------------------------- entrada
def cargar_csv(path):
    """Lee el CSV del cliente (x;y;z;giro;incl;dist_cm;intensidad;t). Devuelve arreglos."""
    rows = []
    with open(path, encoding='utf-8') as f:
        r = csv.reader(f, delimiter=';'); next(r)
        for row in r:
            rows.append([float(v) if v else 0.0 for v in row[:8]] + [0.0] * (8 - len(row[:8])))
    a = np.array(rows, dtype=float).reshape(-1, 8)
    return dict(giro=a[:, 3], incl=a[:, 4], dist_cm=a[:, 5], intensidad=a[:, 6])


def muestras(giro, incl, dist_cm, intensidad):
    """Arma el diccionario de trabajo desde listas (sin filtrar: 0xFFFF / intensidad 0 = sin retorno)."""
    return dict(giro=np.asarray(giro, float), incl=np.asarray(incl, float),
                dist_cm=np.asarray(dist_cm, float), intensidad=np.asarray(intensidad, float))


# ----------------------------------------------------------------------------- bordes y pozos
def analizar(S, altura=H_TILT, umbral_z=UMBRAL_Z, salto_abs=SALTO_ABS, salto_rel=SALTO_REL,
             alcance_piso=4.0, altura_robot=0.5, incl_rasante=4.0):
    """Clasifica cada muestra. Devuelve dict con:
       valido, P (N x 3), clase (0 piso, 1 obstáculo, 2 pozo, 3 sin retorno donde se esperaba piso,
       4 lejos/pared alta, -1 inválido), borde (bool: salto de distancia en la fila)."""
    g, i, dcm, s = S['giro'], S['incl'], S['dist_cm'], S['intensidad']
    valido = (dcm > 0) & (dcm != 0xFFFF) & (s > 0)
    d = np.where(valido, dcm / 100.0, np.nan)
    P = xyz(g, i, np.nan_to_num(d), altura)
    dexp = dist_piso_esperada(i, altura)
    clase = np.full(len(g), -1, int)
    z = P[:, 2]
    clase[valido & (np.abs(z) <= umbral_z)] = 0
    clase[valido & (z > umbral_z) & (z <= altura_robot)] = 1
    clase[valido & (z > altura_robot)] = 4
    clase[valido & (z < -umbral_z)] = 2
    # más lejos que el piso esperado (el piso falta aunque el punto medido quede apenas bajo z = 0,
    # p. ej. la pared lejana de un pozo vista con poca inclinación)
    lejos = valido & np.isfinite(dexp) & (i <= -incl_rasante) & (d > dexp + np.maximum(salto_abs, salto_rel * dexp))
    clase[lejos & (z <= umbral_z)] = 2
    # sin retorno en una dirección donde el piso debería estar a menos de 'alcance_piso'
    # (no se cuenta en incidencia rasante: con menos de ~4° el TFMini-S pierde el retorno del piso)
    clase[(~valido) & (dexp < alcance_piso) & (i <= -incl_rasante)] = 3
    # saltos de distancia entre muestras consecutivas de la misma fila (misma inclinación)
    borde = np.zeros(len(g), bool)
    orden = np.lexsort((g, np.round(i, 2)))
    for a, b in zip(orden[:-1], orden[1:]):
        if abs(i[a] - i[b]) > 1e-3:
            continue
        da, db = d[a], d[b]
        if np.isnan(da) != np.isnan(db):
            borde[a] = borde[b] = True             # aparece / desaparece el retorno
        elif not np.isnan(da) and abs(da - db) > max(salto_abs, salto_rel * min(da, db)):
            borde[a] = borde[b] = True
    return dict(valido=valido, P=P, clase=clase, borde=borde, dexp=dexp, d=d)


def regiones_riesgo(A, celda=CELDA_REGION, min_pts=3, alcance=4.0):
    """Agrupa pozos (2), sin-retorno (3), obstáculos bajos (1) y bordes en regiones conexas
    sobre una grilla XY. Para 'sin retorno' se usa el punto donde el haz tocaría el piso."""
    P, clase, borde = A['P'], A['clase'], A['borde']
    pts, tipo = [], []
    for k in range(len(clase)):
        c = clase[k]
        if c == 3:                                   # proyecta al piso esperado
            dd = A['dexp'][k]
            if not np.isfinite(dd) or dd > alcance:
                continue
            q = xyz(A_giro(A, k), A_incl(A, k), dd)
            pts.append(q); tipo.append(3)
        elif c in (1, 2) or (borde[k] and A['valido'][k] and math.hypot(P[k, 0], P[k, 1]) < alcance):
            pts.append(P[k]); tipo.append(c if c in (1, 2) else 5)
            if c == 2 and np.isfinite(A['dexp'][k]):      # sombra: donde el haz cruzó z = 0 sin tocar piso
                pts.append(xyz(A_giro(A, k), A_incl(A, k), A['dexp'][k])); tipo.append(2)
    if not pts:
        return []
    pts = np.array(pts); tipo = np.array(tipo)
    cel = np.floor(pts[:, :2] / celda).astype(int)
    idx = {}
    for n, cxy in enumerate(map(tuple, cel)):
        idx.setdefault(cxy, []).append(n)
    vis, regs = set(), []
    for c0 in idx:
        if c0 in vis:
            continue
        pila, miembros = [c0], []
        vis.add(c0)
        while pila:
            c = pila.pop(); miembros += idx[c]
            for dx in (-1, 0, 1):
                for dy in (-1, 0, 1):
                    v = (c[0] + dx, c[1] + dy)
                    if v in idx and v not in vis:
                        vis.add(v); pila.append(v)
        if len(miembros) < min_pts:
            continue
        Q, T = pts[miembros], tipo[miembros]
        cnt = {int(t): int((T == t).sum()) for t in np.unique(T)}
        if cnt.get(2, 0) + cnt.get(3, 0) >= max(cnt.get(1, 0), 1) * 0.5:
            nombre = 'pozo' if cnt.get(2, 0) >= cnt.get(3, 0) else 'pozo_sin_retorno'
        elif cnt.get(1, 0):
            nombre = 'obstaculo'
        else:
            nombre = 'borde'
        if nombre.startswith('pozo'):                # extensión del pozo: sólo sus puntos (no los bordes)
            Q = Q[(T == 2) | (T == 3)]
        elif nombre == 'obstaculo':
            Q = Q[T == 1]
        c = Q.mean(axis=0)
        regs.append(dict(tipo=nombre, n=len(miembros), centro=[round(float(v), 3) for v in c],
                         xmin=round(float(Q[:, 0].min()), 3), xmax=round(float(Q[:, 0].max()), 3),
                         ymin=round(float(Q[:, 1].min()), 3), ymax=round(float(Q[:, 1].max()), 3),
                         zmin=round(float(Q[:, 2].min()), 3), zmax=round(float(Q[:, 2].max()), 3),
                         distancia=round(float(math.hypot(c[0], c[1])), 3), conteo=cnt))
    regs.sort(key=lambda r: r['distancia'])
    return regs


def A_giro(A, k): return A['_giro'][k]
def A_incl(A, k): return A['_incl'][k]


def analizar_muestras(S, **kw):
    A = analizar(S, **kw)
    A['_giro'], A['_incl'] = S['giro'], S['incl']
    return A


def roi_para(reg, margen_m=0.10, paso=0.25, radio_min=1.5, radio_max=8.0, altura=H_TILT):
    """Cono de barrido fino (DISP 03 / CMD 07) que cubre la región más un margen."""
    cx, cy = reg['centro'][0], reg['centro'][1]
    cz = 0.0 if reg['tipo'].startswith('pozo') else reg['centro'][2]
    g, i = direccion(cx, cy, cz, altura)
    ext = math.hypot(reg['xmax'] - reg['xmin'], reg['ymax'] - reg['ymin']) / 2 + margen_m
    dist = max(0.2, math.hypot(cx, cy, cz - altura))
    R = min(radio_max, max(radio_min, math.degrees(math.atan2(ext, dist))))
    return dict(centro_giro=round(g, 2), centro_incl=round(i, 2), radio=round(R, 2), paso=paso)


# ----------------------------------------------------------------------------- mapa 2.5D
def mapa_alturas(P, celda=0.05, radio=5.5, umbral_z=UMBRAL_Z):
    """Grilla centrada en el LIDAR. Devuelve dict con zmin, zmax, n (NaN = sin dato) y clases:
       0 desconocido, 1 libre, 2 obstáculo, 3 pozo."""
    n = int(math.ceil(2 * radio / celda))
    zmin = np.full((n, n), np.nan); zmax = np.full((n, n), np.nan); cnt = np.zeros((n, n), int)
    ij = np.floor((P[:, :2] + radio) / celda).astype(int)
    ok = (ij >= 0).all(axis=1) & (ij < n).all(axis=1)
    for (ix, iy), z in zip(ij[ok], P[ok, 2]):
        cnt[iy, ix] += 1
        zmin[iy, ix] = z if np.isnan(zmin[iy, ix]) else min(zmin[iy, ix], z)
        zmax[iy, ix] = z if np.isnan(zmax[iy, ix]) else max(zmax[iy, ix], z)
    clase = np.zeros((n, n), int)
    hay = cnt > 0
    clase[hay] = 1
    clase[hay & (zmax > umbral_z)] = 2
    clase[hay & (zmin < -umbral_z)] = 3
    return dict(celda=celda, radio=radio, zmin=zmin, zmax=zmax, n=cnt, clase=clase)


# ----------------------------------------------------------------------------- lógica difusa
def _trap(x, a, b, c, d):
    """Función de pertenencia trapezoidal (vectorizada)."""
    x = np.asarray(x, float)
    y = np.minimum(np.clip((x - a) / max(b - a, 1e-9), 0, 1), np.clip((d - x) / max(d - c, 1e-9), 0, 1))
    return np.where((x >= b) & (x <= c), 1.0, y)


def transitabilidad(M, escalon_max=0.03, rugosidad_max=0.02):
    """Transitabilidad difusa 0..1 por celda (Sugeno de orden 0).
    Entradas: escalón = max |Δh| con las 8 vecinas, rugosidad = zmax - zmin en la celda,
              confianza = cantidad de puntos.
    Reglas:  SI escalón BAJO  y rugosidad BAJA          ENTONCES transitable (1,0)
             SI escalón MEDIO o rugosidad MEDIA         ENTONCES precaución  (0,5)
             SI escalón ALTO  o rugosidad ALTA          ENTONCES bloqueado   (0,0)
             SI hay pozo (zmin < -umbral)               ENTONCES bloqueado   (0,0, con prioridad)
    La confianza baja (pocas mediciones) acerca el resultado a 0,5 (desconocido)."""
    zc = np.where(np.isnan(M['zmax']), np.nan, (M['zmax'] + M['zmin']) / 2)
    n = zc.shape[0]
    pad = np.pad(zc, 1, constant_values=np.nan)
    esc = np.zeros_like(zc)
    for dx in (-1, 0, 1):
        for dy in (-1, 0, 1):
            if dx == dy == 0:
                continue
            v = pad[1 + dy:1 + dy + n, 1 + dx:1 + dx + n]
            esc = np.fmax(esc, np.abs(v - zc))
    esc = np.nan_to_num(esc)
    rug = np.nan_to_num(M['zmax'] - M['zmin'])
    e_b, e_m, e_a = _trap(esc, -1, 0, escalon_max * 0.5, escalon_max), \
        _trap(esc, escalon_max * 0.5, escalon_max, escalon_max, escalon_max * 2.5), \
        _trap(esc, escalon_max, escalon_max * 2.5, 99, 100)
    r_b, r_m, r_a = _trap(rug, -1, 0, rugosidad_max * 0.5, rugosidad_max), \
        _trap(rug, rugosidad_max * 0.5, rugosidad_max, rugosidad_max, rugosidad_max * 3), \
        _trap(rug, rugosidad_max, rugosidad_max * 3, 99, 100)
    pozo = (M['clase'] == 3).astype(float)
    w1 = np.minimum(e_b, r_b)
    w2 = np.maximum(e_m, r_m)
    w3 = np.maximum(np.maximum(e_a, r_a), pozo)
    out = (w1 * 1.0 + w2 * 0.5 + w3 * 0.0) / np.maximum(w1 + w2 + w3, 1e-9)
    conf = 1 - np.exp(-M['n'] / 3.0)
    T = conf * out + (1 - conf) * 0.5
    T = T * (1 - pozo)                            # regla de seguridad: un pozo bloquea siempre
    T[M['n'] == 0] = np.nan
    return T


# ----------------------------------------------------------------------------- reconstrucción
def cajas_escena(M, min_celdas=2, umbral_z=UMBRAL_Z):
    """Convierte las celdas de obstáculo y pozo en cajas (corridas por fila fusionadas) para
    reconstruir la escena en CoppeliaSim. Devuelve lista de dict(tipo, x, y, sx, sy, z0, z1)."""
    c, cel, R = M['clase'], M['celda'], M['radio']
    out = []
    for tipo, cod in (('obstaculo', 2), ('pozo', 3)):
        usado = np.zeros_like(c, bool)
        n = c.shape[0]
        for iy in range(n):
            ix = 0
            while ix < n:
                if c[iy, ix] == cod and not usado[iy, ix]:
                    j = ix
                    while j + 1 < n and c[iy, j + 1] == cod:
                        j += 1
                    # crece hacia abajo mientras la corrida se repita
                    k = iy
                    while k + 1 < n and all(c[k + 1, ix:j + 1] == cod) and not usado[k + 1, ix:j + 1].any():
                        k += 1
                    usado[iy:k + 1, ix:j + 1] = True
                    if (j - ix + 1) * (k - iy + 1) >= min_celdas:
                        bloque = slice(iy, k + 1), slice(ix, j + 1)
                        if cod == 2:
                            z0, z1 = 0.0, float(np.nanmax(M['zmax'][bloque]))
                        else:
                            z0, z1 = float(np.nanmin(M['zmin'][bloque])), 0.0
                        out.append(dict(tipo=tipo, x=round(-R + (ix + j + 1) / 2 * cel, 3),
                                        y=round(-R + (iy + k + 1) / 2 * cel, 3),
                                        sx=round((j - ix + 1) * cel, 3), sy=round((k - iy + 1) * cel, 3),
                                        z0=round(z0, 3), z1=round(z1, 3)))
                    ix = j + 1
                else:
                    ix += 1
    return out


# ----------------------------------------------------------------------------- salida
def figura(A, M, T, regs, png, titulo='GIAR LIDAR - percepción'):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    from matplotlib.colors import ListedColormap
    R = M['radio']
    ext = (-R, R, -R, R)
    fig, ax = plt.subplots(1, 3, figsize=(18, 6.2))
    zc = np.where(np.isnan(M['zmax']), np.nan, (M['zmax'] + M['zmin']) / 2)
    im = ax[0].imshow(zc, origin='lower', extent=ext, cmap='terrain', vmin=-0.3, vmax=1.8)
    fig.colorbar(im, ax=ax[0], fraction=0.046, label='altura [m]'); ax[0].set_title('Mapa de alturas 2.5D')
    cm = ListedColormap(['#eeeeee', '#7fc97f', '#386cb0', '#e41a1c'])
    ax[1].imshow(M['clase'], origin='lower', extent=ext, cmap=cm, vmin=0, vmax=3, interpolation='nearest')
    ax[1].set_title('Clases: gris desconocido, verde libre, azul obstáculo, rojo pozo')
    im = ax[2].imshow(T, origin='lower', extent=ext, cmap='RdYlGn', vmin=0, vmax=1)
    fig.colorbar(im, ax=ax[2], fraction=0.046, label='transitabilidad'); ax[2].set_title('Transitabilidad (difusa)')
    for a in ax:
        a.plot(0, 0, 'k^', ms=9); a.set_xlabel('X [m]'); a.set_ylabel('Y [m]')
        for r in regs:
            if r['tipo'].startswith('pozo'):
                a.add_patch(plt.Rectangle((r['xmin'], r['ymin']), r['xmax'] - r['xmin'] + 0.02,
                                          r['ymax'] - r['ymin'] + 0.02, fill=False, ec='m', lw=2))
    fig.suptitle(titulo)
    fig.tight_layout(); fig.savefig(png, dpi=80); plt.close(fig)
    return png


def resumen_json(A, M, T, regs, cajas, path, extra=None):
    cl = A['clase']
    d = dict(muestras=int(len(cl)), validas=int(A['valido'].sum()),
             clases={k: int((cl == v).sum()) for k, v in
                     (('piso', 0), ('obstaculo', 1), ('pozo', 2), ('sin_retorno_esperando_piso', 3),
                      ('alto', 4), ('invalido', -1))},
             bordes=int(A['borde'].sum()), regiones=regs,
             mapa=dict(celda_m=M['celda'], radio_m=M['radio'],
                       celdas={'libre': int((M['clase'] == 1).sum()), 'obstaculo': int((M['clase'] == 2).sum()),
                               'pozo': int((M['clase'] == 3).sum())},
                       transitabilidad_media=float(np.nanmean(T)) if np.isfinite(T).any() else None),
             cajas_escena=cajas)
    if extra:
        d.update(extra)
    with open(path, 'w', encoding='utf-8') as f:
        json.dump(d, f, indent=1, ensure_ascii=False)
    return d


def procesar(S, png=None, js=None, celda=0.05, radio=5.5, altura=H_TILT, titulo='GIAR LIDAR - percepción', extra=None):
    A = analizar_muestras(S, altura=altura)
    regs = regiones_riesgo(A)
    P = A['P'][A['valido']]
    # zona de sombra de los pozos: del cruce del haz con z = 0 hasta el punto medido (altura medida)
    k2 = np.where((A['clase'] == 2) & np.isfinite(A['dexp']))[0]
    if len(k2):
        somb = []
        for k in k2:
            d0, d1 = A['dexp'][k], A['d'][k]
            for f in np.linspace(0, 1, max(2, int((d1 - d0) / (celda / 2)) + 1)):
                q = xyz(A['_giro'][k], A['_incl'][k], d0 + f * (d1 - d0), altura)
                q[2] = min(A['P'][k, 2], -0.05)        # profundidad desconocida: al menos 5 cm
                somb.append(q)
        P = np.vstack([P, np.array(somb)])
    M = mapa_alturas(P, celda, radio)
    T = transitabilidad(M)
    cajas = cajas_escena(M)
    if png:
        figura(A, M, T, regs, png, titulo)
    res = resumen_json(A, M, T, regs, cajas, js, extra) if js else None
    return A, M, T, regs, cajas, res


def main():
    ap = argparse.ArgumentParser(description='Bordes, pozos, mapa 2.5D y transitabilidad de una nube GIAR LIDAR')
    ap.add_argument('csv', help='nube guardada por el cliente (CSV con giro, inclinación, distancia)')
    ap.add_argument('--png', default=None); ap.add_argument('--json', default=None)
    ap.add_argument('--celda', type=float, default=0.05); ap.add_argument('--radio', type=float, default=5.5)
    ap.add_argument('--altura', type=float, default=H_TILT, help='altura del eje de inclinación sobre el piso [m]')
    a = ap.parse_args()
    S = cargar_csv(a.csv)
    base = os.path.splitext(a.csv)[0]
    _, M, T, regs, cajas, _ = procesar(S, a.png or base + '_mapa.png', a.json or base + '_mapa.json',
                                       a.celda, a.radio, a.altura, os.path.basename(a.csv))
    print(f'{len(regs)} regiones de riesgo; {len(cajas)} cajas para reconstruir la escena')
    for r in regs[:10]:
        print(f"  {r['tipo']:17s} a {r['distancia']:.2f} m  centro {r['centro']}  n={r['n']}")


if __name__ == '__main__':
    main()
