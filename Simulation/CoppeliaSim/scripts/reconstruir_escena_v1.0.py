#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
 GIAR Low Cost 3D LIDAR - Reconstrucción de la escena a partir de la nube
 Archivo : reconstruir_escena_v1.0.py         Versión: 1.0   Fecha: 12/12/2026
 Proyecto: GIAR-Low_Cost_3D_LIDAR / Simulation          (ver SIM-006 §8)
--------------------------------------------------------------------------------
 Lee el JSON que generan 'giar_lidar_client_v1.5.py bordes|mapa' o
 'giar_percepcion_v1.0.py' (campo "cajas_escena": obstáculos y pozos del mapa
 2.5D) y crea en CoppeliaSim (abierto, ZeroMQ Remote API en el puerto 23000)
 un ambiente equivalente: un piso, cajas azules para los obstáculos y cajas
 rojas semitransparentes para los pozos. Se ubica desplazado (por defecto
 x + 12 m) para compararlo al lado de la escena original. Los objetos NO son
 detectables por el rayo del LIDAR (no alteran nuevas mediciones).

   python reconstruir_escena_v1.0.py bordes_giar_lidar_mapa.json [--dx 12] [--dy 0]
================================================================================
"""
import argparse, json


def construir(sim, cajas, dx=12.0, dy=0.0, radio=5.5):
    def prim(size, pos, col, alias, transp=None):
        h = sim.createPrimitiveShape(sim.primitiveshape_cuboid, size, 0)
        sim.setObjectPosition(h, -1, pos)
        sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, col)
        if transp is not None:
            sim.setShapeColor(h, None, sim.colorcomponent_transparency, [transp])
        sim.setObjectAlias(h, alias)
        sim.setObjectInt32Param(h, sim.objintparam_visibility_layer, 1)
        sim.setObjectSpecialProperty(h, 0)          # ni detectable ni colisionable
        sim.setObjectParent(h, raiz, True)
        return h

    raiz = sim.createDummy(0.02)
    sim.setObjectAlias(raiz, 'Escena_Reconstruida')
    sim.setObjectPosition(raiz, -1, [dx, dy, 0])
    prim([2 * radio, 2 * radio, 0.01], [dx, dy, -0.005], [0.85, 0.85, 0.80], 'Piso_Reconstruido')
    n = {'obstaculo': 0, 'pozo': 0}
    for k, c in enumerate(cajas):
        alto = max(0.01, c['z1'] - c['z0'])
        pos = [dx + c['x'], dy + c['y'], (c['z0'] + c['z1']) / 2]
        if c['tipo'] == 'pozo':
            prim([c['sx'], c['sy'], alto], pos, [0.9, 0.1, 0.1], f'Pozo_{k:03d}', 0.5)
        else:
            prim([c['sx'], c['sy'], alto], pos, [0.2, 0.4, 0.85], f'Obstaculo_{k:03d}')
        n[c['tipo']] = n.get(c['tipo'], 0) + 1
    # marcador del LIDAR
    h = sim.createPrimitiveShape(sim.primitiveshape_cone, [0.08, 0.08, 0.12], 0)
    sim.setObjectPosition(h, -1, [dx, dy, 0.06]); sim.setObjectAlias(h, 'LIDAR_Origen')
    sim.setShapeColor(h, None, sim.colorcomponent_ambient_diffuse, [1, 0.2, 0.2])
    sim.setObjectSpecialProperty(h, 0); sim.setObjectParent(h, raiz, True)
    return n


def main():
    ap = argparse.ArgumentParser(description='Reconstruye en CoppeliaSim el ambiente visto por el LIDAR')
    ap.add_argument('json'); ap.add_argument('--dx', type=float, default=12.0); ap.add_argument('--dy', type=float, default=0.0)
    ap.add_argument('--host', default='127.0.0.1'); ap.add_argument('--port', type=int, default=23000)
    a = ap.parse_args()
    d = json.load(open(a.json, encoding='utf-8'))
    cajas = d.get('cajas_escena', [])
    radio = d.get('mapa', {}).get('radio_m', 5.5)
    from coppeliasim_zmqremoteapi_client import RemoteAPIClient
    sim = RemoteAPIClient(a.host, a.port).require('sim')
    n = construir(sim, cajas, a.dx, a.dy, radio)
    print(f'Escena reconstruida en x = {a.dx:+.1f} m: {n.get("obstaculo", 0)} obstáculos, {n.get("pozo", 0)} pozos '
          f'(regiones: {[r["tipo"] for r in d.get("regiones", [])]})')


if __name__ == '__main__':
    main()
