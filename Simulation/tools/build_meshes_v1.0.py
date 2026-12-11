"""GIAR Low Cost 3D LIDAR - Generador de mallas para CoppeliaSim (v1.0)
Toma los STL del repositorio (piezas en coordenadas locales), aplica las
transformaciones del ensamble STEP 'Conjunto V3.0 (plano)' y las del modelo
Rhino (base fija), simplifica las mallas y las guarda en coordenadas del
MODELO (mm, origen en el piso, eje Z vertical = eje de giro de la torreta).
Uso: python build_meshes_v1.0.py <raiz_repo> <carpeta_salida>
"""
import sys, os, numpy as np, trimesh, fast_simplification

REPO = sys.argv[1]; OUT = sys.argv[2]
P3 = os.path.join(REPO, 'Hardware/Part_desing/STL/Archivos STL - Pierpaoli/Conjunto  V3.0 (plano)-STL')
PR = os.path.join(REPO, 'Hardware/Part_desing/STL')
DZ_RHINO = 60.2   # z_modelo = z_rhino + 60.2  (Apoya_base apoya en z=0)
DZ_V3 = 79.2      # z_modelo = z_V3 + 79.2     (traba ruleman V3 = traba ruleman Rhino ver21)
TILT_Z_V3 = 58.8  # altura del eje de inclinación en el marco V3

def T(o=(0,0,0), z=(0,0,1), x=(1,0,0)):
    z = np.array(z, float); x = np.array(x, float); y = np.cross(z, x)
    M = np.eye(4); M[:3,0]=x; M[:3,1]=y; M[:3,2]=z; M[:3,3]=o; return M

V3 = T((0,0,DZ_V3))
RH = T((0,0,DZ_RHINO))
# (archivo, carpeta, matriz en marco modelo, eslabón, fracción de triángulos a conservar)
C_DRV = T((0,26.43,27.75),(0,0,1),(0,-1,0))
C_MCU = T((-1,-10.13,20),(0,0,1),(0,1,0))
C_MOT = T((37.4,0,38.7),(0,0,1),(0,-1,0))
C_HS  = T((-18.5,0,44.8),(0,0,-1),(-1,0,0))
C_HI  = T((18,0,11.58),(0,0,1),(0,1,0))
C_LID = T((0,0,58.8),(0,0,1),(0,1,0))
parts = [
 # ---- base fija (modelo Rhino)
 ('Apoya_base_ver19.stl', PR, RH, 'fija', 0.15),
 ('Base_ver18.stl', PR, RH, 'fija', 0.15),
 ('Tapa_de_base_ver22.stl', PR, RH, 'fija_transp', 0.10),
 ('Perfil Rodamiento central.stl', P3, V3, 'fija', 0.5),
 ('Perfil Iman neodinio.stl', P3, V3@T((18,0,7),(0,0,1),(0.145,-0.989,0)), 'fija', 1),
 # ---- torreta (giro en Z, motor NEMA17 + correa GT2 20T/125T)
 ('Perfil polea 2GT-125d-6mm.stl', P3, V3, 'torreta', 0.02),
 ('Perfil base lidar.stl', P3, V3@T((0,0,8.5),(0,0,1),(0,-1,0)), 'torreta', 0.04),
 ('Perfil traba ruleman.stl', P3, V3@T((0,0,9.5),(0,0,1),(-1,0,0)), 'torreta', 0.1),
 ('Perfil Sensor efecto hall.stl', P3, V3@C_HI, 'torreta', 1),
 ('Encastre sensor hall inferiór.stl', P3, V3@C_HI@T((0,0,0),(0,0,1),(-1,0,0)), 'torreta', 1),
 ('Driver motor.stl', P3, V3@C_DRV, 'torreta', 1),
 ('Perfil MCU.stl', P3, V3@C_MCU@T((0,-1,0),(0,0,1),(-1,0,0)), 'torreta', 1),
 ('Perfil canal MCU - Cubierta.stl', P3, V3@T((0,-41,21.75)), 'torreta', 1),
 ('Perfil cubierta lidar.stl', P3, V3@T((0,0,9.5),(0,0,1),(-1,0,0)), 'torreta_transp', 0.06),
 ('Perfil motor pazo a pazo.stl', P3, V3@C_MOT, 'torreta', 0.3),
 ('Soporte motor lateral .stl', P3, V3@C_MOT@T((0,0,3.8),(0,0,1),(0,1,0)), 'torreta', 1),
 ('Soporte motor lateral (espejado) .stl', P3, V3@C_MOT@T((0,0,3.8),(0,0,-1),(0,1,0)), 'torreta', 1),
 ('Perfil tapa lidar.stl', P3, V3@T((0,0,43.5),(0,0,1),(-1,0,0)), 'torreta', 0.1),
 ('Perfil tapa motor paso a paso.stl', P3, V3@T((0,0,44.5),(0,0,1),(0,1,0)), 'torreta', 1),
 ('Perfil Sensor efecto hall.stl', P3, V3@C_HS@T((0,0,0),(0,0,1),(-1,0,0)), 'torreta', 1),
 ('Encastre sensor hall superior (arriba).stl', P3, V3@C_HS, 'torreta', 1),
 ('Encastre sensor hall superior (abajo).stl', P3, V3@C_HS, 'torreta', 1),
 ('Perfil asiento rodamiento lidar (Motor paso a paso).stl', P3, V3@T((29.6,0,44.5)), 'torreta', 0.05),
 ('Perfil asiento rodamiento lidar (Extremo libre).stl', P3, V3@T((-29.6,0,44.5)), 'torreta', 0.05),
 ('Perfil Rodamiento Lidar.stl', P3, V3@T((29.6,0,58.8),(-1,0,0),(0,0.123,-0.992)), 'torreta', 0.5),
 ('Perfil Rodamiento Lidar.stl', P3, V3@T((-29.6,0,58.8),(-1,0,0),(0,0.999,-0.048)), 'torreta', 0.5),
 # ---- cabezal (giro en X, micromotor 118:1 acoplado directo)
 ('Perfil eje motor paso a paso.stl', P3, V3@T((32.4,0,58.8),(0,0,1),(0,1,0)), 'cabezal', 1),
 ('Perfil soporte lidar.stl', P3, V3@C_LID, 'cabezal', 0.4),
 ('Perfil sensor lidar.stl', P3, V3@C_LID@T((-5.5,0,0),(0,0,1),(0,-1,0)), 'cabezal_sensor', 0.4),
 ('Perfil Iman neodinio.stl', P3, V3@C_LID@T((0,18.5,-12),(0,0,1),(0.471,0.882,0)), 'cabezal', 1),
]
os.makedirs(OUT, exist_ok=True)
manifest = []
names = {}
for fname, folder, M, link, keep in parts:
    m = trimesh.load(os.path.join(folder, fname), force='mesh')
    m.merge_vertices()
    if keep < 1 and len(m.faces) > 3000:
        v, f = fast_simplification.simplify(m.vertices.astype(np.float32), m.faces, target_reduction=1-keep)
        m = trimesh.Trimesh(v, f)
    m.apply_transform(M)
    base = os.path.splitext(fname)[0].strip().replace(' ', '_').replace('(', '').replace(')', '').replace('ó','o')
    names[base] = names.get(base, 0) + 1
    if names[base] > 1: base += f'_{names[base]}'
    out = base + '.stl'
    m.export(os.path.join(OUT, out))
    bb = m.bounds
    manifest.append((out, link, len(m.faces), bb))
    print(f'{out:55s} {link:15s} tris={len(m.faces):6d} min={np.round(bb[0],1)} max={np.round(bb[1],1)}')
with open(os.path.join(OUT, 'meshes_manifest_v1.0.csv'), 'w', encoding='utf-8') as f:
    f.write('archivo;eslabon;triangulos;xmin;ymin;zmin;xmax;ymax;zmax\n')
    for out, link, n, bb in manifest:
        f.write(f'{out};{link};{n};' + ';'.join(f'{x:.2f}' for x in list(bb[0])+list(bb[1])) + '\n')
