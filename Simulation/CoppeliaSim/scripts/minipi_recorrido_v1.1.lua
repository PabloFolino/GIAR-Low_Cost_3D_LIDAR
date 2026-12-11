--[[
================================================================================
 GIAR Low Cost 3D LIDAR - Robot MiniPI (UTN-FRBA) con recorrido preestablecido
 Archivo : minipi_recorrido_v1.1.lua          Versión: 1.1   Fecha: 11/12/2026
 v1.1: ruedas Ø52 mm y trocha 94 mm del MiniPI con forma real (constructor v1.6).
 Proyecto: GIAR-Low_Cost_3D_LIDAR / Simulation
--------------------------------------------------------------------------------
 Script de simulación asociado al objeto 'MiniPI' de la escena grande
 (build_giar_lidar_model_v1.6.py, escena grande).

 Mueve el robot en forma CINEMÁTICA (sin física) siguiendo una lista de puntos
 de paso, como un robot de tracción diferencial: gira en el lugar hasta apuntar
 al próximo punto y luego avanza en línea recta. Las ruedas giran de acuerdo
 con la velocidad de cada una (sólo visual).

 Datos del MiniPI (paper "MiniPI: Plataforma Inteligente de Tamaño Reducido",
 UTN-FRBA): 100 x 100 mm, tracción diferencial, velocidad máxima 1,2 m/s.
 La velocidad de recorrido por defecto (0,05 m/s) es deliberadamente baja.
 Rueda Ø52 mm y trocha 94 mm son ESTIMADOS de fotogramas del video (ver SIM-005).
================================================================================
]]

do local ok, m = pcall(require, 'sim'); if ok and m then sim = m end end

-------------------------------------------------------------------- CONFIGURACIÓN
ROBOT = {
    V          = 0.05,                 -- velocidad lineal [m/s]
    W_DEG      = 20,                   -- velocidad de giro en el lugar [°/s]
    WAYPOINTS  = { {1.5, 1.0}, {3.5, 1.0}, {3.5, 2.5}, {1.5, 2.5} },   -- [m] en el marco de la escena
    LOOP       = true,                 -- vuelve a empezar al terminar
    PAUSA_S    = 0.0,                  -- espera en cada punto de paso [s]
    WHEEL_R    = 0.026,                -- radio de rueda [m] (ESTIMADO, Ø52 mm)
    TROCHA     = 0.094,                -- distancia entre ruedas [m] (ESTIMADO)
    DIBUJAR    = true,                 -- dibuja el recorrido en el piso
}

local st = { i = 2, x = 0, y = 0, yaw = 0, pausa = 0, ql = 0, qr = 0, h = {}, escala = 1 }

local function log(s) if sim.addLog then sim.addLog(sim.verbosity_scriptinfos or 450, '[MiniPI] '..s) else print('[MiniPI] '..s) end end

local function setPos(h, p)
  if not pcall(sim.setObjectPosition, h, p, sim.handle_world) then sim.setObjectPosition(h, sim.handle_world, p) end
end
local function setOri(h, o)
  if not pcall(sim.setObjectOrientation, h, o, sim.handle_world) then sim.setObjectOrientation(h, sim.handle_world, o) end
end
local function wrap(a) return (a + math.pi) % (2 * math.pi) - math.pi end

local function findInTree(base, alias)
  for _, h in ipairs(sim.getObjectsInTree(base, sim.handle_all or -1, 0)) do
    local ok, a = pcall(sim.getObjectAlias, h, 0)
    if ok and a == alias then return h end
  end
end

function sysCall_init()
  local self = sim.getObject('.')
  if sim.sceneobject_script and sim.getObjectType(self) == sim.sceneobject_script then self = sim.getObjectParent(self) end
  st.h.base = self
  st.h.wl = findInTree(self, 'MiniPI_Junta_Rueda_Izq')
  st.h.wr = findInTree(self, 'MiniPI_Junta_Rueda_Der')
  local W = ROBOT.WAYPOINTS
  st.x, st.y = W[1][1], W[1][2]
  st.yaw = math.atan(W[2][2] - W[1][2], W[2][1] - W[1][1])
  st.i = 2
  setPos(self, { st.x, st.y, 0 }); setOri(self, { 0, 0, st.yaw })
  if ROBOT.DIBUJAR and sim.addDrawingObject then
    local d = sim.addDrawingObject(sim.drawing_lines, 3, 0, -1, 64, { 0.1, 0.45, 0.95 })
    for k = 1, #W do
      local a, b = W[k], W[k % #W + 1]
      if k < #W or ROBOT.LOOP then sim.addDrawingObjectItem(d, { a[1], a[2], 0.002, b[1], b[2], 0.002 }) end
    end
    st.drawing = d
  end
  log(string.format('Recorrido de %d puntos a %.2f m/s (giro %d °/s)', #W, ROBOT.V, ROBOT.W_DEG))
end

function sysCall_actuation()
  local dt = sim.getSimulationTimeStep()
  local W = ROBOT.WAYPOINTS
  if st.i > #W then
    if ROBOT.LOOP then st.i = 1 else return end
  end
  if st.pausa > 0 then st.pausa = st.pausa - dt; return end
  local tx, ty = W[st.i][1], W[st.i][2]
  local dx, dy = tx - st.x, ty - st.y
  local dist = math.sqrt(dx * dx + dy * dy)
  local vl, vr = 0, 0                             -- velocidad de cada rueda [m/s]
  if dist < 1e-3 then
    log(string.format('t=%.1f s  llegó al punto %d (%.2f, %.2f)', sim.getSimulationTime(), st.i, tx, ty))
    st.i = st.i + 1; st.pausa = ROBOT.PAUSA_S
  else
    local err = wrap(math.atan(dy, dx) - st.yaw)
    local w = math.rad(ROBOT.W_DEG)
    if math.abs(err) > math.rad(0.5) then          -- gira en el lugar
      local dyaw = math.max(-w * dt, math.min(w * dt, err))
      st.yaw = wrap(st.yaw + dyaw)
      vr = (dyaw / dt) * ROBOT.TROCHA / 2; vl = -vr
    else                                           -- avanza en línea recta
      st.yaw = math.atan(dy, dx)
      local s = math.min(ROBOT.V * dt, dist)
      st.x, st.y = st.x + s * math.cos(st.yaw), st.y + s * math.sin(st.yaw)
      vl, vr = s / dt, s / dt
    end
  end
  setPos(st.h.base, { st.x, st.y, 0 }); setOri(st.h.base, { 0, 0, st.yaw })
  st.ql = st.ql + vl * dt / ROBOT.WHEEL_R; st.qr = st.qr + vr * dt / ROBOT.WHEEL_R
  if st.h.wl then sim.setJointPosition(st.h.wl, st.ql) end
  if st.h.wr then sim.setJointPosition(st.h.wr, st.qr) end
end

function sysCall_cleanup()
  if st.drawing then pcall(sim.removeDrawingObject, st.drawing) end
end
