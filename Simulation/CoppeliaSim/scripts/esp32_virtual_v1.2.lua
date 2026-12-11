--[[
================================================================================
 GIAR Low Cost 3D LIDAR - ESP32 VIRTUAL (script interno de CoppeliaSim)
 Archivo : esp32_virtual_v1.2.lua            Versión: 1.2   Fecha: 10/12/2026
 v1.2: DIR=0 del giro hacia el lado opuesto al NEMA17 (PAN_SIGN_HORARIO=+1, confirmado
       por el usuario); inclinación limitada a ~90° (-15°..+75°), configurable.
 v1.1: carga explícita de 'sim' (evita el aviso 'module sim was implicitly loaded').
 Proyecto: GIAR-Low_Cost_3D_LIDAR / Simulation
--------------------------------------------------------------------------------
 Emula el firmware Software/src/main.cpp del ESP32:
   * Recibe por TCP (IP:puerto) exactamente el mismo flujo de bytes que el
     equipo real recibe por la UART0 (USB) y responde con las mismas tramas.
   * Trama: 0x59 0x59 LONG DISP CMD [DATOS] CHECKSUM  (CHK = suma mod 256)
   * FIFO de comandos (15), ejecución secuencial y movimientos bloqueantes
     (igual que pasosMotor() en el firmware).
   * Motores: NEMA17 (giro, correa GT2 20T->125T) y micromotor 18°/paso con
     reductor 118,067:1 (inclinación). Micropasos, timeStep y corriente rms
     configurables por comando.
   * Sensor: TFMini-S como sensor de proximidad tipo rayo (0,1..12 m).
   * Sensores Hall (index de giro y home de inclinación) - EXTENSIÓN v1.0.

 Se asocia como script de simulación ("child script") al objeto base del
 modelo GIAR_LIDAR_Virtual.  Lo inserta automáticamente el constructor
 build_giar_lidar_model_v1.0.py, o puede pegarse a mano.
 Requiere LuaSocket (incluido en CoppeliaSim: require('socket')).
================================================================================
]]

do local ok, m = pcall(require, 'sim'); if ok and m then sim = m end end

-------------------------------------------------------------------- CONFIGURACIÓN
CFG = {
    HOST               = '*',        -- '*' = todas las interfaces; '127.0.0.1' = sólo local
    PORT               = 5005,       -- puerto TCP del LIDAR virtual
    DECODE_MODE        = 'firmware', -- 'firmware': 16 bits = HH*255+LL (como main.cpp)
                                     -- 'estandar': 16 bits = HH*256+LL
    LIDAR_FRAME_COMPAT = false,      -- true: respuesta de medición como el firmware actual
                                     --   (LONG=0x0B, 11 bytes, sin checksum)
                                     -- false: trama corregida (LONG=0x0C, 12 bytes)
    EXTENSIONS         = true,       -- tramas binarias extra (estado motor, fin de
                                     -- movimiento, sensores Hall). false = firmware puro
    DEBUG_TEXT         = false,      -- true: imita los mensajes de texto de depuración
    EMULATE_LOOP_DELAY = false,      -- true: 2 s entre comandos (delay(1000) x2 del loop)
    TIMING             = 'realista', -- 'realista': los movimientos duran pulsos*2*timeStep
                                     -- 'instantaneo': los movimientos se aplican al instante
    NOISE              = true,       -- ruido de medición según hoja de datos TFMini-S
    SHOW_POINTS        = true,       -- dibuja en la escena los puntos medidos
    MAX_POINTS         = 200000,
    POINT_SIZE         = 3,
    TEMP_C             = 25,         -- temperatura simulada del TFMini-S
    HALL_WINDOW_DEG    = 2.0,        -- ventana de detección de los Hall (± grados)
    HALL_PAN_ZERO_DEG  = 0.0,        -- ángulo de giro donde está el imán de index
    HALL_TILT_ZERO_DEG = 0.0,        -- ángulo de inclinación donde está el imán de home
    PAN_SIGN_HORARIO   = 1,          -- DIR=0: el haz (en +Y) gira hacia -X, el lado opuesto al
                                     -- NEMA17 (antihorario visto desde arriba). Confirmado 10/12/2026
    TILT_SIGN_HORARIO  = -1,         -- DIR=0 (HORARIO): el haz baja (visto desde +X)
    TILT_MIN_DEG       = -15,        -- recorrido del micromotor actual: ~90° (dato del usuario).
    TILT_MAX_DEG       = 75,         -- Debajo de ~-16° el haz toca la tapa de la torreta.
                                     -- Cambiar al reemplazar el motor (nil = sin límite).
}

-------------------------------------------------------------- CONSTANTES DEL EQUIPO
local NEMA17, MICROMOTOR = 0, 1
local TIME_STEP, TIME_STEP_MAX = 100, 1000         -- µs (main.cpp)
local RMS_CURRENT, RMS_MAX = 400, 600              -- mA (main.cpp)
local MICROSTEPS = 16
local LONG_BUFFER_RX, LONG_COMANDOS_RX = 15, 15
local MOTOR = {
  [NEMA17]     = { name='Nema17',     step_deg=1.8,  ratio=125/20,  sign=function() return CFG.PAN_SIGN_HORARIO end },
  [MICROMOTOR] = { name='Micromotor', step_deg=18.0, ratio=118.067, sign=function() return CFG.TILT_SIGN_HORARIO end },
}
local TFMINI = { MIN=0.10, MAX=12.0 }

------------------------------------------------------------------------ ESTADO
local st = {
  rx = '', clients = {}, server = nil,
  queue = {}, busy = nil, nextFree = 0, holaT = 0, hola = 0,
  lidarRate = 1000, drawing = nil,
  m = {
    [NEMA17]     = { micro=MICROSTEPS, ts=TIME_STEP, rms=RMS_CURRENT, angle=0.0, lastDir=0 },
    [MICROMOTOR] = { micro=MICROSTEPS, ts=TIME_STEP, rms=RMS_CURRENT, angle=0.0, lastDir=0 },
  },
  h = {},
}

------------------------------------------------------------------ UTILIDADES
local function log(s) if sim and sim.addLog then sim.addLog(sim.verbosity_scriptinfos or 450, '[ESP32 virtual] '..s) else print('[ESP32 virtual] '..s) end end
local function u16(ll, hh) if CFG.DECODE_MODE == 'estandar' then return hh*256+ll end return hh*255+ll end
local function lo(v) return v & 0xFF end
local function hi(v) return (v >> 8) & 0xFF end
local function i32(v) v = math.floor(v + 0.5); if v < 0 then v = v + 4294967296 end
  return { v & 0xFF, (v >> 8) & 0xFF, (v >> 16) & 0xFF, (v >> 24) & 0xFF } end
local function checksum(t, n) local s = 0; for i = 1, n do s = s + t[i] end; return s & 0xFF end
local function degPerPulse(m) local M = MOTOR[m]; return M.step_deg / st.m[m].micro / M.ratio end

local function send(bytes)
  local s = (type(bytes) == 'string') and bytes or string.char(table.unpack(bytes))
  for i = #st.clients, 1, -1 do
    local c = st.clients[i]
    local ok, err = c:send(s)
    if not ok and err == 'closed' then table.remove(st.clients, i) end
  end
end
local function dbg(fmt, ...) if CFG.DEBUG_TEXT then send(string.format(fmt, ...)..'\r\n') end end
local function frame(body)       -- body = {DISP, CMD, datos...}; agrega 59 59 LONG ... CHK
  local t = { 0x59, 0x59, #body + 4 }
  for _, b in ipairs(body) do t[#t+1] = b end
  t[#t+1] = checksum(t, #t)
  return t
end

----------------------------------------------------------- CINEMÁTICA / ESCENA
local function setJoints()
  if st.h.pan then sim.setJointPosition(st.h.pan, math.rad(st.m[NEMA17].angle)) end
  if st.h.tilt then sim.setJointPosition(st.h.tilt, math.rad(st.m[MICROMOTOR].angle)) end
  if st.h.nemaShaft then sim.setJointPosition(st.h.nemaShaft, math.rad(st.m[NEMA17].angle * MOTOR[NEMA17].ratio)) end
end

local function hallState(m)       -- 0 = imán detectado (A3144 activo bajo), 1 = libre
  local a = st.m[m].angle - ((m == NEMA17) and CFG.HALL_PAN_ZERO_DEG or CFG.HALL_TILT_ZERO_DEG)
  a = (a + 180) % 360 - 180
  return (math.abs(a) <= CFG.HALL_WINDOW_DEG) and 0 or 1
end

local function gauss()
  local u1, u2 = math.random(), math.random()
  return math.sqrt(-2 * math.log(u1 + 1e-12)) * math.cos(2 * math.pi * u2)
end

-- Medición del TFMini-S: devuelve distancia [cm], intensidad, temperatura (cruda)
local function measure()
  setJoints()
  local dist, strength = 0xFFFF, 0
  if st.h.sensor then
    sim.handleProximitySensor(st.h.sensor)
    local res, d, pt, obj, n = sim.readProximitySensor(st.h.sensor)
    if res and res > 0 and d and d >= TFMINI.MIN and d <= TFMINI.MAX then
      local cosI = 1.0
      if n and #n >= 3 then cosI = math.abs(n[3]) / math.max(1e-9, math.sqrt(n[1]^2 + n[2]^2 + n[3]^2)) end
      strength = math.floor(math.min(65000, 30000 * cosI / (d * d) + 200 * cosI))
      if CFG.NOISE then
        local sigma = (d <= 6.0) and 0.03 or (0.005 * d)
        d = d + sigma * gauss()
      end
      if strength >= 100 then
        dist = math.max(0, math.floor(d * 100 + 0.5))
        if CFG.SHOW_POINTS and st.drawing and pt then
          local M = sim.getObjectMatrix(st.h.sensor, sim.handle_world or -1)
          local w = sim.multiplyVector(M, pt)
          sim.addDrawingObjectItem(st.drawing, w)
        end
      else
        strength = 0
      end
    end
  end
  local temp = (CFG.TEMP_C + 256) * 8
  return dist, strength, temp
end

--------------------------------------------------------------- EJECUCIÓN
local function motorStatusFrame(m)       -- EXTENSIÓN v1.0: 02/01
  local s = st.m[m]
  local pulses = s.angle / degPerPulse(m)
  local p, a = i32(pulses), i32(s.angle * 1000)
  return frame({ 0x02, 0x01, m, s.lastDir, s.micro, lo(s.ts), hi(s.ts), lo(s.rms), hi(s.rms),
                 p[1], p[2], p[3], p[4], a[1], a[2], a[3], a[4],
                 (st.busy and st.busy.m == m) and 1 or 0, hallState(m) })
end

local function finishMove(b)
  st.m[b.m].angle = b.a1
  setJoints()
  if CFG.EXTENSIONS then             -- EXTENSIÓN v1.0: aviso de fin de movimiento 02/06
    local a = i32(b.a1 * 1000)
    send(frame({ 0x02, 0x06, b.m, b.dir, lo(b.pulses), hi(b.pulses), a[1], a[2], a[3], a[4] }))
  end
  dbg('Pasos Motor-: %d pasos', b.pulses)
  st.busy = nil
end

local function startMove(m, dir, pulses, now)
  local s = st.m[m]
  local sign = MOTOR[m].sign() * ((dir == 0) and 1 or -1)
  local a1 = s.angle + sign * pulses * degPerPulse(m)
  if m == MICROMOTOR then
    if CFG.TILT_MIN_DEG and a1 < CFG.TILT_MIN_DEG then a1 = CFG.TILT_MIN_DEG end
    if CFG.TILT_MAX_DEG and a1 > CFG.TILT_MAX_DEG then a1 = CFG.TILT_MAX_DEG end
  end
  s.lastDir = dir
  dbg('Se acciona el motor %s', (m == NEMA17) and 'NEMA17' or 'MICROMOTOR')
  local dur = pulses * 2 * s.ts * 1e-6
  local b = { m=m, dir=dir, pulses=pulses, a0=s.angle, a1=a1, t0=now, t1=now+dur }
  st.busy = b
  if CFG.TIMING == 'instantaneo' or dur <= 0 then finishMove(b) end
end

local function execute(c, now)
  local dev, cmd = c[1], c[2]
  if dev == 0x01 then                                     ------------- LIDAR
    if cmd == 0x01 then
      dbg('Dispositivo:%02X Comando:%02X  ', dev, cmd)
      local d, i, t = measure()
      if CFG.LIDAR_FRAME_COMPAT then
        local f = { 0x59, 0x59, 0x0B, 0x01, 0x01, lo(d), hi(d), lo(i), hi(i), lo(t), hi(t) }
        send(f)                                            -- 11 bytes, sin checksum (H-02)
      else
        send(frame({ 0x01, 0x01, lo(d), hi(d), lo(i), hi(i), lo(t), hi(t) }))
      end
      dbg('Distancia= %dcm, Intensidad= %d , Temperatura= %d Centigrados', d, i, t)
    elseif cmd == 0x02 then
      dbg('Se resetea el LIDAR'); st.lidarRate = 1003
    elseif cmd == 0x03 then
      st.lidarRate = u16(c[3], c[4])
      dbg('Las muestras por segundo son: %d ', st.lidarRate)
      send(frame({ 0x01, 0x03, c[3], c[4] }))
    else
      dbg('Dispositivo:%02X Comando:%02X--NO soportado  ', dev, cmd)
    end
  elseif dev == 0x02 then                                 ------------- MOTORES
    local m = c[3]
    dbg('Dispositivo:%02X Comando:%02X  ', dev, cmd)
    if m ~= NEMA17 and m ~= MICROMOTOR then dbg('Motor no soportado'); return end
    local s = st.m[m]
    if cmd == 0x01 then
      dbg('== Estado del TMC2208 ==')
      if CFG.EXTENSIONS then send(motorStatusFrame(m)) end
    elseif cmd == 0x02 then
      local v = u16(c[4], c[5])
      if v > TIME_STEP_MAX then v = TIME_STEP_MAX; dbg('CONFIG Motor- Se limitó el Time Step: %d useg', v)
      else dbg('CONFIG Motor- %s Time Step: %d useg', MOTOR[m].name, v) end
      s.ts = v
    elseif cmd == 0x04 then
      local u = c[4]
      if u==1 or u==2 or u==4 or u==8 or u==16 or u==32 or u==64 or u==128 then
        s.micro = u; dbg('CONFIG Motor- Se configuró para el motor: %s %3d micropasos ', MOTOR[m].name, u)
      else dbg('CONFIG Motor- Error de Micropasos ') end
    elseif cmd == 0x05 then
      local v = u16(c[4], c[5])
      if v > RMS_MAX then v = RMS_MAX; dbg('CONFIG Motor- Se limito Irms maxima: %d mA', v)
      else dbg('CONFIG Motor- Irms maxima: %d mA', v) end
      s.rms = v
    elseif cmd == 0x06 then
      startMove(m, (c[4] == 0) and 0 or 1, u16(c[5], c[6]), now)
    else
      dbg('Dispositivo:%02X Comando:%02X--NO soportado  ', dev, cmd)
    end
  elseif (dev == 0x04 or dev == 0x05) and CFG.EXTENSIONS then  -- Hall (EXTENSIÓN v1.0)
    if cmd == 0x01 then
      send(frame({ dev, 0x01, hallState((dev == 0x04) and NEMA17 or MICROMOTOR) }))
    end
  else
    dbg('DISPOSIVO- NO soportado')
  end
end

------------------------------------------------------------ RECEPCIÓN DE TRAMAS
local function parseRx()
  while #st.rx >= 2 do
    local p = st.rx:find('\x59\x59', 1, true)
    if not p then st.rx = st.rx:sub(-1); return end
    if p > 1 then dbg('TRAMA-ERROR 1er Flag de inicio erroneo'); st.rx = st.rx:sub(p) end
    if #st.rx < 3 then return end
    local len = st.rx:byte(3)
    if len < 4 or len > LONG_BUFFER_RX then
      dbg('TRAMA-ERROR de longitud'); st.rx = st.rx:sub(2)
    else
      if #st.rx < len then return end
      local t = { st.rx:byte(1, len) }
      if checksum(t, len - 1) ~= t[len] then
        dbg('TRAMA-ERROR de CHECKSUM'); st.rx = st.rx:sub(2)
      else
        st.rx = st.rx:sub(len + 1)
        dbg('TRAMA-Se detecto Flag de inicio')
        if len >= 6 then
          if #st.queue < LONG_COMANDOS_RX then
            local c = {}; for i = 4, len - 1 do c[#c+1] = t[i] end
            for i = #c + 1, 7 do c[i] = 0 end
            st.queue[#st.queue+1] = c
          else dbg('FIFO de comandos llena: comando descartado') end
        else dbg('DISPOSIVO- NO soportado') end
      end
    end
  end
end

------------------------------------------------------------------- RED (TCP)
local function netPoll()
  if not st.server then return end
  local c = st.server:accept()
  while c do
    c:settimeout(0)
    if c.setoption then pcall(function() c:setoption('tcp-nodelay', true) end) end
    st.clients[#st.clients+1] = c
    log('Cliente conectado')
    if CFG.DEBUG_TEXT then c:send('Iniciando...\r\nUART USB iniciada\r\n') end
    c = st.server:accept()
  end
  for i = #st.clients, 1, -1 do
    local cl = st.clients[i]
    local data, err, partial = cl:receive(4096)
    local d = data or partial
    if d and #d > 0 then st.rx = st.rx .. d end
    if err == 'closed' then table.remove(st.clients, i); log('Cliente desconectado') end
  end
end

---------------------------------------------------------------- CICLO PRINCIPAL
function esp32Step(now)
  netPoll()
  parseRx()
  if st.busy then
    local b = st.busy
    local f = (b.t1 > b.t0) and math.min(1, (now - b.t0) / (b.t1 - b.t0)) or 1
    st.m[b.m].angle = b.a0 + (b.a1 - b.a0) * f
    setJoints()
    if now >= b.t1 then finishMove(b); if CFG.EMULATE_LOOP_DELAY then st.nextFree = now + 2.0 end end
  end
  while not st.busy and #st.queue > 0 and now >= st.nextFree do
    local c = table.remove(st.queue, 1)
    execute(c, now)
    if CFG.EMULATE_LOOP_DELAY and not st.busy then st.nextFree = now + 2.0 end
  end
  if CFG.DEBUG_TEXT and now - st.holaT >= 2.0 then
    st.holaT = now; send(string.format('%4d-Hola...\r\n', st.hola)); st.hola = st.hola + 1
  end
end

local function findInTree(base, alias)
  for _, h in ipairs(sim.getObjectsInTree(base, sim.handle_all or -1, 0)) do
    local ok, a = pcall(sim.getObjectAlias, h, 0)
    if ok and a == alias then return h end
  end
  return nil
end

function esp32Init(socketLib)
  local self = sim.getObject('.')
  if sim.sceneobject_script and sim.getObjectType(self) == sim.sceneobject_script then
    self = sim.getObjectParent(self)
  end
  st.h.pan       = findInTree(self, 'Junta_Giro')
  st.h.tilt      = findInTree(self, 'Junta_Inclinacion')
  st.h.sensor    = findInTree(self, 'TFMini_S_Rayo')
  st.h.nemaShaft = findInTree(self, 'Junta_Eje_NEMA17')
  if not (st.h.pan and st.h.tilt and st.h.sensor) then
    log('ADVERTENCIA: no se encontraron Junta_Giro / Junta_Inclinacion / TFMini_S_Rayo en el modelo')
  end
  if CFG.SHOW_POINTS and sim.addDrawingObject then
    st.drawing = sim.addDrawingObject(sim.drawing_points, CFG.POINT_SIZE, 0, -1, CFG.MAX_POINTS, {1, 0.1, 0.1})
  end
  setJoints()
  local socket = socketLib or require('socket')
  local srv, err = socket.bind(CFG.HOST, CFG.PORT)
  if not srv then log('ERROR: no se pudo abrir el puerto '..tostring(CFG.PORT)..': '..tostring(err)); return end
  srv:settimeout(0)
  st.server = srv
  log(string.format('Servidor TCP escuchando en %s:%d (modo %s, extensiones %s)',
      CFG.HOST, CFG.PORT, CFG.DECODE_MODE, tostring(CFG.EXTENSIONS)))
end

function esp32Cleanup()
  for _, c in ipairs(st.clients) do pcall(function() c:close() end) end
  if st.server then pcall(function() st.server:close() end) end
  if st.drawing then pcall(sim.removeDrawingObject, st.drawing) end
  st.clients, st.server = {}, nil
end

-- Acceso para pruebas fuera de CoppeliaSim
function esp32State() return st end

------------------------------------------------------- FUNCIONES DE COPPELIASIM
function sysCall_init()
  if not sim then sim = require('sim') end
  esp32Init()
end
function sysCall_actuation()
  esp32Step(sim.getSimulationTime())
end
function sysCall_cleanup()
  esp32Cleanup()
end
