--[[
================================================================================
 GIAR Low Cost 3D LIDAR - ESP32 VIRTUAL (script interno de CoppeliaSim)
 Archivo : esp32_virtual_v1.4.lua            Versión: 1.4   Fecha: 11/12/2026
 v1.4: anima la correa GT2 (segmentos Correa_GT2_Seg_*) entre la polea 20T del NEMA17
       y la polea 125T de la torreta; panel emergente (simUI) con flechas para mover
       los dos motores, volver a 0/0 y medir. Los comandos del panel pasan por la
       misma FIFO y el mismo modelo de tiempos que los del cliente TCP.
 v1.3: modelo de TIEMPOS realista (SIM-004): UART 115200 8N1 en ambos sentidos,
       espera de trama del TFMini-S (según su frecuencia y el timeout de 1200 µs
       del firmware), pérdida de pasos si se supera la frecuencia de arranque de
       los motores, perfiles 'firmware_actual' | 'firmware_optimizado' | 'ideal'.
       Varios comandos por paso de simulación (reloj virtual).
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
    PERFIL             = 'firmware_optimizado',
                                     -- 'firmware_actual'    : como main.cpp hoy: delay(1000)x2 por
                                     --    vuelta de loop() (1 comando cada ~2 s), +1 s en estado de
                                     --    driver y reset de LIDAR, tiempo de los textos de depuración.
                                     -- 'firmware_optimizado': loop sin delays (propuesta SIM-004);
                                     --    sólo cuentan UART, TFMini-S y motores.
                                     -- 'ideal'              : todo instantáneo (pruebas rápidas).
    EMULATE_LOOP_DELAY = nil,        -- nil = lo decide PERFIL; true/false fuerza el delay de 2 s
    TIMING             = nil,        -- nil = lo decide PERFIL; 'realista' | 'instantaneo'
    UART_BPS           = 115200,     -- UART0 (USB) del ESP32: 10 bits por byte (8N1)
    TFMINI_UART_BPS    = 115200,     -- UART2 hacia el TFMini-S
    TFMINI_RATE_MAX    = 1000,       -- Hz máximos del TFMini-S (hoja de datos)
    FW_FRAME_TIMEOUT_US= 1200,       -- find_frame_start_TFmini(): timeout del firmware
    CMD_OVERHEAD_US    = 50,         -- procesamiento de un comando en el ESP32
    TMC_UART_US        = 2000,       -- acceso por UART a un TMC2208 (config/estado)
    STALL_MODEL        = true,       -- el motor no se mueve si se supera su frecuencia de arranque
    NEMA17_MAX_FULLSTEP_HZ = 600,    -- pasos completos/s sin rampa (ESTIMADO, el firmware no acelera)
    MICRO_MAX_FULLSTEP_HZ  = 600,    -- micromotor: 600 PPS de arranque (800 PPS en marcha), hoja de datos
    WARN_DT_S          = 0.010,      -- avisa si el paso de simulación es mayor
    UI_PANEL           = true,       -- panel emergente con flechas para los motores (simUI)
    UI_PASO_IDX        = 3,          -- paso inicial del panel (1..6 = 0,5 / 1 / 5 / 15 / 45 / 90 °)
    BELT_ANIM          = true,       -- anima la correa GT2 (segmentos creados por el constructor v1.6)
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
  queue = {}, busy = nil, cpu = 0, txFree = 0, rxFree = 0, vt = 0, outbox = {},
  holaT = 0, hola = 0, stats = { cmds = 0, meas = 0, stalls = 0, tfTimeouts = 0 },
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

local function realTiming() return CFG.TIMING ~= 'instantaneo' end
local function byteTime(n, bps) return realTiming() and (n * 10 / (bps or CFG.UART_BPS)) or 0 end

local function rawSend(s)
  for i = #st.clients, 1, -1 do
    local c = st.clients[i]
    local ok, err = c:send(s)
    if not ok and err == 'closed' then table.remove(st.clients, i) end
  end
end
-- Transmite por la "UART0" virtual: los bytes salen en serie a UART_BPS a partir del
-- reloj virtual st.vt; se entregan al cliente TCP cuando termina de salir el último byte.
-- Si la cola de salida supera 128 bytes (FIFO de la UART del ESP32) la CPU se bloquea.
local function send(bytes, onlyTime)
  local s = (type(bytes) == 'string') and bytes or string.char(table.unpack(bytes))
  st.txFree = math.max(st.txFree, st.vt) + byteTime(#s)
  local backlog = st.txFree - st.vt - byteTime(128)
  if backlog > 0 then st.vt = st.vt + backlog end
  if not onlyTime then st.outbox[#st.outbox+1] = { t = st.txFree, s = s } end
end
local function dbg(fmt, ...)
  if CFG.DEBUG_TEXT then send(string.format(fmt, ...)..'\r\n')
  elseif CFG.PERFIL == 'firmware_actual' then send(string.format(fmt, ...)..'\r\n', true) end
end
local function flushOutbox(now)
  local i = 1
  while i <= #st.outbox do
    if st.outbox[i].t <= now + 1e-9 then rawSend(st.outbox[i].s); table.remove(st.outbox, i) else i = i + 1 end
  end
end
local function frame(body)       -- body = {DISP, CMD, datos...}; agrega 59 59 LONG ... CHK
  local t = { 0x59, 0x59, #body + 4 }
  for _, b in ipairs(body) do t[#t+1] = b end
  t[#t+1] = checksum(t, #t)
  return t
end

----------------------------------------------------------- CINEMÁTICA / ESCENA
-- Correa GT2 abierta: polea 125T (centro 0,0) y polea 20T del NEMA17 (centro BELT.D,0).
-- Radios a la línea media de la correa. Recorrido antihorario visto desde arriba.
BELT = { R = 0.0400, r = 0.0066, D = 0.0578, Z = 0.0785 }
do
  local b = BELT
  b.beta = math.asin((b.R - b.r) / b.D)
  b.Ls = math.sqrt(b.D^2 - (b.R - b.r)^2)
  b.au = math.pi / 2 - b.beta
  b.LA = b.R * (math.pi + 2 * b.beta)
  b.LC = b.r * (math.pi - 2 * b.beta)
  b.L = b.LA + b.Ls + b.LC + b.Ls
end
-- Punto (x, y) y rumbo de la correa a la distancia s del inicio (tangente superior de la polea 125T)
function beltPoint(s)
  local b = BELT
  s = s % b.L
  if s < b.LA then
    local a = b.au + s / b.R
    return b.R * math.cos(a), b.R * math.sin(a), a + math.pi / 2
  end
  s = s - b.LA
  if s < b.Ls then
    local x0, y0 = b.R * math.cos(-b.au), b.R * math.sin(-b.au)
    local x1, y1 = b.D + b.r * math.cos(-b.au), b.r * math.sin(-b.au)
    local f = s / b.Ls
    return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, math.atan(y1 - y0, x1 - x0)
  end
  s = s - b.Ls
  if s < b.LC then
    local a = -b.au + s / b.r
    return b.D + b.r * math.cos(a), b.r * math.sin(a), a + math.pi / 2
  end
  s = s - b.LC
  local x0, y0 = b.D + b.r * math.cos(b.au), b.r * math.sin(b.au)
  local x1, y1 = b.R * math.cos(b.au), b.R * math.sin(b.au)
  local f = s / b.Ls
  return x0 + (x1 - x0) * f, y0 + (y1 - y0) * f, math.atan(y1 - y0, x1 - x0)
end

local function setLocalPose(h, rel, p, o)
  if not pcall(sim.setObjectPosition, h, p, rel) then sim.setObjectPosition(h, rel, p) end
  if not pcall(sim.setObjectOrientation, h, o, rel) then sim.setObjectOrientation(h, rel, o) end
end

local function updateBelt()
  local segs = st.h.belt
  if not (CFG.BELT_ANIM and segs and #segs > 0) then return end
  local off = math.rad(st.m[NEMA17].angle) * BELT.R        -- la correa avanza con la superficie de la 125T
  if st.beltOff and math.abs(off - st.beltOff) < 1e-6 then return end
  st.beltOff = off
  local step = BELT.L / #segs
  for i, h in ipairs(segs) do
    local x, y, hd = beltPoint(off + (i - 1) * step)
    setLocalPose(h, st.h.base, { x, y, BELT.Z }, { 0, 0, hd })
  end
end

local function setJoints()
  if st.h.pan then sim.setJointPosition(st.h.pan, math.rad(st.m[NEMA17].angle)) end
  if st.h.tilt then sim.setJointPosition(st.h.tilt, math.rad(st.m[MICROMOTOR].angle)) end
  if st.h.nemaShaft then sim.setJointPosition(st.h.nemaShaft, math.rad(st.m[NEMA17].angle * MOTOR[NEMA17].ratio)) end
  updateBelt()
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
-- Reloj virtual: st.vt es el instante (tiempo de simulación) en que el ESP32 virtual
-- está ejecutando; st.cpu, cuándo queda libre. Un comando que tarda (movimiento,
-- espera del TFMini-S, delay) se registra en st.busy = {t1, fn} y se completa en t1.
local function fwActual() return CFG.PERFIL == 'firmware_actual' end
local function defer(kind, dur, fn, extra)
  local b = extra or {}
  b.kind, b.t0, b.t1, b.fn = kind, st.vt, st.vt + (realTiming() and dur or 0), fn
  st.busy = b
end

local function motorStatusFrame(m)       -- EXTENSIÓN v1.0: 02/01
  local s = st.m[m]
  local pulses = s.angle / degPerPulse(m)
  local p, a = i32(pulses), i32(s.angle * 1000)
  return frame({ 0x02, 0x01, m, s.lastDir, s.micro, lo(s.ts), hi(s.ts), lo(s.rms), hi(s.rms),
                 p[1], p[2], p[3], p[4], a[1], a[2], a[3], a[4],
                 (st.busy and st.busy.kind == 'move' and st.busy.m == m) and 1 or 0, hallState(m) })
end

local function finishMove(b)
  st.m[b.m].angle = b.a1
  setJoints()
  if CFG.EXTENSIONS and not b.ui then             -- EXTENSIÓN v1.0: aviso de fin de movimiento 02/06
    local a = i32(b.a1 * 1000)
    send(frame({ 0x02, 0x06, b.m, b.dir, lo(b.pulses), hi(b.pulses), a[1], a[2], a[3], a[4] }))
  end
  dbg('Pasos Motor-: %d pasos', b.pulses)
end

-- Frecuencia de pasos completos que pide el comando y límite del motor
local function fullStepHz(m) local s = st.m[m]; return 1e6 / (2 * math.max(1, s.ts)) / s.micro end
local function maxFullStepHz(m) return (m == NEMA17) and CFG.NEMA17_MAX_FULLSTEP_HZ or CFG.MICRO_MAX_FULLSTEP_HZ end

local function startMove(m, dir, pulses)
  local s = st.m[m]
  local sign = MOTOR[m].sign() * ((dir == 0) and 1 or -1)
  local a1 = s.angle + sign * pulses * degPerPulse(m)
  if m == MICROMOTOR then
    if CFG.TILT_MIN_DEG and a1 < CFG.TILT_MIN_DEG then a1 = CFG.TILT_MIN_DEG end
    if CFG.TILT_MAX_DEG and a1 > CFG.TILT_MAX_DEG then a1 = CFG.TILT_MAX_DEG end
  end
  s.lastDir = dir
  dbg('Se acciona el motor %s', (m == NEMA17) and 'NEMA17' or 'MICROMOTOR')
  if CFG.STALL_MODEL and realTiming() and pulses > 0 and fullStepHz(m) > maxFullStepHz(m) then
    st.stats.stalls = st.stats.stalls + 1
    log(string.format('ATENCIÓN: %s pide %.0f pasos completos/s (> %d, sin rampa): el motor pierde pasos y no se mueve. '..
        'Subir timeStep o los micropasos.', MOTOR[m].name, fullStepHz(m), maxFullStepHz(m)))
    a1 = s.angle
  end
  local dur = pulses * 2 * s.ts * 1e-6     -- pasosMotor(): HIGH ts + LOW ts por pulso
  defer('move', dur, finishMove, { m=m, dir=dir, pulses=pulses, a0=s.angle, a1=a1, ui=st.curUI })
end

local function sendMeasurement(d, i, t, ui)
  if ui then                                   -- pedido desde el panel: se muestra, no se envía
    st.uiDist = (d == 0xFFFF or i == 0) and 'sin blanco' or string.format('%d cm (intensidad %d)', d, i)
    return
  end
  if CFG.LIDAR_FRAME_COMPAT then
    send({ 0x59, 0x59, 0x0B, 0x01, 0x01, lo(d), hi(d), lo(i), hi(i), lo(t), hi(t) }) -- 11 bytes (H-02)
  else
    send(frame({ 0x01, 0x01, lo(d), hi(d), lo(i), hi(i), lo(t), hi(t) }))
  end
  st.stats.meas = st.stats.meas + 1
  dbg('Distancia= %dcm, Intensidad= %d , Temperatura= %d Centigrados', d, i, t)
  if fwActual() and not CFG.DEBUG_TEXT then send(string.rep(' ', 330), true) end -- volcado de bytes
end

-- Medición: el firmware vacía la UART2, busca la cabecera 59 59 del flujo continuo
-- del TFMini-S (timeout 1200 µs) y lee 7 bytes más.
local function startMeasurement()
  local rate = math.min(st.lidarRate, CFG.TFMINI_RATE_MAX)
  local ui = st.curUI
  if not realTiming() then local d, i, t = measure(); sendMeasurement(d, i, t, ui); return end
  local wait
  if rate <= 0 then wait = math.huge
  else local P = 1 / rate; wait = P - ((st.vt - st.tfPhase) % P) end
  if wait * 1e6 > CFG.FW_FRAME_TIMEOUT_US then
    st.stats.tfTimeouts = st.stats.tfTimeouts + 1
    defer('lidar', CFG.FW_FRAME_TIMEOUT_US * 1e-6, function()
      dbg('NO encontro el inicio de trama del LIDAR')
      sendMeasurement(0, 0, 0, ui)        -- en el ESP32 real: variables sin inicializar
    end)
  else
    defer('lidar', wait + byteTime(9, CFG.TFMINI_UART_BPS), function()
      local d, i, t = measure(); sendMeasurement(d, i, t, ui)
    end)
  end
end

local function execute(c)
  local dev, cmd = c[1], c[2]
  st.curUI = c.ui
  if dev == 0x01 then                                     ------------- LIDAR
    if cmd == 0x01 then
      dbg('Dispositivo:%02X Comando:%02X  ', dev, cmd)
      startMeasurement()
    elseif cmd == 0x02 then
      dbg('Se resetea el LIDAR')
      defer('wait', 1.0, function() st.lidarRate = 1003 end)   -- delay(1000) + config 1003 Hz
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
      local function reply() if CFG.EXTENSIONS then send(motorStatusFrame(m)) end end
      defer('wait', CFG.TMC_UART_US * 1e-6 + (fwActual() and 1.0 or 0), reply)  -- statusDriver(): delay(1000)
    elseif cmd == 0x02 then
      local v = u16(c[4], c[5])
      if v > TIME_STEP_MAX then v = TIME_STEP_MAX; dbg('CONFIG Motor- Se limitó el Time Step: %d useg', v)
      else dbg('CONFIG Motor- %s Time Step: %d useg', MOTOR[m].name, v) end
      s.ts = v
      if CFG.STALL_MODEL and fullStepHz(m) > maxFullStepHz(m) then
        log(string.format('ATENCIÓN: con timeStep=%d µs y %d micropasos %s necesita %.0f pasos/s (> %d): perderá pasos.',
            v, s.micro, MOTOR[m].name, fullStepHz(m), maxFullStepHz(m)))
      end
    elseif cmd == 0x04 then
      local u = c[4]
      if u==1 or u==2 or u==4 or u==8 or u==16 or u==32 or u==64 or u==128 then
        s.micro = u; dbg('CONFIG Motor- Se configuró para el motor: %s %3d micropasos ', MOTOR[m].name, u)
      else dbg('CONFIG Motor- Error de Micropasos ') end
      defer('wait', CFG.TMC_UART_US * 1e-6, nil)
    elseif cmd == 0x05 then
      local v = u16(c[4], c[5])
      if v > RMS_MAX then v = RMS_MAX; dbg('CONFIG Motor- Se limito Irms maxima: %d mA', v)
      else dbg('CONFIG Motor- Irms maxima: %d mA', v) end
      s.rms = v
      defer('wait', CFG.TMC_UART_US * 1e-6, nil)
    elseif cmd == 0x06 then
      startMove(m, (c[4] == 0) and 0 or 1, u16(c[5], c[6]))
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
local function parseRx(now)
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
            st.rxFree = math.max(st.rxFree, now or 0) + byteTime(len)   -- llega por la UART0
            c.ready = st.rxFree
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

------------------------------------------------------------- PANEL (simUI)
local UI_PASOS = { 0.5, 1, 5, 15, 45, 90 }
local function enc16(v)
  v = math.max(0, math.floor(v + 0.5))
  if CFG.DECODE_MODE == 'estandar' then return v & 0xFF, (v >> 8) & 0xFF end
  local hh = v // 255; return v - 255 * hh, hh
end
-- Encola un movimiento relativo de 'grados' (eje del motor m), como si llegara por la UART
local function uiMover(m, grados)
  local n = math.floor(math.abs(grados) / degPerPulse(m) + 0.5)
  local sign = MOTOR[m].sign()
  local dir = ((grados > 0) == (sign > 0)) and 0 or 1
  local now = sim.getSimulationTime()
  while n > 0 do
    local k = math.min(n, 65000)
    local ll, hh = enc16(k)
    if #st.queue < LONG_COMANDOS_RX then st.queue[#st.queue+1] = { 0x02, 0x06, m, dir, ll, hh, 0, ready = now, ui = true } end
    n = n - k
  end
end
local function uiPaso() return UI_PASOS[st.uiPaso or CFG.UI_PASO_IDX] or 5 end
function giarUi_giroAnti()  uiMover(NEMA17, uiPaso()) end
function giarUi_giroHor()   uiMover(NEMA17, -uiPaso()) end
function giarUi_inclArriba() uiMover(MICROMOTOR, uiPaso()) end
function giarUi_inclAbajo()  uiMover(MICROMOTOR, -uiPaso()) end
function giarUi_home()
  -- destino de la cola: ángulos al terminar lo pendiente no se conocen; se usa el ángulo actual
  uiMover(NEMA17, -st.m[NEMA17].angle); uiMover(MICROMOTOR, -st.m[MICROMOTOR].angle)
end
function giarUi_medir()
  if #st.queue < LONG_COMANDOS_RX then
    st.uiDist = 'midiendo...'
    st.queue[#st.queue+1] = { 0x01, 0x01, 0, 0, 0, 0, 0, ready = sim.getSimulationTime(), ui = true }
  end
end
function giarUi_paso(ui, id, idx) st.uiPaso = idx + 1 end

local UI_XML = [[
<ui title="GIAR LIDAR virtual - motores" closeable="false" resizable="false" placement="relative" position="-30,100" layout="vbox">
  <label id="1" text="Giro: 0,00°   Inclinación: 0,00°" style="font-weight: bold;"/>
  <group layout="grid" flat="true">
    <label text=""/><button id="11" text="▲  Subir (incl.)" on-click="giarUi_inclArriba"/><label text=""/><br/>
    <button id="12" text="◄  Antihorario" on-click="giarUi_giroAnti"/>
    <button id="13" text="Inicio 0° / 0°" on-click="giarUi_home"/>
    <button id="14" text="Horario  ►" on-click="giarUi_giroHor"/><br/>
    <label text=""/><button id="15" text="▼  Bajar (incl.)" on-click="giarUi_inclAbajo"/><label text=""/>
  </group>
  <group layout="form" flat="true">
    <label text="Paso por clic:"/>
    <combobox id="20" on-change="giarUi_paso"><item>0,5°</item><item>1°</item><item>5°</item><item>15°</item><item>45°</item><item>90°</item></combobox>
  </group>
  <button id="16" text="Medir distancia (TFMini-S)" on-click="giarUi_medir"/>
  <label id="2" text="Distancia: -"/>
  <label id="3" text="Estado: libre"/>
</ui>
]]

local function uiInit()
  if not CFG.UI_PANEL then return end
  local ok, lib = pcall(require, 'simUI')
  if not ok or not lib then log('Panel no disponible (falta el plugin simUI)'); return end
  simUI = lib
  local ok2, h = pcall(simUI.create, UI_XML)
  if not ok2 then log('No se pudo crear el panel: '..tostring(h)); return end
  st.ui = h
  pcall(simUI.setComboboxSelectedIndex, h, 20, CFG.UI_PASO_IDX - 1, true)
end

local function uiUpdate(now)
  if not st.ui or now - (st.uiT or -1) < 0.1 then return end
  st.uiT = now
  local txt = string.format('Giro: %.2f°   Inclinación: %.2f°', st.m[NEMA17].angle, st.m[MICROMOTOR].angle)
  if txt ~= st.uiTxt then st.uiTxt = txt; pcall(simUI.setLabelText, st.ui, 1, txt) end
  local d = 'Distancia: '..(st.uiDist or '-')
  if d ~= st.uiDtxt then st.uiDtxt = d; pcall(simUI.setLabelText, st.ui, 2, d) end
  local e = 'Estado: '..((st.busy and st.busy.kind == 'move') and ('moviendo '..((st.busy.m == NEMA17) and 'giro' or 'inclinación'))
            or (#st.queue > 0 and ('en cola: '..#st.queue) or 'libre'))
  if e ~= st.uiEtxt then st.uiEtxt = e; pcall(simUI.setLabelText, st.ui, 3, e) end
end

---------------------------------------------------------------- CICLO PRINCIPAL
local function loopDelay() return CFG.EMULATE_LOOP_DELAY and 2.0 or 0 end   -- delay(1000) x2
-- Instante en que loop() toma el próximo comando: con delay(1000)x2 sólo al inicio de
-- cada vuelta (cada 2 s aunque no haya nada que hacer).
local function nextStart(ready)
  local t, L = st.cpu, loopDelay()
  if ready > t then
    if L > 0 then t = t + math.ceil((ready - t) / L - 1e-9) * L else t = ready end
  end
  return t
end

function esp32Step(now)
  netPoll()
  parseRx(now)
  while true do
    local b = st.busy
    if b then
      if b.t1 > now then break end
      st.vt = b.t1
      if b.fn then b.fn(b) end
      st.busy = nil
      st.cpu = st.vt + loopDelay()
    elseif #st.queue > 0 then
      local t = nextStart(st.queue[1].ready or 0)
      if t > now then break end
      local c = table.remove(st.queue, 1)
      st.vt = t + (realTiming() and CFG.CMD_OVERHEAD_US * 1e-6 or 0)
      st.stats.cmds = st.stats.cmds + 1
      execute(c)
      if not st.busy then st.cpu = st.vt + loopDelay() end
    else
      break
    end
  end
  if st.busy and st.busy.kind == 'move' then          -- animación del movimiento en curso
    local b = st.busy
    local f = (b.t1 > b.t0) and math.max(0, math.min(1, (now - b.t0) / (b.t1 - b.t0))) or 1
    st.m[b.m].angle = b.a0 + (b.a1 - b.a0) * f
    setJoints()
  end
  if CFG.DEBUG_TEXT and now - st.holaT >= 2.0 then
    st.holaT = now; st.vt = math.max(st.vt, now); send(string.format('%4d-Hola...\r\n', st.hola)); st.hola = st.hola + 1
  end
  flushOutbox(now)
  uiUpdate(now)
  if now - (st.statT or 0) >= 10.0 then             -- velocidad de adquisición en la consola
    local dm = st.stats.meas - (st.statM or 0)
    if dm > 0 then
      log(string.format('Adquisición: %.1f mediciones/s (%d en %.0f s, perfil %s, %d comandos, %d timeouts TFMini, %d pérdidas de pasos)',
          dm / (now - (st.statT or 0)), dm, now - (st.statT or 0), CFG.PERFIL, st.stats.cmds, st.stats.tfTimeouts, st.stats.stalls))
    end
    st.statT, st.statM = now, st.stats.meas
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
  if CFG.TIMING == nil then CFG.TIMING = (CFG.PERFIL == 'ideal') and 'instantaneo' or 'realista' end
  if CFG.EMULATE_LOOP_DELAY == nil then CFG.EMULATE_LOOP_DELAY = (CFG.PERFIL == 'firmware_actual') end
  st.tfPhase = math.random() * 0.001
  if sim.getSimulationTimeStep then
    local ok, dt = pcall(sim.getSimulationTimeStep)
    if ok and dt and dt > CFG.WARN_DT_S + 1e-9 and CFG.TIMING == 'realista' then
      log(string.format('AVISO: paso de simulación dt = %.0f ms. Cada comando tarda al menos un paso, '..
          'así que la simulación será más lenta que el equipo real. Usar dt = 5 ms (ver SIM-004).', dt * 1000))
    end
  end
  local self = sim.getObject('.')
  if sim.sceneobject_script and sim.getObjectType(self) == sim.sceneobject_script then
    self = sim.getObjectParent(self)
  end
  st.h.pan       = findInTree(self, 'Junta_Giro')
  st.h.tilt      = findInTree(self, 'Junta_Inclinacion')
  st.h.sensor    = findInTree(self, 'TFMini_S_Rayo')
  st.h.nemaShaft = findInTree(self, 'Junta_Eje_NEMA17')
  st.h.base = self
  st.h.belt = {}
  do                                     -- segmentos de la correa, ordenados por número
    local list = {}
    for _, h in ipairs(sim.getObjectsInTree(self, sim.handle_all or -1, 0)) do
      local ok, a = pcall(sim.getObjectAlias, h, 0)
      if ok and type(a) == 'string' then
        local n = a:match('^Correa_GT2_Seg_(%d+)$')
        if n then list[#list+1] = { tonumber(n), h } end
      end
    end
    table.sort(list, function(p, q) return p[1] < q[1] end)
    for _, p in ipairs(list) do st.h.belt[#st.h.belt+1] = p[2] end
  end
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
  uiInit()
  log(string.format('Servidor TCP escuchando en %s:%d (modo %s, extensiones %s, perfil %s, tiempos %s)',
      CFG.HOST, CFG.PORT, CFG.DECODE_MODE, tostring(CFG.EXTENSIONS), CFG.PERFIL, CFG.TIMING))
end

function esp32Cleanup()
  if st.ui and simUI then pcall(simUI.destroy, st.ui); st.ui = nil end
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
