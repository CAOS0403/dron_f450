--[[
failsafe_pi.lua  (23 nov 2026)  Pixhawk 1, ArduCopter 4.7.1, en la SD: APM/scripts/

Si la Raspberry Pi se apaga (o pierde el enlace) mientras el control de la Pi vuela el dron en
GUIDED_NOGPS, el Pixhawk:
  1. deja de obedecer el ultimo comando de la Pi: nivelado, mismo rumbo,
  2. sube (o baja) hasta ALT_OBJ m sobre el punto donde se armo (barometro; +-0.3 m de deriva),
  3. pasa a ALT_HOLD y avisa por STATUSTEXT. El piloto aterriza a mano.
     (con la palanca de gas al centro ALT_HOLD mantiene la altura; al mover el switch de modo el
      piloto toma el modo que elija).

Como sabe que la Pi se apago: el control (aterrizaje_tiempo_real.py) manda HEARTBEAT de GCS a 5 Hz
mientras comanda. El failsafe se ARMA solo cuando ve esos heartbeats rapidos estando en
GUIDED_NOGPS (asi no actua con otros controles, p. ej. ~/mav/aterrizar.py, ni con MAVProxy solo,
que manda 1 por segundo). Ya armado, si pasan T_SIN_PI s sin ningun heartbeat de GCS (ni el de
MAVProxy: la Pi entera esta caida), actua.
No actua si el dron no esta volando (posado en la plataforma) ni fuera de GUIDED_NOGPS.
Si el control de la Pi muere pero la Pi sigue viva, MAVProxy sigue mandando su heartbeat de 1 Hz:
entonces actua GUID_TIMEOUT (3 s): el dron queda nivelado sin subir ni bajar en GUIDED_NOGPS.
Para quitarlo: SCR_ENABLE = 0 (y reiniciar) o borrar el archivo.
]]

local MODO_GUIDED_NOGPS = 20
local MODO_ALT_HOLD = 2
local PERIODO_MS = 50
local T_SIN_PI_MS = 1000      -- sin heartbeat de GCS (Pi apagada; el control manda 5 por s)
local GAP_RAPIDO_MS = 600     -- heartbeats mas seguidos que esto = el control de la Pi esta activo
local ALT_OBJ = 1.5           -- [m] sobre el punto de armado (barometro / EKF)
local TOL_ALT = 0.10
local V_SUBE = 0.5            -- [m/s]
local V_BAJA = 0.3
local T_MAX_SUBIR_MS = 10000  -- despues de esto pasa a ALT_HOLD aunque no llegue
local T_ESTABLE_MS = 800

local armado_fs = false       -- el control de la Pi esta activo en esta sesion de GUIDED_NOGPS
local ult_visto = 0
local estado = "espera"       -- espera | subir
local t_ini = 0
local t_en_alt = 0
local yaw_deg = 0

local function aviso(sev, txt) gcs:send_text(sev, "FS_PI: " .. txt) end

local function altura()
  local d = ahrs:get_relative_position_D_home()
  if d == nil then return nil end
  return -d
end

local function a_alt_hold(motivo)
  local ok = vehicle:set_mode(MODO_ALT_HOLD)
  aviso(ok and 2 or 0, (ok and "ALT_HOLD: " or "NO pude poner ALT_HOLD: ") .. motivo .. ". PILOTO: aterriza")
  estado = "espera"
  armado_fs = false
end

local function update()
  local ahora = millis():toint()
  local modo = vehicle:get_mode()
  local visto = gcs:last_seen():toint()

  if estado == "subir" then
    if modo ~= MODO_GUIDED_NOGPS or not arming:is_armed() then
      aviso(4, "el piloto cambio de modo: termino")
      estado = "espera"
      armado_fs = false
      return update, PERIODO_MS
    end
    local h = altura()
    local vz = 0
    if h ~= nil then
      if h < ALT_OBJ - TOL_ALT then vz = V_SUBE
      elseif h > ALT_OBJ + TOL_ALT then vz = -V_BAJA end
    end
    vehicle:set_target_angle_and_climbrate(0, 0, yaw_deg, vz, false, 0)
    if h ~= nil and math.abs(h - ALT_OBJ) <= TOL_ALT then
      if t_en_alt == 0 then t_en_alt = ahora end
      if ahora - t_en_alt >= T_ESTABLE_MS then
        a_alt_hold(string.format("a %.2f m", h))
      end
    else
      t_en_alt = 0
    end
    if estado == "subir" and ahora - t_ini > T_MAX_SUBIR_MS then
      a_alt_hold(string.format("tiempo de subida agotado (h %.2f m)", h or -1))
    end
    return update, PERIODO_MS
  end

  -- estado espera
  if modo ~= MODO_GUIDED_NOGPS or not arming:is_armed() then
    armado_fs = false
    ult_visto = visto
    return update, PERIODO_MS
  end
  if visto ~= ult_visto then
    if ult_visto ~= 0 and visto - ult_visto <= GAP_RAPIDO_MS and not armado_fs then
      armado_fs = true
      aviso(6, "armado (control de la Pi activo)")
    end
    ult_visto = visto
  end
  if armado_fs and visto ~= 0 and ahora - visto > T_SIN_PI_MS then
    if vehicle:get_likely_flying() then
      estado = "subir"
      t_ini = ahora
      t_en_alt = 0
      yaw_deg = math.deg(ahrs:get_yaw_rad())
      local h = altura()
      aviso(1, string.format("SIN LA PI %.1f s: subo a %.1f m (h %.2f) y paso a ALT_HOLD",
                             (ahora - visto) / 1000, ALT_OBJ, h or -1))
    else
      aviso(4, "sin la Pi pero posado: no hago nada")
      armado_fs = false
    end
  end
  return update, PERIODO_MS
end

aviso(6, string.format("cargado: Pi caida %.1f s en GUIDED_NOGPS -> %.1f m y ALT_HOLD",
                       T_SIN_PI_MS / 1000, ALT_OBJ))
return update, 1000
