-- odor_sensor.lua : 악취 센서 값을 MAVLink NAMED_VALUE_FLOAT 로 지상(텔레메트리)에 전송
--
-- 비행컨트롤러(ArduPilot)에서 실행되며, 동반컴퓨터 없이 텔레메트리 라디오만으로
-- 센서 데이터를 지상 ROS(MAVROS)로 보낸다. 데이터플래시 로그(ODOR)에도 기록한다.
--
--   MODE = 0 : SITL 모사 (가우시안 플룸 모델로 가상 악취원 계산)
--   MODE = 1 : 아날로그 센서 (예: 전기화학식 H2S/NH3 센서 모듈 0~3.3V 출력)
--
-- 지상에서 받는 이름(최대 10자): ODOR(주 채널, ppm), H2S, NH3, VOC
-- 실기체 설치: SD카드 APM/scripts/ 에 복사, SCR_ENABLE=1, 재부팅

local MODE        = 0       -- 0=SIM, 1=ANALOG
local RATE_HZ     = 2       -- 전송 주기 (57600bps 텔레메트리 고려 1~5Hz)
local ANALOG_PIN  = 15      -- MODE=1: 센서 아날로그 핀 (Pixhawk ADC 3.3V 포트=15, 6.6V=14)
local V_ZERO      = 0.40    -- MODE=1: 0ppm 에서의 출력 전압 (센서 데이터시트로 교정)
local PPM_PER_V   = 50.0    -- MODE=1: 1V 당 ppm (센서 데이터시트로 교정)

-- MODE=0 모사 파라미터: 홈 기준 악취원 위치(북, 동 m), 풍향(바람이 불어오는 방향, deg), 풍속(m/s)
local SRC_N, SRC_E, SRC_H = 60.0, -40.0, 0.0
local WIND_FROM_DEG, WIND_MS = 225.0, 3.0
local Q = 4000.0            -- 배출 강도(임의 단위)

local analog = nil
if MODE == 1 then
  analog = analog_in:channel()
  analog:set_pin(ANALOG_PIN)
end

-- Pasquill-Gifford 안정도 D 근사 (y,z 확산폭)
local function sigma(x)
  local sy = 0.08 * x / math.sqrt(1 + 0.0001 * x)
  local sz = 0.06 * x / math.sqrt(1 + 0.0015 * x)
  return math.max(sy, 1.0), math.max(sz, 1.0)
end

local function plume_ppm(n, e, h)
  -- 바람이 불어가는 방향 단위벡터
  local to = math.rad(WIND_FROM_DEG + 180.0)
  local wn, we = math.cos(to), math.sin(to)
  local dn, de = n - SRC_N, e - SRC_E
  local x = dn * wn + de * we              -- 풍하 거리
  local y = -dn * we + de * wn             -- 횡단 거리
  if x <= 0.5 then
    local r2 = dn * dn + de * de
    return 0.02 + 8.0 * math.exp(-r2 / 8.0)  -- 악취원 바로 근처
  end
  local sy, sz = sigma(x)
  local c = Q / (2 * math.pi * WIND_MS * sy * sz)
          * math.exp(-y * y / (2 * sy * sy))
          * (math.exp(-(h - SRC_H) ^ 2 / (2 * sz * sz)) + math.exp(-(h + SRC_H) ^ 2 / (2 * sz * sz)))
  return 0.02 + c
end

local function noise(scale)
  return (math.random() - 0.5) * 2 * scale
end

local function read_sensor()
  if MODE == 1 then
    local v = analog:voltage_average()
    local ppm = math.max(0, (v - V_ZERO) * PPM_PER_V)
    return ppm, ppm, -1, -1
  end
  local home = ahrs:get_home()
  local loc = ahrs:get_location()
  if not home or not loc then return nil end
  local ne = home:get_distance_NE(loc)
  local h = (loc:alt() - home:alt()) * 0.01
  local ppm = plume_ppm(ne:x(), ne:y(), h)
  ppm = math.max(0, ppm * (1 + noise(0.08)) + noise(0.01))
  -- 혼합 악취 성분 비율 모사 (H2S 주성분, NH3/VOC 부성분)
  return ppm, ppm * 0.6, ppm * 0.3 + 0.05, ppm * 1.8 + 0.2
end

function update()
  local odor, h2s, nh3, voc = read_sensor()
  if odor then
    gcs:send_named_float('ODOR', odor)
    gcs:send_named_float('H2S', h2s)
    if nh3 >= 0 then gcs:send_named_float('NH3', nh3) end
    if voc >= 0 then gcs:send_named_float('VOC', voc) end
    logger:write('ODOR', 'ppm,h2s,nh3,voc', 'ffff', odor, h2s, nh3, voc)
  end
  return update, math.floor(1000 / RATE_HZ)
end

gcs:send_text(6, string.format('odor_sensor.lua started (mode=%d)', MODE))
return update, 2000
