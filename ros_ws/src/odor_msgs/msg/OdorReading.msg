# 위치가 태깅된 악취 센서 측정값 1건
std_msgs/Header header          # stamp = 측정 시각, frame_id = map
string source                   # mavlink | serial | sim
float32 odor_ppm                # 주 채널 (예: 복합악취 환산 ppm 또는 H2S ppm)
string[] names                  # 채널 이름 (ODOR, H2S, NH3, VOC ...)
float32[] values                # 채널 값 (names 와 같은 순서)
bool position_valid             # GPS/로컬 위치가 유효했는지
float64 latitude
float64 longitude
float32 altitude_rel            # 이륙지점 기준 고도 (m)
geometry_msgs/Point position    # 로컬 ENU 좌표 (map 프레임, m)
