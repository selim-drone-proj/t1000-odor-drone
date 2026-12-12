#!/usr/bin/env python3
"""T1000 옥토콥터 제원(YAML) → Gazebo SDF 모델 + PX4 SITL airframe + RViz URDF 생성.

    python3 sim/gen_t1000.py                # sim/t1000_octo.yaml 사용
    python3 sim/gen_t1000.py my_spec.yaml

모터 번호/위치/회전방향은 PX4 표준 Octo X (airframe 8001) 와 동일하게 배치한다.
→ 실기체 Pixhawk MAIN1~8 배선 순서와 시뮬레이션의 모터 번호가 일치.
"""
import math
import sys
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parent.parent
G = 9.80665

# PX4 Octo X (8001) — 각도는 FRD 기준 (전방 x 에서 오른쪽(y) 방향으로 +), dir 은 위에서 본 회전방향
OCTO_X = [
    (22.5, "cw"), (202.5, "cw"), (67.5, "ccw"), (157.5, "ccw"),
    (-22.5, "ccw"), (-112.5, "ccw"), (-67.5, "cw"), (112.5, "cw"),
]


def load(path):
    c = yaml.safe_load(Path(path).read_text())
    f, m, p = c["frame"], c["mass"], c["propulsion"]
    r = f["wheelbase_m"] / 2
    bx, by, bz = f["body_size_m"]
    d = dict(c=c, r=r, bx=bx, by=by, bz=bz)
    d["rotor_z"] = bz / 2 + f["rotor_height_m"]
    d["skid_z"] = -bz / 2 - f["landing_gear_height_m"]
    d["spawn_z"] = -d["skid_z"] + 0.02
    # FRD → FLU(gz/ROS): y 부호 반전
    d["rotors"] = []
    for i, (ang, direction) in enumerate(OCTO_X):
        a = math.radians(ang)
        px, py = r * math.cos(a), r * math.sin(a)          # FRD (PX4 CA_ROTOR)
        d["rotors"].append(dict(i=i, px=px, py=py, x=px, y=-py, dir=direction))
    # 질량/관성: 중앙 박스 + 모터 점질량 (프롭은 별도 링크)
    base_mass = m["total_kg"] - 8 * m["prop_kg"]
    body_mass = base_mass - 8 * m["motor_kg"]
    if body_mass <= 0:
        raise SystemExit("mass.total_kg 가 모터 질량 합보다 작습니다.")
    ixx = body_mass * (by**2 + bz**2) / 12
    iyy = body_mass * (bx**2 + bz**2) / 12
    izz = body_mass * (bx**2 + by**2) / 12
    for rt in d["rotors"]:
        mm, z = m["motor_kg"], d["rotor_z"] - 0.03
        ixx += mm * (rt["y"]**2 + z**2)
        iyy += mm * (rt["x"]**2 + z**2)
        izz += mm * (rt["x"]**2 + rt["y"]**2)
    d.update(base_mass=base_mass, ixx=ixx, iyy=iyy, izz=izz)
    # 추력계수: 풀스로틀 총추력 = TWR × 무게
    w = p["max_rot_vel_rad_s"]
    d["kf"] = p["thrust_to_weight"] * m["total_kg"] * G / 8 / w**2
    d["hover_w"] = math.sqrt(m["total_kg"] * G / 8 / d["kf"])
    lp = p["prop_diameter_m"]
    d["prop_izz"] = m["prop_kg"] * lp**2 / 12
    return d


# --------------------------------------------------------------------------- SDF
def sensors_sdf():
    def noise(sd):
        return f'<noise type="gaussian"><mean>0</mean><stddev>{sd}</stddev></noise>'
    xyz = lambda tag, sd: "".join(f"<{a}>{noise(sd)}</{a}>" for a in "xyz")
    return f"""
      <sensor name="air_pressure_sensor" type="air_pressure">
        <gz_frame_id>base_link</gz_frame_id><always_on>1</always_on><update_rate>50</update_rate>
        <air_pressure><pressure>{noise(3)}</pressure></air_pressure>
      </sensor>
      <sensor name="magnetometer_sensor" type="magnetometer">
        <gz_frame_id>base_link</gz_frame_id><always_on>1</always_on><update_rate>100</update_rate>
        <magnetometer>{xyz('m', 0.0001)}</magnetometer>
      </sensor>
      <sensor name="imu_sensor" type="imu">
        <gz_frame_id>base_link</gz_frame_id><always_on>1</always_on><update_rate>250</update_rate>
        <imu>
          <angular_velocity>{xyz('w', 0.0008726646)}</angular_velocity>
          <linear_acceleration>{xyz('a', 0.00637)}</linear_acceleration>
        </imu>
      </sensor>
      <sensor name="navsat_sensor" type="navsat">
        <gz_frame_id>base_link</gz_frame_id><always_on>1</always_on><update_rate>30</update_rate>
      </sensor>"""


def box(name, pose, size, color=None, collision=False):
    tag = "collision" if collision else "visual"
    mat = "" if collision or color is None else \
        f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>"
    return (f'<{tag} name="{name}"><pose>{pose}</pose><geometry><box><size>{size}</size></box>'
            f"</geometry>{mat}</{tag}>")


def cyl(name, pose, radius, length, color, tag="visual"):
    mat = "" if tag == "collision" else \
        f"<material><ambient>{color}</ambient><diffuse>{color}</diffuse></material>"
    return (f'<{tag} name="{name}"><pose>{pose}</pose><geometry><cylinder><radius>{radius}</radius>'
            f"<length>{length}</length></cylinder></geometry>{mat}</{tag}>")


def make_sdf(d):
    c, p = d["c"], d["c"]["propulsion"]
    name = c["name"]
    carbon, grey, red, blue = "0.15 0.15 0.15 1", "0.4 0.4 0.4 1", "0.8 0.1 0.1 0.6", "0.1 0.3 0.9 0.6"
    vis = [box("body", "0 0 0 0 0 0", f"{d['bx']} {d['by']} {d['bz']}", carbon),
           box("front_marker", f"{d['bx']/2} 0 {d['bz']/2} 0 0 0", "0.06 0.04 0.01", "1 0.5 0 1")]
    for rt in d["rotors"]:
        yaw = math.atan2(rt["y"], rt["x"])
        vis.append(box(f"arm_{rt['i']}", f"{rt['x']/2} {rt['y']/2} {d['bz']/2-0.015} 0 0 {yaw}",
                       f"{d['r']} 0.025 0.025", carbon))
        vis.append(cyl(f"motor_{rt['i']}", f"{rt['x']} {rt['y']} {d['rotor_z']-0.03} 0 0 0", 0.03, 0.04, grey))
    # 랜딩기어: 다리 4개 + 스키드 2개
    gz, gy = d["skid_z"], d["by"] / 2 + 0.05
    for s, yy in (("l", gy), ("r", -gy)):
        for fx in (0.15, -0.15):
            vis.append(box(f"leg_{s}{fx}", f"{fx} {yy} {(gz - d['bz']/2)/2} 0 0 0",
                           f"0.02 0.02 {abs(gz) - d['bz']/2}", carbon))
        vis.append(box(f"skid_{s}", f"0 {yy} {gz} 0 0 0", "0.55 0.03 0.03", carbon))
    col = [box("body_col", "0 0 0 0 0 0", f"{d['bx']} {d['by']} {d['bz']}", collision=True),
           box("skid_l_col", f"0 {gy} {gz} 0 0 0", "0.55 0.03 0.03", collision=True),
           box("skid_r_col", f"0 {-gy} {gz} 0 0 0", "0.55 0.03 0.03", collision=True)]

    rotor_links, plugins = [], []
    for rt in d["rotors"]:
        i, color = rt["i"], (blue if rt["dir"] == "ccw" else red)
        rotor_links.append(f"""
    <link name="rotor_{i}">
      <pose>{rt['x']} {rt['y']} {d['rotor_z']} 0 0 0</pose>
      <inertial><mass>{c['mass']['prop_kg']}</mass>
        <inertia><ixx>{d['prop_izz']/50}</ixx><iyy>{d['prop_izz']}</iyy><izz>{d['prop_izz']}</izz></inertia>
      </inertial>
      {cyl(f"rotor_{i}_disc", "0 0 0 0 0 0", p['prop_diameter_m']/2, 0.004, color)}
      {box(f"rotor_{i}_blade", "0 0 0.003 0 0 0", f"{p['prop_diameter_m']} 0.03 0.004", "0.1 0.1 0.1 1")}
      {box(f"rotor_{i}_col", "0 0 0 0 0 0", f"{p['prop_diameter_m']} 0.03 0.002", collision=True)}
    </link>
    <joint name="rotor_{i}_joint" type="revolute">
      <parent>base_link</parent><child>rotor_{i}</child>
      <axis><xyz>0 0 1</xyz><limit><lower>-1e16</lower><upper>1e16</upper></limit></axis>
    </joint>""")
        plugins.append(f"""
    <plugin filename="gz-sim-multicopter-motor-model-system" name="gz::sim::systems::MulticopterMotorModel">
      <jointName>rotor_{i}_joint</jointName><linkName>rotor_{i}</linkName>
      <turningDirection>{rt['dir']}</turningDirection>
      <timeConstantUp>{p['time_constant_up_s']}</timeConstantUp>
      <timeConstantDown>{p['time_constant_down_s']}</timeConstantDown>
      <maxRotVelocity>{p['max_rot_vel_rad_s']}</maxRotVelocity>
      <motorConstant>{d['kf']:.6e}</motorConstant>
      <momentConstant>{p['moment_constant']}</momentConstant>
      <commandSubTopic>command/motor_speed</commandSubTopic>
      <motorNumber>{i}</motorNumber>
      <rotorDragCoefficient>{p['rotor_drag_coefficient']}</rotorDragCoefficient>
      <rollingMomentCoefficient>1e-06</rollingMomentCoefficient>
      <rotorVelocitySlowdownSim>10</rotorVelocitySlowdownSim>
      <motorType>velocity</motorType>
    </plugin>""")

    nl = "\n      "
    return f"""<?xml version="1.0" encoding="UTF-8"?>
<!-- AUTO-GENERATED by sim/gen_t1000.py from sim/t1000_octo.yaml — 직접 수정하지 마세요 -->
<sdf version="1.9">
  <model name="{name}">
    <pose>0 0 {d['spawn_z']:.3f} 0 0 0</pose>
    <self_collide>false</self_collide>
    <link name="base_link">
      <inertial><mass>{d['base_mass']:.4f}</mass>
        <inertia><ixx>{d['ixx']:.5f}</ixx><ixy>0</ixy><ixz>0</ixz>
                 <iyy>{d['iyy']:.5f}</iyy><iyz>0</iyz><izz>{d['izz']:.5f}</izz></inertia>
      </inertial>
      {nl.join(vis)}
      {nl.join(col)}
      {sensors_sdf()}
    </link>{''.join(rotor_links)}{''.join(plugins)}
  </model>
</sdf>
"""


def make_model_config(d):
    return f"""<?xml version="1.0"?>
<model>
  <name>{d['c']['name']}</name>
  <version>1.0</version>
  <sdf version="1.9">model.sdf</sdf>
  <description>T1000 octocopter (Octo X), generated from t1000_octo.yaml</description>
</model>
"""


# ---------------------------------------------------------------------- airframe
def make_airframe(d):
    c, p, px = d["c"], d["c"]["propulsion"], d["c"]["px4"]
    L = [f"""#!/bin/sh
#
# @name Gazebo T1000 Octo X  (AUTO-GENERATED by sim/gen_t1000.py)
#
# @type Octorotor x
#

. ${{R}}etc/init.d/rc.mc_defaults

PX4_SIMULATOR=${{PX4_SIMULATOR:=gz}}
PX4_GZ_WORLD=${{PX4_GZ_WORLD:=default}}
PX4_SIM_MODEL=${{PX4_SIM_MODEL:={c['name']}}}

param set-default MAV_TYPE 14
param set-default SIM_GZ_EN 1
param set-default CA_AIRFRAME 0
param set-default CA_ROTOR_COUNT 8
"""]
    for rt in d["rotors"]:
        i = rt["i"]
        L.append(f"param set-default CA_ROTOR{i}_PX {rt['px']:.3f}")
        L.append(f"param set-default CA_ROTOR{i}_PY {rt['py']:.3f}")
        L.append(f"param set-default CA_ROTOR{i}_KM {0.05 if rt['dir'] == 'ccw' else -0.05}")
    L.append("")
    for i in range(8):
        L.append(f"param set-default SIM_GZ_EC_FUNC{i+1} {101+i}")
        L.append(f"param set-default SIM_GZ_EC_MIN{i+1} {int(p['min_rot_vel_rad_s'])}")
        L.append(f"param set-default SIM_GZ_EC_MAX{i+1} {int(p['max_rot_vel_rad_s'])}")
    L.append("")
    L.append(f"param set-default MPC_THR_HOVER {px['mpc_thr_hover']}")
    if px.get("sim_disable_gcs_check"):
        L.append("# SITL 전용: QGC 연결 없이 아밍 허용 (실기체에서는 절대 사용 금지)")
        L.append("param set-default NAV_DLL_ACT 0")
    return "\n".join(L) + "\n"


# -------------------------------------------------------------------------- URDF
def make_urdf(d):
    c, p = d["c"], d["c"]["propulsion"]

    def mat(n, rgba):
        return f'<material name="{n}"><color rgba="{rgba}"/></material>'

    def vbox(xyz, rpy, size, m):
        return (f'<visual><origin xyz="{xyz}" rpy="{rpy}"/><geometry><box size="{size}"/></geometry>'
                f'<material name="{m}"/></visual>')

    vis = [vbox("0 0 0", "0 0 0", f"{d['bx']} {d['by']} {d['bz']}", "carbon"),
           vbox(f"{d['bx']/2} 0 {d['bz']/2}", "0 0 0", "0.06 0.04 0.01", "orange")]
    gz, gy = d["skid_z"], d["by"] / 2 + 0.05
    for yy in (gy, -gy):
        vis.append(vbox(f"0 {yy} {gz}", "0 0 0", "0.55 0.03 0.03", "carbon"))
        for fx in (0.15, -0.15):
            vis.append(vbox(f"{fx} {yy} {(gz - d['bz']/2)/2}", "0 0 0",
                            f"0.02 0.02 {abs(gz) - d['bz']/2}", "carbon"))
    links, joints = [], []
    for rt in d["rotors"]:
        yaw = math.atan2(rt["y"], rt["x"])
        vis.append(vbox(f"{rt['x']/2} {rt['y']/2} {d['bz']/2-0.015}", f"0 0 {yaw}",
                        f"{d['r']} 0.025 0.025", "carbon"))
        i, m = rt["i"], ("ccw" if rt["dir"] == "ccw" else "cw")
        links.append(f"""  <link name="rotor_{i}">
    <visual><geometry><cylinder radius="{p['prop_diameter_m']/2}" length="0.004"/></geometry><material name="{m}"/></visual>
  </link>""")
        joints.append(f"""  <joint name="rotor_{i}_joint" type="fixed">
    <parent link="base_link"/><child link="rotor_{i}"/>
    <origin xyz="{rt['x']:.4f} {rt['y']:.4f} {d['rotor_z']}" rpy="0 0 0"/>
  </joint>""")
    return f"""<?xml version="1.0"?>
<!-- AUTO-GENERATED by sim/gen_t1000.py — RViz 시각화용 (파랑=CCW, 빨강=CW, 주황=전방) -->
<robot name="{c['name']}">
  {mat('carbon', '0.15 0.15 0.15 1')}
  {mat('orange', '1 0.5 0 1')}
  {mat('ccw', '0.1 0.3 0.9 0.6')}
  {mat('cw', '0.8 0.1 0.1 0.6')}
  <link name="base_link">
    {chr(10).join('    ' + v for v in vis).strip()}
  </link>
{chr(10).join(links)}
{chr(10).join(joints)}
</robot>
"""


def main():
    spec = sys.argv[1] if len(sys.argv) > 1 else ROOT / "sim" / "t1000_octo.yaml"
    d = load(spec)
    c = d["c"]
    model_dir = ROOT / "sim" / "models" / c["name"]
    model_dir.mkdir(parents=True, exist_ok=True)
    (model_dir / "model.sdf").write_text(make_sdf(d))
    (model_dir / "model.config").write_text(make_model_config(d))
    af = ROOT / "sim" / "airframes" / f"{c['airframe_id']}_gz_{c['name']}"
    af.parent.mkdir(parents=True, exist_ok=True)
    af.write_text(make_airframe(d))
    urdf = ROOT / "ros_ws" / "src" / "t1000_description" / "urdf" / f"{c['name']}.urdf"
    urdf.parent.mkdir(parents=True, exist_ok=True)
    urdf.write_text(make_urdf(d))

    p, m = c["propulsion"], c["mass"]
    hover_thr = (d["hover_w"] - p["min_rot_vel_rad_s"]) / (p["max_rot_vel_rad_s"] - p["min_rot_vel_rad_s"])
    print(f"생성 완료: {model_dir.relative_to(ROOT)}/, {af.relative_to(ROOT)}, {urdf.relative_to(ROOT)}")
    print(f"  질량 {m['total_kg']} kg, 로터 반경 {d['r']:.3f} m, 관성 Ixx/Iyy/Izz = "
          f"{d['ixx']:.3f}/{d['iyy']:.3f}/{d['izz']:.3f} kg·m²")
    print(f"  motorConstant {d['kf']:.3e}  →  모터당 최대추력 {d['kf']*p['max_rot_vel_rad_s']**2:.1f} N, "
          f"호버 {d['hover_w']:.0f} rad/s (스로틀≈{hover_thr:.2f})")


if __name__ == "__main__":
    main()
