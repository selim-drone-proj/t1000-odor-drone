"""배터리 건강 상태(SOH) 및 잔존 수명(RUL) 추정 — ROS 비의존 순수 파이썬 (단위 테스트 가능).

비행 1회마다
  - 실제 용량: 이륙 전/착륙 후 '휴지 전압' → OCV-SOC 표로 SOC 변화량, 그 사이 적산 소모량(mAh)
               capacity = 소모 mAh / ΔSOC   (ΔSOC ≥ min_soc_drop 일 때만 유효)
  - 내부저항: 비행 중 (전류, 전압) 샘플의 선형회귀 기울기  R = -dV/dI  [mΩ, 팩 전체]
  - 등가 완전 사이클(EFC) = 누적 소모 mAh / 공칭 용량
누적 이력으로
  - SOH = 최근 용량 추정치 중앙값 / 공칭 용량 × 100
  - RUL = SOH-EFC 선형 추세가 교체 기준(기본 80%)에 닿을 때까지 남은 사이클
          (유효 데이터 3회 미만이면 제조사 정격 사이클 기준으로 대체하고 그렇게 표시)
  - 내부저항이 초기값 대비 +60% 이상이면 교체 권장
"""
import json
import os
import statistics
import time

# LiPo 셀 휴지 전압(OCV) → SOC %  (일반적인 LiPo 곡선)
OCV = [(3.27, 0), (3.61, 5), (3.69, 10), (3.71, 15), (3.73, 20), (3.75, 25), (3.77, 30), (3.79, 35),
       (3.80, 40), (3.82, 45), (3.84, 50), (3.85, 55), (3.87, 60), (3.91, 65), (3.95, 70), (3.98, 75),
       (4.02, 80), (4.08, 85), (4.11, 90), (4.15, 95), (4.20, 100)]


def soc_from_ocv(cell_v):
    if cell_v <= OCV[0][0]:
        return 0.0
    for (v0, s0), (v1, s1) in zip(OCV, OCV[1:]):
        if cell_v <= v1:
            return s0 + (s1 - s0) * (cell_v - v0) / (v1 - v0)
    return 100.0


def linfit(xs, ys):
    n = len(xs)
    mx, my = sum(xs) / n, sum(ys) / n
    sxx = sum((x - mx) ** 2 for x in xs)
    if sxx <= 1e-12:
        return None
    b = sum((x - mx) * (y - my) for x, y in zip(xs, ys)) / sxx
    return my - b * mx, b


class BatteryHealth:
    def __init__(self, path, battery_id, nominal_mah, cells, rated_cycles=300, eol_soh=80.0, min_soc_drop=15.0):
        self.path, self.cells = path, cells
        self.eol, self.min_drop = eol_soh, min_soc_drop
        self.db = {"battery_id": battery_id, "nominal_mah": nominal_mah, "cells": cells,
                   "rated_cycles": rated_cycles, "flights": []}
        if os.path.exists(path):
            with open(path) as f:
                self.db.update(json.load(f))
        self.db["nominal_mah"], self.db["rated_cycles"] = nominal_mah, rated_cycles
        self.reset_flight()

    def reset_flight(self):
        self.fl = None

    # ------------------------------------------------------------ 비행 중 수집
    def start_flight(self, rest_pack_v, consumed_mah):
        self.fl = {"t0": time.time(), "rest_v0": rest_pack_v, "mah0": consumed_mah, "vi": [], "min_cell": 9.9,
                   "max_i": 0.0}

    def sample(self, pack_v, current_a):
        if not self.fl:
            return
        if current_a > 1.0 and pack_v > 1.0:
            if len(self.fl["vi"]) < 20000:
                self.fl["vi"].append((current_a, pack_v))
        self.fl["min_cell"] = min(self.fl["min_cell"], pack_v / self.cells)
        self.fl["max_i"] = max(self.fl["max_i"], current_a)

    def end_flight(self, rest_pack_v, consumed_mah):
        """착륙 후 휴지 전압(전류 낮을 때)으로 호출. 기록을 저장하고 결과 dict 반환."""
        fl, self.fl = self.fl, None
        if not fl:
            return None
        used = consumed_mah - fl["mah0"]
        if used < 50:                       # 시동만 걸었다 끈 경우 등
            return None
        soc0 = soc_from_ocv(fl["rest_v0"] / self.cells) if fl["rest_v0"] else None
        soc1 = soc_from_ocv(rest_pack_v / self.cells) if rest_pack_v else None
        cap = None
        if soc0 is not None and soc1 is not None and soc0 - soc1 >= self.min_drop:
            cap = used / ((soc0 - soc1) / 100.0)
        r_mohm = None
        vi = fl["vi"]
        if len(vi) >= 30:
            cur = [c for c, _ in vi]
            if max(cur) - min(cur) > 3.0:
                fit = linfit(cur, [v for _, v in vi])
                if fit and fit[1] < 0:
                    r_mohm = -fit[1] * 1000.0
        rec = {"date": time.strftime("%Y-%m-%d %H:%M"), "duration_min": round((time.time() - fl["t0"]) / 60, 1),
               "used_mah": round(used), "rest_v_start": round(fl["rest_v0"], 2) if fl["rest_v0"] else None,
               "rest_v_end": round(rest_pack_v, 2) if rest_pack_v else None,
               "soc_start": round(soc0, 1) if soc0 is not None else None,
               "soc_end": round(soc1, 1) if soc1 is not None else None,
               "capacity_est_mah": round(cap) if cap else None,
               "r_int_mohm": round(r_mohm, 1) if r_mohm else None,
               "min_cell_v": round(fl["min_cell"], 3), "max_current_a": round(fl["max_i"], 1)}
        self.db["flights"].append(rec)
        self.save()
        return rec

    def save(self):
        os.makedirs(os.path.dirname(self.path), exist_ok=True)
        tmp = self.path + ".tmp"
        with open(tmp, "w") as f:
            json.dump(self.db, f, indent=2, ensure_ascii=False)
        os.replace(tmp, self.path)

    # ------------------------------------------------------------ 평가
    def report(self, consumed_now_mah=0.0):
        nom = self.db["nominal_mah"]
        fl = self.db["flights"]
        efc_list, acc = [], 0.0
        for f in fl:
            acc += f["used_mah"] / nom
            efc_list.append(acc)
        efc_now = acc + consumed_now_mah / nom
        caps = [(e, f["capacity_est_mah"]) for e, f in zip(efc_list, fl) if f.get("capacity_est_mah")]
        rs = [f["r_int_mohm"] for f in fl if f.get("r_int_mohm")]
        out = {"battery_id": self.db["battery_id"], "flights": len(fl), "equiv_cycles": round(efc_now, 2),
               "rated_cycles": self.db["rated_cycles"], "eol_soh_pct": self.eol,
               "capacity_samples": len(caps)}
        soh = None
        if caps:
            recent = [c for _, c in caps[-3:]]
            soh = min(110.0, statistics.median(recent) / nom * 100)
            out["soh_pct"] = round(soh, 1)
            out["capacity_now_mah"] = round(statistics.median(recent))
        rul, method = None, None
        if len(caps) >= 3:
            fit = linfit([e for e, _ in caps], [c / nom * 100 for _, c in caps])
            if fit and fit[1] < -1e-3:
                a, b = fit
                rul = max(0.0, (self.eol - a) / b - efc_now)
                method = f"SOH 추세 ({len(caps)}회 측정, 사이클당 {b:.3f}%p)"
        if rul is None:
            base = self.db["rated_cycles"]
            if soh is not None and soh < 100:
                rul = max(0.0, base * (soh - self.eol) / (100 - self.eol) - 0)
                method = "현재 SOH × 정격 사이클 (추세 데이터 부족)"
            else:
                rul = max(0.0, base - efc_now)
                method = "제조사 정격 사이클 기준 (용량 측정 데이터 부족)"
        out["rul_cycles"] = round(rul)
        out["rul_method"] = method
        if fl:
            per = statistics.mean(f["used_mah"] for f in fl[-5:]) / nom
            if per > 0:
                out["rul_flights"] = round(rul / per)
        if rs:
            base_r = statistics.median(rs[:3])
            now_r = statistics.median(rs[-3:])
            out["r_int_mohm"] = round(now_r, 1)
            out["r_growth_pct"] = round((now_r / base_r - 1) * 100, 1) if base_r > 0 else None
        warn = []
        if soh is not None and soh < self.eol:
            warn.append(f"SOH {soh:.0f}% < {self.eol:.0f}% → 교체 권장")
        if out.get("r_growth_pct") is not None and out["r_growth_pct"] >= 60:
            warn.append(f"내부저항 초기 대비 +{out['r_growth_pct']:.0f}% → 교체 권장")
        if rul is not None and rul < 20:
            warn.append(f"잔존 수명 약 {rul:.0f} 사이클")
        out["warnings"] = warn
        out["status"] = "REPLACE" if any("교체" in w for w in warn) else ("WATCH" if warn else
                                                                            ("OK" if caps else "LEARNING"))
        return out
