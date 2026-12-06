"""
test_motion_smooth.py
=====================
2026-12-06 の 3 つの修正のテスト (実機のモータ・GPIO・カメラには触れない)。

    python3 test/test_motion_smooth.py

  1. ソフトストップ: 止まるときに出力を少しずつ下げる (gpiozero の偽のピンで確認)
  2. カメラの起動を別スレッドで行う (ConeWatcher.start_async、偽のカメラ)
  3. なめらかな操舵 (SmoothSteering): 比例・変化の速さの上限・境目の行き来なし、
     ノイズのある方位で従来の 3 段階より蛇行が少ないこと (簡単な走行シミュレーション)
  4. ロスタイム削減: フェーズ開始の LED 点滅を待たない (Phase2 だけ従来どおり待つ)、
     Phase3 の GPS 平均化を省略
"""
import math
import random
import sys
import threading
import time
import unittest
from pathlib import Path

import numpy as np

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "test"))
import _testenv            # noqa: E402,F401  (本番機の設定でテストする)
import mission_facade      # noqa: E402,F401  (sys.path)
from mission import config as C          # noqa: E402
from mission import hardware as HW       # noqa: E402
from mission.navigation import SmoothSteering   # noqa: E402
import goal_vision as gv                 # noqa: E402


# ===========================================================================
# 1. ソフトストップ
# ===========================================================================
class Recorder:
    """PWMOutputDevice の代わり。書かれた値をすべて記録する。"""
    def __init__(self):
        self._v = 0.0
        self.writes = []
        self.lock = threading.Lock()

    @property
    def value(self):
        return self._v

    @value.setter
    def value(self, v):
        with self.lock:
            self._v = v
            self.writes.append((time.time(), v))

    def close(self):
        pass


class TestSoftStop(unittest.TestCase):
    SAVE = ("STOP_RAMP_SEC", "STOP_RAMP_MIN_MOVE_SEC", "STOP_RAMP_STEP_SEC", "RAMP_UPDATE_INTERVAL_SEC")

    @classmethod
    def setUpClass(cls):
        from gpiozero import Device
        from gpiozero.pins.mock import MockFactory, MockPWMPin
        cls.Device = Device
        cls.old_factory = Device.pin_factory
        Device.pin_factory = MockFactory(pin_class=MockPWMPin)
        cls.old_log = HW.log
        HW.log = lambda *a, **k: None

    @classmethod
    def tearDownClass(cls):
        cls.Device.pin_factory.reset()
        cls.Device.pin_factory = cls.old_factory
        HW.log = cls.old_log

    def setUp(self):
        self.saved = {k: getattr(C, k) for k in self.SAVE}
        C.STOP_RAMP_SEC, C.STOP_RAMP_MIN_MOVE_SEC, C.STOP_RAMP_STEP_SEC = 0.2, 0.3, 0.02
        C.RAMP_UPDATE_INTERVAL_SEC = 0.05
        self.Device.pin_factory.reset()
        self.m = HW.MotorController()
        self.m._pwm_a.close()
        self.m._pwm_b.close()
        self.m._pwm_a, self.m._pwm_b = Recorder(), Recorder()

    def tearDown(self):
        self.m.close()
        for k, v in self.saved.items():
            setattr(C, k, v)

    def writes_after(self, rec, t0):
        return [v for t, v in rec.writes if t >= t0]

    def test_long_move_ramps_down(self):
        self.m.forward()
        time.sleep(0.4)
        before = self.m._pwm_a.value
        self.assertGreater(before, 0.7)
        t0 = time.time()
        self.m.stop()
        took = time.time() - t0
        vals = self.writes_after(self.m._pwm_a, t0)
        self.assertGreaterEqual(took, 0.15, "ゆっくり止める (STOP_RAMP_SEC 待つ)")
        self.assertEqual(vals[-1], 0)
        middle = [v for v in vals if 0 < v < before]
        self.assertGreaterEqual(len(middle), 5, "途中の値を通って下がる")
        self.assertEqual(vals[:len(middle)], sorted(vals[:len(middle)], reverse=True), "下がる一方")

    def test_short_pulse_stops_immediately(self):
        self.m.turn_left_strong()
        time.sleep(0.1)
        t0 = time.time()
        self.m.stop()
        self.assertLess(time.time() - t0, 0.05, "短い動きはすぐ止める (Phase5 の旋回パルスの角度を変えない)")
        self.assertEqual(self.m._pwm_a.value, 0)

    def test_hard_stop(self):
        self.m.forward()
        time.sleep(0.4)
        t0 = time.time()
        self.m.stop(soft=False)
        self.assertLess(time.time() - t0, 0.05)
        self.assertEqual((self.m._pwm_a.value, self.m._pwm_b.value), (0, 0))

    def test_new_command_during_soft_stop_wins(self):
        self.m.forward()
        time.sleep(0.4)
        th = threading.Thread(target=self.m.stop)
        th.start()
        time.sleep(0.06)
        self.m.turn_left_strong()          # 下げている途中で次の動作
        th.join()
        time.sleep(0.12)                    # ソフトスタートの更新を待つ
        self.assertGreater(self.m._pwm_a.value, 0.5, "次の動作が止められていない")
        self.assertIsNotNone(self.m._move_start_time)

    def test_stop_when_already_stopped_is_immediate(self):
        t0 = time.time()
        self.m.stop()
        self.assertLess(time.time() - t0, 0.05)

    def test_drive_sets_both_wheels_immediately(self):
        label = self.m.drive(1.0, 0.5, "TURN_L_ARC")
        self.assertEqual(label, "TURN_L_ARC")
        self.assertAlmostEqual(self.m._pwm_a.value, C.RAMP_START_DUTY, places=2)
        self.assertAlmostEqual(self.m._pwm_b.value, C.RAMP_START_DUTY * 0.5, places=2)
        self.m.drive(0.0, 1.0)
        self.assertEqual(self.m._pwm_a.value, 0.0)


# ===========================================================================
# 2. カメラの起動を別スレッドで
# ===========================================================================
class SlowCam:
    def __init__(self, start_sec=0.5, ok=True):
        self.start_sec, self.ok = start_sec, ok
        self.started = self.closed = 0
        self.last_error = None if ok else "テスト: 起動失敗"

    def start(self):
        time.sleep(self.start_sec)
        self.started += 1
        return self.ok

    def capture_rgb(self, discard=0):
        img = np.zeros((240, 320, 3), dtype=np.uint8)
        img[:] = (60, 120, 45)
        img[80:180, 140:180] = (210, 30, 30)
        return img

    def close(self):
        self.closed += 1


class TestCameraAsyncStart(unittest.TestCase):
    def wait_for(self, cond, sec=10):
        end = time.time() + sec
        while not cond() and time.time() < end:
            time.sleep(0.02)
        return cond()

    def test_returns_immediately_then_runs(self):
        cam = SlowCam(0.5)
        w = gv.ConeWatcher(cam, gv.ColorGoalDetector(), interval=0.05, threaded=True)
        t0 = time.time()
        w.start_async()
        self.assertLess(time.time() - t0, 0.1, "起動を待たずにすぐ戻る (その間も GPS 誘導を続けられる)")
        self.assertTrue(w.starting)
        self.assertIsNone(w.latest())
        self.assertTrue(self.wait_for(lambda: w.state == "running"))
        self.assertTrue(self.wait_for(lambda: w.latest() is not None))
        self.assertTrue(w.latest()[0].detected)
        w.close()
        self.assertEqual(cam.closed, 1)

    def test_failure_is_reported(self):
        w = gv.ConeWatcher(SlowCam(0.1, ok=False), gv.ColorGoalDetector(), threaded=True)
        w.start_async()
        self.assertTrue(self.wait_for(lambda: w.state == "failed"))
        self.assertIn("起動失敗", w.error)
        w.close()

    def test_close_while_starting_waits_for_boot(self):
        cam = SlowCam(0.4)
        w = gv.ConeWatcher(cam, gv.ColorGoalDetector(), threaded=True)
        w.start_async()
        w.close()                       # 起動が終わるのを待ってから閉じる (カメラを取り合わない)
        self.assertEqual((cam.started, cam.closed), (1, 1))
        self.assertNotEqual(w.state, "running")


# ===========================================================================
# 3. なめらかな操舵
# ===========================================================================
class TestSmoothSteering(unittest.TestCase):
    def settle(self, s, diff, sec=3.0):
        out = None
        t = 0.0
        while t < sec:
            out = s.update(diff, t)
            t += C.LOOP_DT
        return out

    def test_small_error_goes_straight(self):
        r, l, label = self.settle(SmoothSteering(), 3.0)
        self.assertEqual((r, l, label), (1.0, 1.0, "FORWARD"))

    def test_proportional_and_direction(self):
        r, l, _ = self.settle(SmoothSteering(), 20.0)           # 目標が左 → 左が内側
        self.assertEqual(r, 1.0)
        self.assertTrue(C.STEER_MIN_INNER < l < 1.0)
        r2, l2, _ = self.settle(SmoothSteering(), 40.0)
        self.assertLess(l2, l, "ずれが大きいほど内側を遅く")
        r3, l3, label = self.settle(SmoothSteering(), -40.0)    # 目標が右 → 右が内側
        self.assertEqual((l3, round(r3, 3)), (1.0, round(l2, 3)))
        self.assertTrue(label.startswith("TURN_R_ARC"))

    def test_slew_limit(self):
        s = SmoothSteering()
        s.update(0.0, 0.0)
        r, l, _ = s.update(60.0, 0.1)          # 急に大きくずれても…
        self.assertGreaterEqual(l, 1.0 - C.STEER_SLEW_PER_SEC * 0.1 - 1e-9, "1 周期で変われる量は上限まで")

    def test_spin_with_hysteresis(self):
        s = SmoothSteering()
        r, l, label = self.settle(s, 120.0)
        self.assertEqual((r, l, label), (1.0, 0.0, "TURN_L_STRONG"))
        r, l, label = self.settle(s, 70.0, 0.5)          # 60° 以上の間は片輪旋回を続ける
        self.assertEqual(label, "TURN_L_STRONG")
        r, l, label = self.settle(s, 40.0)               # 60° 未満で弧に戻る
        self.assertTrue(label.startswith("TURN_L_ARC"))

    def test_near_180_turns_right(self):
        for d in (175.0, -175.0):
            with self.subTest(d=d):
                r, l, label = self.settle(SmoothSteering(), d)
                self.assertEqual(label, "TURN_R_STRONG")

    def test_noise_around_zero_does_not_flip_flop(self):
        s = SmoothSteering()
        rng = random.Random(1)
        labels = set()
        for i in range(300):
            _, _, label = s.update(rng.gauss(0, 4.0), i * C.LOOP_DT)
            labels.add(label.split("(")[0])
        self.assertEqual(labels, {"FORWARD"}, "数度のぶれでは曲がらない")


def run_drive(mode, seed=0, sec=60.0, noise=6.0, bearing_jitter=8.0, delay_steps=3, tau=0.3):
    """
    簡単な走行シミュレーション。目標方位 45°、最初は北 (0°) を向いている。
      - 地磁気のぶれ noise [度] + EMA (本番と同じ 0.25)、測定の遅れ delay_steps × 0.1 秒
      - GPS (1 秒ごと) から計算する目標方位のぶれ bearing_jitter [度] (ゴールに近いほど大きい)
      - 機体の回り方は時定数 tau 秒で遅れて追いつく (慣性)
    戻り値: (落ち着いてからの回る速さの RMS [deg/s], 向きのずれの RMS [度], 左右の振れの回数)
    """
    rng = random.Random(seed)
    heading, target = 0.0, 45.0
    s = SmoothSteering()
    meas, yaw, bearing = 0.0, 0.0, target
    hist = [heading] * delay_steps
    yaw_sq = err_sq = 0.0
    n = swings = last = 0
    t = 0.0
    while t < sec:
        if abs(t - round(t)) < 0.05:
            bearing = target + rng.gauss(0, bearing_jitter)
        hist.append(heading)
        meas = 0.75 * meas + 0.25 * (hist.pop(0) + rng.gauss(0, noise))
        diff = (meas - bearing + 180) % 360 - 180          # calc_direction_diff と同じ (正 = 左へ曲がる)
        if mode == "smooth":
            r, l, _ = s.update(diff, t)
        else:                                               # 従来の apply_diff と同じ 3 段階
            ad = abs(diff)
            if ad < C.ANGLE_DEADBAND:
                r, l = 1.0, 1.0
            elif ad > C.ANGLE_TURN_STRONG:
                r, l = (1.0, 0.0) if diff > 0 else (0.0, 1.0)
            else:
                r, l = (1.0, C.WEAK_RATIO) if diff > 0 else (C.WEAK_RATIO, 1.0)
        yaw += ((l - r) * 70.0 - yaw) * min(1.0, C.LOOP_DT / tau)   # 右タイヤだけ回ると左旋回 = 方位が減る
        heading = (heading + yaw * C.LOOP_DT) % 360
        sign = (yaw > 3) - (yaw < -3)
        if t > 10.0:
            if sign and last and sign != last:
                swings += 1
            yaw_sq += yaw * yaw
            err_sq += ((heading - target + 180) % 360 - 180) ** 2
            n += 1
        if sign:
            last = sign
        t += C.LOOP_DT
    return math.sqrt(yaw_sq / n), math.sqrt(err_sq / n), swings


class TestSmoothVsLegacy(unittest.TestCase):
    def test_less_weaving(self):
        for jitter in (3.0, 8.0):
            with self.subTest(jitter=jitter):
                res = {m: [run_drive(m, seed, bearing_jitter=jitter) for seed in range(6)]
                       for m in ("smooth", "legacy")}
                avg = {m: [sum(r[i] for r in v) / len(v) for i in range(3)] for m, v in res.items()}
                print(f"\n  目標方位のぶれ {jitter:.0f}°: 回る速さの RMS smooth={avg['smooth'][0]:.1f} "
                      f"legacy={avg['legacy'][0]:.1f} deg/s / 向きのずれ smooth={avg['smooth'][1]:.1f} "
                      f"legacy={avg['legacy'][1]:.1f}° / 振れ smooth={avg['smooth'][2]:.1f} legacy={avg['legacy'][2]:.1f} 回")
                self.assertLess(avg["smooth"][0], avg["legacy"][0] * 0.5, "左右に振れる速さが半分以下")
                self.assertLess(avg["smooth"][1], avg["legacy"][1], "目標の向きからのずれも小さい")
                self.assertLess(avg["smooth"][2], avg["legacy"][2], "振れの回数が少ない")


# ===========================================================================
# 4. ロスタイム削減
# ===========================================================================
from mission import logger as LG                  # noqa: E402
from mission import state as ST                   # noqa: E402
from mission import phase3_calibration as P3      # noqa: E402


class FakeLED:
    def __init__(self):
        self.events = []
        self.closed = False

    def on(self):
        if self.closed:
            raise RuntimeError("closed")
        self.events.append("on")

    def off(self):
        if self.closed:
            raise RuntimeError("closed")
        self.events.append("off")


class TestLossTime(unittest.TestCase):
    def setUp(self):
        self.old = (LG.log, ST.phase, P3.log, C.GPS_CALIB_SAMPLE_SEC,
                    ST.g_gps_valid, ST.g_gps_sats, ST.g_gps_lat, ST.g_gps_lng)
        self.logs = []
        LG.log = P3.log = lambda m, level="INFO": self.logs.append(m)

    def tearDown(self):
        LG.stop_blink()
        (LG.log, ST.phase, P3.log, C.GPS_CALIB_SAMPLE_SEC,
         ST.g_gps_valid, ST.g_gps_sats, ST.g_gps_lat, ST.g_gps_lng) = self.old

    def test_blink_does_not_wait(self):
        ST.phase = 4
        led = FakeLED()
        t0 = time.time()
        LG.blink_led(led, duration=0.5, interval=0.05)
        self.assertLess(time.time() - t0, 0.1, "点滅を待たずにすぐフェーズの処理に入る")
        time.sleep(0.7)
        self.assertGreater(led.events.count("off"), 2, "裏で点滅している")
        self.assertEqual(led.events[-1], "on", "終わったら常時点灯")

    def test_phase2_still_waits(self):
        ST.phase = 2
        self.assertIn(2, C.LED_BLINK_WAIT_PHASES)
        t0 = time.time()
        LG.blink_led(FakeLED(), duration=0.3, interval=0.05)
        self.assertGreaterEqual(time.time() - t0, 0.28, "Phase2 は従来どおり点滅が終わるまで待つ")

    def test_next_blink_stops_previous_and_stop_blink(self):
        ST.phase = 3
        a, b = FakeLED(), FakeLED()
        LG.blink_led(a, duration=5.0, interval=0.05)
        time.sleep(0.15)
        LG.blink_led(b, duration=5.0, interval=0.05)
        n = len(a.events)
        time.sleep(0.2)
        self.assertEqual(len(a.events), n, "前のフェーズの点滅は止まっている")
        self.assertEqual(a.events[-1], "on")
        LG.stop_blink()
        self.assertEqual(b.events[-1], "on")

    def test_closed_led_does_not_crash(self):
        ST.phase = 5
        led = FakeLED()
        LG.blink_led(led, duration=1.0, interval=0.05)
        led.closed = True
        time.sleep(0.15)
        LG.stop_blink()          # 例外で落ちない

    def test_gps_average_skipped(self):
        C.GPS_CALIB_SAMPLE_SEC = 0.0
        ST.g_gps_valid, ST.g_gps_sats = True, 8
        ST.g_gps_lat, ST.g_gps_lng = C.TARGET_LAT + 0.0001, C.TARGET_LNG
        t0 = time.time()
        P3.phase3_gps_stabilize(time.time())
        self.assertLess(time.time() - t0, 0.2, "GPS の平均化で待たない")
        self.assertTrue(any("GPS 位置" in m for m in self.logs))


if __name__ == "__main__":
    unittest.main(verbosity=2)
