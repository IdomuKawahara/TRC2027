"""
test_heading_gap_fix.py
=======================
2026-12-12 の修正のテスト (実機のモータ・GPIO・I2C・カメラには触れない)。

    python3 test/test_heading_gap_fix.py

実機ログ (logs/mission_old_20261212_144417.csv, mission_old_20261212_145056.csv) で見つかった問題:
  A. カメラの起動 (cv2 / picamera2 の初回読み込み) で制御ループが 12〜13 秒止まり、
     その直後に必ずスタック (NOPROGRESS) と誤判定してリカバリングに入っていた
  B. 走行中の振動でジャイロの瞬間値が大きく、「直進中」と判定されず GPS COG がほぼ使われなかった
  C. 曲がっている間、地磁気の方位が実際の回転についてこず、右へ曲がりすぎていた
  D. 地磁気に ±2000 µT 前後の異常値がときどき入り、方位が 180° 近く飛んでいた

  1. preload_camera_libs: cv2 / picamera2 を Phase0 で読み込む
  2. StuckDetector: ループが止まっていたら途中経過を捨てる / Phase4 の走行で誤判定しない
  3. 地磁気の異常値を平滑化に入れない
  4. 直進判定をジャイロの平均で行う
  5. ジャイロの積分で方位を追う (相補フィルタ)。曲がっている間に地磁気が固まる世界で比べる
"""
import math
import sys
import types
import unittest
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "test"))
sys.path.insert(0, str(ROOT / "sensor"))
import _testenv            # noqa: E402,F401  (本番機の設定でテストする)
import test_phase4_sim as P4   # noqa: E402  (Phase4 の走行シミュレーションを使い回す)
import heading_fusion as hf    # noqa: E402
import goal_vision as gv       # noqa: E402
from mission import config as C          # noqa: E402
from mission import state as st          # noqa: E402
from mission import stuck as SK          # noqa: E402
from mission import navigation as NAV    # noqa: E402
from mission import camera as CAM        # noqa: E402

M = P4.M


def new_est(**kw):
    args = dict(gyro_avg_sec=1.0, gyro_track=True, gyro_sign=-1.0,
                mag_gain_straight=1.0, mag_gain_turn=0.02, max_dt_sec=1.0,
                gyro_valid_max_dps=500.0)
    args.update(kw)
    return hf.HeadingEstimator(**args)


def upd(est, t, mag, gyro=0.0, cog=0.0, speed=0.5, forward=True, fix_time=None):
    return est.update(t, mag, gps_valid=True, gps_speed_mps=speed, gps_course=cog,
                      gps_fix_time=float(int(t)) if fix_time is None else fix_time,
                      forward=forward, gyro_z_dps=gyro)


def angdiff(a, b):
    return abs((a - b + 180.0) % 360.0 - 180.0)


# ===========================================================================
# 4. 直進判定をジャイロの平均で
# ===========================================================================
class TestGyroAverageForStraight(unittest.TestCase):
    def drive_with_vibration(self, est, seconds=6.0):
        """真の方位 80° にまっすぐ走る。ジャイロは振動で ±30°/s 振れる (平均 0)。地磁気は +30° ずれる。"""
        for i in range(int(seconds / 0.1)):
            t = i * 0.1
            upd(est, t, 110.0, gyro=30.0 if i % 2 else -30.0, cog=80.0)

    def test_vibration_does_not_block_cog(self):
        est = new_est(gyro_track=False)
        self.drive_with_vibration(est)
        self.assertEqual(est.source, "COG")
        self.assertTrue(est.offset_ready)
        self.assertAlmostEqual(est.offset_deg, -30.0, delta=1.0)

    def test_instantaneous_gyro_never_uses_cog(self):
        """以前の動き (平均なし) では COG が使われない = 実機ログの状態。"""
        est = new_est(gyro_avg_sec=0.0, gyro_track=False)
        self.drive_with_vibration(est)
        self.assertEqual(est.source, "MAG")
        self.assertEqual(est.n_samples, 0)

    def test_real_turn_is_still_a_turn(self):
        est = new_est(gyro_track=False)
        for i in range(30):
            upd(est, i * 0.1, 110.0, gyro=40.0, cog=80.0)
        self.assertNotEqual(est.source, "COG")


# ===========================================================================
# 5. ジャイロの積分で方位を追う
# ===========================================================================
class TestGyroTracking(unittest.TestCase):
    def test_follows_gyro_when_mag_is_stuck_during_turn(self):
        est = new_est()
        for i in range(10):                       # 止まっている: 方位 90°
            upd(est, i * 0.1, 90.0, forward=False)
        self.assertAlmostEqual(est.heading, 90.0, delta=0.5)
        # 左へ 45°/s で 2 秒 (= 90° 回る)。地磁気は 90° のまま固まっている (実機ログの症状)
        for i in range(10, 30):
            upd(est, i * 0.1, 90.0, gyro=+45.0, forward=False)
        self.assertLess(angdiff(est.heading, 0.0), 20.0, f"heading={est.heading:.1f}")

    def test_without_tracking_mag_is_used_as_is(self):
        est = new_est(gyro_track=False)
        for i in range(30):
            upd(est, i * 0.1, 90.0, gyro=+45.0 if i >= 10 else 0.0, forward=False)
        self.assertAlmostEqual(est.heading, 90.0, delta=0.5)

    def test_converges_to_mag_when_straight(self):
        est = new_est()
        upd(est, 0.0, 90.0, forward=False)
        for i in range(1, 60):                     # ジャイロは 0、地磁気は 130° (旋回後に追いつく)
            upd(est, i * 0.1, 130.0, forward=False)
        self.assertAlmostEqual(est.heading, 130.0, delta=1.0)

    def test_right_turn_increases_heading(self):
        est = new_est()
        upd(est, 0.0, 10.0, forward=False)
        for i in range(1, 11):
            upd(est, i * 0.1, 10.0, gyro=-60.0, forward=False)   # 右回り: ジャイロ Z が負
        self.assertGreater((est.heading - 10.0) % 360.0, 40.0)

    def test_cog_snaps(self):
        est = new_est()
        for i in range(40):
            upd(est, i * 0.1, 200.0, cog=80.0)
        self.assertEqual(est.source, "COG")
        self.assertAlmostEqual(est.heading, 80.0, delta=0.01)

    def test_gyro_spike_ignored(self):
        """実機ログにある ±2000°/s の異常値 1 回で方位が飛ばない。"""
        est = new_est()
        for i in range(10):
            upd(est, i * 0.1, 90.0, forward=False)
        upd(est, 1.0, 90.0, gyro=2025.5625, forward=False)
        self.assertLess(angdiff(est.heading, 90.0), 1.0)
        self.assertEqual(est.gyro_rejected, 1)

    def test_loop_gap_restarts_from_reference(self):
        est = new_est()
        for i in range(5):
            upd(est, i * 0.1, 90.0, forward=False)
        upd(est, 0.5, 90.0, gyro=+90.0, forward=False)
        # 3 秒止まっていた (カメラの読み込みなど)。積分せず、地磁気から取り直す
        upd(est, 3.5, 250.0, gyro=+90.0, forward=False)
        self.assertAlmostEqual(est.heading, 250.0, delta=0.01)


# ===========================================================================
# 3. 地磁気の異常値
# ===========================================================================
class TestMagSpikeRejected(unittest.TestCase):
    def setUp(self):
        self.saved = (st.g_mag_ema, st.g_mag_rejected)
        st.g_mag_ema = None
        st.g_mag_rejected = 0

    def tearDown(self):
        st.g_mag_ema, st.g_mag_rejected = self.saved

    def test_spike_and_zero_do_not_move_heading(self):
        good = [-24.7, 14.4, -41.0]                # 実機ログの値 (|B| ≒ 50 µT)
        for _ in range(20):
            az = NAV.calc_azimuth_with_front(good)
        ema = list(st.g_mag_ema)
        for bad in ([2000.9, -4.1, -41.8], [0.19, -2041.5, -35.0], [0.0, 0.0, 0.0],
                    [float("nan"), 1.0, 1.0]):
            with self.subTest(bad=bad):
                self.assertAlmostEqual(NAV.calc_azimuth_with_front(bad), az, places=6)
                self.assertEqual(st.g_mag_ema, ema)
        self.assertEqual(st.g_mag_rejected, 4)

    def test_valid_range(self):
        self.assertTrue(NAV.mag_is_valid([30.0, 0.0, -20.0]))
        self.assertFalse(NAV.mag_is_valid([2018.25, -1.25, -31.4]))
        self.assertFalse(NAV.mag_is_valid([0.0, 0.0, 0.0]))


# ===========================================================================
# 2. スタック判定: ループが止まっていたら数え直す
# ===========================================================================
class TestStuckDetectorLoopGap(unittest.TestCase):
    def setUp(self):
        self.d = SK.StuckDetector(baseline_horiz_acc=0.3)
        self.lat, self.lng = C.TARGET_LAT, C.TARGET_LNG

    def upd(self, t):
        # 前進指令・振動あり (加速度は大きい)・位置は動かない
        return self.d.update(t, True, 2.0, True, 0.05, 3.0, 0.0, self.lat, self.lng, driving=True)

    def test_gap_does_not_count_as_no_progress(self):
        for i in range(50):                         # 5 秒
            self.assertFalse(self.upd(i * 0.1)[1])
        r = self.upd(4.9 + 12.0)                    # 12 秒止まっていた → 再開直後
        self.assertFalse(r[1], r)
        self.assertEqual(self.d.gap_resets, 1)
        t = 4.9 + 12.0
        confirmed_at = None
        while t < 40.0:
            t += 0.1
            if self.upd(t)[1]:
                confirmed_at = t
                break
        # 本当に進んでいなければ、再開から STUCK_NOPROGRESS_SEC 後にはちゃんと検知する
        self.assertIsNotNone(confirmed_at)
        self.assertAlmostEqual(confirmed_at - (4.9 + 12.0), C.STUCK_NOPROGRESS_SEC, delta=0.3)
        self.assertEqual(self.d.last_reason, "NOPROGRESS")


class TolerantMotor(P4.SimMotor):
    """回避動作で使うピボット等 (P4.SimMotor に無いもの) は「止まる」扱いにする。"""
    def __getattr__(self, name):
        if name.startswith("_"):
            raise AttributeError(name)
        return lambda *a, **k: self.stop()


class FreezeWorld(P4.World2D):
    """frozen の間は GPS が更新されない (実機では読み込み中は GPS のスレッドも止まっていた)。"""
    frozen = False

    def update_gps(self):
        if not self.frozen:
            super().update_gps()


class TestPhase4CameraFreeze(P4.Phase4SimBase):
    SAVE = P4.Phase4SimBase.SAVE + ("make_goal_detector", "STUCK_LOOP_GAP_RESET_SEC")

    def run_with_freeze(self):
        w = FreezeWorld(-6.0, -9.0, heading=34.0, gps_noise=0.05)   # 約 10.8 m、ほぼ目標向き
        real = M.make_goal_detector

        def slow_detector(*a, **k):
            # cv2 の初回読み込みで 12 秒止まる。その間、機体は直前の指令のまま動き、GPS は止まる
            w.frozen = True
            P4.CLOCK.sleep(12.0)
            w.frozen = False
            return real(*a, **k)

        M.make_goal_detector = slow_detector
        w.objects = []                               # コーンは見えない (GPS だけで 2m へ)
        M.TIMEOUT_SEC = 60
        res, _ = self.run_p4(w, cam=True)
        return res

    def test_no_false_stuck_after_freeze(self):
        res = self.run_with_freeze()
        text = self.log_text()
        self.assertIn("制御ループが 12.0 秒止まっていました", text)
        self.assertNotIn("スタック検知", text, text[-1500:])
        self.assertEqual(res, "NEAR_GOAL")

    def test_old_behaviour_gives_false_stuck(self):
        """数え直しを無効にすると、実機ログと同じく再開直後にスタックと誤判定する (テストが意味を持つことの確認)。"""
        M.STUCK_LOOP_GAP_RESET_SEC = 1e9
        saved = P4.SimMotor
        P4.SimMotor = TolerantMotor
        try:
            self.run_with_freeze()
        finally:
            P4.SimMotor = saved
        with M.log_lock:
            notes = [r[-1] for r in M.log_rows]
        self.assertTrue(any("STUCK!NOPROGRESS" in str(n) for n in notes))


# ===========================================================================
# 5. 走行シミュレーション: 曲がっている間、地磁気が固まる世界
# ===========================================================================
class StuckMagBNO(P4.SimBNO):
    """
    曲がっている間 (ヨーレート 20°/s 以上) は地磁気が回転についてこない (直前の方位のまま)。
    実機ログでは 40〜80°/s の旋回中に地磁気の方位がほとんど変わらなかった。
    """
    FREEZE_DPS = 20.0

    def __init__(self, world):
        super().__init__(world)
        self.held = world.heading

    def getMag(self):
        if abs(self.world.yaw_rate) < self.FREEZE_DPS:
            self.held = self.world.heading
        a = math.radians(self.held + self.world.mag_bias + 90.0 - M.MAG_DECLINATION)
        return [30 * math.cos(a), 30 * math.sin(a), -20.0]


class TestPhase4StuckMag(P4.Phase4SimBase):
    SAVE = P4.Phase4SimBase.SAVE + ("HEADING_GYRO_TRACK",)

    def setUp(self):
        super().setUp()
        self._bno, self._motor = P4.SimBNO, P4.SimMotor
        P4.SimBNO, P4.SimMotor = StuckMagBNO, TolerantMotor

    def tearDown(self):
        P4.SimBNO, P4.SimMotor = self._bno, self._motor
        super().tearDown()

    def run_case(self, track):
        self.tearDown(); self.setUp()
        M.HEADING_GYRO_TRACK = track
        M.TIMEOUT_SEC = 120
        w = P4.World2D(-18.0, -14.0, heading=200.0, mag_bias=0.0)   # 目標と逆向きから
        res, _ = self.run_p4(w, cam=False)
        return res, w.path

    def test_gyro_tracking_gives_shorter_path(self):
        r_old, p_old = self.run_case(False)
        r_new, p_new = self.run_case(True)
        self.assertEqual(r_new, "NEAR_GOAL", self.log_text()[-1500:])
        straight = math.hypot(18.0, 14.0)
        self.assertLess(p_new, straight * 1.5 + 6.0, f"ジャイロあり {p_new:.1f} m")
        # ジャイロなし (以前の動き) は、地磁気が固まったまま回り続けて着かないか、遠回りになる
        self.assertTrue(r_old != "NEAR_GOAL" or p_new < p_old,
                        f"ジャイロあり {p_new:.1f} m / なし {p_old:.1f} m ({r_old})")


# ===========================================================================
# 1. カメラのライブラリを前もって読み込む
# ===========================================================================
class TestPreloadCameraLibs(unittest.TestCase):
    def setUp(self):
        self.saved = (gv.load_cv2, CAM.log, sys.modules.get("picamera2"))
        self.logs = []
        self.calls = 0

        def fake_load():
            self.calls += 1
            return True
        gv.load_cv2 = fake_load
        CAM.log = lambda m, level="INFO": self.logs.append((level, m))

    def tearDown(self):
        gv.load_cv2, CAM.log, pc = self.saved
        if pc is None:
            sys.modules.pop("picamera2", None)
        else:
            sys.modules["picamera2"] = pc

    def test_loads_cv2_and_picamera2(self):
        sys.modules["picamera2"] = types.ModuleType("picamera2")
        CAM.preload_camera_libs()
        self.assertEqual(self.calls, 1)
        text = "\n".join(m for _, m in self.logs)
        self.assertIn("OpenCV の読み込み: OK", text)
        self.assertIn("picamera2 の読み込み: OK", text)

    def test_missing_picamera2_only_warns(self):
        sys.modules["picamera2"] = None          # import すると ImportError になる
        CAM.preload_camera_libs()
        self.assertTrue(any(level == "WARN" and "picamera2" in m for level, m in self.logs))

    def test_phase0_calls_preload(self):
        import inspect
        from mission import phase0_init as P0
        self.assertIn("preload_camera_libs()", inspect.getsource(P0.phase0_init))


if __name__ == "__main__":
    unittest.main(verbosity=2)
