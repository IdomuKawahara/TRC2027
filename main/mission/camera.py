"""
camera.py
=========
カメラ・色検知器・超音波ゴール確認設定を config から組み立てる (make_*)。
(main6.py から機械的に分割。動作は変更していない)
元の位置: main6.py 2403〜2427 行
"""

import time

import goal_vision as gv

from . import config as C
from .logger import log

def make_goal_detector(backend: str = None) -> "gv.ColorGoalDetector":
    """設定値セクションの CAM_* から色検知器を作る。"""
    return gv.ColorGoalDetector(
        hue_ranges=C.CAM_HUE_RANGES, s_min=C.CAM_S_MIN, v_min=C.CAM_V_MIN,
        red_margin=C.CAM_RED_MARGIN, red_max_gb_ratio=C.CAM_RED_MAX_GB_RATIO,
        work_width=C.CAM_SIZE[0],
        min_area_ratio=C.CAM_MIN_AREA_RATIO, near_area_ratio=C.CAM_NEAR_AREA_RATIO,
        contact_area_ratio=C.CAM_CONTACT_AREA_RATIO,
        backend=backend or C.CAM_BACKEND, shape_min_score=C.CAM_SHAPE_MIN_SCORE)


def make_goal_check_config() -> "gv.GoalCheckConfig":
    """設定値セクションの GOAL_* から超音波ゴール確認の閾値をまとめる。"""
    return gv.GoalCheckConfig(
        goal_dist_m=C.GOAL_SONAR_DIST_M, min_valid=C.GOAL_SONAR_MIN_VALID,
        max_spread_m=C.GOAL_SONAR_MAX_SPREAD_M,
        backoff_confirm_dist_m=C.GOAL_BACKOFF_CONFIRM_DIST_M,
        push_tolerance_m=C.GOAL_PUSH_TOLERANCE_M)


def make_camera() -> "gv.PiCameraCapture":
    return gv.PiCameraCapture(size=C.CAM_SIZE, full_fov=C.CAM_FULL_FOV,
                              rotate180=C.CAM_ROTATE_180, swap_rb=C.CAM_SWAP_RB,
                              warmup_sec=C.CAM_WARMUP_SEC, log=log)


def preload_camera_libs() -> None:
    """
    ★追加 (2026-12-12): OpenCV (cv2) と picamera2 を前もって読み込んでおく (Phase0 で呼ぶ)。

    以前は Phase4 でゴールまで CAM_P4_ACTIVATE_RADIUS_M に入ったときに初めて読み込んでいた。
    Pi Zero 2 W ではこの読み込みに 10 秒以上かかり、その間は Python の他のスレッドも
    ほとんど動けない (読み込みは別スレッドにしても同じ)。そのため走行中に
      * 制御ループが 12〜13 秒止まり、モータが直前の指令のまま走り続ける (GPS 誘導が止まる)
      * GPS の読み取りスレッドも止まり、再開直後にスタック (NOPROGRESS) と誤判定する
    ということが起きていた。止まっている間に読み込んでおけば、走行中は何も読み込まない。
    """
    t0 = time.time()
    if C.CAM_BACKEND in ("auto", "cv2"):
        ok = gv.load_cv2()
        log(f"[Camera] OpenCV の読み込み: {'OK' if ok else '使えません (numpy 版の検知器を使います)'} "
            f"({time.time() - t0:.1f} s)")
    t1 = time.time()
    try:
        import picamera2  # noqa: F401
        log(f"[Camera] picamera2 の読み込み: OK ({time.time() - t1:.1f} s)")
    except Exception as e:
        log(f"[Camera] picamera2 を読み込めません ({e})。カメラは使えない見込みです", "WARN")
