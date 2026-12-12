"""
navigation.py
=============
航法計算: Haversine 距離・目標方位・地磁気からの方位・方位差。
(main6.py から機械的に分割。動作は変更していない)
元の位置: main6.py 1032〜1095 行, 1192〜1214 行
"""

import math

from . import config as C
from . import state as st

# ===========================================================================
# 航法計算 (★変更: Haversine距離 + 大圆初期方位角の標準公式に変更)
# ===========================================================================
# ★変更: 従来は「経度差×cos(lat)×地球半径」「緯度差×地球半径」による
#        平面近似 (等長円筒図法, 十数m規模ではこれでも大きな誤差は出ないが
#        厳密ではない) で距離・方位を求めていた。実運用ログを分析した結果、
#        この近似式自体の数値は手計算とも一致しており大きなバグは無かったが、
#        「精度をさらに上げてほしい」との要望と、GPS誘導の信頼性を少しでも
#        高める目的で、球面三角法に基づく標準的な Haversine 距離公式・
#        大圆(great-circle)初期方位角公式に置き換えた。緯度によって
#        経度1度あたりの実距離が変わる影響も正確に扱えるため、より高緯度や
#        長距離でも精度が保たれる。

def calc_distance(lat, lng) -> float:
    """
    Haversine の公式による現在地から目標地点までの球面距離 [m]。
    平面近似より厳密に地球の曲率を考慮するため、緯度・経度差が
    大きい場合でも誤差が蓄積しにくい。
    """
    lat1 = math.radians(lat)
    lat2 = math.radians(C.TARGET_LAT)
    dlat = math.radians(C.TARGET_LAT - lat)
    dlng = math.radians(C.TARGET_LNG - lng)
    a = (math.sin(dlat / 2.0) ** 2
         + math.cos(lat1) * math.cos(lat2) * math.sin(dlng / 2.0) ** 2)
    c = 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))
    return C.EARTH_RADIUS * c

def calc_distance_between(lat1, lng1, lat2, lng2) -> float:
    """★追加: 2 点間の Haversine 距離 [m] (スタック検知の「進んでいるか」判定用)。"""
    p1 = math.radians(lat1)
    p2 = math.radians(lat2)
    dlat = math.radians(lat2 - lat1)
    dlng = math.radians(lng2 - lng1)
    a = (math.sin(dlat / 2.0) ** 2
         + math.cos(p1) * math.cos(p2) * math.sin(dlng / 2.0) ** 2)
    return C.EARTH_RADIUS * 2.0 * math.atan2(math.sqrt(a), math.sqrt(1.0 - a))


def calc_target_bearing(lat, lng) -> float:
    """
    大圆 (great-circle) 初期方位角の公式による、現在地から目標地点への
    真方位 [度, 0〜360, 北を0として時計回り]。
    """
    lat1 = math.radians(lat)
    lat2 = math.radians(C.TARGET_LAT)
    dlng = math.radians(C.TARGET_LNG - lng)
    x = math.sin(dlng) * math.cos(lat2)
    y = (math.cos(lat1) * math.sin(lat2)
         - math.sin(lat1) * math.cos(lat2) * math.cos(dlng))
    theta = math.atan2(x, y)
    return (math.degrees(theta) + 360.0) % 360.0

def calc_azimuth(mag: list) -> float:
    """
    生の地磁気ベクトルから磁北基準の方位角 [度, 北=0, 東=90, 南=180, 西=270,
    時計回り] を計算する。

    ★変更: 反転系のフラグ (AZIMUTH_MIRROR_FIX) を廃止し、test_GPSrun.py と
    全く同じ「素の」計算式に統一した。フラグを増やして条件分岐で
    細かく補正しようとすると、フラグ同士の組み合わせが増えて逆に
    機体の動きが把握しづらくなる (今回発生した混乱の原因)。取り付け
    向きの補正は BNO_ORIENTATION (Axis Remap, Phase0で1回設定) だけに
    一本化し、方位計算式自体は常に固定・単純に保つ。
    """
    azimuth = 90.0 - math.degrees(math.atan2(mag[1], mag[0]))
    azimuth *= -1
    azimuth += C.MAG_DECLINATION
    return azimuth % 360.0

def calc_direction_diff(azimuth: float, bearing: float) -> float:
    diff = (azimuth - bearing) % 360.0
    if diff > 180.0:
        diff -= 360.0
    return diff


def mag_is_valid(mag) -> bool:
    """★追加 (2026-12-12): 地磁気ベクトルの大きさが地球の磁場としてありえる範囲か。"""
    try:
        n = math.sqrt(float(mag[0]) ** 2 + float(mag[1]) ** 2 + float(mag[2]) ** 2)
    except (TypeError, ValueError, IndexError):
        return False
    return math.isfinite(n) and C.MAG_VALID_MIN_UT <= n <= C.MAG_VALID_MAX_UT


def calc_azimuth_with_front(mag: list) -> float:
    """
    ★変更: 前方オフセット (g_front_offset_deg) の加算は、BNO055 側の
    Axis Remap (set_bno_orientation, Phase0 で1回設定) に一本化した
    ため廃止した。この関数は calc_azimuth() へ渡す前に地磁気ベクトルへ
    EMA (指数移動平均) フィルタを適用する処理のみを担う。

    実機ログ解析により、モータへ高デューティで通電している間、地磁気
    センサの読み取り値が100ms間隔で数十〜100度以上もジャンプするほどの
    ノイズ (モータ電流による磁気干渉と推定) が発生し、これが原因で
    機体方位が暴れて GPS 誘導が発散 (目標から遠ざかる) することが
    確認された。そのため、まず地磁気ベクトルへ EMA フィルタ (g_mag_ema,
    MAG_EMA_ALPHA) を適用してノイズを平滑化した上で calc_azimuth() へ渡す。
    """
    # ★追加 (2026-12-12): 異常値 (I2C の読み取り化け・読み取りエラーの 0) は平滑化に入れない
    if not mag_is_valid(mag):
        st.g_mag_rejected += 1
        if st.g_mag_ema is not None:
            return calc_azimuth(st.g_mag_ema)   # 前の値を保つ
        return calc_azimuth(mag)                 # まだ 1 つも正しい値が無い (計算できる値を返すだけ)
    if st.g_mag_ema is None:
        st.g_mag_ema = [float(mag[0]), float(mag[1]), float(mag[2])]
    else:
        st.g_mag_ema[0] = C.MAG_EMA_ALPHA * mag[0] + (1.0 - C.MAG_EMA_ALPHA) * st.g_mag_ema[0]
        st.g_mag_ema[1] = C.MAG_EMA_ALPHA * mag[1] + (1.0 - C.MAG_EMA_ALPHA) * st.g_mag_ema[1]
        st.g_mag_ema[2] = C.MAG_EMA_ALPHA * mag[2] + (1.0 - C.MAG_EMA_ALPHA) * st.g_mag_ema[2]

    return calc_azimuth(st.g_mag_ema)


# ===========================================================================
# ★追加 (2026-12-06): なめらかな操舵 (GPS 誘導のグネグネ走行の対策)
# ===========================================================================
class SmoothSteering:
    """
    方位のずれ diff [度] (正 = 目標が左、負 = 目標が右。apply_diff と同じ向き) から、
    左右のタイヤの出力倍率を決める。

    従来の apply_diff は「前進 / 弱旋回 / 強旋回」の 3 段階を 0.1 秒ごとに切り替えていたため、
    方位が数度ぶれるだけで段階が行き来して蛇行していた。ここでは
      1. ずれに比例して内側のタイヤを少しずつ遅くする (弧を描いて曲がる)
           ずれ STEER_STRAIGHT_DEG 以内 → 両輪同じ (まっすぐ)
           ずれ STEER_FULL_DEG       → 内側 = STEER_MIN_INNER
      2. 出力の変化の速さに上限 (STEER_SLEW_PER_SEC) を付け、急に切り替わらないようにする
         (左右の切り替えも、まっすぐを通ってなめらかに移る)
      3. ずれが STEER_SPIN_ENTER_DEG 以上のときだけ片輪を止めて大きく向きを変え、
         STEER_SPIN_EXIT_DEG 未満になるまで続ける (境目で行き来しない)。
         ほぼ真逆 (ANGLE_180_PREFER_RIGHT_DEG 以上) では右回りに固定する (従来と同じ)。

    内部の状態 curve: -1.0 (右へ最大) 〜 0 (まっすぐ) 〜 +1.0 (左へ最大)。
    内側のタイヤの倍率 = 1 - |curve|。
    """
    FORWARD_LABEL_MAX = 0.10   # |curve| がこれ以下なら "FORWARD" と表示 (ほぼまっすぐ。スタック判定・方位の融合用)

    def __init__(self):
        self.reset()

    def reset(self):
        self.curve = 0.0
        self.spinning = False
        self.spin_sign = 0
        self.last_t = None

    def target_curve(self, diff: float) -> float:
        ad = abs(diff)
        if self.spinning:
            if ad < C.STEER_SPIN_EXIT_DEG:
                self.spinning = False
        elif ad >= C.STEER_SPIN_ENTER_DEG:
            self.spinning = True
            self.spin_sign = -1 if ad >= C.ANGLE_180_PREFER_RIGHT_DEG else (1 if diff > 0 else -1)
        if self.spinning:
            return float(self.spin_sign)
        if ad <= C.STEER_STRAIGHT_DEG:
            return 0.0
        span = max(1e-6, C.STEER_FULL_DEG - C.STEER_STRAIGHT_DEG)
        k = min(1.0, (ad - C.STEER_STRAIGHT_DEG) / span) * (1.0 - C.STEER_MIN_INNER)
        return k if diff > 0 else -k

    def update(self, diff: float, now: float):
        """戻り値: (右タイヤの倍率, 左タイヤの倍率, 表示用の名前)"""
        dt = C.LOOP_DT if self.last_t is None else min(0.5, max(0.0, now - self.last_t))
        self.last_t = now
        target = self.target_curve(diff)
        step = C.STEER_SLEW_PER_SEC * dt
        self.curve += max(-step, min(step, target - self.curve))
        c = self.curve
        inner = max(0.0, 1.0 - abs(c))
        if c > 0:      # 左へ: 左が内側
            right, left = 1.0, inner
        else:          # 右へ: 右が内側
            right, left = inner, 1.0
        if abs(c) <= self.FORWARD_LABEL_MAX:
            label = "FORWARD"
        elif self.spinning and abs(c) >= 0.99:
            label = "TURN_L_STRONG" if c > 0 else "TURN_R_STRONG"
        else:
            label = ("TURN_L_ARC" if c > 0 else "TURN_R_ARC") + f"({inner:.2f})"
        return right, left, label
