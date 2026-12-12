"""
heading_fusion.py
=================
地磁気の方位と GPS の進行方位 (COG: Course Over Ground) を組み合わせて、
機体の方位を求める。

TRC2027/sensor/heading_fusion.py

━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
背景:
    実機ログで、モータに電流が流れている間は地磁気の方位が数十〜100° 跳ねる
    ことが分かっている。また、モータ・電池の磁気で地磁気の方位には一定の
    ずれ (オフセット) も乗る。一方 GPS の COG は磁気の影響を受けないが、
    ・ある程度の速さで動いていないと値がでたらめ
    ・曲がっている最中は「今の向き」ではなく「少し前からの移動方向」になる
    ・1 秒に 1 回しか更新されない
    という弱点がある。

方式:
    1. まっすぐ前進している (前進指令 & ジャイロの旋回速度が小さい状態が
       straight_min_sec 続いている) & GPS 速度が十分 & COG が新しい
       → COG をそのまま機体の方位として使う (source="COG")
       同時に「COG − 地磁気」のずれを学習する (円周上の指数移動平均)
    2. それ以外 (旋回中・低速・停止中)
       → 地磁気 + 学習したずれ を使う (source="MAG+OFS")
       ずれをまだ学習していなければ地磁気のみ (source="MAG")
    学習中に 1 回だけ大きく外れた値 (地磁気の瞬間的な跳ね) は無視し、
    外れた値が続いたら「ずれ自体が変わった」とみなして学習し直す。

★追加 (2026-12-12):
    3. 「直進中か」の判定は、瞬間のジャイロではなく直近 gyro_avg_sec 秒の平均で行う。
       走行中の振動でジャイロは瞬間的に ±10〜50°/s 振れるため、瞬間値で判定すると
       ほぼ常に「曲がっている」扱いになり、COG が使われていなかった (実機ログで 99.9% が MAG)。
    4. gyro_track=True なら、方位はジャイロの積分で追い、上の 1・2 の方位 (COG / 地磁気+ずれ)
       へ少しずつ寄せる (相補フィルタ)。曲がっている間は地磁気がモータの磁気で乱れて
       回転についてこない (実機ログ) ため、寄せる強さを弱くしてジャイロを優先する。
       COG を使えるときは COG にそのまま合わせる。地磁気の 1 回だけの跳ねもほぼ無視される。
━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━━
"""

import math


def wrap180(deg: float) -> float:
    """角度を -180〜+180 に正規化する。"""
    return (deg + 180.0) % 360.0 - 180.0


def wrap360(deg: float) -> float:
    return deg % 360.0


class HeadingEstimator:
    def __init__(self,
                 cog_min_speed_mps=0.30,
                 straight_min_sec=1.5,
                 gyro_max_dps=8.0,
                 cog_max_age_sec=1.5,
                 offset_alpha=0.25,
                 min_offset_samples=3,
                 outlier_deg=45.0,
                 outlier_reset_count=5,
                 gyro_avg_sec=0.0,
                 gyro_track=False,
                 gyro_sign=-1.0,
                 mag_gain_straight=1.0,
                 mag_gain_turn=0.02,
                 max_dt_sec=None,
                 gyro_valid_max_dps=None):
        """
        gyro_avg_sec     : 直進判定に使うジャイロの平均時間 [s] (0 なら瞬間値。従来どおり)
        gyro_track       : True ならジャイロの積分で方位を追う (相補フィルタ)
        gyro_sign        : 方位の変化 [deg/s] = gyro_sign × gyro_z_dps
                           (BNO055 を上向きに付けた場合、左旋回で gyro_z が正 → 方位は減る → -1)
        mag_gain_straight: 直進中、COG 以外の基準 (地磁気+ずれ) へ寄せる強さ [1/s]
        mag_gain_turn    : 曲がっている間の寄せる強さ [1/s] (小さい = ジャイロ優先)
        max_dt_sec       : 前回の呼び出しからこれ以上空いたら、積分をやめて基準の方位に戻す (None: 見ない)
        gyro_valid_max_dps: ジャイロの値の大きさがこれを超えたら異常値 (I2C の読み取り化け) とみなし、
                           前回の値を使う (None: 見ない)
        """
        self.cog_min_speed_mps = cog_min_speed_mps
        self.straight_min_sec = straight_min_sec
        self.gyro_max_dps = gyro_max_dps
        self.cog_max_age_sec = cog_max_age_sec
        self.offset_alpha = offset_alpha
        self.min_offset_samples = min_offset_samples
        self.outlier_deg = outlier_deg
        self.outlier_reset_count = outlier_reset_count

        self.straight_since = None
        self.offset_deg = 0.0          # 学習した「COG − 地磁気」 [deg]
        self.n_samples = 0             # 学習に使ったサンプル数
        self.n_outliers = 0            # 連続した外れ値の数
        self._last_cog_fix = None      # 最後に学習に使った GPS fix の時刻 (同じ fix で二重に学習しない)
        self.source = "MAG"
        self.heading = None

        self.gyro_avg_sec = gyro_avg_sec
        self.gyro_track = gyro_track
        self.gyro_sign = gyro_sign
        self.mag_gain_straight = mag_gain_straight
        self.mag_gain_turn = mag_gain_turn
        self.max_dt_sec = max_dt_sec
        self._gyro_hist = []           # [(時刻, gyro_z)] 直進判定の平均用
        self.gyro_avg_dps = 0.0        # 直近の平均ヨー角速度 (表示用)
        self._last_t = None
        self.gyro_valid_max_dps = gyro_valid_max_dps
        self._last_gyro = 0.0
        self.gyro_rejected = 0         # 異常値として捨てたジャイロの数

    @property
    def offset_ready(self) -> bool:
        return self.n_samples >= self.min_offset_samples

    def _learn(self, err: float):
        """COG − 地磁気 のずれ err を学習する (円周上の EMA + 外れ値の除外)。"""
        if self.n_samples == 0:
            self.offset_deg = wrap180(err)
            self.n_samples = 1
            return
        if self.offset_ready and abs(wrap180(err - self.offset_deg)) > self.outlier_deg:
            self.n_outliers += 1
            if self.n_outliers < self.outlier_reset_count:
                return                       # 地磁気の瞬間的な跳ね → 無視
            # 外れ値が続いた → ずれそのものが変わった。学習し直す
            self.offset_deg = wrap180(err)
            self.n_samples = 1
            self.n_outliers = 0
            return
        self.n_outliers = 0
        a = self.offset_alpha
        s = (1 - a) * math.sin(math.radians(self.offset_deg)) + a * math.sin(math.radians(err))
        c = (1 - a) * math.cos(math.radians(self.offset_deg)) + a * math.cos(math.radians(err))
        self.offset_deg = math.degrees(math.atan2(s, c))
        self.n_samples += 1

    def update(self, now: float, mag_heading: float, *,
               gps_valid: bool, gps_speed_mps: float, gps_course: float,
               gps_fix_time: float, forward: bool, gyro_z_dps: float) -> float:
        """
        1 ループごとに呼ぶ。戻り値: 機体の方位 [deg, 0〜360, 北=0 時計回り]
          mag_heading : 地磁気から求めた方位 [deg]
          forward     : 直前のループで「前進」を指令していたか
          gyro_z_dps  : ヨー方向の角速度 [deg/s] (符号は問わない)
          gps_fix_time: GPS の値が最後に更新された時刻 (now と同じ時計)
        """
        # ★追加 (2026-12-12): ジャイロの異常値 (±2000°/s 前後。I2C の読み取りで最上位ビットが化けた値) を捨てる。
        #   そのまま積分すると 1 回 (0.1 秒) で方位が約 200° 飛ぶ
        if self.gyro_valid_max_dps is not None:
            if not math.isfinite(gyro_z_dps) or abs(gyro_z_dps) > self.gyro_valid_max_dps:
                self.gyro_rejected += 1
                gyro_z_dps = self._last_gyro
            else:
                self._last_gyro = gyro_z_dps

        dt = None if self._last_t is None else now - self._last_t
        self._last_t = now
        gap = dt is not None and (dt < 0 or (self.max_dt_sec is not None and dt > self.max_dt_sec))
        if gap:
            # ループが止まっていた (カメラの読み込みなど) → 古い情報は捨てる
            self._gyro_hist.clear()
            self.straight_since = None

        if self.gyro_avg_sec > 0:
            self._gyro_hist.append((now, gyro_z_dps))
            while self._gyro_hist and now - self._gyro_hist[0][0] > self.gyro_avg_sec:
                self._gyro_hist.pop(0)
            gyro_for_straight = sum(g for _, g in self._gyro_hist) / len(self._gyro_hist)
        else:
            gyro_for_straight = gyro_z_dps
        self.gyro_avg_dps = gyro_for_straight

        straight = forward and abs(gyro_for_straight) <= self.gyro_max_dps
        if straight:
            if self.straight_since is None:
                self.straight_since = now
        else:
            self.straight_since = None

        cog_ok = (straight
                  and now - self.straight_since >= self.straight_min_sec
                  and gps_valid
                  and gps_speed_mps >= self.cog_min_speed_mps
                  and gps_fix_time is not None
                  and 0 <= now - gps_fix_time <= self.cog_max_age_sec)

        if cog_ok:
            if gps_fix_time != self._last_cog_fix:
                self._last_cog_fix = gps_fix_time
                self._learn(wrap180(gps_course - mag_heading))
            self.source = "COG"
            ref = wrap360(gps_course)
        elif self.offset_ready:
            self.source = "MAG+OFS"
            ref = wrap360(mag_heading + self.offset_deg)
        else:
            self.source = "MAG"
            ref = wrap360(mag_heading)

        if not self.gyro_track or self.heading is None or dt is None or gap or cog_ok:
            # 従来どおり / 最初の 1 回 / ループが止まっていた / COG が使える → 基準の方位そのもの
            self.heading = ref
            return self.heading

        # ── 相補フィルタ: ジャイロで回した方位を、基準の方位へ少しだけ寄せる ──
        pred = self.heading + self.gyro_sign * gyro_z_dps * dt
        turning = abs(gyro_for_straight) > self.gyro_max_dps
        gain = self.mag_gain_turn if turning else self.mag_gain_straight
        k = min(1.0, max(0.0, gain * dt))
        self.heading = wrap360(pred + k * wrap180(ref - pred))
        return self.heading

    def summary(self) -> str:
        ofs = f"{self.offset_deg:+.1f}°(n={self.n_samples})" if self.n_samples else "未学習"
        h = f"{self.heading:.1f}°" if self.heading is not None else "---"
        g = "+GYRO" if self.gyro_track else ""
        return f"方位={h} src={self.source}{g} 地磁気補正={ofs} ジャイロ平均={self.gyro_avg_dps:+.1f}°/s"
