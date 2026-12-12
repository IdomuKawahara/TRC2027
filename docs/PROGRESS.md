# 進捗 (リファクタリング + 改善)

ブランチ: `feature/refactor-stuck-recovery`  開始: 2026-11-10

分割の元ファイル: `main/main6.py` (= main2.py + 方位融合/キャリブ保存/Phase4カメラ。Phase1〜3,5 は main2.py と同一)
バックアップ: `main/main2_before_refactor.py`, `main/main6_before_refactor.py`

## 記録
- [x] ブランチ作成、バックアップ作成 (cmp で一致確認)
- [x] main6.py を main/mission/ に分割 (生成スクリプト: トークン単位で C./st. を付与、global 行を削除)
      config.py / state.py / logger.py / hardware.py / navigation.py / camera.py / phase0_init.py ...
      phase5_camera.py、main/main.py (run_phase4_and_5 + main のみ)
- [x] 全ファイル py_compile OK、import OK
- [x] 等価性の機械検証: 各モジュールのトークン列が main6.py の該当範囲と一致 (C./st. 除去後)、
      state.py は原文一致、config 154 値を AST 比較して一致・漏れなし (SENSOR_NAMES は state.py に配置)
- [ ] 既存シミュレーションテスト (Phase4/Phase5, 42 件) を mission パッケージに対して実行
- [ ] main.py の状態遷移テスト (test/test_mission_flow.py)
- [x] 既存シミュレーションテスト 42 件 (test_phase5_camera 21 + test_main6_improvements 21) を
      テスト本文を変えずに mission パッケージへ向けて実行 (test/test_mission_equivalence.py) → 全部 OK
- [x] main.py の状態遷移テスト test/test_mission_flow.py 12 件 OK
- [x] リファクタリングをコミット (動作変更なし)。ここから先が改善作業

## 改善作業 (リファクタリング後)
- [x] 地磁気偏角プリセット (仙台/能代/種子島, auto, override) を config.py に追加。国土地理院 2020.0 値 + 年変化で外挿
- [x] mission/stuck.py: StuckDetector (A/B 従来 + C: GPS 無進行, D: 片輪空転の窓判定) と
      StuckRecovery (段差型: 後退→ジャイロで回転確認→前進 / 轍型: ツイスト→ロッキング→回転確認 / 最大 3 ラウンド / cancel)
- [x] hardware.py: pivot_left / pivot_right (後退禁止ロック中は拒否)
- [x] navigation.py: calc_distance_between
- [x] phase4_gps.py: 検知/回避を stuck.py に差し替え、回避スレッドの二重起動防止と Phase4 終了時の中断
- [x] phase5_camera.py: 重要な瞬間の画像を別枠で保存 (CAM_SAVE_EVENT_MAX)、初検知/見失いも保存
- [x] test/test_stuck_recovery.py 19 件 OK (偽時計の GIL 問題と罠の配置を修正して通過)
- [ ] 既存テスト (equivalence 42 / flow 12 / goal_vision 51 / heading 9) の再実行
- [ ] REFACTOR_REPORT.md, README, FIELD_CHECKLIST 更新 → コミット → push
- [x] 偏角プリセットの単体テストを test_mission_flow.py に追加、test_phase5_live.py を mission パッケージ (Facade 経由) に切り替え
- [x] README (ファイル一覧) / FIELD_CHECKLIST (偏角・スタック試験) を更新
- [x] 回帰スイート一式: flow 16 / equivalence 42 / stuck 19 / heading 9 / goal_vision 51 → 全部 OK
- [x] REFACTOR_REPORT.md 作成
- [x] コミット → push (feature/refactor-stuck-recovery)

## 整理 (2026-11-11)
- [x] 削除: main2〜6.py・リファクタ前バックアップ・runtest.py / sensor の重複 (GPS2, GPStest, motor_thread, test_avoid, test_fall2) /
      test の試作版 (test_main*.py 16 本, test_GPSrun*.py 8 本, guided_navigation.py, test_fall*, test_finishv*, test_GPS, test_avoid/go/straight,
      空ファイル 2 本, test_mission_equivalence.py)。すべて git の履歴に残っている
- [x] 移動: 実機の道具 → tools/ (phase5_live.py, bno055_calibrate.py, finishv2.py, motor_test.py, led_test.py)、
      SSH/Wi-Fi 試験 → tools/network/、報告書 → docs/
- [x] test_phase5_camera.py → test_phase5_sim.py、test_main6_improvements.py → test_phase4_sim.py
      (main2/main6 ではなく mission パッケージを直接テストするように変更)
- [x] test/run_all.py を追加。整理後に全テスト 137 件 OK
- [x] README (ファイル一覧)・FIELD_CHECKLIST・PHASE5_GUIDE のパスを更新、リポジトリ直下に README.md を追加

## 機体プロファイル (2026-11-17)
- [x] mission/vehicle.py: 機体の選択 (環境変数 → config/active_vehicle → 既定 honban)、vehicle.toml の読み込み、[overrides] の検証と適用
- [x] config.py の末尾で適用。計算で決まる値 (WEAK_RATIO, 偏角) は計算し直す。BNO_CALIB_FILE は機体ごと
- [x] bno_calib.py: 機体名と BNO055 固有 ID を保存し、違えば起動時に使わない
- [x] phase0: 機体名・差分・試験用機体の警告を表示、ログのファイル名に機体名、BMP180_REQUIRED
- [x] tools/vehicle.py (status/show/use/new/check), tools/vehicle_measure.py, bno055_calibrate.py を機体ごとの保存に
- [x] 自動テストは常に本番機の設定 (test/_testenv.py)。test/test_vehicle.py 32 件
- [x] docs/VEHICLES.md、README・FIELD_CHECKLIST 更新

## 機体の切り替えを単純にした (2026-11-17)
- [x] vehicle.toml・config/active_vehicle・tools/vehicle.py をやめ、config.py の 1 ファイルにまとめた
      (一番上の VEHICLE = "honban"/"old" で切り替え、一番下の if VEHICLE == "old": に過去機体だけ違う値)
- [x] 書き間違い (config.py に無い名前・型違い・計算で決まる値の直接変更) は起動時にエラー (mission/vehicle.py)
- [x] キャリブレーション結果は config/bno055_calib_<機体名>.json。機体名と BNO055 固有 ID の照合はそのまま
- [x] vehicle_measure.py は測定後に「今の値 → 目安」を見せ、yes のときだけ config.py に書き込む (読み込み直して確認、だめなら元に戻す)
- [x] test_vehicle.py 28 件 (リポジトリの config.py が honban になっているかも確認する)
- [x] docs/VEHICLE_SETUP_GUIDE.md: 過去機体はプログラムの確認用、本番機で値を調整する進め方の手順書
- [x] tools/motor_test.py: ピン番号の直書き (本番と前後が逆だった) をやめ、config.py のピンと MotorController を使うように。A/D で片輪ずつ確認できる
- [x] 2026-11-29 過去機体で motor_test.py を実行 → 前後は正しく左右の旋回が逆。config.py のモータピンの A の組と B の組を入れ替え (A=右: 18/24/23、B=左: 13/6/5)。本番機も同じ配線の想定

## 走行のなめらかさの改善 (2026-12-06)
- [x] ソフトストップ: MotorController.stop() で STOP_RAMP_SEC (0.4 s) かけて出力を下げてから止める。
      STOP_RAMP_MIN_MOVE_SEC (0.5 s) より短い動き (Phase5 の旋回パルスなど) は従来どおり即停止。
      下げている途中で次の動作が来たらそちらを優先。stop(soft=False) で即停止 (close() はこちら)
- [x] Phase4 のカメラ起動を別スレッドに (ConeWatcher.start_async)。起動中も GPS 誘導を続ける。失敗したら GPS だけで誘導
- [x] なめらかな操舵 (navigation.SmoothSteering, NAV_STEER_MODE = "smooth"): ずれに比例して内側のタイヤを遅くする +
      出力の変化の速さに上限 + 90° 以上だけ片輪旋回 (60° 未満まで続ける)。MotorController.drive(右, 左) を追加
- [x] test/test_motion_smooth.py (16 件)。遅れ・慣性・GPS の目標方位のぶれを入れた簡単なシミュレーションで、
      左右に振れる速さが従来の 1/4〜1/10
- [x] test_phase5_sim の 1 周判定の回数のテストを、丸め誤差で 1 回多く回る場合も許すように修正 (前のコミットでも失敗していた)

## ロスタイム削減 (2026-12-06)
- [x] フェーズ開始の LED 点滅 (10 秒) を待たないように (logger.blink_led を裏で点滅)。Phase1・3・4・5 で各 10 秒、
      Phase5 から Phase4 に戻るたびにも 20 秒の削減。Phase2 だけは LED_BLINK_WAIT_PHASES = (2,) で従来どおり待つ
      (着地して落ち着くまでの待ちを兼ねている可能性があるため。Phase2 は変更しない約束)
- [x] Phase3 の GPS 平均化 (最大 8 秒、実際は約 5 秒) を省略 (GPS_CALIB_SAMPLE_SEC = 0)。平均位置はログに出すだけで誘導に使っていなかった
- [x] main.py の終了処理で裏の点滅を止めてから LED を閉じる

## Phase4 の誘導の不具合の修正 (2026-12-12)
過去機体の走行ログ (logs/mission_old_20261212_144417.csv, _145056.csv) で見つかった問題と修正。
- [x] カメラ起動で制御ループが 12〜13 秒止まっていた (cv2 の初回読み込みが制御ループ内、picamera2 の読み込みも
      他のスレッドを止める)。その間モータは直前の指令のまま・GPS も更新されない
      → camera.preload_camera_libs() で cv2 / picamera2 を Phase0 で読み込む
- [x] その直後に毎回スタック (NOPROGRESS) と誤判定してリカバリングに入っていた
      → StuckDetector はループが STUCK_LOOP_GAP_RESET_SEC (1 s) 以上止まっていたら途中経過を捨てて数え直す。
        Phase4 はループが止まっていたら WARN を出す
- [x] 地磁気に 1 軸だけ ±2000 µT 前後の異常値 (I2C の読み取り化けとみられる) が入り、方位が 180° 近く飛んでいた
      → 大きさが MAG_VALID_MIN_UT〜MAG_VALID_MAX_UT (5〜150 µT) の外のサンプルは平滑化に入れない
- [x] 振動でジャイロの瞬間値が大きく (直進中の中央値 12°/s)、「直進中」と判定されず GPS COG がほぼ使われなかった (99.9% が地磁気のみ)
      → 直進判定はジャイロの HEADING_GYRO_AVG_SEC (1 s) 平均で行う。過去機体は HEADING_GYRO_MAX_DPS = 12
- [x] 曲がっている間、地磁気の方位が回転についてこず (右旋回でジャイロは約 120° 回っているのに地磁気は数度)、右へ曲がりすぎていた
      → HeadingEstimator(gyro_track=True): ジャイロの積分で方位を追い、COG / 地磁気+ずれ へ寄せる (相補フィルタ)。
        寄せる強さは直進中 1.0/s、旋回中 0.02/s。COG が使えるときは COG に合わせる
- [x] test/test_heading_gap_fix.py (18 件)。シミュレータのジャイロの向きを実機に合わせた (左回りで正)
- [ ] 未対応 (ハード側): I2C の速度を下げる (/boot/firmware/config.txt に dtparam=i2c_arm_baudrate=50000 など)
