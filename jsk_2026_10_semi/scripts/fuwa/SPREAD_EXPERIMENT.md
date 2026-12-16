# テーブルクロス展開実験（歩行あり）手順

`motion/g1_spread_sequence.py` 1本で、次の一連の動作を区間ごとに確認しながら進める。

PREPARE → LIFT → 歩行 APPROACH → LOWER → 歩行 DRAW → SPREAD_1〜SPREAD → 布の取り外し確認 → 安全姿勢へ復帰

- 軌道と設定は、模擬環境で成功した `results/g1_walk_spread` のもの（`config/spread_walk.yaml`、`config/spread_measured.yaml`）をそのまま使う。
- 腕の各区間は、計画 → FK・全身衝突・布幅の検査 → RVizに表示 → 確認文字列の入力 → MoveIt標準のExecuteTrajectory → 終端確認、の順に進む。どこかで失敗したら、後続の区間はすべて中止する。
- 歩行はスクリプトが GEAR Sonic の `/cmd_vel` に指令する（`--walk-mode script`、既定）。参考リポジトリ（Nyomonyomo6543/jsk_demos の `scripts/wada/refactoring/module/base_control.py`）と同じく、一定速度×時間の開ループで、距離は測っていない。速度は `config/spread_walk.yaml` の `base_walk`（0.10 m/s、上限 0.20 m/s）。停止後に机までの実測距離を入力し、その距離でPlanning Sceneを更新し、読み戻して照合してから、次の区間を計画する。許容範囲外なら、差の分の補正歩行を確認文字列つきで提案する。従来どおり人がteleopで歩かせる場合は `--walk-mode operator`。
- 展開後は `motion/g1_safe_pose.py` と同じ処理で安全姿勢（`config/safe_pose.yaml`、参考リポジトリの `alltarget[0]` をそのまま移したもの）へ直接戻る（`--return-mode safe`、既定）。両手を閉じてから、17関節を2点軌道で `gear_sonic_controller` に送る。MoveIt の計画は使わず、関節空間の直線経路をPlanning Sceneで衝突検査してから送る。安全姿勢は手を体の前・低めに置くため、机が近いと直線経路が机に当たる（模擬環境で、開始姿勢からでも机手前端が 0.39 m 以内なら衝突、0.55 m 以上なら衝突なし）。そこで往路を逆にたどる：腕を SPREAD→LOWER へ戻す（RETURN_1〜4）→ DRAW 分を後退（`BACK_DRAW`、0.39 m まで）→ LIFT へ戻す（RETURN_5）→ APPROACH 分を後退（`BACK_APPROACH`、0.96 m まで）→ …。各段の前に安全姿勢への直線経路を検査し、衝突しなくなった時点で安全姿勢へ移る。後退も前進と同じく、確認文字列 → スクリプト歩行 → 実測距離の入力（許容 ±0.05 m）。
- `--execute` を付けない限り PLAN ONLY。

## 1. 研究室PCの準備

```bash
ssh leus@desktop-73b2
cd ~/fuwa/jsk_demos/jsk_2026_10_semi/scripts/fuwa
git pull                                   # このリポジトリの更新を取り込む
source tools/setup_environment.bash hardware ~/ros/colcon_ws/install/setup.bash   # ROS_DOMAIN_ID=164
```

以降、スクリプトはすべてこのディレクトリから実行する（設定ファイルを相対パスで参照するため）。

## 2. 別端末で起動しておくもの（既存の手順どおり）

1. GEAR Sonic を有効にした実機ブリングアップと、MoveIt（`use_gear_sonic:=true`）。これで MoveIt の実行先が `gear_sonic_controller` になる。
2. MoveIt の RViz。表示するもの：Planning Scene、`/display_planned_path`、`/measured_spread_table_marker`。
3. GEAR Sonic の制御を有効にする（スクリプトからは呼ばない）。`/cmd_vel` の購読者がいないと歩行区間で止まる。
   ```bash
   ros2 service call /gear_sonic_interface/enable_control std_srvs/srv/SetBool "{data: true}"
   ```
   `--walk-mode operator` のときだけ、別端末で `ros2 run teleop_twist_keyboard teleop_twist_keyboard` を使う。

## 3. 計測するもの

- `--near-m`：pelvis から机手前端の中点までの前方距離 [m]。開始時の公称値は 0.96。
- 必要なら机の横ずれ `--y-m` と向き `--yaw-rad`（歩行後の入力では `near y yaw` のように空白区切りで続けて書ける）。
- 机の寸法と pelvis 高さは `config/spread_measured.yaml` で設定する。仮の値の行にはコメントが付いている。

## 4. 実行の順序

### 4.1 実機MoveItで計画だけ確認する（ロボットは動かない）

```bash
python3 motion/g1_spread_sequence.py --mode hardware --near-m <実測値>
```

- 実機用の Planning Scene を更新する。更新のたびに `UPDATE HARDWARE SCENE`、歩行区間の掃引では `SWEEP HARDWARE SCENE` の入力を求められる。終了時に机の位置は開始時の値へ戻す。
- 歩行後の距離はEnterで公称値になる。各区間の計画が RViz に順に表示される。

### 4.2 布なしで実行する

```bash
python3 motion/g1_spread_sequence.py --mode hardware --execute --near-m <実測値>
```

入力を求められる文字列は次のとおり。それ以外の入力はキャンセルとして扱い、その時点で中止する。

| タイミング | 入力 |
|---|---|
| Scene更新 | `UPDATE HARDWARE SCENE` / `SWEEP HARDWARE SCENE` |
| 各区間の実行 | `EXECUTE HARDWARE PREPARE 1/1` など（画面の表示どおり） |
| 歩行の前 | `WALK APPROACH 0.570 m` など（距離は直前の実測値から計算） |
| 歩行の後 | 実測距離 `near_m [y_m [yaw_rad]]`（実機実行では省略できない） |
| 範囲外のとき | `WALK APPROACH CORRECTION 0.030 m` など（補正歩行） |
| 復帰の前 | `CLOTH REMOVED` |
| 安全姿勢 | `SAFE POSE`（衝突検査が使えないときは先に `SAFE POSE UNCHECKED`） |

歩行の手順：
1. スクリプトが `=== WALK APPROACH by script: 0.570 m forward on /cmd_vel ... (allowed 0.360..0.400 m) ===` と表示し、確認文字列を求める。
2. 入力すると 0.10 m/s で所定の時間だけ前進し、速度 0 を送って 2 秒待つ。歩行中の Ctrl+C は速度 0 を送ってから中止する。
3. 机までの実測距離を入力する。範囲外なら補正歩行を確認文字列つきで行い、測り直す。

許容範囲外の値を入れると拒否される。その場合は歩行を調整して測り直す。公称値は APPROACH 0.390 m、DRAW 0.110 m。手前で止まる（値が大きい）と、SPREAD で手が届かなくなる。

各区間の実行後には次を確認し、満たさなければ中止する。

- pelvis 高さが変わっていないこと
- 手首の位置・向きが計画終端と一致していること（許容値は `execution_check`）
- 全身が衝突していないこと
- Scene が変わっていないこと

歩行の後には、手（把持点）が pelvis に対して動いていないことも確認する。

### 4.3 布ありで実行する

コマンドは 4.2 と同じ。SPREAD のあと布を保持したまま止まるので、人が布を外してから `CLOTH REMOVED` を入力すると、腕の戻しと後退歩行で往路を逆にたどり、安全姿勢へ直接移れる位置まで来たら安全姿勢へ戻る。開始姿勢へ逆たどりで戻したい場合は `--return-mode retrace`。

### 4.3.1 安全姿勢だけに戻す

```bash
python3 motion/g1_safe_pose.py --mode hardware             # 変化量と衝突検査の結果だけ表示
python3 motion/g1_safe_pose.py --mode hardware --execute   # SAFE POSE を入力すると動く
```

MoveIt が落ちていても使える（衝突検査なしで送る前に `SAFE POSE UNCHECKED` を求める）。歩行だけを試す場合は `python3 motion/g1_base_walk.py --distance-m 0.10 --execute`。

### 4.4 途中で中止したときの復帰

各実行の記録は `results/sequence_runs/<時刻>-hardware-execute/` に残る（`history.json`、`sequence.json`、`start_pose.json`）。止まった位置から、通過した区間を逆にたどって開始姿勢へ戻すには次を実行する。

```bash
python3 motion/g1_spread_sequence.py --mode hardware --execute \
    --return-from results/sequence_runs/<中止した回> --near-m <現在の実測値>
```

現在の手の位置が記録の最後の終端から離れすぎている場合は拒否される。

### 4.5 単一区間だけを扱う場合（従来のコマンド）

```bash
python3 motion/g1_measured_spread.py --plan-stage LIFT --near-m 0.96 --execute hardware
python3 motion/g1_measured_spread.py --plan-stage SPREAD_ALL --near-m 0.11 --execute hardware
python3 motion/g1_measured_spread.py --plan-stage RETURN --near-m 0.11 --return-pose <saved.json> --execute hardware
```

## 5. ローカル模擬環境での確認（実機に接続しない）

```bash
source tools/setup_environment.bash local ~/semi_ws/install/setup.bash      # ROS_DOMAIN_ID=165, localhost
ros2 launch ./launch/g1_local_moveit.launch.py rviz:=false                   # 別端末
python3 motion/g1_spread_sequence.py --mode simulation --nominal-walk        # 全区間 計画のみ
python3 motion/g1_spread_sequence.py --mode simulation --execute             # 模擬実行（入力は実機と同じ形式）
```

## 6. 実機で未検証の事項

- GEAR Sonic での手首の追従誤差と待ち時間。`execution_check` の 0.02 m / 0.15 rad / 3 s は仮の値で、最初は布なしで調整する。
- 実行前の開始状態の確認（`check_start_state`）は、脚を含む全関節を 0.03 rad で比較する。ポリシーが立位を保つ間の脚の揺れで止まるかどうかは確認していない。
- 歩行中の手の保持（`gear_sonic_controller` は最後の手首目標を pelvis 基準で送り続ける）と、`walk_hold_tolerance_m` 0.04 m が妥当かどうか。
- 停止位置の許容範囲 `stop_window_m` は、模擬環境の仮寸法の机で、OMPL を1回ずつ試した結果から決めた暫定値。網羅的な探索はしていない。
- pelvis 高さ 0.80 m、机の厚さ、手首から把持点までの距離（`offsets` 0.245 m）は実測と較正が必要。
- 研究室の MoveIt が `both_arms_with_waist`（`pelvis_height_joint` を含む）と `/check_state_validity`、`/compute_fk`、`/apply_planning_scene` を提供していること。
- スクリプト歩行は開ループ（速度×時間）。GEAR Sonic での実際の前進量、加減速の遅れ、速度 0 を受けてから止まるまでの距離は未測定。最初は布なし・短い距離（`g1_base_walk.py --distance-m 0.10`）で確認する。
- 安全姿勢 `config/safe_pose.yaml` は参考リポジトリの別タスクで教示された値で、この机・布の配置では未確認。関節空間の直線で動くので、衝突検査は MoveIt の Planning Scene にある物体に対してだけ行われる。
- 安全姿勢から次の回をそのまま始めると、PREPARE の把持点の経路が直線から外れて計画が拒否される（模擬環境で 0.13 m のずれ）。次の回は実験前の開始姿勢から始める。
