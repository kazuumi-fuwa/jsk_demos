# テーブルクロス展開実験（歩行あり）手順

`motion/g1_spread_sequence.py` 1本で、次の一連の動作を区間ごとに確認しながら進める。

PREPARE → LIFT → 歩行 APPROACH（オペレータ）→ LOWER → 歩行 DRAW（オペレータ）→ SPREAD_1〜SPREAD → 両手を開く（オペレータ、`HANDS OPEN`）→ RAISE（両手を真上に 0.12 m）→ 歩行 WALK_BACK（オペレータ、後退）→ SAFE POSE（`safety.py` の移植。両手を閉じて安全姿勢0へ）

- 軌道と設定は、模擬環境で成功した `results/g1_walk_spread` のもの（`config/spread_walk.yaml`、`config/spread_measured.yaml`）をそのまま使う。
- 腕の各区間は、計画 → FK・全身衝突・布幅の検査 → RVizに表示 → 確認文字列の入力 → MoveIt標準のExecuteTrajectory → 終端確認、の順に進む。どこかで失敗したら、後続の区間はすべて中止する。
- 歩行指令はスクリプトから出さない。オペレータが GEAR Sonic の `/cmd_vel` で歩かせ、停止後に机までの実測距離を入力する。入力した距離でPlanning Sceneを更新し、読み戻して照合してから、次の区間を計画する。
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
3. 歩行操作用の端末。例：
   ```bash
   ros2 service call /gear_sonic_interface/enable_control std_srvs/srv/SetBool "{data: true}"
   ros2 run teleop_twist_keyboard teleop_twist_keyboard     # /cmd_vel
   ```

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
| 歩行の後 | 実測距離 `near_m [y_m [yaw_rad]]`（実機実行では省略できない） |
| SPREAD の後（両手を開いた後） | `HANDS OPEN` |
| 後退の後、安全姿勢へ | `SAFE POSE` |

歩行の手順：
1. スクリプトが `=== WALK APPROACH ... until the near edge is 0.390 m ahead ... (allowed 0.360..0.400 m) ===` と表示する。
2. 手を動かさず `/cmd_vel` で前進し、停止して安定するまで待つ。
3. 実測距離を入力する。

許容範囲外の値を入れると拒否される。その場合は歩行を調整して測り直す。公称値は APPROACH 0.390 m、DRAW 0.110 m。手前で止まる（値が大きい）と、SPREAD で手が届かなくなる。

各区間の実行後には次を確認し、満たさなければ中止する。

- pelvis 高さが変わっていないこと
- 手首の位置・向きが計画終端と一致していること（許容値は `execution_check`）
- 全身が衝突していないこと
- Scene が変わっていないこと

歩行の後には、手（把持点）が pelvis に対して動いていないことも確認する。

### 4.3 布ありで実行する

コマンドは 4.2 と同じ。SPREAD のあと布を保持したまま止まる。

1. 別端末で両手を開く（例：`python3 motion/g1_hand_control.py --hand left --action open --execute`、`--hand right` も）。布が机の上で自由になったことを確認し、`HANDS OPEN` を入力する。
2. RAISE：両手を腰の前傾を保ったまま真上に `return.raise_m`（0.12 m）上げる。他の区間と同じく計画・検査・確認文字列・実行・終端確認を行う。
3. WALK_BACK：手を上げたまま `/cmd_vel` で後退し、机手前端までの実測距離を入力する。公称 0.80 m、許容 0.75〜0.85 m（`return.walk_back`）。手（pelvis 前方約 0.61 m）が机手前端より後ろに来る距離。
4. SAFE POSE：`motion/g1_safe_pose.py`（wada さんの `safety.py` の移植、`config/safe_pose.yaml` は `alltarget[0]` の写し）で、両手を閉じてから腰・両腕17関節を直線の関節経路で安全姿勢0へ送る（実機は `gear_sonic_controller`）。送る前に、後退後の机位置の Planning Scene でその経路を `/check_state_validity` で検査し、`SAFE POSE` の入力で実行する。PLAN ONLY では検査だけ行う。単体でも `python3 motion/g1_safe_pose.py --mode hardware --execute` で実行できる。
   - 別セッションの模擬では、机手前端が 0.39 m 以内だと安全姿勢への直線経路が机に当たり、0.55 m 以上なら当たらなかった。SPREAD 終端から直接送ると衝突する。

`raise_m`、`back_to_m` はローカルのビューアで決めた仮の値。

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
