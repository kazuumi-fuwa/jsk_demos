# テーブルクロス展開実験（歩行あり）手順

`motion/g1_spread_sequence.py` 1本で、次の一連の動作を区間ごとに確認しながら進める。

PREPARE → LIFT → 歩行 APPROACH → LOWER → 歩行 DRAW → SPREAD_1〜SPREAD → 両手を開く（オペレータ、`HANDS OPEN`）→ RAISE（両手を真上に 0.12 m）→ 歩行 WALK_BACK（後退）→ SAFE POSE（`safety.py` の移植。両手を閉じて安全姿勢0へ）

- 軌道と設定は、模擬環境で成功した `results/g1_walk_spread` のもの（`config/spread_walk.yaml`、`config/spread_measured.yaml`）をそのまま使う。
- 腕の各区間は、計画 → FK・全身衝突・布幅の検査 → RVizに表示 → 確認文字列の入力 → MoveIt標準のExecuteTrajectory → 終端確認、の順に進む。どこかで失敗したら、後続の区間はすべて中止する。
- 歩行（APPROACH・DRAW・WALK_BACK）はスクリプトが GEAR Sonic の `/cmd_vel` に指令する（`--walk-mode script`、既定、`motion/g1_base_walk.py`）。参考リポジトリ（Nyomonyomo6543/jsk_demos の `scripts/wada/refactoring/module/base_control.py`）と同じく一定速度×時間の開ループで、距離は測っていない。速度は `config/spread_walk.yaml` の `base_walk`（0.10 m/s、上限 0.20 m/s）。停止後に机までの実測距離を入力し、その距離でPlanning Sceneを更新し、読み戻して照合してから、次の区間を計画する。人が teleop で歩かせる場合は `--walk-mode operator`。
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
3. GEAR Sonic の制御を有効にする（スクリプトからは呼ばない）。実機では `/cmd_vel` の購読者がいないと歩行区間で止まる。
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
| （すべて） | 画面に出る短い単語でもよい（`go`、`walk`、`ok` など。[LAB_PROCEDURE.md](LAB_PROCEDURE.md) 8 章） |
| Scene更新 | `UPDATE HARDWARE SCENE` / `SWEEP HARDWARE SCENE` |
| 各区間の実行 | `EXECUTE HARDWARE PREPARE 1/1` など（画面の表示どおり） |
| 歩行の前 | `WALK APPROACH 0.360 m` → `WALK APPROACH REST 0.210 m`（途中で机を測る）、`WALK WALK_BACK -0.690 m` など（距離は直前の実測値から計算、負は後退） |
| 歩行の後 | 実測距離 `near_m [y_m [yaw_rad]]`（実機実行では省略できない）。頭カメラで測れたときは `CAMERA`、APPROACH の後は `ESTIMATE` も選べる（[LAB_PROCEDURE.md](LAB_PROCEDURE.md) 4 章） |
| 範囲外のとき | `WALK APPROACH CORRECTION 0.030 m` など（補正歩行） |
| SPREAD の後（両手を開いた後） | `HANDS OPEN` |
| 後退の後、安全姿勢へ | `SAFE POSE` |

歩行の手順（`--walk-mode script`）：
1. スクリプトが `=== WALK APPROACH by script: 0.570 m forward on /cmd_vel ... (allowed 0.360..0.400 m) ===` と表示し、確認文字列を求める。
2. 入力すると 0.10 m/s で所定の時間だけ歩き、速度 0 を送って 2 秒待つ。歩行中の Ctrl+C は速度 0 を送ってから中止する。
3. 机までの実測距離を入力する。

許容範囲外の値を入れると拒否され、差の分の補正歩行を確認文字列つきで行ってから測り直す。公称値は APPROACH 0.390 m、DRAW 0.110 m。手前で止まる（値が大きい）と、SPREAD で手が届かなくなる。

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
3. WALK_BACK：手を上げたまま、スクリプトが `/cmd_vel` で後退させる（確認文字列は `WALK WALK_BACK -0.690 m` など）。停止後、机手前端までの実測距離を入力する。公称 0.80 m、許容 0.75〜0.85 m（`return.walk_back`）。手（pelvis 前方約 0.61 m）が机手前端より後ろに来る距離。
4. SAFE POSE：`motion/g1_safe_pose.py`（wada さんの `safety.py` の移植、`config/safe_pose.yaml` は `alltarget[0]` の写し）で、両手を閉じてから腰・両腕17関節を直線の関節経路で安全姿勢0へ送る（実機は `gear_sonic_controller`）。送る前に、後退後の机位置の Planning Scene でその経路を `/check_state_validity` で検査し、`SAFE POSE` の入力で実行する。PLAN ONLY では検査だけ行う。単体でも `python3 motion/g1_safe_pose.py --mode hardware --execute` で実行できる。
   - 別セッションの模擬では、机手前端が 0.39 m 以内だと安全姿勢への直線経路が机に当たり、0.55 m 以上なら当たらなかった。SPREAD 終端から直接送ると衝突する。

`raise_m`、`back_to_m` はローカルのビューアで決めた仮の値。

### 4.3b 認識した布の角を両手でつかんでから始める（`--pick-from`、未検証）

固定の PREPARE の代わりに、認識した手前の２つの角を両手でつかむ。実装は `motion/cloth_pick_stages.py`、設定は `config/spread_walk.yaml` の `pick:`（すべて仮の値）。

PICK_PREGRASP（両手を把持点の `approach_m` 上へ）→ PICK_DESCEND（把持点へ下ろす）→ GRASP（両手を閉じる）→ PICK_LIFT（真上に LIFT の高さまで）→ 以降は LIFT から従来どおり

- 角の入力：`--pick-from live` は `/cloth/corners_3d`（pelvis 座標）を `motion/cloth_pick_targets.py` と同じ検査で集める。`--pick-from <JSON>` は `cloth_pick_targets.py` が保存したファイルを使う（`max_age_s` より古いものは拒否。間にロボットを動かさないこと）。
- 把持点：角から手前の辺に沿って内側へ `inset_side_m`、辺と直交する方向に布の上へ `inset_depth_m`、表面から `clearance_m` 上。両手の間隔が布幅を超えると拒否する。
- 布は**手が届く別の台の上**にある前提。開始時の展開用の机（`initial_near_m` 先）には届かない。その台は自分で Planning Scene に追加し、ID を `surface_object_id` に書くと計画時に存在を必須にできる。
- 腕の各区間は従来と同じく、計画 → FK・全身衝突・布幅の検査 → RViz → 確認入力 → 実行 → 終端確認、の順で進む。
- GRASP は `--execute` のときだけ、`GRASP CLOTH` の入力後に両手を閉じ、目視で `CLOTH GRASPED` を入力してから PICK_LIFT へ進む。把持できたかをセンサで判定する機能はない。計画のみのときは表示だけ。
- `--reach-only`（= `--stop-after PICK_DESCEND`）を付けると、両手を布へ伸ばしたところで止まる。`--stop-after GRASP` / `PICK_LIFT` で段階ごとに止められる。手でつかめない場合は `--grasp-mode attached`（人が布を手に貼り付ける）。
- `--approach` を付けると、布の手前の辺が手の届く距離（`pick.approach.target_x_m`）に来るまで `/cmd_vel` で歩き、止まるたびに再認識して補正する。台の衝突物は認識結果から自動で作る（`pick.surface`）。`--stop-after` 付きの拾うだけの実行では `--near-m` は不要。
- 段階的な検証手順、事前チェック（`tools/preflight_check.py`）、異常時の復帰メニューは [LAB_PROCEDURE.md](LAB_PROCEDURE.md) を参照。

```bash
# 計画のみ：両手を伸ばすところまで
python3 motion/g1_spread_sequence.py --mode hardware --near-m <実測値> --pick-from live --reach-only
# 計画のみ：つかんで LIFT し、展開まで
python3 motion/g1_spread_sequence.py --mode hardware --near-m <実測値> --pick-from live
```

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
- スクリプト歩行は開ループ（速度×時間）。GEAR Sonic での実際の前進・後退量、加減速の遅れ、速度 0 を受けてから止まるまでの距離は未測定。最初は布なし・短い距離（`python3 motion/g1_base_walk.py --distance-m 0.10 --execute`）で確認する。
- 安全姿勢 `config/safe_pose.yaml` は参考リポジトリの別タスクで教示された値で、この机・布の配置では未確認。
- 安全姿勢から次の回をそのまま始めると、PREPARE の把持点の経路が直線から外れて計画が拒否される（模擬環境で 0.13 m）。次の回は実験前の開始姿勢から始める。
