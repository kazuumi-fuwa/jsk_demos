# G1 Tablecloth Manipulation

## Technical documentation

The English documentation below describes the source-inspected implementation as of 2026-11-13. It distinguishes implemented behavior, historical verification reports, and unverified integration. The historical notes below are preserved; their successful-test claims were not independently reproduced for this documentation baseline.

- [Architecture and ROS interfaces](../../docs/architecture.md)
- [Perception, calibration, and reconstruction](../../docs/perception.md)
- [Motion planning and execution boundaries](../../docs/motion.md)
- [Development and verification procedures](../../docs/development.md)

Unitree G1によるテーブルクロスの認識・把持・展開を目的としたROS 2プロジェクト。

机上の布の検出から計画確認までの手順は [TABLETOP_REACH.md](TABLETOP_REACH.md) を参照。
歩行を含むテーブルクロス展開実験の手順は [SPREAD_EXPERIMENT.md](SPREAD_EXPERIMENT.md) を参照。
認識して拾う → 広げる、を段階的に検証する研究室での手順（事前チェック、異常時の復帰）は [LAB_PROCEDURE.md](LAB_PROCEDURE.md) を参照。

## 開発環境

- Ubuntu 24.04
- ROS 2 Jazzy
- MoveIt 2
- Grounding DINO + SAM2
- Intel RealSense RGB-D Camera
- Unitree G1（Inspire Hand）

## ディレクトリ構成

| ディレクトリ | 内容 |
|---|---|
| `perception/` | テーブルクロスの認識、四隅検出、3D座標推定 |
| `motion/` | G1の軌道計画、実機実行インターフェース、ハンド制御 |
| `tools/` | rosbag解析、画像抽出、カメラ較正 |
| `tests/` | 個別機能の検証 |
| `legacy/` | 過去の実験コード |

既存のスクリプトは互換性のため、一部をルートにも残している。

## 実装済みの機能

- Grounding DINOによるテーブルクロス候補検出
- SAM2によるマスク生成・追跡
- OpenCVによる四隅の検出
- RGB画像とDepth画像のタイムスタンプ対応付け
- RGB-Dからの3D位置推定コード
- MoveItによる右腕のPre-grasp / Approach軌道計画
- Inspire Hand開閉用のアクション通信コード

## 動作確認済み

- Grounding DINO + SAM2による画像認識
- 四隅の2D検出
- Mock座標を用いたMoveItの軌道計画
- 2段階の連続軌道計画
- ハンド開閉コマンドのDRY RUN

## 未検証

- G1搭載カメラのRGB-Depth較正とTF
- 実カメラからの3D把持候補を用いた軌道計画
- 手首から指先への位置変換
- テーブル・床の障害物設定
- 実機コントローラによる軌道実行
- 実機ハンドの開閉
- 布の把持・持ち上げ・展開

## シミュレーション

ROS 2環境を読み込んでMoveItを起動する。

```bash
source /opt/ros/jazzy/setup.bash
source ~/semi_ws/install/setup.bash

ros2 launch g1_moveit_config demo.launch.py hand_type:=inspire_dfq
```

別ターミナルで：

```bash
cd ~/semi_ws/src/jsk_demos/jsk_2026_10_semi/scripts/fuwa/motion

python3 g1_plan_approach.py --mode mock --plan
python3 g1_execute_pregrasp.py --mode mock
python3 g1_hand_control.py --hand right --action open
```

いずれも実機を動かさないテスト。

## 実機テスト前の注意

現状の腕の姿勢と把持位置は検証用である。カメラ較正、TF、衝突環境、コントローラ、緊急停止、手先姿勢を確認するまで、実機実行オプションは使用しない。

## 次の作業

1. G1搭載カメラのCameraInfo・Depth・TFを確認
2. 実カメラから3D把持位置を計算
3. MoveItの軌道実行先を確認
4. 実機ハンドの開閉を検証
5. 布のPre-grasp → Approach → Grasp → Liftを段階的に実装

## 認識の一括起動と計画

実機とローカルは別の ROS グラフで作業する。各ターミナルで、PC ごとに存在を確認した ROS ワークスペースの setup を指定する（不要なら第２引数を省略）。GPU PC では `~/ros/colcon_ws/install/setup.bash` や `~/takeuchi/semi_ws/install/setup.bash` の存在と必要パッケージを確認する。既存 bringup や RViz は別途起動し、重複させない。

```bash
cd ~/fuwa/jsk_demos/jsk_2026_10_semi/scripts/fuwa
source tools/setup_environment.bash hardware ~/ros/colcon_ws/install/setup.bash
# ドライバ/SDK で確認した値を入力（0.001 は実機で未検証）
read -r -p '深度スケール [m/単位]: ' DEPTH_SCALE
ros2 launch ./launch/perception.launch.py depth_scale:="$DEPTH_SCALE"
```

第２引数の代わりに `FUWA_WORKSPACE_SETUP` でも指定できる。別 PC ではその PC のリポジトリとワークスペースのパスに変更する。ローカルの rosbag・模擬環境には `source tools/setup_environment.bash local /path/to/install/setup.bash` を使う。local は既定 domain 165 と localhost 限定、hardware は domain 164 と subnet 探索を設定する。ローカルの domain を変える場合は事前に `FUWA_LOCAL_DOMAIN_ID` を設定する。設定だけで既存プロセスを隔離できないため、別ターミナルの設定と配信元も確認する。

カメラ側で RGB の `compressed` と深度の `compressedDepth`（16UC1、PNG）を配信する。両方とも型は `sensor_msgs/msg/CompressedImage`。配信確認は[カメラと TF の確認手順](TABLETOP_REACH.md#2-カメラと-tf-を確認するロボットは動かさない)を参照。生画像の rosbag を使う場合は `rgb_topic:=/head_camera/d435/color/image_raw depth_topic:=/head_camera/d435/depth/image_rect_raw` のように指定する。末尾が `/compressed` または `/compressedDepth` のときだけ圧縮画像として購読する。

launch の引数は `ros2 launch ./launch/perception.launch.py --show-args` で確認できる。

| 引数 | 既定値と意味 |
|---|---|
| `model_python` | `~/fuwa/.venv-grounding/bin/python3` の絶対パス。DINO/SAM2 と ROS モジュールを読める Python |
| `ros_python` | `/usr/bin/python3`。他のノード用の ROS 互換 Python |
| `rgb_topic` | `/head_camera/d435/color/image_raw/compressed` |
| `depth_topic` | `/head_camera/d435/depth/image_rect_raw/compressedDepth` |
| `color_info_topic` | `/head_camera/d435/color/camera_info` |
| `depth_info_topic` | `/head_camera/d435/depth/camera_info` |
| `depth_scale` | `0.0`（起動不可）。確認済みの深度整数１単位あたりの m を指定 |
| `corner` | `top_right`。他に `top_left`, `bottom_left`, `bottom_right`。画像上の位置 |
| `prompt` | `a tablecloth. a piece of fabric. a cloth.`。DINO の検出文 |
| `chunk_size`, `queue_size` | `4`, `12`。追跡の処理枚数と待ち行列。2 ≤ chunk ≤ queue |
| `marker` | `true`。`false` でマーカーを省略 |
| `corners_3d` | `true`。四隅を pelvis 座標で `/cloth/corners_3d` に配信（両手把持用）。`false` で省略 |
| `use_sim_time` | `false`。記録時刻を使う場合は `true` とし `/clock` を供給 |

例えば元の PC の環境では `model_python:="$HOME/semi_ws/.venv-grounding/bin/python3"` を追加する。プロンプトは `prompt:='a blue cloth.'` のように引用する。仮想環境の有効化は不要だが、[個別起動手順](TABLETOP_REACH.md#3-布の検出と３次元位置を確認するロボットは動かさない)にある import と CUDA の確認は必要。launch は各ログを画面に出し、必須ノードが終了すると全体を停止する。Ctrl+C で終了する。代替の `grounded_sam2_ros.py` 等は同じマスクを配信するので同時起動しない。

別ターミナルで同じ環境を設定し、計画のみを実行する：

```bash
source tools/setup_environment.bash hardware ~/ros/colcon_ws/install/setup.bash
python3 motion/g1_reach_cloth_corner.py
```

机上の布を両手でつかむ場合の把持点（ロボットに近い２隅）は、次のコマンドで確認・保存できる。`/cloth/corners_3d` を 10 フレーム集めて、左右（pelvis の Y で判定）・間隔（`measured.cloth_width_m` ±0.08 m）・高さ差・ぶれ（1 cm 以内）を検査し、`results/pick_targets/<時刻>.json` に保存する。比較用に、固定値の PREPARE 目標も併記する。ロボットへの指令は出さない。把持・持ち上げの動作は `g1_spread_sequence.py` に未統合。

```bash
python3 motion/cloth_pick_targets.py
```

認識 launch はロボットに動作指令を送らない。計画コマンドの既定も PLAN ONLY。個別起動、実機側の接続・RViz、座標と障害物の確認は [TABLETOP_REACH.md](TABLETOP_REACH.md) を参照。

起動しない場合は Python のパスと実行権限、仮想環境の `rclpy`, `cv_bridge`, `torch`, `sam2`, `transformers`、モデルの取得状態を確認する。目標が出ない場合は各トピック、16UC1 深度、CameraInfo、画像時刻の TF とログを確認する。実機では深度スケール、較正、座標の実測、遅延、配信元を確認し、模擬ハードウェアを実機グラフに混在させない。

## 実験前の腕姿勢を保存し、復帰軌道を計画する

この機能は緊急停止の代わりではない。保存姿勢や SRDF の `home` が安全であると自動判定しない。ロボットと周囲を静止させ、実際の `/joint_states` の配信元と時刻を確認したうえで保存する。保存は動作指令を送らない。既存ファイルは上書きしない。

```bash
# ROS 環境を設定したターミナルで。右腕が既定
python3 tools/save_joint_pose.py --output home_pose.json
# 実験後：MoveIt と RViz を起動し、現在の Planning Scene を確認して計画
python3 motion/g1_return_to_pose.py --input home_pose.json
```

`--group left_arm` または `--group both_arms` を保存時に指定できる。JSON にはグループ、受信メッセージの ROS 時刻、対象関節名と角度を保存する。すべての対象関節が同じ新しい `/joint_states` メッセージに含まれる必要がある。配信元や必要な関節が異なる場合は `--joint-states-topic` を指定する。ファイルを編集・流用する場合は、ロボット構成と角度を確認する。既定は計画だけで、RViz の `/display_planned_path` に表示する。

SRDF の `both_arms_with_waist` には腰が含まれるため、`both_arms` は右腕・左腕の順に個別計画する。計画のみの場合はどちらも現在姿勢からの独立した計画で、連続実行の保証はない。後の表示が前の表示を置き換える。実行時は右腕を確認・実行した後、実際の新しい姿勢から左腕を再計画し、再度確認する。各軌道は対象の腕７関節以外を拒否し、腰・下半身・ハンドへの軌道を送らない。

保存時は `ROS clock minus stamp` が負ならメッセージの時計が先行している。タイムアウトには受信数、時刻による拒否数、不足関節と不正メッセージ数を表示する。許容範囲は未来 0.1 秒以内、過去 1 秒以内。

時計の確認には両 PC で `date -u` と `timedatectl status` を実行し、NTP 同期の状態を確認する。chrony 使用時は両 PC で `chronyc tracking` と `chronyc sources -v` を確認する。`ros2 topic echo /joint_states --once` の `header.stamp` と受信側の時刻、配信元、`use_sim_time` も確認し、時刻源を同期してから再試行する。

```bash
# 実機で RViz の軌道と周囲を確認し、表示された確認文字列を入力
python3 motion/g1_return_to_pose.py --input home_pose.json --execute hardware
```

別途許可された模擬実行では `--execute simulation` を指定し、各腕の表示後に画面の確認文字列を入力する。模擬と実機の識別は自動ではないため、実機から分離された ROS グラフでのみ使用する。実機でも各腕の確認文字列を要求する。コントローラは MoveIt が設定から選ぶ。必要なら `--controllers <MoveItコントローラ名>` で上書きできる。G1 の gear sonic 用設定には `gear_sonic_controller` が登録されているが、起動中の MoveIt がその設定を使用しているか確認する。`--required-objects <ID>` を指定すると、その衝突物の登録も検査する。省略しても MoveIt の衝突判定は有効であり、未登録の障害物はオペレータが確認する。コントローラが腕だけの軌道を受け付けるか、指令先と実際の動作範囲を現地で確認する。Planning Scene の机・床・周辺物体、許容衝突設定、モデル、手を含む全経路、現在姿勢、緊急停止と監視体制を事前に確認する。ID の存在だけでは形状や配置の正しさを保証しない。

実行前にシーンと開始姿勢を再確認し、計画失敗や拒否時には実行しない。タイムアウトや Ctrl+C ではキャンセルを試みるが、通信断などでは停止を保証できない。実行中の障害物変化やバランスを監視して停止する機能はない。現在姿勢が目標の各関節について 0.001 rad 以内なら動作指令を送らず終了する。速度・加速度の既定スケールは 0.05。

## 両腕での布の展開：計画のみ

把持がすでに成立し、布の同じ辺の２角を両手で保持して静止している状態を前提とする。`lift`（持ち上げ）、`stretch`（手を広げる）、`reach`（奥へ運ぶ）、`lower`（自由端を下ろす）、`pull`（手前へ引く）の順に両手首の目標を計画する。`release`（解放）と `retreat`（退避）は構想上の後続段階で、未実装。ハンド指令、軌道実行、異常時の自動復帰は行わない。将来の把持処理とは、把持完了を人が確認した後に明示起動する境界であり、自動接続していない。

[config/spread_motion.yaml](config/spread_motion.yaml) は未設定のテンプレートであり、そのままでは起動できない。各段階の `left` / `right` の `position` は pelvis 座標系の手首リンク XYZ [m]、`orientation` は単位 quaternion [x,y,z,w]。作業範囲 `workspace.min/max`、必要な Planning Scene 衝突物 ID、両手首の最小・最大距離と最大高さ差、計画時間・許容誤差を設定する。実環境の値を推測して記入しない。スケーリングは最大 0.1、腰許容差は最大 0.01 rad。テンプレートを複製して編集する。

```bash
cp config/spread_motion.yaml /tmp/spread_lab.yaml
# /tmp/spread_lab.yaml を編集した後：設定だけ検証（ROS 接続なし）
python3 motion/g1_spread_cloth.py --config /tmp/spread_lab.yaml --dry-run
# 別途 MoveIt・RViz と Planning Scene を準備して計画
python3 motion/g1_spread_cloth.py --config /tmp/spread_lab.yaml
# 単独段階は前段を計画せず、現在の Planning Scene 姿勢から開始
python3 motion/g1_spread_cloth.py --config /tmp/spread_lab.yaml --stage pull
```

実機から隔離した `local` 環境で、模擬 MoveIt と RViz を立ち上げ、確認済みの机・床などを Planning Scene に登録する。`/joint_states` が新鮮でシーンの腕・腰姿勢と一致する必要がある。RViz の MotionPlanning の Planned Path または `/display_planned_path` で表示し、モデル・自己干渉・机とのクリアランスを各段階で確認する。`--stage` で各段階を個別に再計画できる。全段階では前段の終端関節姿勢を次の開始姿勢に使い、累積した軌道を表示する。各段階のログと途中結果を確認する。

左右の手首目標を１つの `both_arms_with_waist` の制約として要求し、両腕の同一時間軸の関節軌道を計画する。腰は開始姿勢に拘束し、出力の全点で変化を検査する。ただし腰関節が軌道に含まれる場合があり、完全固定ではなく設定許容差以内である。手首間距離・高さ・作業範囲は**設定目標のみ**を検査する。経路中の FK、左右の手先速度や同期、布の張力・変形、机との布の接触、バランスは保証しない。MoveIt の衝突判定は登録済み剛体モデルと Planning Scene に依存し、布の展開成功を意味しない。両腕グループ専用の IK 設定は確認できず、実際に計画できるか未検証。Cartesian Path による両手同時計画も未検証。

研究室で測定・設定するもの：机・床・周辺物体の形状と pelvis に対する位置、布の寸法、把持点と手首・指先の関係、開始姿勢、各段階の左右手首の位置と向き、作業範囲、許容する手首間隔・高さ差、衝突物 ID、速度・加速度・姿勢許容差。実機前にはモデルと TF・衝突設定・実機のバランス・コントローラ・緊急停止を確認し、布の物理挙動と全経路を別途検証する。計画は実行機能を備えていない。

## 実測環境向けの布展開・腕腰復帰の計画

`motion/g1_measured_spread.py` は布単体の `near_edge_candidate.yaml` を実測机・布の寸法へ変換し、両手首の目標を `both_arms_with_waist` で計画する。ハンドは布の隣接角に固定済みと仮定する。既定では計画専用。明示的に `--execute hardware --controllers ...` を指定した場合は、表示・確認・再検証後にMoveItの標準実行アクションへ各区間を送る。ハンド操作は行わない。

[config/spread_measured.yaml](config/spread_measured.yaml) は計画の出発点であり、距離0.30 m、机厚0.03 m、左右の手首姿勢 `[0,0,0,1]`、手首から布把持点へのオフセット `[0,0,0]` は**未較正の仮値**。pelvis高さ0.80 mも概数。机は左右対称台形、pelvisの+Xが机の奥、+Yが左、机とpelvisの軸は平行と仮定する。研究室で距離、机厚・左右位置、軸の向き、左右の布固定点から手首までの変換と両手首姿勢を確認してから設定する。傾いた机やpelvisのyawがある場合、この平行仮定は使えない。`workspace` と `hand_distance` も例示であり安全な作業範囲を保証しない。

`wrist_to_grasp_m` は**手首リンク座標系での手首原点から布把持点へのベクトル**、`wrist_orientation_xyzw` はpelvis基準の手首quaternion。変換は `手首位置 = 布把持点 − R(手首姿勢) × wrist_to_grasp`。`motion.lift_extra_m`、`stage_offset_m`、`stage_side_offset_m` で共通・左右別の移動量を変更できる。姿勢は左右それぞれ全段階で一定。元の旧机手前端を基準に、手前側のXを布長比、机上側のXを机奥行比、Yを `measured.grasp_spacing_m` の半分ずつ机中心の左右に配置し、Zに天板高さ差を加えてからpelvis座標へ変換する。把持点間隔は布幅以下に設定する。元の布設定のハッシュと軌道の組み合わせも検証する。

例示設定での布把持点・手首位置は次のとおり。左右Yは ±0.28 m、姿勢は左右とも仮の `[0,0,0,1]`。単位はm、pelvis座標。把持点と手首は仮のオフセットがゼロのため一致する。

| 段階 | X | Z | 意味 |
|---|---:|---:|---|
| `lift` | -0.2936 | 0.28 | 元の初期把持点から仮に3 cm上げる |
| `approach` | 0.2888 | 0.28 | 元の手前接近点へ移動 |
| `lower` | 0.2888 | 0.05 | 元の下降点 |
| `forward` | 0.7375 | 0.05 | 元の前方移動点 |
| `spread` | 0.8125 | 0.05 | 元の解放直前点。解放はしない |

各段階は MoveIt の `/compute_fk` を用いて両把持点を関節軌道上でサンプリングし、変換後の目標区間との距離を `path_check` の許容値と比較する。逸脱時は中間目標を追加して再計画し、分割上限を超えれば停止する。これはサンプル間の連続経路や布の物理挙動を保証しない。開始時には把持点が元軌道の初期点付近にある必要がある。

特に初期Xはpelvisより後方、終点Xは0.81 mと大きく、実機で到達可能とは確認していない。旧軌道の元の被覆率は布のみ・旧寸法の評価であり、これらの手首目標がG1で成立する根拠にはならない。

```bash
# fuwa ディレクトリから。計画前にコピーを編集し、まずROS非接続で目標を確認
cp -n config/spread_measured.yaml /tmp/spread_lab_measured.yaml
python3 motion/g1_measured_spread.py --config /tmp/spread_lab_measured.yaml --dry-run

# 以下は研究室でMoveIt・RViz・実測したPlanning Sceneを準備後に実行するPLAN ONLY
source tools/setup_environment.bash hardware ~/ros/colcon_ws/install/setup.bash
# 初期姿勢を1回の新鮮なJointStateから保存。上書きしない
python3 tools/save_joint_pose.py --group both_arms_with_waist --output g1_initial_arms_waist.json
# 1段階だけ計画（ほかに approach、lower、forward、spread）
python3 motion/g1_measured_spread.py --config /tmp/spread_lab_measured.yaml --stage lift
# 全段階を、前段階の計画終点から連鎖して計画
python3 motion/g1_measured_spread.py --config /tmp/spread_lab_measured.yaml
# 保存した両腕・腰への復帰も計画のみ
python3 motion/g1_return_bimanual.py --config /tmp/spread_lab_measured.yaml --input g1_initial_arms_waist.json
```

計画時はスナップショットURDF上の独立42関節（脚・指・腕・腰・仮想高さを含む）について、Planning Sceneと新鮮な `/joint_states` がそろい一致することを要求する。仮想 `pelvis_height_joint` は現在値から1 µm以内に拘束し、計画された全軌道点でも検査する。腰Yaw・Roll・Pitchは設定の絶対角度範囲とURDF制限を満たす必要がある。URDFパスは実際のロボット構成と一致するファイルへ設定する。仮想高さがモデルや関節状態にない場合、この設定では計画を拒否する。

机の台形天板は各MoveGroup要求のPlanning Scene差分に衝突メッシュとして追加する。グローバルなPlanning Sceneには永続登録しない。床など `required_objects` は事前に実際のPlanning Sceneに登録し、周囲と机脚・取付物も別途追加する。机の同じIDが既に存在する場合は衝突形状の取り違えを避けて停止する。RVizを先に起動し、MotionPlanningのPlanned Pathに `/display_planned_path`、Marker表示に `/measured_spread_table_marker` を設定する。Markerは要求内の机と同じ形状の表示で、Planning Sceneの永続オブジェクトではない。表示された始点、両手、腰、机、周囲と全経路を確認する。`--stage` は常に現在状態から計画し、全段階の連鎖は各段階の**予測終点**を使うため実際の動作を意味しない。計画失敗時は後続段階を中止する。

実行する場合は `--execute hardware --controllers gear_sonic_controller` を展開または復帰コマンドに追加する。各区間をRVizで確認し、表示される確認文字列を入力する。復帰時には先に `CLOTH REMOVED` を入力して布の取り外しを確認する。実行前に、MoveIt simple controller managerの登録と全軌道関節の対応、Planning Sceneの変化、全関節の新鮮な状態と軌道開始姿勢を再確認する。仮想 `pelvis_height_joint` を含む関節が登録したコントローラの対応一覧にない場合は送信せず停止する。これはMoveItの他のコントローラ管理方式の対応確認には使えない。軌道上の各点、速度、加速度、時間を維持する。計画や実行に失敗した場合は残りの区間へ進まない。

取得したMoveIt設定には `both_arms_with_waist` の専用IKプラグイン設定が見当たらず、実機側で同時姿勢目標を解けるか未確認。MoveItのモデル、同グループのIK設定、腕・腰と仮想高さの配信、時計同期、コントローラ、実測TF、障害物、布を固定したハンドの形状・干渉を研究室で確認する。布の変形・張力、同期した把持点間距離、ロボットの支持やバランスは計画だけでは保証しない。
