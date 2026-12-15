# G1 Tablecloth Manipulation

## Technical documentation

The English documentation below describes the source-inspected implementation as of 2026-11-13. It distinguishes implemented behavior, historical verification reports, and unverified integration. The historical notes below are preserved; their successful-test claims were not independently reproduced for this documentation baseline.

- [Architecture and ROS interfaces](../../docs/architecture.md)
- [Perception, calibration, and reconstruction](../../docs/perception.md)
- [Motion planning and execution boundaries](../../docs/motion.md)
- [Development and verification procedures](../../docs/development.md)

Unitree G1によるテーブルクロスの認識・把持・展開を目的としたROS 2プロジェクト。

机上の布の検出から計画確認までの手順は [TABLETOP_REACH.md](TABLETOP_REACH.md) を参照。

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

launch の引数は `ros2 launch ./launch/perception.launch.py --show-args` で確認できる。

| 引数 | 既定値と意味 |
|---|---|
| `model_python` | `~/fuwa/.venv-grounding/bin/python3` の絶対パス。DINO/SAM2 と ROS モジュールを読める Python |
| `ros_python` | `/usr/bin/python3`。他のノード用の ROS 互換 Python |
| `rgb_topic` | `/head_camera/d435/color/image_raw` |
| `depth_topic` | `/head_camera/d435/depth/image_rect_raw` |
| `color_info_topic` | `/head_camera/d435/color/camera_info` |
| `depth_info_topic` | `/head_camera/d435/depth/camera_info` |
| `depth_scale` | `0.0`（起動不可）。確認済みの深度整数１単位あたりの m を指定 |
| `corner` | `top_right`。他に `top_left`, `bottom_left`, `bottom_right`。画像上の位置 |
| `prompt` | `a tablecloth. a piece of fabric. a cloth.`。DINO の検出文 |
| `chunk_size`, `queue_size` | `4`, `12`。追跡の処理枚数と待ち行列。2 ≤ chunk ≤ queue |
| `marker` | `true`。`false` でマーカーを省略 |
| `use_sim_time` | `false`。記録時刻を使う場合は `true` とし `/clock` を供給 |

例えば元の PC の環境では `model_python:="$HOME/semi_ws/.venv-grounding/bin/python3"` を追加する。プロンプトは `prompt:='a blue cloth.'` のように引用する。仮想環境の有効化は不要だが、[個別起動手順](TABLETOP_REACH.md#3-布の検出と３次元位置を確認するロボットは動かさない)にある import と CUDA の確認は必要。launch は各ログを画面に出し、必須ノードが終了すると全体を停止する。Ctrl+C で終了する。代替の `grounded_sam2_ros.py` 等は同じマスクを配信するので同時起動しない。

別ターミナルで同じ環境を設定し、計画のみを実行する：

```bash
source tools/setup_environment.bash hardware ~/ros/colcon_ws/install/setup.bash
python3 motion/g1_reach_cloth_corner.py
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
