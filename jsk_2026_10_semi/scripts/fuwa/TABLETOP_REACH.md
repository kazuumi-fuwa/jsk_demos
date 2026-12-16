# 机上の布へ手を伸ばすための手順

目的は、G1 の右手首を布の少し上まで動かすこと。指を閉じる、接触する、持ち上げる動作は含まない。実機への一連の接続は未検証（2026-11-18 時点）。まず認識と計画だけを確認する。

## 最初に：GPU 用 PC へ個人ブランチを取得する

個人リポジトリの `fuwa/code-cleanup` ブランチを使う。GPU 用 PC のリポジトリは `~/fuwa/jsk_demos`。まだ clone していない場合：

```bash
mkdir -p ~/fuwa
cd ~/fuwa
git clone --branch fuwa/code-cleanup https://github.com/kazuumi-fuwa/jsk_demos.git
```

すでに個人リポジトリを同じ名前で clone 済みの場合は、ブランチと変更を確認してから更新する。

```bash
cd ~/fuwa/jsk_demos
git remote -v
git branch --show-current
git status --short
git switch fuwa/code-cleanup
git pull --ff-only origin fuwa/code-cleanup
```

２つ目の例は `origin` の **fetch 先が `kazuumi-fuwa/jsk_demos`** の場合。元の共有リポジトリが `origin` の既存環境では、このまま使わず `git remote -v` で個人リポジトリのリモート名を確認する。未コミットの変更や未追跡ファイルがある場合は、必要なものを保存してから切り替える。`--ff-only` で更新できない場合はエラーを確認し、強制的な上書きはしない。

元の PC で `~/semi_ws/src/jsk_demos` を使う場合は、上の `cd ~/fuwa/jsk_demos` を `cd ~/semi_ws/src/jsk_demos` に読み替える。リモート名は同様に確認する。

**Git で取得できるのは個人リポジトリに push 済みの内容だけ。** 現在の PC の未コミット・未 push の変更は新しい PC には届かない。`g1_ros` や DINO/SAM2 の Python 環境・モデルも別途必要。ROS パッケージのビルドが必要な場合は、その PC の ROS ワークスペースでビルドし、各ターミナルで `install/setup.bash` を読み直す。元の PC のワークスペースは `~/semi_ws`。

## 0. 状態と準備

- G1、カメラ、机、布を静止させ、緊急停止と監視担当を準備する。机と腕の周囲を空ける。
- 以前の rosbag 再生や模擬 MoveIt を実機の ROS グラフに混ぜない。`ros2 node list`、`ros2 topic info /joint_states -v` で配信元を確認する。複数の `/joint_states` 配信元に注意する。
- 実機で使う各ターミナルで、以下の環境設定を行う。認識モデル用の Python 環境と DINO/SAM2 のモデルも必要。

```bash
source /opt/ros/jazzy/setup.bash
export ROS_DOMAIN_ID=164
export FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
unset ROS_LOCALHOST_ONLY
export ROS_AUTOMATIC_DISCOVERY_RANGE=SUBNET
```

ROS ワークスペースの `install/setup.bash` は PC ごとに場所を確認して読み込む。元の PC では `source ~/semi_ws/install/setup.bash`。GPU 用 PC での場所は未確認。続いて、スクリプトのあるディレクトリへ移動する。

```bash
# GPU 用 PC
cd ~/fuwa/jsk_demos/jsk_2026_10_semi/scripts/fuwa

# 元の PC（上の代わり）
cd ~/semi_ws/src/jsk_demos/jsk_2026_10_semi/scripts/fuwa
```

この設定は、ゼミで使った G1 と通信するための [PR の接続メモ](https://github.com/jsk-ros-pkg/jsk_demos/pull/1420#issuecomment-6629272231) に基づく。異なる実機構成なら、その構成のドメイン・通信設定を確認する。`ROS_LOCALHOST_ONLY=1` はサブネットへの探索を妨げるので解除する。

## 1. 実機の ROS に接続する（動作指令を送らない）

ゼミの G1 と PC を、担当者に確認した同じネットワークにつなぐ。以下の手順は**実機側の ROS がすでに起動していること**を前提とする。PC 側で重複して bringup を起動しない。

```bash
ros2 topic list -t
ros2 node list
ros2 topic info /joint_states -v
ros2 topic echo /joint_states --once
ros2 action list -t
```

`/joint_states` の配信元が実機側で、rosbag や模擬ロボットではないことを確認する。RGB・深度・CameraInfo・`/tf`・`/tf_static` と `/move_action` の有無も確認する。名前が見えるだけで配信中とは限らない。カメラや MoveIt が見えない場合は、実機側の起動状態と構成を担当者に確認する。

トピックが見えない場合、[接続メモ](https://github.com/jsk-ros-pkg/jsk_demos/pull/1420#issuecomment-6629272231) に従い、設定後に daemon を再起動する。daemon は同じユーザーの他の ROS CLI にも影響するため、他の作業で使っていないことを確認する。

```bash
ros2 daemon stop
ros2 topic list -t
```

それでも見えなければ、ネットワーク接続、`ROS_DOMAIN_ID`、`ROS_AUTOMATIC_DISCOVERY_RANGE`、`ROS_LOCALHOST_ONLY` と実機側の稼働を確認する。トピック確認だけのためにバランサー有効化やコントローラの active 化は行わない。

ゼミの [実機 RViz のメモ](https://github.com/jsk-ros-pkg/jsk_demos/pull/1420#issuecomment-6463890674) では次のコマンドを使用する。実機側の MoveIt が利用でき、設定が一致することを確認して起動する。

```bash
ros2 launch g1_moveit_config moveit_rviz.launch.py
```

これは RViz を起動する launch であり、実機の MoveIt サーバーやドライバを起動するものではない。RViz の **Panels → Motion Planning** でパネルを開ける。`g1_moveit_config demo.launch.py` は模擬ハードウェア用で、実機用の起動手順ではない。RViz の Plan & Execute は実機へ動作を送る可能性があるため、以下では計画表示にとどめる。

## 2. カメラと TF を確認する（ロボットは動かさない）

```bash
ros2 topic list -t
ros2 topic info /head_camera/d435/color/image_raw/compressed -v
ros2 topic info /head_camera/d435/depth/image_rect_raw/compressedDepth -v
ros2 topic echo /head_camera/d435/depth/image_rect_raw/compressedDepth --once --field format --qos-reliability best_effort
ros2 run tf2_ros tf2_echo pelvis d435_color_optical_frame
```

両トピックの型が `sensor_msgs/msg/CompressedImage` で配信元があることを確認する。目標生成には深度の format が `16UC1; compressedDepth png`（旧形式は `16UC1; compressedDepth`）のものを使う。RVL は未対応。カラー・深度の CameraInfo と、画像時刻における depth optical → color optical → `pelvis` の TF が必要。`tf2_echo` の成功は最新時刻の接続確認であり、画像時刻の TF の正しさや較正精度を保証しない。実際の frame 名が違う場合は画像と CameraInfo の `header.frame_id` を確認する。

`depth_scale_m_per_unit` は深度の整数値１単位あたりのメートル数。カメラのドライバ／SDK 設定で確認する。過去の rosbag では仮に 0.001 を使って計算できたが、実機の値を検証したわけではない。確認できた値を、目標生成を起動するターミナルで設定する。

## 3. 布の検出と３次元位置を確認する（ロボットは動かさない）

一括起動は [README の認識の一括起動](README.md#認識の一括起動と計画) を参照する。以下は個別起動する場合の手順。各コマンドは別ターミナルで起動する。既に同じ出力を配信するノードがある場合は重複起動しない。

### 認識用の Python 仮想環境

ROS 環境と上記の通信設定を行った後、**DINO/SAM2 を起動するターミナル**で、使用する PC の仮想環境を有効化する。GPU 用 PC では次を使う（ユーザー確認済み）。

```bash
source ~/fuwa/.venv-grounding/bin/activate
```

元の PC では次を使う。

```bash
source ~/semi_ws/.venv-grounding/bin/activate
```

どちらの PC でも有効化後に、Python と依存関係を確認する。

```bash
which python3
python3 -c 'import torch, rclpy, cv_bridge; from sam2.sam2_video_predictor import SAM2VideoPredictor; from transformers import AutoProcessor, AutoModelForZeroShotObjectDetection; print("CUDA:", torch.cuda.is_available())'
```

`which python3` が `.venv-grounding/bin/python3` を指し、読み込みエラーがないことを確認する。GPU 推論には `CUDA: True` が必要。GPU 用 PC は CUDA 対応環境があるとユーザーから確認済み。元の PC では上記の読み込みは確認できたが、PyTorch は CPU 版で `CUDA: False` だった。Git clone だけでは `.venv-grounding` やモデルはコピーされない。

元の PC の環境は Python 3.12 の `venv --system-site-packages` で作られている。これにより OS 側の ROS Python モジュールを参照できる。GPU 用 PC でも上記コマンドで ROS モジュールとモデル用ライブラリを確認する。環境の再現用にバージョンを固定した依存ファイルは、このリポジトリにはない。

仮想環境内で認識ノードを起動する。

```bash
python3 perception/grounded_sam2_tracking_ros.py
```

起動ログで `Loading DINO + SAM2 on cuda` を確認する。`cpu` と表示された場合は GPU を使っていない。モデルがローカルにない場合、初回にダウンロードが必要。終了するには Ctrl+C、そのターミナルで仮想環境を抜けるには `deactivate` を実行する。

### 角と３次元目標

以下は別ターミナルで実行する。ROS 環境と通信設定は各ターミナルで必要だが、DINO/SAM2 の仮想環境の有効化は必須ではない。各ターミナルの Python で `rclpy`、`cv_bridge`、`cv2`、`numpy` が読み込めることが必要。

```bash
python3 perception/cloth_corner_node.py
```

```bash
# 実機のドライバ／SDK で確認した数値を入力する。例示値をそのまま使わない。
read -r -p '深度スケール [m/単位]: ' DEPTH_SCALE
python3 perception/cloth_target_node.py --ros-args \
  -p depth_scale_m_per_unit:="${DEPTH_SCALE:?深度スケールが必要です}" \
  -p corner:=top_right
```

`top_right` は画像上の右上で、ロボットの右側とは限らない。マスクと角の候補は `/grounded_sam2/debug_image`、`/cloth/corners_debug` で画像表示して確認する。例：

```bash
ros2 run rqt_image_view rqt_image_view
```

画像表示で両トピックを選び、布のマスクと角を確認する。次に目標が連続して出ることを確認する。

```bash
ros2 topic echo /cloth/grasp_target --once
ros2 topic hz /cloth/grasp_target
```

目標の `frame_id` は `pelvis`、単位は m。出ない場合は `cloth_target_node` のログを確認する。深度・CameraInfo 未受信、画像時刻と深度の差、画像時刻の TF 不足、角付近の深度不足で出力を見送る。安定した値でも正しいとは限らない。布までの距離・高さを独立に実測し、表示座標との整合を確認する。

RViz に点を表示するには、別ターミナルで次を起動する。

```bash
python3 perception/cloth_target_marker.py
```

RViz の Displays で **Add → By topic → `/cloth/target_marker` → Marker** を追加する。赤い球が目標点で、更新が途切れると２秒で消える。RViz の Fixed Frame を `pelvis` または TF で接続されたフレームにする。rosbag を使う場合は時刻同期を別途設定し、記録時刻と現在時刻の違いに注意する。

## 4. MoveIt で計画のみ表示する

実機向け MoveIt と RViz を適切な構成で起動し、実機の `/joint_states` が反映されることを確認する。次のコマンドは計画のみで、実行オプションを付けない。

```bash
ros2 action list -t
ros2 service list | rg '/get_planning_scene'
python3 motion/g1_reach_cloth_corner.py
```

`/move_action` が必要。新しく安定した３観測を受け取り、MoveIt で右手首への軌道を計算し、`/display_planned_path` に表示する。既定は `right_arm_with_waist` なので腰も動く可能性がある。布点に pelvis の Z 方向 0.12 m を加えた位置と単位クォータニオンは、**計画確認用の仮値**。実機の手首・指先の距離や姿勢を表していない。

机・床を実測し、RViz の MotionPlanning の Planning Scene で衝突物を作成して MoveIt に反映する。モデル上で手・腕・腰の全経路を確認する。計画失敗時は布の位置、ロボット姿勢、目標姿勢、障害物を確認する。机を削除したり制限を緩めたりして成功扱いにしない。

## 5. 実機実行に進む前

この時点で実機実行は未検証。以下を現場で確認し、別途実機動作を許可したうえで進める。

- 深度単位とカメラ→`pelvis` の較正、目標点の実測誤差、観測の遅延と安定性。
- 実機 MoveIt の `/move_action`、`/execute_trajectory`、`/get_planning_scene`、現在の `/joint_states`、実際に動くコントローラ名と実行先。
- 実機が gear_sonic を使用する場合、MoveIt の軌道が `gear_sonic_controller` 経由で送られる構成がある。実際の全身姿勢はポリシーが決めるため、RViz の関節軌道と実機姿勢が完全一致するとは限らない。実行先とバランサーの状態は現場で確認する。
- 手の姿勢に対応した布点から手首までのオフセットと向き、机・床の衝突形状、動かしてよい関節と作業範囲、バランス、緊急停止。
- `--execute hardware` では上記の実測オフセット、向き、許可関節、範囲、衝突物 ID、コントローラ名の明示が必要。表示された経路の確認後に入力確認があり、その後も目標・シーン・開始姿勢を再確認する。ただし実行中に布や障害物を追跡して停止する機能はない。

実機用の引数や詳細は [cloth_corner_reach.md](../../docs/cloth_corner_reach.md) を参照。現在の設定値を確認するまでは実行コマンドを組み立てない。
