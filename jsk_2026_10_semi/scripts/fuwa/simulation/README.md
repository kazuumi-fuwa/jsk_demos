# テーブルクロスの MuJoCo 試験

G1・ROS・MoveIt を使わず、２つの仮想把持点に取り付けた 2D flex を重力・衝突・摩擦で計算する研究用プロトタイプ。値は仮定であり、実機や実際の布の再現ではない。実機への指令はない。

## 環境と実行

Python 3.12、MuJoCo 3.3.7。ROS や認識環境とは別の仮想環境を作る。

```bash
python3 -m venv simulation/.venv
simulation/.venv/bin/pip install -r simulation/requirements.txt
simulation/.venv/bin/python simulation/simulate_cloth.py --config simulation/config/cloth_simulation.yaml --headless
# デスクトップ環境がある場合は --headless を外す
simulation/.venv/bin/python simulation/simulate_cloth.py --config simulation/config/cloth_simulation.yaml
simulation/.venv/bin/python -m unittest discover -s simulation/tests -v
```

結果は既定で `simulation/results/run/` の `metrics.json`、`trajectory.json`、`final_state.npz`、使用設定 `config.yaml` に保存される。`--output /path/to/run` で出力先を変えられる。同じ出力先は上書きする。headless は画像を作らない。viewer の表示・操作は実行する PC の GUI に依存する。

```bash
simulation/.venv/bin/python simulation/search_parameters.py --config simulation/config/cloth_simulation.yaml --trials 3 --output simulation/results/search
simulation/.venv/bin/python simulation/simulate_cloth.py --config simulation/results/search/best_config.yaml --headless
```

探索先は毎回新しいディレクトリにする。試行０は入力設定、残りは `seed` による一様乱数。完走・床接触なし・伸び警告なしの候補だけから被覆率順に選び、同率なら最大伸び率の小さい候補を選ぶ。該当しなければ `best_config.yaml` は作らない。試行ごとにモデル・状態を新規生成し、各設定と指標を保存する。これは少数試行の目安で、実用的な最適化結果を意味しない。

## モデル・座標・設定

ワールドの +Z は上、+X は机の手前から奥、+Y は左。`table.position` は机中心の XY [m]、`height` は床から天板上面まで [m]。width は Y、depth は X、厚さは下向き。床は Z=0。寸法・位置・高さは m、質量は kg、時間は s、速度は m/s、角度のない摩擦係数は無次元。`young` は Pa、`poisson` は無次元、`cloth.thickness` と `radius` は m、`cloth.damping` は弾性 Rayleigh 減衰時間 [s]。屈曲・伸長は `elastic2d=both` を使い、それぞれ独立に曲げ剛性を指定する仕組みではなく Young 率・厚さなどに依存する。頂点の補助的なジョイント減衰 0.01 は振動抑制用の未同定値。摩擦の接線成分以外は MuJoCo の仮値を使用する。

初期布は机の手前の空中に水平配置し、生成された頂点の位置と body 名をコンパイル後に読み取って同じ辺の両端を選ぶ。２つの mocap body と個別の `connect` equality を使い、解除時に両 equality を無効化する。永続 pin は使用しない。INITIALIZE は頂点速度の最大値が `stable_speed` 未満で 0.25 秒続くまで待ち、タイムアウト時は停止する。目標点は滑らかな補間で移動し、PULL の `pull_speed` は平均速度で、最大速度ではない。`release_offset` は PULL 終点からの X 相対移動量。`release_height` などの高さは天板上面からの差。SETTLE の終了は固定時間であり、静止の証明ではない。

解像度 9×9、0.001 秒の刻み、仮の弾性率は CPU での安定性を優先して選んだ。摩擦・弾性・減衰は実測していない。`max_stretch_ratio` 超過時は即停止し、`stretch_warning_ratio` 超過時は完走しても伸び警告を記録する。メッシュの最大辺長／初期辺長の比であり、1.0 が無伸長。現行既定では 1.1 を超え、現実の布として妥当と判断できない。布の貫通や変形の完全な検出は保証しない。

## 評価と限界

被覆率は天板を 100×100 セルで標本化し、天板近傍に投影された三角形の和集合で算出する。重複面積は二重計上しないが、格子誤差があり、天板から 25 mm 以内でも接触中とは限らない。中心はメッシュ頂点の単純平均で、質量重心や被覆領域中心と一致しない。床・机の接触は MuJoCo の接触情報を記録し、`min_contact_distance_m` は全接触の最小符号付き距離、負値は貫通の目安。`max_grip_error_m` は把持中の頂点と把持点の最大距離、解除後の角の Z 変化も記録する。接触検出漏れや微小な重なりは否定できない。反力、しわ、真の静止時間、動画は未実装。

`trajectory.json` は MuJoCo ワールド座標・把持点位置の時系列で、G1 の手首位置や姿勢ではない。MoveIt への利用には pelvis への座標変換、把持点と手首のオフセット、手首姿勢、ロボットの可動性・衝突・バランスを別途確認する。実機用設定の自動生成はしない。布の自己衝突、摩擦、保持は簡略化され、把持力上限や手指の接触、実布の物性と空気抵抗は再現していない。

参照：[MuJoCo 3.3.7 XML reference](https://mujoco.readthedocs.io/en/3.3.7/XMLreference.html)、[公式 drape サンプル](https://github.com/google-deepmind/mujoco/blob/main/model/flex/drape.xml)、[Python API](https://mujoco.readthedocs.io/en/stable/python.html)、将来のロボット統合参考 [unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)。

## 軌道を確認する

```bash
# 各段階の両把持点の目標座標と上面・側面図を保存
simulation/.venv/bin/python simulation/inspect_trajectory.py \
  --config simulation/config/cloth_simulation.yaml \
  --output simulation/results/trajectory
```

`stage_coordinates.csv` は各段階の終点と移動時間、`trajectory_top.svg` は XY 上面図、`trajectory_side.svg` は XZ 側面図。直線は経路の投影であり、移動は滑らかな補間で行う。既定設定の出力例は [trajectory_review](trajectory_review/) にある。初期布は X が −0.73〜−0.23 m、把持辺は X=−0.73 m、自由辺は X=−0.23 m。机は X=−0.20〜0.20 m。+X は机の奥、+Y は左、+Z は上で、どちらの辺が物理的に机に触れるかは変形・接触次第。既定では左右を X=0.25 m まで移動後、X=−0.10 m に引き、X=−0.08 m で解放する。これは適切な展開を保証しない。

自動計画の Viewer では赤・青・黄・マゼンタの球がそれぞれ把持左・把持右・自由左・自由右の布頂点を表す。赤の線は把持辺、マゼンタの線は自由辺で、いずれもメッシュ上の辺に沿って更新する。赤・青の薄い直線は左右の予定経路、濃い線は移動履歴（直近約100点）。画面左上に段階を表示する。`P` で一時停止／再開、`R` で初期状態から再実行する。自動実行はリセット前の途中結果を保存しない。

## 手動で動かし、記録を再生する

```bash
simulation/.venv/bin/python simulation/manual_cloth.py \
  --config simulation/config/cloth_simulation.yaml \
  --output simulation/results/manual
```

Viewer にフォーカスを当てて操作する。キー１回ごとに目標を変え、各把持点は既定で最大 0.05 m/s で目標に近づく。`--max-speed` と `--increment` で変更できる。赤・青の薄い線は現在位置から操作目標まで、濃い線は移動履歴。表示の `MANUAL`、`PAUSED`、`RELEASED` が現在状態を表す。

| キー | 操作 |
|---|---|
| `W` / `S` | 両点を +X（奥） / −X（手前）へ |
| `E` / `D` | 両点を上 / 下へ |
| `A` / `F` | 両点の間隔を広げる / 狭める |
| `X` | 両把持を解除。解除後の再把持は不可 |
| `P` | 一時停止 / 再開 |
| `R` | 現在の記録を保存し、初期状態に戻す |
| `K` | 現在までの記録を保存 |

間隔は 0.02 m 以上、自然幅の 1.05 倍以下に制限する。個別の左右操作は未対応。終了時にも記録する。記録は既存ファイルを上書きせず `manual_001.json` のように連番で作られる。各物理ステップの時刻・左右位置・把持状態と全設定を保存するため長時間では大きくなる。途中の `K` 保存はその時点までの全履歴を保存する。

```bash
# 記録に含まれる設定を使う。--config は指定しない
simulation/.venv/bin/python simulation/manual_cloth.py \
  --replay simulation/results/manual/manual_001.json
# GUI なしの再生検証
simulation/.venv/bin/python simulation/manual_cloth.py \
  --replay simulation/results/manual/manual_001.json --headless
```

再生 Viewer の `P` は停止／再開、`R` は記録の先頭から再生。データは各ステップの入力として再適用する。`samples` から時刻・把持点 XYZ・把持状態を抽出できるが、手動軌道は MuJoCo ワールドの把持点であり、G1 の手首経由点や安全な実機軌道ではない。手首オフセット・姿勢と座標変換の同定を経ずに MoveIt に入力しない。Viewer 操作は実機を制御しない。

## 手前側に自由端を掛ける経路

`manual_006.json` の手動操作をもとに、短い停止をまとめ、初期・下降後・途中・解放前の待機を残した候補を追加した。左右の位置を smoothstep で補間し、各点の最大速度を 0.05 m/s 以下に抑える。左・右とも Y は ±0.30 m、X/Z は次の経由点を通る（m、MuJoCo ワールド）。

| 経由点 | X | Z | 到着後の待機 [s] |
|---|---:|---:|---:|
| 手前へ接近 | −0.21 | 1.10 | 2.166 |
| 自由端を下げる | −0.21 | 0.90 | 1.700 |
| 奥へ移動 | 0.15 | 0.90 | 4.033 |
| 解放位置 | 0.21 | 0.90 | 2.984 |

初期待機 1.334 秒の後に移動し、解放後は 8.515 秒計算する。経由点の詳細は [near_edge_candidate.yaml](config/near_edge_candidate.yaml)。比較結果・図は [trajectory_analysis](trajectory_analysis/README.md) を参照。

```bash
# 従来方式（既定）
simulation/.venv/bin/python simulation/simulate_cloth.py --config simulation/config/cloth_simulation.yaml --headless --motion original --output simulation/results/original
# 手前側を使う方式。GUI 表示は --headless を外す
simulation/.venv/bin/python simulation/simulate_cloth.py --config simulation/config/cloth_simulation.yaml --headless --motion near-edge --output simulation/results/near_edge
# 元記録を再評価し、軌道・時系列の SVG と CSV を生成
simulation/.venv/bin/python simulation/analyze_recording.py --record simulation/results/manual/manual_006.json --output simulation/results/manual_006_analysis
# near-edge の出力 trajectory.json を同じ方法で再評価できる
simulation/.venv/bin/python simulation/analyze_recording.py --record simulation/results/near_edge/trajectory.json --output simulation/results/near_edge_analysis
```

この候補は記録中の布・机・シミュレーション設定と同一の構成でのみ動作する。異なる設定の場合はハッシュの不一致で停止する。GUI 表示時は記録を再生した後、headless の物理評価をもう一度行う。記録と候補の比較は、同じ物性の１回ずつに限定される。どちらも伸び警告があり、実布・実ロボットでの成功を意味しない。

## 固定ベース G1 による到達性の予備検証

**Phase 1–2 の運動学的な試験段階**。手と布は接続していない。位置 IK の可否と有限個の関節姿勢における接触を確認するだけで、動力学的な追従、布の保持・解放、安定性、手首姿勢、全経路の無衝突を保証しない。G1 実機、ROS、MoveIt は操作しない。

### モデルの準備

研究室で使う `g1_description/g1_29dof_rev_1_0_with_inspire_hand_DFQ.urdf` とその `meshes/`、`g1_moveit_config/config/g1_inspire_dfq.srdf` を、リポジトリ外の既存ワークスペースから読み取る。手指を含む URDF はローカルの `mqcmd196/unitree_ros` の commit `7518fdd86de309ae67ba336717740d58d5cc7d85`、SRDF は `jsk-ros-pkg/g1_ros` の commit `02fc62839d400e847687a657535a253e0e0ec5e4` を使用した。前者は Unitree の BSD 3-Clause、後者も BSD 3-Clause ライセンスを確認した。29自由度本体と Inspire DFQ ハンドの URDF だが、実機との形状・関節・ハンドの一致は未検証。ソース自体と大きなメッシュはこのリポジトリへコピーしない。

他の PC では上記のリビジョンをそれぞれ別ディレクトリに取得し、`config/g1_cloth_simulation.yaml` の `model.description_dir` と `model.srdf` を編集する。たとえば、既存作業を上書きしない空ディレクトリに次のように取得できる：

```bash
mkdir -p ~/external/g1_models
cd ~/external/g1_models
git clone https://github.com/mqcmd196/unitree_ros.git
git -C unitree_ros checkout 7518fdd86de309ae67ba336717740d58d5cc7d85
git clone https://github.com/jsk-ros-pkg/g1_ros.git
git -C g1_ros checkout 02fc62839d400e847687a657535a253e0e0ec5e4
```

取得先やリビジョンの利用条件・ライセンスは各リポジトリでも確認する。参考：Unitree の [G1 description](https://github.com/unitreerobotics/unitree_ros/tree/master/robots/g1_description)、[unitree_mujoco](https://github.com/unitreerobotics/unitree_mujoco)、[MuJoCo Menagerie G1](https://github.com/google-deepmind/mujoco_menagerie/tree/main/unitree_g1)。Menagerie モデルと公式 MuJoCo モデルは今回は採用・動作検証していない。

### 起動と操作

```bash
# fuwa ディレクトリから。布なし、元経由点の位置 IK と衝突点検
simulation/.venv/bin/python simulation/simulate_g1_cloth.py --headless --waypoints --multistart 12
# 布・机・固定 G1 を同時表示（布は手に接続されない）
simulation/.venv/bin/python simulation/simulate_g1_cloth.py --scene cloth
# 布なしで手動位置 IK を試す
simulation/.venv/bin/python simulation/simulate_g1_cloth.py --scene arms
```

GUI は運動学的プレビューであり、IK 成功後に関節姿勢を直接変更する。物理追従試験ではない。`W/S` は両点の X、`E/D` は Z、`A/F` は Y 間隔を各 2 cm 変更、`P` は操作の停止／再開、`R` は初期状態へ戻す、`K` は現在までに成功した目標・関節姿勢を `simulation/results/g1_manual/` に保存。赤が要求目標、緑が実際の手の site。失敗時は直前の姿勢を維持しログを出す。`X` は未接続のため解除できない。手動記録の物理再生も未実装。

### 設定と制約

既定の机は幅 0.60 m、奥行 0.40 m、高さ 0.75 m、厚さ 0.03 m、中心 XY=(0,0)。布は幅 0.60 m、長さ 0.50 m、質量 0.10 kg。初期布中心は (−0.48, 0, 1.10) m、把持辺 X=−0.73 m、自由辺 X=−0.23 m。すべて仮値。[cloth_simulation.yaml](config/cloth_simulation.yaml) と [g1_cloth_simulation.yaml](config/g1_cloth_simulation.yaml) で編集する。既定で pelvis は (−0.50, 0, 0.79286) m、yaw 0。足首の衝突球から床高さを算出し、1 mm の隙間を設ける。机の手前端と pelvis X の距離は 0.30 m。`base_x_m` を指定すれば距離設定の代わりにワールド X を直接指定できる。腰・下半身・指の関節は URDF のゼロ姿勢で固定し、腕の初期関節角のみ設定できる。左右の palm ローカル座標での把持点オフセットは仮の `[0.03, 0, 0]` m で、較正値ではない。ワールドの +X は奥、+Y は左、+Z は上。pelvis と手首・palm の変換はモデルの FK で計算し、把持点を手首と同一視しない。

位置のみの減衰最小二乗 IK を両腕一緒に解く。関節範囲でクリップし、一回の更新量を制限する。失敗時は元の関節姿勢を返す。終点とその間の関節補間 31 点を接触判定し、SRDF にある194件の既知の衝突除外を反映する。離散検査のため中間での干渉はあり得る。URDF の pelvis には衝突形状がなく、他にも簡略化・欠落した形状があり得る。衝突なしはモデル上の結果に限る。IK の非収束は真の到達不能の証明ではなく、初期姿勢・冗長性・机位置・把持オフセット・手首姿勢も含めた再検討が必要。

既定位置の元初期把持点は肩と胴体の衝突として拒否。接近・下降の２点は位置誤差 3 mm 未満の解が得られたが、奥側移動・解放点はこの初期値から収束しなかった。別途、固定乱数種42で各点につき最大12個の独立した初期姿勢を試すと、元初期把持点は衝突を検出しない位置解が１つ見つかったが、設定された初期姿勢からその解への経路は確認していない。奥側２点は初期衝突のない試行でも未収束。0.10 m に近づけた比較では奥側の誤差は減ったものの、下降で肩と胴体が干渉した。詳細は [g1_analysis](g1_analysis/) の JSON。これらの結果は元の初期点を含む一連の軌道が成立したことを意味しない。

次は実機の机・手・取り付け位置の測定、完全な衝突形状と関節限界の確認、複数初期値と位置・姿勢 IK、細分化した全経路の検証が必要。布の初期配置を変更する場合は別条件として再評価する。成功経路が得られた後も、制御器による物理追従、手と布の解除可能な接続、把持力、布の伸び、床・机との干渉、バランスの確認が必要。MoveIt に移すには実測の world→pelvis、把持点→手首の変換と手首姿勢を決め、計画シーン・関節制限を検証して別途計画する。自動変換や実機指令は実装していない。

## 配置の検討・可動域のサンプリング

```bash
# 結果図、全点の IK 結果と各経由点の誤差・接触を生成
simulation/.venv/bin/python simulation/g1_workspace.py \
  --config simulation/config/g1_cloth_simulation.yaml \
  --workspace simulation/config/g1_workspace.yaml \
  --alternative simulation/config/g1_alternative_path.yaml \
  --output simulation/results/g1_workspace
```

`left_position.svg` / `right_position.svg` は片腕だけを動かし他方を初期姿勢に保った XZ 標本、`both_position.svg` は両手の Y 間隔を一定にした標本。`*_pose.svg` は位置と手の姿勢の両方を指定する場合。緑は初期関節姿勢から解と31点の関節補間が得られた点、赤は検出された衝突、灰色は局所 IK の未収束。青線は布だけの既存経由点で、実現可能性を表さない。図はそれぞれ有限個の点であり、到達可能領域の境界や全経路の安全性を示すものではない。

`g1_workspace.yaml` で XZ 範囲・分解能・手の間隔・距離・姿勢許容差を変更できる。姿勢付き IK の目標は既定で各 palm の初期ワールド姿勢。必要なら `left_orientation_wxyz` と `right_orientation_wxyz` にワールド座標の単位 quaternion `[w,x,y,z]` を指定できる。把持姿勢は未較正。位置のみの IK は姿勢を拘束しない。`waypoint_errors.csv` は各距離・各経由点の位置誤差、姿勢付きの場合の姿勢誤差、位置のみの場合は指定基準姿勢からの偏差、検出された接触リンクを示す。未収束時の誤差は探索中の最良値で、衝突のない解とは限らない。独立評価は各点を初期姿勢から個別に試し、連続評価は前点の解から次を試す。連続評価は失敗時にそこで止める。

試行した机手前端から pelvis までの距離 0.10、0.15、0.20、0.25、0.30、0.35 m の各条件で、既存４経由点の独立評価は位置のみ・姿勢付きとも 2/4 成功した。連続評価は 0.10 m の位置のみが 1/4、その他は 2/4 で停止した。0.10 m の位置のみでは２点目への補間中に肩と胴体の接触を検出した。これらは単一初期姿勢からの局所 IK による結果で、別解の存在は否定できない。全データと図は [g1_workspace_analysis](g1_workspace_analysis/) にある。

仮の代替案 [g1_alternative_path.yaml](config/g1_alternative_path.yaml) は pelvis 距離 0.10 m、手の間隔 0.60 m、手の初期姿勢を維持し、XZ = (−0.21, 1.10) → (−0.21, 0.90) → (−0.10, 0.90) → (0.00, 0.90) m とする。各区間の関節補間31点では接触を検出せず、４点の位置・姿勢 IK が許容範囲に入った。`alternative.json` と `alternative_workspace.svg` を参照。これは仮の**運動学的候補**であり、布が机手前に掛かるか、机上で展開するか、実機が姿勢を維持できるかは不明。pelvis の衝突形状も欠けており、0.10 m は実機の推奨距離ではない。布初期把持位置・間隔・高さ・解放位置・距離は候補 YAML で変更し、都度再計算する。

### G1 Viewer の配置・手の操作

`--scene arms` または `--scene cloth` で起動し、Viewer にフォーカスする。`H` は両手→左のみ→右のみを切り替え、`W/S` は X、`E/D` は Z、`A/F` は左右方向の間隔を 2 cm 単位で調整する。手の目標は赤、実位置は緑。位置のみ IK の成功・失敗と、検出された衝突リンクを画面に表示する。

`Z/C` で pelvis の X を手前／奥に 2 cm、`1/2` で机の高さを減／増、`3/4` で奥行きを減／増、`5/6` で幅を減／増する。変更時は Viewer とモデルを再生成し、現在の腕角を引き継ぐ。`K` は現在の両手の目標・実位置、全腕関節角、机・G1 の設定、ステータスと検出接触を JSON 保存する。`R` は最後のモデル再生成時の姿勢に戻す。変更は一時的であり元の YAML は書き換えない。Viewer は位置のみの運動学プレビューで、物理制御ではない。

いずれの判定も SRDF の衝突除外と URDF の形状に依存する。pelvis には衝突形状がないため、足・胴体・腰・腕と机の接触を完全には検査できない。姿勢・関節補間の有限サンプル、未較正の把持オフセット、固定ベース、布なしの結果であり、布接続・物理制御・実機での実行には使用できない。
