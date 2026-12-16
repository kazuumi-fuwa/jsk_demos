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

`g1_workspace.yaml` で XZ 範囲・分解能・手の間隔・ワールド Y 中心・距離・姿勢許容差を変更できる。姿勢付き IK の目標は既定で各 palm の初期ワールド姿勢。必要なら `left_orientation_wxyz` と `right_orientation_wxyz` にワールド座標の単位 quaternion `[w,x,y,z]` を指定できる。把持姿勢は未較正。位置のみの IK は姿勢を拘束しない。`waypoint_errors.csv` は各距離・各経由点の位置誤差、姿勢付きの場合の姿勢誤差、位置のみの場合は指定基準姿勢からの偏差、検出された接触リンクを示す。未収束時の誤差は探索中の最良値で、衝突のない解とは限らない。独立評価は各点を初期姿勢から個別に試し、連続評価は前点の解から次を試す。連続評価は失敗時にそこで止める。

試行した机手前端から pelvis までの距離 0.10、0.15、0.20、0.25、0.30、0.35 m の各条件で、既存４経由点の独立評価は位置のみ・姿勢付きとも 2/4 成功した。連続評価は 0.10 m の位置のみが 1/4、その他は 2/4 で停止した。0.10 m の位置のみでは２点目への補間中に肩と胴体の接触を検出した。これらは単一初期姿勢からの局所 IK による結果で、別解の存在は否定できない。全データと図は [g1_workspace_analysis](g1_workspace_analysis/) にある。

仮の代替案 [g1_alternative_path.yaml](config/g1_alternative_path.yaml) は pelvis 距離 0.10 m、手の間隔 0.60 m、手の初期姿勢を維持し、XZ = (−0.21, 1.10) → (−0.21, 0.90) → (−0.10, 0.90) → (0.00, 0.90) m とする。各区間の関節補間31点では接触を検出せず、４点の位置・姿勢 IK が許容範囲に入った。各点の palm 姿勢のみを検査し、補間中の手の姿勢や両手間距離は保証していない。`alternative.json` と `alternative_workspace.svg` を参照。これは仮の**運動学的候補**であり、布が机手前に掛かるか、机上で展開するか、実機が姿勢を維持できるかは不明。pelvis の衝突形状も欠けており、0.10 m は実機の推奨距離ではない。布初期把持位置・間隔・高さ・解放位置・距離は候補 YAML で変更し、都度再計算する。

### G1 Viewer の配置・手の操作

`--scene arms` または `--scene cloth` で起動し、Viewer にフォーカスする。`H` は両手→左のみ→右のみを切り替え、`W/S` は X、`E/D` は Z、`A/F` は左右方向の間隔を 2 cm 単位で調整する。手の目標は赤、実位置は緑。位置のみ IK の成功・失敗と、検出された衝突リンクを画面に表示する。

`Z/C` で pelvis の X を手前／奥に 2 cm、`1/2` で机の高さを減／増、`3/4` で奥行きを減／増、`5/6` で幅を減／増する。変更時は Viewer とモデルを再生成し、現在の腕角を引き継ぐ。`K` は現在の両手の目標・実位置、全腕関節角、机・G1 の設定、ステータスと検出接触を JSON 保存する。`R` は最後のモデル再生成時の姿勢に戻す。変更は一時的であり元の YAML は書き換えない。Viewer は位置のみの運動学プレビューで、物理制御ではない。

いずれの判定も SRDF の衝突除外と URDF の形状に依存する。pelvis には衝突形状がないため、足・胴体・腰・腕と机の接触を完全には検査できない。姿勢・関節補間の有限サンプル、未較正の把持オフセット、固定ベース、布なしの結果であり、布接続・物理制御・実機での実行には使用できない。

## 実測環境の固定ベースプレビュー

`config/g1_measured.yaml` と `config/cloth_measured.yaml` は既存設定を変更せず追加した。転送先 `~/g1_hardware_data/` の 29DOF Inspire DFQ URDF・メッシュと `g1_moveit_config/config/g1_inspire_dfq.srdf` を利用する。別の場所に配置した場合は前者の `model.description_dir` と `model.srdf` を変更する。転送された `hardware_snapshot/g1.urdf` と `g1.srdf` は実機側の記録であり、このプレビューの入力ではない。転送元の simulation と手元の差分は主に手元で変更済みの workspace の手の Y 中心と関連設定・図であり、上書きしていない。

```bash
# fuwa ディレクトリで実行。GUI が必要
simulation/.venv/bin/python simulation/simulate_g1_cloth.py --config simulation/config/g1_measured.yaml --scene cloth
# GUI なしでモデル読み込みと初期接触を表示
simulation/.venv/bin/python simulation/simulate_g1_cloth.py --config simulation/config/g1_measured.yaml --scene cloth --headless
```

机中心は `table.position`、pelvis と手前端の水平距離は `robot.near_edge_distance_m` で変更できる。`base_x_m` を設定した場合は絶対 X が優先される。机は左右対称の台形と仮定し、手前幅 0.60 m、奥幅 0.70 m、奥行 0.50 m、上面高さ 0.70 m の凸メッシュを表示と衝突に使用する。厚さ 0.03 m は仮値。布は 0.56 m 四方、pelvis は高さ約 0.80 m。布の初期位置は衝突回避のため仮に高くしており、手とは接続されていない。物性、把持オフセット、机との距離は未測定。足裏と床の位置も出力する。Viewer は静的な運動学プレビューで、動的な布の展開を確認するものではない。

左腕７関節は `hardware_snapshot/left_home_manual.json` の値を設定に記載した。右腕・腰・脚・指はこの左腕記録に含まれずゼロを仮定する。別時刻の `joint_states.yaml` には各部の値があるが、同時姿勢とは限らず、指の値の有効性も未確認のため混用していない。下半身・腰・指は固定、腕だけが可動。初期接触の `initial_contacts` は従来のロボット自己・机判定、`all_initial_contacts` は布と床を含む MuJoCo の全接触を示す。接触検出はモデルの形状と除外設定に依存する。台形での既存の矩形被覆率評価や既存経由点は実測環境用に再設計しておらず、利用しない。

次の腰込み IK には腰３関節をモデルに残し、腕と腰を共通の自由度として Jacobian・制限・衝突補間を拡張し、固定 pelvis 高さを維持する必要がある。実機の MoveIt 解に含まれた仮想 `pelvis_height_joint` は実機到達距離を保証しない。腰を含む実機動作は未確認であり、姿勢・把持座標・衝突形状・姿勢保持を別途検証する。

## 腰を含む手首ワークスペース解析（Phase 2）

```bash
# 実測机・固定 pelvis（高さ 0.80 m）、実機比較と格子探索
simulation/.venv/bin/python simulation/g1_waist_analysis.py \
  --output simulation/results/g1_waist_analysis
# 机手前端から pelvis までの距離を変更する例
simulation/.venv/bin/python simulation/g1_waist_analysis.py \
  --distance 0.20 --output simulation/results/g1_waist_analysis_020
# 代表解：青=設定初期手首位置、赤=目標、緑=計算手首位置
simulation/.venv/bin/python simulation/g1_waist_analysis.py \
  --preview simulation/results/g1_waist_analysis/results.json --mode arm_with_waist_pitch
```

Viewer の `--mode` は `arm_only`、`arm_with_waist_pitch`、`arm_with_waist`。 `--side left|right`、`--task position|pose`、`--dataset moveit|workspace` で成功点の中から最も前方の点を選ぶ。該当する成功点がなければ表示せずエラーにする。`moveit` は左腕のみ。プレビューは関節姿勢を直接設定し、物理運動や実機指令を行わない。

[設定](config/g1_waist_analysis.yaml) の座標は pelvis 基準。実機比較の目標は MoveIt 記録と同じ `left_wrist_yaw_link` 原点を使う。quaternion は入力の xyzw を正規化して pelvis からワールドへ変換する。格子は左右の Y を鏡映し、姿勢目標は両腕とも同じ pelvis 座標の quaternion とする仮条件。位置のみと姿勢付きは別々に記録する。比較の机手前距離は仮の 0.30 m で、実機の計画シーンとの一致は未確認。

腕７関節と指定された腰０／１／３関節について、位置・姿勢 Jacobian の減衰最小二乗法を解き、URDF の関節範囲内に制限する。腰を含める場合も pelvis は動かず、仮想高さ関節は存在しない。各点は設定初期姿勢と固定乱数種の複数初期値で探索する。解から設定初期姿勢への直線的な関節補間を31点で検査し、モデルの自己・机衝突を除外したものを成功とする。乱数初期値からの経路を実行可能と見なすのではなく、常に設定初期姿勢から解への補間を検査する。`results.json` には全試行と誤差、関節値、検出接触を保存する。失敗時の誤差・関節値は探索中の候補であり、衝突情報は未収束の全空間を検査したことを意味しない。SVG の XZ は Y 固定、XY は Z 固定。3D 図は成功点の斜投影で、空白は未到達の証明ではない。

`simultaneous` 行は両手首に対する単一 Jacobian と共有腰関節を使った位置のみの予備IKである。手首間0.56 mは布把持点間距離を保証しない。左腕の初期角以外は測定されておらずゼロを仮定し、脚と指は固定。実機側の腰込み MoveIt 解には仮想 pelvis 高さの変化が含まれるため条件は一致しない。有限点・有限初期値の結果は最大到達距離や連続経路の保証ではなく、布との接続、手首と把持点の変換、動力学、姿勢保持、実機安全性は未評価。

## インタラクティブ手首IK GUI

```bash
# fuwa ディレクトリから。MuJoCo Viewerと操作パネルの2ウィンドウを開く
simulation/.venv/bin/python simulation/g1_interactive.py
```

`Arm` と `Waist mode` を選び、`IK` を `position` または `pose` にする。XYZはpelvis基準のm、Roll/Pitch/Yawはpelvis基準のradで、固定軸の `Rz(yaw) Ry(pitch) Rx(roll)`。値を入力して `Solve IK` を押す。赤球が目標、緑球が現在の手首リンク原点。目標と手首のRGB軸はそれぞれXYZ方向で、目標の軸を長く描く。`Set target to wrist` は選択中の手首の現在位置・姿勢を入力欄に設定する。腕を切り替えたときも同様に目標を更新する。

`Distance` を編集して `Apply distance` を押すと机手前端からpelvisまでの水平距離を変更し、Viewerを再生成する。新配置で現在のロボット姿勢に衝突がある場合は変更しない。`Reset pose` は設定初期姿勢に戻す。`Add waypoint` は入力された目標と、その時点で実際に保持している腕・腰の関節姿勢を記録する。IK失敗後に記録する場合、目標と保持姿勢は一致しない。`Save JSON` / `Load JSON` で保存・読込、`Replay waypoints` で関節姿勢を順番に補間表示し、`Stop replay` で停止する。ロード・再生時には関節範囲、距離の一致、各区間の31点の衝突を検査し、不適合なら停止する。保存した距離と異なる配置では再生できない。

結果欄は現在保持している姿勢の位置・姿勢誤差と、探索中の候補誤差を区別して表示する。位置のみIKでも姿勢誤差は参考表示であり成功条件ではない。未収束時に衝突情報が空でも、全経路が無衝突であることを意味しない。失敗時は直前の姿勢を維持する。数値欄による操作であり、目標のマウスドラッグは未対応。布は手に接続しておらず、Viewerは運動学的なプレビューである。衝突の連続性、制御器・動力学、実機の安全は保証しない。

姿勢の検証では、左右の手首リンク原点のFKを同一姿勢のIKへ戻し、各腰モードで成功することをテストする。回転誤差と並進・回転Jacobianは数値微分と比較する。実機の腰・左腕の関節原点・軸・位置範囲とSRDF衝突除外は、取得したスナップショットと使用モデルで比較した範囲では一致した。ただし実機の仮想pelvis高さ、残りの初期姿勢、計画シーン、解法・衝突形状と探索条件の差は残るため、姿勢付き比較で解が得られなかった原因は確定していない。

## 布単体の成功軌道をG1に適用する

```bash
# 机手前端からpelvisまで0.50 mの例。計算結果を保存してViewerを開く
simulation/.venv/bin/python simulation/g1_trajectory_replay.py --distance 0.50 \
  --output simulation/results/g1_trajectory_replay/distance_050.json
# GUIなしで計算する場合
simulation/.venv/bin/python simulation/g1_trajectory_replay.py --headless --distance 0.50 \
  --output simulation/results/g1_trajectory_replay/distance_050.json
```

Viewerでは `P` が一時停止／再開、`R` が先頭から再生、`L` が繰り返しの切替。開始時は設定初期姿勢から最初の把持点まで3秒で補間する。灰色は旧環境の元軌道、黄色は実測環境に変換した目標、緑は成功標本のG1把持点、赤球は最初の失敗目標。失敗以降はIKを試さず、最後の成功姿勢で停止する。末尾で数秒停止した後、繰り返しが有効なら初期姿勢から再生する。

使用する軌道は [near_edge_candidate.yaml](config/near_edge_candidate.yaml)。`waypoint_trajectory.generate` が旧設定から生成する、元記録 `simulation/results/manual/manual_006.json` を簡略化した布単体の成功軌道である。元記録の旧環境での被覆率は98.64%、簡略軌道は98.28%。伸び警告があり、実測環境やG1での被覆率ではない。`trajectory_review/` は別の旧既定軌道の図。手動記録は1 msごとのMuJoCoワールド座標・左右の把持状態を持ち、簡略軌道も同じ座標系と旧設定ハッシュを使用する。

寸法変換は机の手前端を基準にする。Xは手前側を布長の比 0.56/0.50、机上側を机奥行の比 0.50/0.40 で拡縮し、Yは机中心から布幅の比 0.56/0.60 で拡縮する。Zは天板の高さ差 -0.05 m を加える。この変換は仮定であり、実機の布や台形天板で元の結果を再現する保証はない。

IKは0.5秒ごとの標本で両腕と共有腰3関節を一緒に解き、前の成功解を次の初期値にする。最初のみ複数初期値を試すが、各解までの経路は必ず現在姿勢から31点で衝突検査する。掌の把持site位置に対する位置のみのIKで、手首原点とは異なる。掌フレームのオフセット `[0.03, 0, 0]` m は未較正の仮値。pelvisは高さ0.80 mに固定し、URDFの関節制限と自己・机衝突を使用する。`--period` は標本間隔、`--seed-count` は最初の点の探索数を変更する。関節補間を描画するため、標本間の把持点が元軌道を正確に追従する保証はない。

出力JSONには全標本の元・変換後座標、試行結果、成功時の関節角度・把持点・接触を保存する。成功数は試行した標本と全標本の両方を数え、最初の失敗後は `null`（未試行）とする。Viewerの布は初期配置付近に表示する静止した未接続の布で、物理ステップや解放は実行しない。ロボットと布の接触もIKの成否には含めない。実機通信や実機指令は行わない。

## G1と布を接続した物理操作プロトタイプ

```bash
# fuwa ディレクトリから。初期状態は一時停止、机手前端からpelvisまで0.40 m
simulation/.venv/bin/python simulation/g1_physical_cloth.py
# 試行前に机との距離を変更
simulation/.venv/bin/python simulation/g1_physical_cloth.py --distance 0.45
```

操作パネルと MuJoCo Viewer が開く。まず `Run / pause` で保持状態を短時間確認する。両腕７関節と腰３関節の欄は目標角 [rad] で、`Apply joint targets` がURDF関節制限、[物理用設定](config/g1_physical.yaml) の腰の制限、現在姿勢からの31点の自己・机衝突を検査する。手先目標は左右の掌の把持点の **ワールドXYZ [m]**。`Target = hands` で現在位置を欄に入れ、`Solve both-hand IK` で両腕を同時に解く。`IK: shared waist` が有効なら腰３関節を共有して解き、無効なら現在の腰角を固定する。IKには現在姿勢に近い解と腰ゼロ付近を好む正則化を使う。IKや衝突検査に失敗した場合は前の関節目標を保持する。表示中の関節欄は目標であり、実際の関節角は追従誤差を含む。

`Release left/right` は対応する布角の拘束を個別に解除する。`Reattach` は角と掌の距離が5 mm以内かつ速度が小さい場合のみ可能。`Reset` は初期状態へ戻して停止し、保存していない現在の記録を消去する。`Table distance` と `Apply distance before run` はリセット直後・停止中だけ使用でき、歩行や動作中のベース移動ではない。`Save recording` は毎物理ステップの制御入力と左右の把持状態、20 ms間隔の関節角・把持点・布頂点・指標をJSONに保存する。`Load and replay` は同じ設定の入力を初期状態から物理再生する。保存ダイアログは既存ファイルを上書きしない。記録は長時間では大きくなる。

構造は、既存 `simulate_g1_cloth.build_scene` と布の `flexcomp` を利用する。布の同じ辺にある角のbodyと左右の掌bodyを `equality/connect` で結び、関節を `position` アクチュエータで駆動して `mj_step` する。布の他の頂点は自由で、重力・机・ロボットとの接触と摩擦を計算する。接続部の接触を除外していない。初期配置は掌間距離約0.56 m、腰角ゼロで、布の両角を掌siteに一致させる。左腕の実機homeを探索の初期値に使用したが、採用した両腕角は**シミュレーション上の推定姿勢**であり実測姿勢ではない。下半身はゼロ姿勢で固定、pelvisは高さ0.80 mに固定する。

パネルは台形天板内の格子標本による被覆率、最大辺長比、掌間距離、左右拘束誤差とMuJoCoの拘束力、自己・机衝突と布・机接触数を表示する。辺長比1.1超は警告し、1.5超、ロボット衝突、数値異常で停止する。拘束力はモデル上の拘束反力の大きさで、実際の把持力ではない。0.40 m条件の短時間検証では接続直後の誤差は1 µm未満、初期拘束力は約0.10/0.21 N、1秒後の誤差は約12/11 mm、辺長比は約1.12だった。未同定の布物性、接触、剛性、ゲインによる試作値であり、実布の伸びや実機の安全性を示さない。格子評価は天板に近い布の投影面積で、接触や展開成功の証明ではない。有限標本の衝突検査も連続的な無衝突を保証しない。把持点オフセットは仮値、指による把持・バランス・歩行・実機制御は未実装。

### DFQハンドと仮想把持点

上記の物理GUIは、現在は既定で [g1_hand_grasp.yaml](config/g1_hand_grasp.yaml) の指付きモデルを起動する。以前の指固定モデルは `--physical simulation/config/g1_physical.yaml` で利用できる。

左右それぞれの `hand: open 0 — pinch 1` スライダーを設定し、`Apply hand closure` を押してから物理計算を進める。０は開いた関節目標、１は仮の把持姿勢。左右別に設定でき、他の指との交差が検出された目標は拒否する。開閉しても布の `connect` 拘束は自動解除されないため、開いた手に布が残る場合がある。`Release left/right` で個別に解除する。

掌に対する把持siteは紫で表示し、親指先端と人差し指の衝突メッシュ間に設定する。旧オフセット `[0.03, 0, 0]` m は手元の把持点ではなかった。新しい左右別オフセットと指角は幾何形状に基づく仮値で、実ハンド・布厚に較正していない。初期状態のメッシュ間隙は左約25 mm、右約20 mmであり、実際に指が布に圧力をかけている状態ではない。左右の指は軸が反転するURDFを使用し、親指中間・先端は親指Pitchにそれぞれ1.6倍・2.4倍、他指中間は近位関節に1倍で追従する `equality/joint` を追加する。拘束は柔らかいため物理動作中の追従誤差はゼロではない。初期姿勢では布角とsiteが一致し、指同士の交差と布・ロボット接触は検出されなかった。指同士の交差はSRDFの除外とは別に非同一指のメッシュ距離でも調べるが、凸メッシュ形状と有限標本に依存する。

`IK: constrain palm orientation` を選ぶと、左右各々のワールド座標Roll・Pitch・Yaw [rad] を位置と同時に指定する。回転の順序は `Rz(yaw) Ry(pitch) Rx(roll)`。`Target = hands` は位置と姿勢の両方を現在の掌siteに合わせる。チェックを外すと位置のみIKとなる。腰の範囲・正則化と両腕の共有腰は従来どおり。目標姿勢は掌のsite姿勢であり、指先個々の姿勢ではない。

初期姿勢と左右の拡大像の描画例は `simulation/results/g1_hand_grasp/` にある。腰はゼロ角、肘と手首も前の仮姿勢より小さな角度を優先したが、人間や実機での自然さは未検証。左右の把持点間隔は約0.56 m。1秒保持後の例では拘束誤差が約10 mm、最大辺長比が約1.10となり、微小な布と指の接触も生じる。接触距離が負ならMuJoCoモデル上の重なりを示し、モデルの形状・布半径の仮定に依存する。厳密な摩擦把持、実機の安全性、展開動作全体は未検証。

## 物理的な布展開の候補探索

```bash
# 既定物性の候補探索。出力は既存フォルダーを上書きしない
simulation/.venv/bin/python simulation/g1_deployment_search.py \
  --output simulation/results/my_deployment_trial
# 未較正の剛性感度試験（Young率を50,000から100,000に変更）
simulation/.venv/bin/python simulation/g1_deployment_search.py \
  --config simulation/config/g1_measured_stiffness_100k.yaml \
  --output simulation/results/my_deployment_100k
# 保存された最良候補の入力を、既存の物理Viewerで再生
simulation/.venv/bin/python simulation/g1_deployment_search.py \
  --view simulation/results/g1_deployment_verified_100k_20261216/near_short.json
```

候補と暫定判定値は [g1_deployment_search.yaml](config/g1_deployment_search.yaml)。初期保持、必要なら腰Pitch、両手の持ち上げ、前進、下降、両手解放、解放後の待機を実行する。各目標には既存の共有腰付き両腕IKを使い、前段階の実状態を次の初期値とする。候補により位置のみ／初期掌姿勢を維持、距離、手の間隔、腰角、移動距離、時間を変える。関節は位置アクチュエータを使い、IK・衝突・物理追従が失敗したら続行しない。pelvisは固定され、手指目標は把持姿勢に保持する。

便宜的な成功判定は、辺長比1.10以下、拘束誤差30 mm以下、把持指の主関節の変化0.15 rad以下、関節余裕0.02 rad以上、被覆率0.60以上、天板近傍に布頂点の75%以上、最低点が天板から10 cm以内、解放後最後の0.5秒の最大頂点速度0.05 m/s以下。被覆率は近傍布面の投影、頂点割合はメッシュ分解能に依存する。２秒の解放後観察であり、安定を永続的に保証しない。条件は研究用の暫定値で、実布の品質基準ではない。伸びと拘束誤差は毎物理ステップで監視し、指間の交差と頂点速度は有限間隔で検査する。関節速度・加速度は20 ms前後の標本であり連続的な最大値ではない。選択は成功条件を満たす候補の中で、被覆率、伸び、腰角、関節速度、拘束誤差を合わせて比較する。

通常の50,000の物性では、初期保持0.187秒で辺長比1.10を超え、候補すべてが解放前に停止した。100,000は実測に基づく値ではなく、現行モデルの感度試験である。物性を変えた結果だけで実際の布で成功すると判断できない。各候補の制御入力、20 ms間隔の全関節・把持点・布頂点・指標、把持状態を個別JSONに、段階別結果・失敗理由・最大値・解放時刻を `summary.json` に保存する。出力先を新しく指定すると結果を保持できる。実機へは接続しない。

検証済みの100,000条件では `near_short` と `close_lean_slow` が上記の暫定条件を満たし、`near_short` を選択した。元の初期布は既に平面状に広げた状態であり、初期保持1秒時の被覆率は約74.1%、解放後は約80.1%。これは折り畳んだ布を広げた試験ではない。最終頂点の約77.8%が天板近傍で、残りの一部は天板から最大約7.3 cm下まで垂れる。試行と評価の詳細は `simulation/results/g1_deployment_verified_100k_20261216/summary.json` を参照。
