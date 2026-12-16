# G1のテーブルクロス展開（ローカル検証、2026-12-16）

机の手前で布を下ろし、姿勢を保った前進で28 cm、両腕と腰で23 cm進める。保持した辺の両角が机の奥端まで届いた。布自体の動きや接触は計算していない。FINISHは両角を保持して2秒静止する。布の取り外しを模擬した場合だけ腕と腰が復帰し、足元は机の前に残る。

![FINISHのRViz表示](FINISH-165.png)

[持ち上げ](LIFT-165.png)・[2回目の前進](DRAW-165.png)・[復帰](RETURN_7-165.png)

## 実測寸法と計画の前提

机は高さ0.70 m、手前幅0.60 m、奥幅0.70 m、奥行き0.50 m。布は0.56 m四方。天板厚0.03 m、机脚は幅0.04 mの角柱4本で中心を縁から0.055 m内側と仮定。pelvisは床上0.80 m、仮想高さ関節は0に固定した。直立、中立の両腕と腰、肘を曲げて前腕を前に向けた模擬初期姿勢を使う。指の指令はない。

左右とも手首yawリンクからローカルX方向に0.245 mを固定点と仮定した。URDFの開いた中指パッドを参考にした値で、布の固定具、手首姿勢、実際の指先位置はいずれも未較正。初期の両角間隔は0.297 mで布にたるみがある。PREPAREで0.54 mに広げる。腕のIKは前段の関節値から開始し、両腕に同一の腰姿勢を与え、手首の回転と関節変化を抑える。手首姿勢はIKの結果であり、固定姿勢を指定していない。

|段階|机手前まで m|把持点X（pelvis）m|手前縁基準X m|床上Z m|腰pitch目標 rad|
|---|---:|---:|---:|---:|---:|
|START|0.96|0.445|−0.515|0.895|0|
|PREPARE|0.96|0.38|−0.58|0.96|0|
|LIFT|0.96|0.38|−0.58|1.09|0|
|APPROACH|0.39|0.38|−0.01|1.09|0|
|LOWER|0.39|0.38|−0.01|0.86|0|
|DRAW|0.11|0.38|0.27|0.86|0|
|SPREAD_1|0.11|0.46|0.35|0.86|0.06|
|SPREAD_2|0.11|0.54|0.43|0.86|0.13|
|SPREAD_3|0.11|0.59|0.48|0.86|0.17|
|SPREAD / FINISH|0.11|0.61|0.50|0.86|0.195|

Y目標は左+0.27 m、右−0.27 m。腰yaw、roll目標は0。各段階の実際の計画終点は [poses.csv](poses.csv) に左右別に収録した。把持点・手首位置はpelvis座標のm、手首姿勢は同座標のxyzw、腰はrad。base_xは開始位置からの累積前進量。復帰7区間は展開時の関節目標を逆順にたどるよう最終配置で新たに計画した。

## 布単体軌道との比較

simulation/config/near_edge_candidate.yaml の机手前基準で、接近後−0.01 m、前方移動後+0.35 m、終了+0.41 m。机上高さは接近時0.35 m、下降後0.15 m。今回は−0.01、+0.35、+0.50 m、机上高さ0.39、0.16 m。元の下降後の移動0.42 mを0.51 mに延ばし、机の奥行きの差を補った。保持幅は0.60 mから0.54 mへ変更した。元の速度・待機時間や布の成功判定は引き継いでいない。

以前の探索では接近の途中でFK偏差を超過し、再配置案は手首の前進量が数cmに留まった。今回もオフセット0.22 mでは遠い目標でIK残差が大きく、0.245 mでも手前距離0.12 m・天板上0.06 mの奥端は約0.05 mの残差があった。天板上0.19 mで成立後、距離を0.11 mにして元の高さに近い0.16 mを採用した。布を机に置き切るには自由端の挙動と取り外し時の落下を別途確認する必要がある。

## 検証結果とデータ

- [trajectory.cdr](trajectory.cdr) は17関節のDisplayTrajectory。ローカル専用の both_arms_with_waist_fixed_pelvis で計画した。前進と保持時間は [sequence.json](sequence.json) にある。config.yaml が動作指定、measured.yaml は読み込み元の寸法・制限、run.json は実行モード。動作指定のoffsets、spacing_m、各時点の机位置が優先される。
- MoveItの計画終了状態を引き継ぎ、時間を6倍、速度を1/6、加速度を1/36にした。全軌道点を含む152状態で全身の状態有効性とFKを検査。最大直線偏差16.4 mm（上限30 mm）、最大把持間隔556.1 mm。前進は57点と29点、間隔1 cm以下で机・机脚を更新し、静止姿勢の全身衝突を検査した。各前進後に机を読み戻した。離散検査のため連続時間での無衝突保証はない。
- [mock.log](mock.log) はGenericSystemとupper_body_controllerによるExecuteTrajectoryの記録。14区間すべて成功。保存回の最大終点差は約0.0000391 rad。別の再計画でも14区間が成功した。前進区間は幾何更新のみで実時間の歩行待ちはない。
- [full_group/trajectory.cdr](full_group/trajectory.cdr) は研究室用と同名の both_arms_with_waist で仮想高さ関節を含む18関節をローカル計画した結果。全14区間、最大偏差16.3 mm。実行していない。初回は高さ関節加速度が許容値を超えた。出力検査を維持し、要求の高さ目標と経路の許容幅を1e−10 mに狭めた。計画上の最大高さ変位は1e−10 m未満。どちらのCDRも保存後に全区間の関節位置の連続性を確認した。
- URDFの足裏衝突形状は各足4球。直立時の足メッシュ前端はpelvis前方約0.142 mで、最終位置では約0.032 mが天板の下に入る。足の外側は中心線から約0.156 m、仮の前脚内側は0.225 m。実際の足運び・遊脚・横桟・張り出し・布と脚の干渉は未検証。実際の机に合わせて必ず再計測する。

## ローカル再現

fuwa直下で各端末の冒頭に次を実行する。スナップショットとg1_rosを含むJazzy環境が必要。別の配信元や古い模擬環境が同じドメインにないことを確認する。

```bash
unset ROS_STATIC_PEERS
export FUWA_LOCAL_DOMAIN_ID=165
source tools/setup_environment.bash local ~/semi_ws/install/setup.bash
```

保存結果を見る場合は次の2行を別端末で実行する。MoveItは不要。終了はCtrl-C。専用のTFとjoint_statesだけを使う。線は把持点の段階終点を結んだガイド、丸は手首に固定した点。机を固定してロボット全体を平行移動させる。表示速度0.10 m/sは歩行指令ではない。

```bash
rviz2 -d config/spread_walk.rviz
python3 tools/view_saved_spread.py results/g1_walk_spread --once --speed 1
```

再計画する場合は別端末で次を起動し、コントローラの起動完了を待つ。標準のMoveIt画面も使う場合はrviz引数をtrueにする。

```bash
ros2 launch ./launch/g1_local_moveit.launch.py rviz:=false
```

以下は模擬環境専用。既存出力先は上書きしない。再実行時は新しい出力先を指定する。標準グループの計画、模擬実行の順に示す。

```bash
python3 tools/setup_local_scene.py --walk config/spread_walk.yaml
python3 tools/g1_evaluate_candidate.py --walk config/spread_walk.yaml --output /tmp/g1-full-plan --full-group --mock-cloth-removed
python3 tools/g1_evaluate_candidate.py --walk config/spread_walk.yaml --output /tmp/g1-mock-run --execute-mock --mock-cloth-removed
```

--mock-cloth-removed はFINISH後に取り外したと仮定する指定。省略時はFINISHで終了する。実行途中で停止した場合やFINISHで終えた場合は中立開始を満たすため模擬launchを再起動する。--execute-mockを省くと計画のみ。保存軌道を再送せず毎回再計画する。

## 研究室への移行

1. 研究室で許可された計画環境のURDF、SRDF、関節制限、机・床・障害物、実測の固定点とpelvis高さを確認する。config/spread_measured.yaml と config/spread_walk.yaml のコピーで寸法とoffsetsを更新する。机中央Yと進行方向を合わせる。登録済みの床、台形天板、机脚のIDは floor、measured_spread_table、spread_assumed_legs。机脚は実測形状を登録する。ローカルのシーン書き換えツールを研究室で使わない。
2. 各停止位置で現在の関節状態と机を再観測し、Planning Sceneを更新する。下記は先頭段階の計画例。--near-m は実測値に置き換える。--configには寸法と制限を、--walkには保持位置と姿勢の設定を渡す。机の照合に失敗したら登録形状・座標を確認する。後続区間では実際の直前姿勢から次の段階だけを計画する。

```bash
python3 motion/g1_measured_spread.py --config config/spread_measured.yaml --walk config/spread_walk.yaml --plan-stage PREPARE --near-m 0.96
```

3. 一連の計画・実行は [SPREAD_EXPERIMENT.md](../../SPREAD_EXPERIMENT.md) の `motion/g1_spread_sequence.py` を使う（以下は当時の記述）。この入口は計画専用。PREPARE、LIFT、前進・停止、LOWER、前進・停止、SPREAD_1～3、SPREADの順で、停止誤差、手首方向、全身と周囲の余裕を毎回確認する。前進はg1_rosのgear_sonic_interfaceにある既存の身体座標系 /cmd_vel と停止確認を使う想定。距離は実測フィードバックが必要。一定時間の速度指令で距離を保証できない。今回のコードから歩行指令は出さない。
4. gear_sonic_controllerは両手首と胴体のFK目標を保持するが、実関節角はポリシーで変化する。仮想高さは既定0.789 mに関節値を加える仕様で、今回の床上0.80 mは幾何の近似。実測に合わせて再計画する。実機ではupper_body_controllerとの同時使用を避け、研究室側のコントローラ構成、実測追従、停止手段、転倒防止、周囲の退避を確認する。
5. 実機実行には別途許可と段階ごとの確認が必要。保存CDRの直接実行は禁止。既存の実行時の開始状態・シーン・関節範囲・コントローラ・対話確認を保った実機側の統合が残る。初回は布なしで確認し、布ありでは終端保持後に取り外しを人が確認する。復帰は事前に保存した実姿勢と現在の机配置で g1_return_bimanual.py の計画を確認し、必要なら段階的に戻す。実機やGEAR Sonicは今回起動していない。
