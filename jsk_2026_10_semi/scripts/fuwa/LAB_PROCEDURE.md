# 研究室での実行手順（認識して拾う → 広げる、段階的に検証）

2026-12-18 作成。対象はブランチ `fuwa/develop`（`kazuumi-fuwa/jsk_demos`）。**ここに書いたものはすべて実機で未検証**で、確認したのはオフラインのテストだけ。各段階で「計画のみ → 布なしで実行 → 布ありで実行」の順に進め、うまくいかなければその段階で止める。

全体は３つのフェーズに分けて検証し、両方うまくいったら最後につなげる。

```
フェーズA（拾う）  認識 → PICK_PREGRASP → PICK_DESCEND → GRASP → PICK_LIFT
フェーズB（広げる）PREPARE →（受け渡し）→ LIFT → 歩行 → LOWER → 歩行 → SPREAD → 解放 → RAISE → 後退 → 安全姿勢
フェーズC（つなぐ）A を PICK_LIFT まで → そのまま B、または１回で --pick-from live
```

把持は２通りある。手の開閉でつかめない場合は `--grasp-mode attached` を使い、人が布を手に貼り付ける（テープなど）。この場合、つかむ・離す動作はどちらも確認文字列の入力だけで、指は動かさない。

## 当日の手順（まずここだけ見る）

2026-12-22 作成。細かい説明は 0 章以降。**実機ではまだ一度も通していない。**

| 順 | やること | 進んでよい条件 |
|---|---|---|
| 0 | 行く前：右手・吊り・担当者を聞く、研究室 PC で確認コマンド、持ち物 | `READY` と `models OK, CUDA True` |
| 1 | **ロボットを吊った状態で**、ロボット側のサービスを起動（歩行制御・ハンド・bringup・カメラが全部起動する） | ログにエラーがない |
| 2 | 吊ったまま、足が床に着く高さで机の手前 0.96 m に置き、`PART=spread tools/robot_screens.bash` | 画面が開く |
| 3 | 非常停止の担当を確認 → GEAR Sonic を有効化（ここで自分で立つ）→ 吊り具をゆるめる → Enter で再チェック | 事前チェックが合格 |
| 4 | 後半：計画だけ → 布なしで `--execute` → 布を貼って `--execute` | 1 つずつ、問題がなければ次へ |
| 5 | 右手が動くなら、手で布を握らせて引いてみる | 抜けない（抜けるなら、前半はやめる） |
| 6 | 前半：`DEPTH_SCALE=0.001 PART=pick tools/robot_screens.bash`。布なしで回転と歩行 → 布あり | 同じ順で 1 つずつ |
| 終わり | **ロボットを吊って支えてから**、サービスを止める | 止めた瞬間に全身の力が抜ける |

どの段階でも、`go` などの単語を打つまで次の動きには進まない。おかしければ、それ以外を入力して止める。危ないときは非常停止。

### 腕だけで広げる（カメラなし。まずこれ）

机の近くに立たせ、布を手に貼り、下ろす → 約 29 cm 前進 → 腕を伸ばして広げる。カメラと遠くからの歩行は使わない。**実機では未検証。** シミュレーションの様子は [close_spread.jpg](simulation/close_spread.jpg)。

| 設定 | 値 | シミュレーションで確かめた範囲 |
|---|---|---|
| 腰（pelvis）の中心から机の手前の縁まで | **0.39 m** | 0.36〜0.42 m（0.33 m 以下は計画が不合格） |
| 左右のずれ | 0 | ±3 cm |
| 机の向き | まっすぐ | ±1.5°（3° では前進したとき腰が机に近すぎて止まる） |
| 前進した後の距離 | 0.10 m | 0.08〜0.11 m |

布の仕上がりは、立つ距離 0.36・0.39・0.45 m でほぼ同じ（つかんだ端が手前の縁から 40〜42 cm、机の面積の約 8 割を覆う）。

1. ロボットを吊って支え、GEAR Sonic を有効にして立たせる。**机はロボットが立ってから寄せる**（立つときに腕が当たらないように）。後ろは 1 m 以上空ける（最後に約 0.7 m 下がる）。
2. メジャーで 0.39 m に合わせ、`<実測>` に測った値を入れる。最初は計画だけ、次に布なしで `--execute`、最後に布あり。

   ```bash
   python3 motion/g1_spread_sequence.py --mode hardware --close --grasp-mode attached --near-m <実測>             # 計画だけ（動かない）
   python3 motion/g1_spread_sequence.py --mode hardware --close --grasp-mode attached --near-m <実測> --execute   # 動く
   ```
3. 前進した後に距離を聞かれるので、メジャーで測って入れる。0.08〜0.11 m から外れていれば、差の分を歩き直すか聞かれる。

**吊ったまま、歩かずに腕だけ試す（`--no-walk`）**：上のコマンドに `--no-walk` を足すと、`/cmd_vel` を一切使わない（前進・後退なし）。机は 0.39 m のまま。布は机の手前 18 cm ほどまでしか届かない（シミュレーション）ので、腕の動きの確認用。

- **人が机を動かせば、歩く版に近い動きになる。** 伸ばす `go` の前に机を寄せ（腰から縁まで 15〜20 cm）、手前に戻す `go` の前に机を離す（70 cm 以上）。その場面で画面に「机を動かす所です」と出る。プログラムは机の動きを知らないので、隙間は目で見る。
- **脚が動かないわけではない。** 腕は GEAR Sonic（全身の制御）が動かすので、`enable_control` をした時点で脚もバランスを取ろうとして動く。足が宙に浮いていると蹴るような動きをするかもしれない。足が床に着く高さで吊り、脚の周りに人と物を置かない。
- **必ず `enable_control` → `--execute` の順。** 有効にする前に `--execute` すると、ロボットは動かないまま最後の手の目標が残り、後で有効にした瞬間にそこへ急に動くおそれがある。

**`--close` の許容**：実機では手が目標から 1〜6 cm ずれた（2026-12-22。伸ばし切ると手前に約 5 cm、下に 1〜3 cm。腰が計画ほど前に傾かない）。そのため `--close` では手の位置 15 cm・手首の向き 0.35 rad（約 20°）まで許し、前へ伸ばす動きは 1 回の `go` にまとめ、予定の 7 割以上伸びれば次へ進む（`config/spread_walk.yaml` の `close.loose_*`）。衝突検査と、両手が布の幅（または今の間隔）より 5 cm 以上離れる計画を使わない検査は残る。シミュレーションでは、手が 5 cm 届かず 2 cm 低くても机の約 68 % を覆う（ずれなしは 84 %）。

**布も机も置かずに動きだけ見る**：`--no-cloth` を足す。`held` と `open` を聞かれず、両手の間隔も検査しない。**実物の机と布は置かない**。

腕を前へ出したまま待つと肩のモーターが熱くなる（2026-12-22）。`go` は間を空けずに打ち、熱いと言われたら `safe`（6 章）。

**手で布を握る（`--grasp-mode hands`）**：テープの代わりに両手の開閉で布を持つ。`attached` を `hands` に変えるだけで、増えるのは次の所。

1. `go` で腕が上がった後に `open` → 両手が開く。**腕を下ろしたままでは開かない**（指が膝に当たる。2026-12-22）。
2. 布の角を手のひらに当てて `grasp` → 両手が閉じる。軽く引いて、持てていれば `held`、だめなら `again`（開いてやり直す）。
3. 広げた後の `open` → 両手が開いて布が離れる。手に引っかかっていないか見てから `go`。
4. 止まった後のメニューの `back` は、腕を下ろす直前に `close`（両手を閉じる）を聞く。手が低いときの `open` は、長い言葉を打たないと開かない。

画面と事前チェックは `PART=close tools/robot_screens.bash`、シミュレーションは `PART=close tools/sim_debug.bash`。立つ距離は `config/spread_walk.yaml` の `close.near_m`。

### 行く前に確かめる

1. 人に聞く：右手は動くか（12/15 のメモでは故障）。吊らずに歩かせてよいか。非常停止の担当がいるか。吊り具を使えるか（起動・停止のときに必要）。
2. 研究室 PC で次を実行する（ロボットには何も送らない）。`READY` と `models OK, CUDA True` が出れば合格。

   ```bash
   ssh leus@desktop-73b2
   cd ~/fuwa/jsk_demos/jsk_2026_10_semi/scripts/fuwa
   git status --short          # 何か出たら、ブランチを切り替える前に中身を見る
   git fetch kazuumi-fuwa      # リモートがなければ 1 章
   git switch -c fuwa/develop --track kazuumi-fuwa/fuwa/develop   # 2 回目からは git switch fuwa/develop && git pull --ff-only
   source tools/setup_environment.bash hardware ~/ros/colcon_ws/install/setup.bash
   python3 tools/preflight_check.py --mode hardware --phase fetch --offline
   HF_HUB_OFFLINE=1 ~/fuwa/.venv-grounding/bin/python3 -c "
   import torch, rclpy, cv_bridge
   from transformers import AutoProcessor, AutoModelForZeroShotObjectDetection as M
   from sam2.sam2_video_predictor import SAM2VideoPredictor as S
   d='IDEA-Research/grounding-dino-tiny'; AutoProcessor.from_pretrained(d); M.from_pretrained(d)
   S.from_pretrained('facebook/sam2.1-hiera-tiny', device='cpu'); print('models OK, CUDA', torch.cuda.is_available())"
   ```

   URDF がないと出たら、手元の PC の `~/g1_hardware_data` をコピーする。
3. 持ち物：布（56 cm 角）、机（高さ 0.70 m）、メジャー、布を手に貼るテープ。前半もやるなら、高さ 0.87 m（0.86〜0.88）で天板の下が空いた台と、滑り止め。

### 実行

1. **ロボットを吊った状態で**、ロボット側のサービスを起動する。これ 1 つで GEAR Sonic（`deploy.sh`）、ハンド、bringup（MoveIt を含む）、頭カメラが起動する（g1_ros の README の systemd の章）。

   ```bash
   ssh unitree@192.168.123.164
   systemctl is-active ros2-g1-gear-sonic-bringup gear-sonic inspire-g1    # もう active なら起動しない
   sudo systemctl start ros2-g1-gear-sonic-bringup
   journalctl -u ros2-g1-gear-sonic-bringup -f                             # 見終わったら Ctrl+C（サービスは止まらない）
   ```

   **研究室 PC では bringup を起動しない**（二重になる）。RViz は次のスクリプトが開く。サービスがロボットに入っていないときだけ、g1_ros の README の「Real robot」のとおり手で起動する。

   **止めるとき：必ず先にロボットを吊って支える。** bringup を止めると停止の指令が送られ、**全身の力が抜けて倒れる**。非常時以外、立ったまま止めない。

   ```bash
   sudo systemctl stop ros2-g1-gear-sonic-bringup gear-sonic inspire-g1
   ```
2. **後半から始める。** ロボットを吊ったまま、足が床に着く高さで机の手前の縁から約 0.96 m に置き、PC の画面のある端末で実行する。

   ```bash
   PART=spread tools/robot_screens.bash
   ```
3. 監視役が非常停止を押せることを確かめ、GEAR Sonic を有効にする（コマンドは画面に出る）。**ロボットが自分で立つのはここから。** 安定して立ったのを見てから吊り具をゆるめ、机までの距離を確かめ直す。

   後半だけの実行でも、布を持つ前に頭カメラで机を測り、**向き（`turn` で回る）→ 左右のずれ（`side` で横に歩く）**の順に直す。動くたびに測り直し、向き約 3°・左右 3 cm 以内になるまで続ける（最大 4 回）。最後に `cam` で、測った距離・左右・向きをまとめて使う。左右は 40 cm までで、それ以上は置き直す。机の両脇が画像に入っていないと左右は測れず、横には動かない。机がまったく測れないときは聞かれるので、`again`（もう一度見る）、`skip`（**直さずに**進む）、`stop` のどれかを打つ。**横歩きは実機で試していない。** 最初は布なしで、横に物がないことを見てから `side` を打つ。画面に出る向き（left / right）が実際と合っているかも先に見る。Enter で再チェックし、合格したら、表示されたコマンドを別の端末で打つ。順番は **計画だけ → 布なしで `--execute` → 布を手に貼って `--execute`**。`--near-m camera` がうまくいかなければ、メジャーの値に替える。
4. 右手が動くなら前半へ。先にロボットを動かさず、開いた手のひらに布の端を垂らして指を閉じ、引いても抜けないか試す。**抜けるなら前半はやめ、後半だけにする。**
5. 台を右 90°・約 0.80 m に置き、布を手前に 16 cm 垂らす。最初は布なしで、回転と歩行だけ試す（布がないと認識の所で止まるので、そこで `stop`）。

   ```bash
   DEPTH_SCALE=0.001 PART=pick tools/robot_screens.bash
   ```

   0.001 は、2026-11-11 の録画で床までの距離がカメラの高さとほぼ合うことを確かめた値（1.31 m と約 1.27 m）。

### 時計のずれ（何もしなくてよい）

ロボットの時計は PC と数秒ずれていることがある（2026-12-22 は約 8.7 秒進んでいた）。スクリプトは届いた `/joint_states` からずれを測り、差し引いて使うので、**時計を合わせなくてよい**。事前チェックの `clock` の行にずれが出る。topic が途切れたり遅れたりしたことは、今までどおり検査で止まる。

- 60 秒を超えるずれは差し引かない（古い録画の再生が混ざっている可能性がある）。そのときは `in the FUTURE` や `from now` の FAIL になるので、混ざっていないか確かめ、なければ両方の `date` を見る。
- カメラだけが FAIL のときは、時計ではなく通信の遅れ（2026-11-11 の録画で最大 1 秒以上）。無線なら有線にする、他の重い受信（点群など）を止める。

## 0. 役割と原則

- 操作者（コマンド入力）と監視役（非常停止をすぐ押せる位置）を必ず分ける。
- 次へ進むには、画面に出る短い単語（`go`、`walk`、`turn` など。8 章の表）を入力する。それ以外の入力はキャンセルになり、その時点で止まる。この文書にある長い確認文字列（`EXECUTE HARDWARE ...` など）もそのまま使える。
- `--execute` を付けなければ PLAN ONLY（ロボットは動かない）。
- スクリプトはすべて `scripts/fuwa` から実行する（設定ファイルを相対パスで読むため）。

## 1. 準備

**最新は常に `fuwa/develop`。** 新しい作業は別のブランチで行い、確認できたものだけを `fuwa/develop` に入れる。

このブランチは個人の fork（`https://github.com/kazuumi-fuwa/jsk_demos`）にだけある。研究室PCの `origin` は本家（jsk-ros-pkg）なので、`origin` から pull しても取れない（「最新」と表示されるだけ）。fork はリモート名 `kazuumi-fuwa` で登録して使う。

```bash
ssh leus@desktop-73b2
cd ~/fuwa/jsk_demos
git remote -v        # kazuumi-fuwa がなければ下の行で登録する（初回だけ）
git remote add kazuumi-fuwa https://github.com/kazuumi-fuwa/jsk_demos
git fetch kazuumi-fuwa
git switch fuwa/develop
git branch -u kazuumi-fuwa/fuwa/develop     # 追跡先を fork にする（初回だけ）
git pull --ff-only
git status -sb       # 1行目が "## fuwa/develop...kazuumi-fuwa/fuwa/develop" で、behind/ahead がなければ最新
cd jsk_2026_10_semi/scripts/fuwa
source tools/setup_environment.bash hardware ~/ros/colcon_ws/install/setup.bash
```

- 研究室PCに `fuwa/develop` がまだないときは、`git switch` と `git branch -u` の２行の代わりに `git switch -c fuwa/develop --track kazuumi-fuwa/fuwa/develop`。
- `git status -sb` に `ahead` や `diverged` が出たら、研究室PCにしかないコミットがある。`git log --oneline kazuumi-fuwa/fuwa/develop..HEAD` で中身を見るまで reset しない。
- `??` の未追跡ファイル（実験データ、エディタの一時ファイル）は pull の妨げにならない。

**画面と事前チェックをまとめて開く**（ロボットへの指令は送らない。次に打つコマンドを表示するだけ）：

```bash
DEPTH_SCALE=<値> tools/robot_screens.bash     # RViz・認識・監視画面を開き、事前チェックをする
PART=pick tools/robot_screens.bash            # 前半だけ / PART=spread は後半だけ（布の認識は使わない）
```

bringup と MoveIt（下の 1）は先に起動しておく。画面のある端末で実行し（ssh だけでは窓が開かない）、表示されたコマンドは別の端末で打つ。`DEPTH_SCALE` を省くと認識は起動しない（別に起動済みのとき）。Ctrl+C か `q` で、このスクリプトが開いたものだけを閉じる。

別端末で起動しておくもの（[SPREAD_EXPERIMENT.md](SPREAD_EXPERIMENT.md) の２章と同じ）：

1. GEAR Sonic 有効の実機 bringup と MoveIt（`use_gear_sonic:=true`）、MoveIt の RViz
2. 歩行するフェーズ（B・C）だけ：`ros2 service call /gear_sonic_interface/enable_control std_srvs/srv/SetBool "{data: true}"`
3. 認識するフェーズ（A・C）だけ：認識の一括起動（[README](README.md#認識の一括起動と計画)。`/cloth/corners_3d` もこれで出る）
   ```bash
   read -r -p '深度スケール [m/単位]: ' DEPTH_SCALE
   ros2 launch ./launch/perception.launch.py depth_scale:="$DEPTH_SCALE"
   ```
4. 布を置く台の衝突物は、既定（`pick.surface.estimate: true`）では認識した角から自動で作る（布の範囲＋余白 5 cm、床から布の高さまでの箱 `pick_surface_estimated`）。歩くたびに作り直す。手で置く場合は `estimate: false` にして `pick.surface_object_id` に ID を書く（ロボットが歩くと位置がずれるので `--approach` とは併用できない）。

## 2. 事前チェック（毎回、各フェーズの直前に）

```bash
python3 tools/preflight_check.py --mode hardware                  # いつもこれ（関節・MoveIt・制御・カメラ・認識を全部見る）
python3 tools/preflight_check.py --mode hardware --phase spread   # 後半だけのとき。見る項目は同じで、カメラ・布の認識・ハンドは無くても警告
python3 tools/preflight_check.py --mode hardware --phase safe     # 安全姿勢だけ使うとき
```

読み取りだけで、何も指令しない。`READY` 以外（FAIL が１つでもある）なら進まない。結果は `results/preflight/` に保存される。

| 確認項目 | 内容 |
|---|---|
| 設定 | 設定ファイル・URDF・安全姿勢（URDF の関節範囲内か）・`pick` 設定 |
| 環境 | `ROS_DOMAIN_ID=164`、`ROS_LOCALHOST_ONLY` 未設定 |
| ロボット | `/joint_states` の配信元が１つ、新しい（0.5 s 以内、未来は 0.1 s まで）、全関節がある |
| MoveIt | `/move_action`、`/execute_trajectory`、各サービス、`gear_sonic_controller` の登録 |
| Scene | `floor` と台の ID がある。現在の姿勢が衝突していない。`floor`・展開用の机・推定した布の台はスクリプトが最初の Scene 更新（`UPDATE HARDWARE SCENE`）で追加するので、起動直後に無いのは WARN（`safe` では安全姿勢の検査に入らない、という警告）。手で置く台（`pick.surface_object_id`）が無いのは FAIL |
| 制御 | 安全姿勢用の腕アクション、両手のアクション（hands のときは必須）、`/cmd_vel` の購読者（歩行するとき） |
| カメラ | RGB・深度・CameraInfo が新しい、深度形式、TF（カメラ → pelvis） |
| 認識 | `/cloth/corners_3d` が新しい、pelvis 座標、把持点まで計算できる |

PASS でも、その動作が安全だという保証にはならない。

## 3. フェーズA：認識して拾う

布を台に置き、ロボットを布の正面（横ずれ 0.10 m・向き 0.20 rad 以内）に、手が届くより少し遠めに立たせる。距離は測らなくてよい。各段階のあとは必ず「解放 → 安全姿勢」（7章）で戻してから次へ進む。

| 段階 | コマンド（`python3 motion/g1_spread_sequence.py --mode hardware ...` に続けて） | 確認すること |
|---|---|---|
| A0 認識のみ | （ロボットのコマンドは使わない）`python3 motion/cloth_pick_targets.py` | 角の座標・間隔が実物と合うか（メジャーで測る）。`rqt_image_view` でマスクと角 |
| A1 計画のみ | `--pick-from live --approach --reach-only` | 何 m 歩く予定か（表示）、RViz で台の箱と、両手が角の上 → 角へ下りる経路 |
| A1' 近づくだけ | `--pick-from live --approach --reach-only --execute` で、歩き終わった後の `EXECUTE HARDWARE PICK_PREGRASP 1/1` を入力しない（そこで止まり、復帰メニューで Enter） | 歩いて止まった位置。表示される布までの距離 `near edge ... ahead` を実測と比べる |
| A2 両手を伸ばす | `--pick-from live --approach --reach-only --execute` | 布の手前で止まるか。最初は布をどけて、手の高さを測ってもよい |
| A3 つかむ | `--pick-from live --approach --stop-after GRASP --execute`（貼り付けなら `--grasp-mode attached` を追加） | パッドが角に来ているか。指が台に当たらないか |
| A4 持ち上げる | `--pick-from live --approach --stop-after PICK_LIFT --execute`（同上） | 布が落ちずに上がるか。両手の間隔で布が張りすぎないか |

- **近づく（`--approach`）**：角を認識 → 布の手前の辺の中点が pelvis から `pick.approach.target_x_m`（仮 0.42 m。0.33 m では横に 1 cm ずれただけで布の角がカラー画像の外に出る）になるよう、差を `/cmd_vel` で歩く（1回最大 0.25 m、確認文字列 `WALK PICK_APPROACH_1 0.250 m` など）→ 止まって再認識、を 2 cm 以内になるまで繰り返す。歩く前には毎回、移動後の位置で台の箱と全身の衝突を確認する。歩いた距離が誤差を含んでも、止まるたびに測り直すので補正される。横ずれ・向きのずれは直せない（横歩きしない）ので、範囲外なら置き直しを求めて止まる。合計 1.0 m を超える場合も止まる。
- `--stop-after` を付けた拾うだけの実行では、`--near-m`（展開用の机までの距離）は不要。その場合、展開用の机は Planning Scene に入れない（以前の机が残っていれば警告し、障害物として扱う）。
- `target_x_m` は手が届く距離として検証した値ではない。A1 で IK が届かなければ、この値を調整する。
- `--pick-from live` で実行するとき、PICK_PREGRASP の後に角をもう一度認識し、`recheck_tolerance_m`（3 cm）以上動いていたら下ろさない。腕で隠れて見えない場合は `DESCEND UNCHECKED` と入力したときだけ進む。
- 認識をファイルで渡す場合：`python3 motion/cloth_pick_targets.py` で保存し、`--pick-from results/pick_targets/<時刻>.json`。60 s より古いファイルは拒否する。保存後にロボットを動かさないこと。
- 調整は `config/spread_walk.yaml` の `pick:` で行う（`clearance_m`、`inset_*`、`approach_m`、`waist_pitch_rad`、`approach.*`、`surface.*`）。

## 4. フェーズB：広げる（布は手に持たせる）

### 机までの距離をカメラで測る（確認中。値はまだメジャーで入れる）

`tools/measure_table.py` は頭カメラの深度から机の縁までの距離を測って表示する。受信だけで、ロボットには何も送らない。ロボットと机を止めて使う。机が写った実機の深度ではまだ確かめていないので、先にメジャーと比べる。

```bash
python3 tools/measure_table.py --save --tape-m <メジャーの値>   # 机を 0.80・0.96・1.10 m に置いて各 3 回
```

- 「メジャーの値」は pelvis から机の手前の縁の中央まで（`--near-m` と同じ測り方）。
- `camera - tape` がどの距離でも 1.5 cm 以内で、いつも同じ向きにずれていなければ合格。それまでは `--near-m` にメジャーの値を入れる。
- いつも同じ向きに 1〜2 cm ずれる場合は、カメラの取り付け角（TF）を疑う。2026-11-11 の録画では床が pelvis 座標で 1.1〜1.6° 傾いて見えた。カメラの角度が 1.4° 違うと、机の縁は約 1.4 cm ずれる。数値を足して打ち消さず、TF を直す。
- `top` は天板の高さ（pelvis から）。設定（`table_height_m − pelvis_height_m`）と 5 cm 以上違うと警告が出る。
- 結果は `results/table_edge/<時刻>/` に残る（深度 1 枚 `frame.npz` と全フレームの数値 `result.json`）。

展開シーケンス（`--mode hardware --execute`、スクリプト歩行）も同じ方法で測り、次の時点で値を表示する。**カメラの値は、人が入力して選んだときだけ使う。**

| 時点 | 表示・入力 |
|---|---|
| 開始時（任意） | `--near-m camera` で測る。`USE CAMERA NEAR 0.953` と入力すると使う |
| 布へ近づいた後（`--approach`） | カメラの値と、指令距離から計算した値を表示。Enter = 計算値、`CAMERA` = カメラ、数値 = メジャー |
| APPROACH の途中（机まで 0.60 m） | いったん止まって測り、残りの距離を計算し直す。`WALK APPROACH REST 0.242 m` のような確認文字列で歩く |
| APPROACH の後 | 布で机が隠れるので、ふつうは測れない。途中（0.60 m）で測れていれば、`ESTIMATE` で「途中の値 − 残りの歩行距離」を仮に使う |
| LOWER の後 | 机がまた見えるので測り直す。`ESTIMATE` を使ったときは、`CAMERA` かメジャーの値に必ず置き換える。値を入力していたときは、2 cm を超えて違う場合だけ聞く（`CAMERA`、メジャーの値、`CONTINUE DRAW` = 入力した値のまま）。Enter だけなら DRAW の前に止まる |
| DRAW の後 | 測れたときだけ `CAMERA` を選べる。選ぶと測り直し、表示値と 1 cm 以内なら使う |
| WALK_BACK の後 | 同上。机に布が載っていても手前の縁は見える（シミュレーションでは布の垂れの分、1.0〜1.3 cm 近く出る） |

- **メジャーとの比較（最初の 1 回だけ。カメラの取り付けや TF を変えたらやり直す）に合格するまで、`CAMERA`・`ESTIMATE` は入力しない。** 合格した後は、測れている限りメジャーは要らない。 APPROACH の残りの距離は、測れるとカメラの値で計算される。`Remaining APPROACH walk: ... (camera; commanded 0.210 m)` の 2 つの距離が大きく違うときは確認文字列を入力しない。途中で止めずに従来どおり一度に歩かせるには、`config/spread_walk.yaml` の `camera_checkpoint_near_m` を消す。
- 予想と 10 cm 以上違う、ばらつきが 1 cm を超える、天板の高さが設定と 5 cm 以上違う、のどれかなら `NOT usable` と表示し、選べない。高さの警告が出るときは `pelvis_height_m` を実測して直す（2026-11-11 の録画では約 0.84 m、設定は 0.80 m）。
- カメラが映らない・TF がないときは `no estimate` と表示し、今までどおりメジャーの入力で続ける。

| 段階 | コマンド（同上に続けて） | 確認すること |
|---|---|---|
| B1 計画のみ | （追加なし） | 各区間の経路、歩行の掃引 |
| B2 布なしで実行 | `--execute` | [SPREAD_EXPERIMENT.md](SPREAD_EXPERIMENT.md) 4.2 と同じ |
| B3 布ありで実行 | `--execute --handover --grasp-mode attached`（手で握るなら `--grasp-mode hands`） | PREPARE の姿勢で布を渡し、`CLOTH ATTACHED`（hands なら `GRASP CLOTH` → `CLOTH GRASPED`）を入力してから LIFT |

SPREAD のあとの解放は、貼り付けの場合は布を手から外して `HANDS OPEN` を入力する。その後 RAISE → 後退 → 安全姿勢へ進む（4.3 と同じ）。

## 5. フェーズC：つなぐ

A と B がそれぞれ成功してから行う。

1. **２回に分けてつなぐ（まずはこちら）**：A4 の終わりで布を持ったまま止める。続けて、`--handover` を付けずにフェーズBのコマンドを `--execute` で実行する。PREPARE が布を持ったまま両手を所定の位置へ動かし、そこから展開を続ける。
2. **１回で通す**：`--pick-from live --approach --execute --near-m <開始時の展開用の机までの実測>`（必要なら `--grasp-mode attached`）。
   - 近づく間は、展開用の机も指令した歩行距離だけ近づけて衝突を確認する（開ループなので誤差を含む）。LIFT は机の位置に合わせてずらさない。その後の APPROACH 歩行では従来どおり机までの実測を入力するので、そこで距離が合う。
   - 布の台と展開用の机の配置によっては、歩行の距離が１回の上限（1.0 m）を超えて止まる。その場合は配置を見直す。

3. **布の台が横にある場合（`--fetch`）**：`--fetch --execute --near-m camera`（または実測値。必要なら `--grasp-mode attached`）。**回転歩行を含め、実機では未検証。** 最初は布を持たせず、回転と歩行だけを確かめる。

   机を向いて立ち、布の台を右 90° の方向、布の手前の辺が約 0.80 m の所に置く（`config/spread_walk.yaml` の `fetch:`）。

   **布のつかみ方は 2 通り。** `--fetch` の既定は「すくう」（`--pick-style scoop`）。

   | | すくう（`scoop`、既定） | 上から（`top`） |
   |---|---|---|
   | 台の高さ | **0.87 m**（計算で確かめたのは 0.86〜0.88 m） | 机と同じくらい（0.70 m） |
   | 台の形 | 天板の下に手を入れるので、**下が空いた台**。脚は布の角の真下に置かない | 何でもよい |
   | 布の置き方 | 手前の辺を台の縁から **16 cm 垂らす**（下端の高さが設定と 4 cm 以上違うと止まる） | 平らに置く |
   | 握る所 | 垂れた下端。横の端から 8 cm 内側。以後の両手の間隔は 39 cm | 角。間隔 54 cm |

   すくう場合は、布へ歩く前に手のひらを上に向けて構え（`SCOOP_READY`）、`PICK_SCOOP` で下からすくい、握ってから `PICK_PULL` で手前へ引き、`PICK_LIFT_*` で上げながら手のひらを内側へ戻す。
   **指だけで持てるかは未確認。** 模擬の結果は摩擦の計算方法で変わり、正確な計算では持ち上げ始めに抜けた（`simulation/HANGING_EDGE_GRASP.md`）。`PICK_SCOOP` の `go` の前に、指先が布の下端より手前・下にあるかを目で見る（腰を曲げると頭カメラに布全体が入らないため、角の再確認はしない）。

   先に実物で確かめること：ロボットを動かさず、開いた手のひらに布の端を垂らし、指を閉じて（`motion/g1_hand_control.py`）、布を引いても抜けないか。布が台から自分の重みで滑り落ちないか（16 cm 垂らすと、摩擦係数 0.4 未満で滑る計算。滑るなら台に滑り止めを敷く）。

   **つかめなければ、前半と後半を分ける：** 前半は `--fetch --stop-after PICK_LIFT`、後半は机の前（0.96 m）に立たせて `--handover --grasp-mode attached --near-m <実測>`（布を手に貼り付けて広げる）。

   | 区間 | 動き |
   |---|---|
   | `TURN_TO_CLOTH` | 右へ 90° 回る |
   | `SCOOP_READY` | （すくう場合）手のひらを上に向けて構え、頭カメラで布の奥の角まで見えるよう腰を少し反らす |
   | `WALK_TO_VIEW` | 認識なしで、布まで 0.55 m（上からの場合 0.58 m）の所へ歩く。カラー画像に布全体が入る距離は限られる（計算値） |
   | `TURN_TO_CLOTH_FIX` | 認識した布の辺から向きを直す（約 3° を超えてずれたとき） |
   | `PICK_APPROACH_n` 〜 `PICK_LIFT`、`LIFT` | 近づいて拾う（フェーズ A と同じ） |
   | `WALK_FROM_CLOTH`、`TURN_TO_TABLE` | 近づいた分だけ下がり、左へ 90° 回る |
   | `TURN_TO_TABLE_FIX`、`TABLE_MEASURE` | カメラで机の向きと距離を測って直す。測れなければメジャーで入力する |
   | `APPROACH` 以降 | フェーズ B と同じ |

   - 歩行と回転のたびに、台と机の両方を動かして全身の衝突を確認する。オドメトリはないので、位置は指令どおりに動いたとした予測。RViz で実物と見比べる。
   - 布の角がそろわないときは「何度回すか」を聞かれる。rqt の CORNERS を見て、布の右側が切れていれば負の数（例 `-7`）を入れる。`stop` で止まる。
   - 机の左右のずれも、両脇が見えれば測って横歩きで直す（`ALIGN_SIDE`）。測れなかったとき（持っている布や腕で隠れるなど）は、ずれて見えたら `TABLE_MEASURE` で `near y`（例 `0.95 0.03`）と入力する。

## 6. 異常時（フォールバック）

### 自動で止まる・拒否する条件

- 起動時：`--near-m` が範囲外（拾う動作がない実行のみ）、机の横ずれ 0.20 m 超・回転 0.35 rad 超、オプションの組み合わせの誤り、古い・pelvis 座標でない認識ファイル。
- 計画時：作業範囲外、IK が届かない、両手の間隔が布幅を超える、両手の高さの差、経路が直線から 3 cm 以上ずれる、全身衝突、Scene の変化（OMPL は最大３回まで計画し直すが、実行し直すことはない）。
- 実行前：開始姿勢と `/joint_states` の不一致、古い関節状態、Scene の変化、コントローラの不一致。
- 実行後：終端が計画とずれる（実機は手首の位置 2 cm・角度 0.15 rad）、歩行中に手が pelvis に対して 4 cm 以上動いた、pelvis の高さが変わった。
- 認識：角が安定しない、間隔・高さが不自然、下ろす前に布が動いた。
- 近づく：布が横にずれている・斜め、合計の歩行距離が上限超え、規定回数で目標に入らない、移動後の位置で全身が台の箱（または机）に当たる。

### 止まった後（`--execute` のとき）

実行中のゴールはキャンセルされ（応答も待つ）、歩行は速度 0 を送って止まる。ロボットはその姿勢を保つ。`failure.json` を記録フォルダに残し、次のメニューを出す。**自動では何も動かない。**

| 入力 | 動作 |
|---|---|
| `safe` | 下の「途中で安全姿勢に戻す」と同じ |
| Enter / `HOLD` | 何もせず終了し、手動コマンドを表示する（既定） |
| `RELEASE` | 両手を開く（`OPEN BOTH HANDS`）か、貼り付けた布を外す（`CLOTH DETACHED`） |
| `RETRACE` | 通過した区間の終端を逆にたどって開始姿勢へ戻る（`CLOTH REMOVED` が必要、各区間で計画・確認） |
| `SAFE POSE` | 安全姿勢へ（経路の衝突検査と `SAFE POSE` の入力が必要） |

`RETRACE` と `SAFE POSE` の前に、机までの現在の実測距離を入力できる（歩行の途中で止まった場合は必ず入力する）。どちらかが失敗しても、メニューに戻ってロボットは止まったまま。Ctrl+C でメニューを抜ける。物理的に危ないと感じたら、メニューより先に非常停止。

### 途中で安全姿勢に戻す（`safe`）

腕が熱い、様子がおかしいなどのときは、**いつでも `safe` + Enter**。`go` を待っているところでも、腕が動いている途中や歩行中でも効く（動きを止めてから進む）。

1. `safe` と打つ → 腕や歩行が止まる。机の距離は聞かれない。
2. 「人・机・障害物がないことを確認したら、もう一度 safe」と出る。周りを見てから、もう一度 `safe` → 両手を閉じて安全姿勢へ動く。

登録してある机の位置だと腕が当たる場合は、その旨が出る。**そのまま `safe` と打つと、机があっても動く。** 机をどけられないときは別の文字を打ち、メニューで `back`（来た道を戻る）。危ないときは非常停止。

2026-12-22 まで、腕が動いている途中の Ctrl+C は効いていなかった（MoveIt が動き終わるまで中止を受け取らない）。今は腕の制御に直接、中止を送る。実機では未検証。

### 手動の復帰コマンド

```bash
python3 motion/g1_hand_control.py --hand left --action open --execute     # --hand right も
python3 motion/g1_spread_sequence.py --mode hardware --execute --return-from results/sequence_runs/<回> --near-m <実測>
python3 motion/g1_safe_pose.py --mode hardware --execute
```

## 7. 各段階の後に戻す手順

1. 布を持っていれば解放する（手を開く／外す）。
2. 腕が台や机の近くにある場合は、先に `--return-from` で開始姿勢へ戻す（台の近くから安全姿勢へ直接動かすと、経路が台に当たることがある）。
3. `python3 motion/g1_safe_pose.py --mode hardware`（計画のみ）で衝突検査を確認してから、`--execute`。

### 安全姿勢スクリプト（`motion/g1_safe_pose.py`）について

- 両手を閉じてから、腰と両腕の17関節を関節空間の直線で安全姿勢0へ送る（≥3 s、最大 0.5 rad/s）。MoveIt で計画はしない。
- 送る前に、その直線経路を現在の Planning Scene で衝突検査する。検査できない場合は `SAFE POSE UNCHECKED` の入力が必要。
- 検査は Scene が正しい場合にしか意味がない。机の位置が古い・布や他の物体は入っていない、という限界がある。
- 今回の修正：(1) 中断・タイムアウト時にキャンセルの応答を待って結果を表示する（以前は要求を出すだけで、届いたか不明だった）。(2) 手を閉じている間に腕がずれたら送らない。(3) 中断時のメッセージを「キャンセル済み」と断定しない表現にした。(4) 検査の限界を表示する。
- 残っている注意点：位置２点だけの軌道なので、始点と終点で速度が急に変わる（コントローラの補間次第）。実機では GEAR Sonic が手首姿勢を追うので、関節の最終誤差は表示だけで判定しない。手を閉じる 0.5 s の間は、指の周りを空けておく。

## 8. 確認文字列（追加分）

短い入力（`motion/short_words.py`）。質問が出る前に打った文字は捨てる。

| 入力 | 意味 |
|---|---|
| `go` | 腕を動かす |
| `walk` / `turn` / `side` | 歩く / その場で回る / 横に歩く |
| `ok` | Planning Scene を更新する |
| `grasp` → `held` | 指を閉じる → 布を持てた（貼り付けの場合は `held` だけ） |
| `open` | 手を開いた（開く） |
| `safe` | 安全姿勢へ動かす |
| `cam` / `est` / `keep` | 机の距離にカメラの値 / 計算値 / 入力済みの値を使う |
| `off` / `clear` | 貼り付けた布を外した / 布を片付けた |

検査を飛ばす `DESCEND UNCHECKED` と `SAFE POSE UNCHECKED` だけは、全部打つ必要がある。

| タイミング | 入力 |
|---|---|
| 下ろす前に角が見えないとき | `DESCEND UNCHECKED` |
| 手で握る | `GRASP CLOTH` → 目視で `CLOTH GRASPED` |
| 貼り付け | `CLOTH ATTACHED` |
| 復帰メニューで解放 | `OPEN BOTH HANDS` / `CLOTH DETACHED` |

その他（`EXECUTE HARDWARE ...`、`WALK ...`、`HANDS OPEN`、`SAFE POSE` など）は [SPREAD_EXPERIMENT.md](SPREAD_EXPERIMENT.md) 4.2 の表のとおり。

## 9. 未検証・要確認

- 拾う動作の値（`pick:` の全項目、手首の向き、手首からパッドまでのオフセット 0.245 m）は仮の値。台の高さによっては IK が届かない。
- 指を閉じるときに台と干渉しないか。布の厚みで握れるか。
- 認識の精度（深度スケール、カメラ → pelvis の較正）。
- 復帰メニュー・事前チェックの ROS 部分は、ROS のない環境で書いたもので未実行。最初は計画のみ・模擬環境で動作を確かめる。

## 10. RViz の意図表示（表示だけ）

### ロボットなしで流れを見る

```bash
tools/sim_debug.bash          # 模擬 MoveIt・模擬の部屋（MuJoCo）・RViz・rqt を起動し、--fetch の全体を流す
WORLD_ARGS='--turn-scale 0.93 --walk-scale 0.95' tools/sim_debug.bash     # 回転・歩行が足りない場合
```

3 つのウィンドウが開く。

- **MuJoCo**：布の変形、机・台との接触、指の開閉を物理計算した画面。左上に区間と次に打つ単語が出る。
- **RViz**：手の目標と経路。色付きの机・台・布が「本当の位置」、白い線がスクリプトの「思っている位置」で、2 つのずれが誤差になる（白い線は歩き終わるたびに更新する）。RViz の手は開いたまま表示される。
- **rqt**：認識の監視（下記）。カメラ画像には腕と、垂れた布も写る。

```bash
WORLD_ARGS='--grip fingers' tools/sim_debug.bash   # 布を手に固定せず、指の摩擦だけで持つ
WORLD_ARGS='--record /tmp/run1' tools/sim_debug.bash   # 動きを /tmp/run1.npz と .mjb に残す
PHYSICS=0 tools/sim_debug.bash                     # 物理なし（板の布。何でも貫通する）
PART=pick tools/sim_debug.bash                     # 前半だけ（布を取って持ち上げるまで）
PART=spread tools/sim_debug.bash                   # 後半だけ（布を手に貼り付けて広げる）
PICK=top tools/sim_debug.bash                      # 低い台から、上からつかむ（以前の方式）
python3 simulation/replay_fingers.py /tmp/run1 /tmp/run1_fingers   # 残した動きを、布を固定せず指だけで持つ条件で計算し直す（数分）
```

分かること・分からないこと：

- 画面を見ながらの実行では布の格子が粗く、指の摩擦だけでは持てないので、`held` と打った時に、握った手の中にある布を固定する（手の中に布がなければ固定せず、MuJoCo の画面に `NO CLOTH` と出る）。**指だけで持てるかは `replay_fingers.py` で確かめる。** 上からつかむ方式は、指だけでは持てなかった（布の 4 cm 上で指が閉じて空振りする）。
- 体は指令どおりに動く。足の動き、ふらつき、腕のたわみは計算しない。腕と机の衝突は MoveIt が検査し、MuJoCo では腕は机を通り抜ける（指は台に当たる）。
- 布の硬さ・摩擦・指の力は仮の値。布どうしの接触は計算しない。
- 布の角は模擬の部屋が計算して出すので、**SAM2 や角検出の確認にはならない**。机までの距離は、模擬の深度画像から実機と同じコードで測る。

### 認識の監視（実機でも同じ）

```bash
python3 tools/perception_monitor.py                     # 受信だけ
ros2 run rqt_image_view rqt_image_view /fuwa/monitor    # 別端末
```

マスク・布の角・深度の 3 枚と、`STEP`（いまの区間と次に打つ単語）、`CLOTH`（布の位置）、`TABLE`（机の距離と向き）を 1 画面に出す。緑は正常、赤は「届いていない・2 秒以上古い・値がおかしい」。布の台を見ている間、`TABLE` は台を机と見なして赤になることがある。

### 表示の内容

実行中に、ロボットが「これから何をするか」を RViz の 1 画面に出す。別端末で、MoveIt と同じ環境（`source tools/setup_environment.bash ...` 済み）から `tools/intent_rviz.bash` を実行する（Fixed Frame は `pelvis`）。MoveIt の表示に必要な SRDF などは move_group のパラメータにしかないため、このスクリプトが起動中の `/move_group` から写して RViz に渡す。`rviz2 -d config/spread_intent.rviz` を直接起動すると、Planning Scene と計画経路の表示が「SRDF を読めない」エラーになる。

| 表示 | 内容 |
|---|---|
| 文字（頭の少し上） | 1 行目に `区間 \| 状態`、2 行目に詳細（RViz の文字は空白が極端に広くなるため、空白は `_` で表示する。確認文字列は端末の表示どおりに空白で入力する）。確認文字列を受理した後は、歩行なら WALKING、安全姿勢なら EXECUTING に変わる。状態の色：PLANNED 青、WAITING 黄（入力待ち。詳細に確認文字列）、EXECUTING 緑（`t=経過/全体 s \| lag … rad (関節名)`）、CHECKING 水色、WALKING 橙、DONE 薄緑、ABORTED 赤、IDLE 灰 |
| 球と線（`intent/arm`） | 最後の区間の把持点。左は青、右は橙。薄い小球が開始点、大きい球が目標点、線が経路（最大 15 点） |
| 矢印と線（`intent/walk`） | 歩行の向きと距離（床の高さ）。緑の線が歩行後に机の手前端が来るはずの位置、黄の 2 本が許容範囲、灰の線が現在の手前端。机距離の入力が受理されると消える |
| ロボット・Planning Scene・計画経路 | 実際の関節状態のロボット、机などの衝突物、`/display_planned_path`（ループ再生なし、軌跡あり） |
| 頭部カメラの深度 | `/head_camera/d435/depth/image_rect_raw` の DepthCloud |

実行中に止まって復帰メニュー（HOLD / RELEASE / RETRACE / SAFE POSE）に入ると、予定の表示は消え、赤字で `STOPPED (...) - recovery menu in terminal` が出る。続きは端末で選ぶ。

終了すると（正常でも例外でも）予定の表示はすべて消え、計画経路の半透明のロボットも実際のロボットに重ねて見えなくし、灰色の `IDLE | last run: … at … HH:MM:SS` だけが残る。計画や経路が残っていたら、それは古い表示として扱う。

- RViz に出るのは**ロボットが信じている世界**。深度の机と衝突モデルの机がずれていたら止める。
- この表示は検査・許容値・確認入力の代わりではない。表示が出ても出なくても、動作の判断は従来どおり（`EXECUTE HARDWARE ...` などの入力、各検査）。表示側の失敗は警告を 1 回出すだけで、動作には影響しない。
- 未検証：深度の DepthCloud（このリポジトリに PointCloud2 のトピックは無いため深度画像を指定。compressedDepth の扱いと TF は実機で未確認）、実機での遅れ（lag）の値、実機での RViz の見え方。
