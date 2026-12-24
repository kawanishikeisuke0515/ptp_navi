# Path Control 全体仕様

2026-12-23 改訂（始点Aの明示指定、INIT・CANCELINGの廃止）

本書は現行の実装仕様。始点AをGoalで明示指定し、INIT・CANCELINGを廃止する。Action Server、シーケンサー、Action定義、設定はこの構成に対応する。`path_control` はROS 2 Action Serverとして1区間ずつ走行する。シーケンサは別ノードのAction Clientとし、ROS 2 CLIからも目標を送信できる。

直線経路追従と、ポテンシャル法による障害物回避の仕様をまとめる。
経路追従・Boolによる一時停止に、斥力の加算とBool検出条件の10 cm化を実装済み。実機動作は未検証。
設定値は `config/path_control.yaml` を基準とし、ノード内の既定値も同じ値に揃える。

## 1. 目的とシステム構成

全方向移動ロボットを、始点Aから終点Bへ向かう直線経路に沿って走行させる。経路方向の移動、横ずれ補正、車体方向の補正を同時に行う。目標車体方向は走行中、A→Bの方向に固定する。

```text
UWB機器（有効5 Hz）
  ↓ シリアル距離
uwb_position_publisher（距離取得＋位置推定＋5点移動平均）
  ↓ /uwb/position
  ├──────────────────────────────┐
ZED → zed_heading_publisher → /zed/heading   │
  └──────────────────────────────┤
                    uwb_robot_pose_publisher
                    時刻同期・タグ位置から車体中心への補正
                              ↓ /uwb/robot_pose
                    path_control（本仕様・20 Hz）
                              ↓ /rov_cmd_vel
                    locomotion_core_rpm
                    Twist → 車輪RPM（20 Hz）
                              ↓ /rov/motor_rpm
                    Roboteqドライバ → モーター
```

上図の位置・方位はともに `uwb_robot_pose_publisher` に入力する。Path Controlへの統合入力を `/uwb/robot_pose` とする想定。Jetson電力配信は監視用途であり、経路制御の必須入力にはしない。

## 2. 座標系と入出力

ワールド座標の+x方向を姿勢角0、反時計回りを正とする。出力座標変換は現行の `core.py` を維持する。実機での指令Yの正方向は確認事項とする。回転は反時計回りを正とする。現在位置・始点・終点は同じUWBワールド座標系で表し、単位はm、姿勢角はrad。

| 方向 | トピック・設定 | 型・内容 |
| --- | --- | --- |
| 入力 | `/uwb/robot_pose` | `geometry_msgs/PoseStamped`。補正済み車体中心位置PとQuaternion姿勢。実効約5 Hz |
| 入力 | `/lidar/obstacle_groups` | `lidar_obstacle_interfaces/ObstacleGroupArray`。最近点の距離・角度。回避用 |
| 入力 | `/lidar/obstacle_detected` | `std_msgs/Bool`。接近停止用。trueで停止 |
| Action入力 | 終点B | `ExecutePath.Goal.target` のxy [m]。`world_frame_id` と同じ座標系 |
| Action入力 | 始点A | `ExecutePath.Goal.start` のxy [m]。`world_frame_id` と同じ座標系。走行中固定 |
| 出力 | `/rov_cmd_vel` | `geometry_msgs/Twist`。linear.x/y [m/s]、angular.z [rad/s]。20 Hz |
| 出力 | 状態・異常通知 | 状態、異常理由、解除を通知。`/path_control/status`（std_msgs/String、JSON）、20 Hz |

起動時はIDLEで速度ゼロを維持する。Goalの送信を開始トリガーとし、受付後はIDLEで新規有効Poseを待ってから走行する。IDLE・PAUSE・ERROR・COMPLETEではゼロ指令を送る。指令の発行元は一つにする。

### 座標整合の確認点

既存の `uwb_robot_pose_publisher` は、ZEDの `robot_yaw_rad` にπ/2を加えた角度でタグ補正と姿勢出力を行う。これがUWBワールド+x方向＝yaw 0と一致するか実機で確認する。Path Control側で同じ補正を重ねない。

校正ツールは校正開始時の向きを基準としたzero_heading_degを生成する。その開始方向とUWBワールド軸の対応も確認が必要。

### 始点A・終点Bの指定

Action `/path_control/execute` のGoalで始点Aと終点Bを必須指定する。詳細とCLI操作例は13章を参照する。Goalごとに指定されたA・Bを設定し、到着・異常・キャンセル後は次のGoalを待つ。

## 3. 採用パラメーター

| 項目 | パラメーター名 | 現行YAML設定・ノード既定値 |
| --- | --- | --- |
| Pose入力 | `pose_topic` | `/uwb/robot_pose` |
| 速度指令出力 | `command_topic` | `/rov_cmd_vel` |
| 状態出力 | `status_topic` | `/path_control/status` |
| 停止Bool入力 | `obstacle_topic` | `/lidar/obstacle_detected` |
| ワールド座標系 | `world_frame_id` | `world` |
| Action名 | `action_name` | `/path_control/execute` |
| 制御周期 | `control_rate_hz` | 20 Hz（50 ms周期） |
| 通常の経路方向速度 | `path_speed_m_s` | 0.15 m/s。通過後は−0.15 m/s |
| 並進速度の下限 | `min_linear_speed_m_s` | 0.05 m/s。現行の移動中に適用。回避中は引き上げない設計 |
| 並進速度の上限 | `max_linear_speed_m_s` | 0.15 m/s |
| 横ずれ補正ゲイン | `cross_track_gain` | 0.3 [1/s] |
| 角度補正ゲイン | `heading_gain` | 2.0 [1/s] |
| 回転速度上限 | `max_angular_speed_rad_s` | 0.4 rad/s（±0.4に制限） |
| 到着許容距離 | `goal_tolerance_m` | 0.15 m |
| Bool解除待ち時間 | `obstacle_clear_sec` | 1.0秒 |
| 回避用トピック | `obstacle_groups_topic` | `/lidar/obstacle_groups` |
| 斥力ゲイン | `obstacle_repulsion_gain` | 0.12 |
| 斥力の指数 | `obstacle_repulsion_exponent` | 2.0 |

YAMLを指定しない場合も上表と同じ既定値を使用する。始点の平均取得を廃止し、`init_sample_count` は設定・ノードから削除した。

上記の名称を使用する。終点近傍での減速、加速度制限、Path Control独自の車輪RPM制限は設けない。下位の `locomotion_core_rpm` による車輪RPM上限制限は引き続き適用される。

## 4. 始点Aの指定と走行準備

Goalで指定した `start.point.x/y` を始点A、`target.point.x/y` を終点Bとして保持する。Aは経路を定義する固定座標であり、実際の車体中心位置Pとは区別する。現在位置の平均取得、現在位置への置き換え、走行中・PAUSE復帰時の再推定は行わない。Aと実際のPが異なる場合も、指定した直線A→Bへの横ずれ補正を行う。Aへの移動を先行する段階は設けない。

Goal受付時に前回のA・Bを破棄し、新しいA・Bを設定する。Goal受付済みのIDLEではゼロ指令を維持し、受付後の最初の新規有効Poseを待つ。受付前に保持したPoseだけでは走行を開始しない。平均用のサンプル収集は行わない。

新規Poseの検証後、現在位置PがBから `goal_tolerance_m` 以内ならCOMPLETEへ進む。到着判定には指定始点Aを使わない。範囲外なら経路長を確認し、1e-9 m未満なら `degenerate_path` でERRORとする。有効な経路で障害物による走行制限があればPAUSE、それ以外はDRIVEへ進む。Pose未受信ではIDLEで待機し、不正入力ではERRORへ移行する。次のGoalでは新たに指定されたA・Bを使う。

## 5. 経路追従の制御式

### 5.1 経路方向への移動

```text
L = sqrt((B.x − A.x)^2 + (B.y − A.y)^2)
t = (B − A) / L = (t_x, t_y)
n = (−t_y, t_x)
d_remaining = (B − P) · t

許容範囲外かつ d_remaining ≥ 0：v_forward = +0.15 m/s
許容範囲外かつ d_remaining < 0：v_forward = −0.15 m/s
v_path = v_forward · t
```

tは経路の進行方向、nは経路の左向き単位ベクトル。終点通過後は同じ経路に沿って戻り、車体の目標方向はA→Bのままとする。

### 5.2 横ずれ補正

```text
e_CT = (P − A) · n
v_CT = −K_CT · e_CT · n
v_world = v_path + v_CT
K_CT = 0.3 [1/s]
```

経路左側のずれを正とする。正なら右向き、負なら左向きに補正する。

### 5.3 現行の並進速度制限と座標変換

```text
s = norm(v_world)
移動中かつ s > 0：
    v_world = v_world · clamp(s, 0.05, 0.15) / s
s = 0 の場合：v_world = (0, 0)

linear.x =  cos(theta) · v_world.x + sin(theta) · v_world.y
linear.y = sin(theta) · v_world.x − cos(theta) · v_world.y
```

合成速度の方向を維持して大きさを制限する。停止状態では最低速度を適用しない。回転変換で速度の大きさは変わらない。

### 5.4 車体方向の補正

```text
theta_AB = atan2(B.y − A.y, B.x − A.x)
e_theta = atan2(sin(theta_AB − theta), cos(theta_AB − theta))
angular.z = clamp(K_theta · e_theta, −0.4, +0.4)
K_theta = 2.0 [1/s]
```

短い方向に回転する。横ずれ補正中も車体方向はA→Bのままとし、移動方向だけが斜めになる。

### 5.5 障害物回避の入力と未検出時の動作

- トピック：`/lidar/obstacle_groups`
- 型：`lidar_obstacle_interfaces/msg/ObstacleGroupArray`
- `header`：元のLaserScanの計測時刻。座標系は車体中心の `base_link`（既定）
- `groups[].distance_m`：車体中心からグループ内の最近点までの距離 [m]
- `groups[].angle_rad`：その最近点の車体中心基準の角度 [rad]

現行検出ノードは車体中心からの距離昇順で最大1グループの最近点を配信する。本実装では受信側でも距離最小の点を選択する。
空配列は障害物なしとして斥力をゼロにし、前回の斥力を残さない。未受信・受信途絶は空配列とは区別する。
障害物グループの有無によらず横ずれ補正を適用する。空配列では回避成分のみゼロにする。車体方向の補正とBoolによる停止は維持する。
回避情報の監視は最初の受信から開始し、未受信では従来の経路追従を行う。
回避情報は最後に受信した値を保持する。未来・重複・逆順の計測時刻、非有限値、正でない距離はERRORとする。
frame_idは空でないことを要求し、初回の値から変わった場合はERRORとする。
取り付け軸は本書のLiDAR角度規約と一致させる。
回避情報の異常は実行中Goalを失敗終了する。正常な回避情報で異常を解消し、新しいGoalを送信して再実行する。

現行の検出距離範囲はLiDAR計測距離で0.1～1.5 m。隣接点の距離差0.3 m未満でグループ化し、20点以上のグループを採用する。各点を車体中心基準へ補正して最近点を選ぶ。
LiDARの前方オフセットは `lidar_forward_offset_m`（既定0.335 m）、出力frameは `output_frame`（既定 `base_link`）で設定する。
停止は別のBool検出ノードがLaserScanから直接判定するため、グループ検出の
0.1 m未満の除外や最小点数条件に依存しない。

### 5.6 斥力の式

rは受信した `distance_m`、αは `angle_rad` とし、いずれも車体中心基準とする。車体表面からの隙間ではない。

```text
f(r) = K / rⁿ
h(r) = 0.07 / rⁿ
```

現行YAML・コード既定値ともにK=0.12、n=2。Kとnは起動時パラメータ `obstacle_repulsion_gain` と `obstacle_repulsion_exponent` で設定し、有限かつ正とする。横方向成分の係数0.07はコード内の固定値であり、パラメータ化されていない。両係数の単位はmⁿ⁺¹/s。

有限かつ正のr、有限のαのみを用いる。不正入力時は5.5節の停止・復帰条件を適用する。回避成分単独の上限は設けず、経路速度と合成した後に速度上限を適用する。

| r [m] | 斥力0.12/r² [m/s] | 横方向成分0.07/r² [m/s] |
| --- | --- | --- |
| 1.0 | 0.120 | 0.070 |
| 0.7 | 0.245 | 0.143 |
| 0.5 | 0.480 | 0.280 |
| 0.3 | 1.333 | 0.778 |

車体中心から正面0.5 m、横ずれゼロ、車体方向が経路方向と一致する場合、経路速度0.15 m/sとの合成指令は制限前で (−0.33, −0.28) m/s、上限0.15 m/s適用後は約 (−0.114, −0.097) m/sとなる。前進と斥力のX成分が釣り合っても横方向成分が残るため、並進停止とはならない。

### 5.7 斥力の座標変換と合成速度制限

世界座標の経路速度は、現行の `core.py` の変換を維持して出力指令座標に変換する。

```text
T(ψ) = [[cosψ,  sinψ],
        [sinψ, -cosψ]]
v_path_cmd = T(ψ) (v_path + v_CT)
```

斥力も現行の出力指令座標にそろえてから加算する。

車体中心基準の距離・角度を使用する。角度0 radは正面、上から見て反時計回りが正（左側が正）。グループ検出ノードでLiDARの前方オフセットを補正済みのため、Path Controlで再補正しない。

```text
v_rep_cmd = (-f(r) cosα - h(r) sinα,
             +f(r) sinα - h(r) cosα)
v_raw_cmd = v_path_cmd + v_rep_cmd
```

斥力に加え、障害物方向に対して横向きの成分を加算する。正面の障害物では指令XとYの両方が負となる。実機での左右の動作は確認事項とする。

処理順序は次とする。

1. 速度制限前の前進・横ずれ復帰成分を求める。
2. 現行の変換で出力指令座標に変換する。
3. 同じ座標にそろえた最近点の斥力と横方向成分を加算する。
4. 合成ベクトル全体の大きさを最大並進速度で制限する。
5. 並進指令と既存の姿勢制御による角速度を出力する。

```text
v_cmd = v_raw_cmd                                      if ||v_raw_cmd|| <= v_max
v_cmd = v_max * v_raw_cmd / ||v_raw_cmd||               otherwise
```

回避対象がある場合は、合成後に上限のみを適用する。対象がない場合は従来の速度上下限を適用する。
合成速度を最低速度まで引き上げると減速・釣り合いを妨げるため、回避中は引き上げない方針とする。
姿勢制御は従来どおり経路方向への追従を維持する。

## 6. 到着判定

DRIVEで新しい有効Poseを受信するたびに、車体中心位置Pと終点Bの平面距離を評価する。

```text
d_goal = norm(B − P)
d_goal ≤ goal_tolerance_m（現行設定0.15 m） → COMPLETE
```

範囲内の位置を1回受信した時点で到着とする。保持時間、連続サンプル数、姿勢角、実速度は完了条件に含めない。制御タイマーで同じ位置を再評価して到着を成立させることはしない。Goal受付済みIDLEでの最初の新規有効Pose受信時とPAUSE中も、新しい有効位置に同じ到着条件を適用する。

COMPLETEへの遷移時は、受信コールバックで並進・回転ともゼロ指令を即時配信する。成功Resultを返してIDLEへ移り、次のGoalまで20 Hzでゼロ指令を維持する。停止は速度指令ゼロを意味し、実際の車輪停止や停止後の位置が許容範囲内に収まることを保証するものではない。

入力異常は到着判定より優先する。遅れて届いたPoseも、有限値・時刻順序などの検証を満たせば受け付ける。到着判定は障害物によるPAUSEより優先し、有効位置が範囲内なら障害物の検知・解除待ちの状態でもCOMPLETEへ進む。

範囲外なら到着とせず、走行可能な場合は経路追従を続ける。終点通過後は経路方向の速度を反転して戻る。位置のばらつきによる一度だけの範囲内判定も到着として受け入れる。範囲内のサンプルが得られなければ往復が続く可能性があるが、今回の変更では走行時間上限や進捗停滞によるエラー判定は追加しない。不正入力の判定は維持する。

### 6.1 障害物による一時停止

障害物情報の監視は最初の受信から開始する。検知true、解除待ち中は走行を制限する。到着範囲外のDRIVEはPAUSEへ遷移し、Goal受付済みのIDLEでは、新規有効Poseで到着範囲外かつ経路が有効と判定した後、走行制限があればPAUSEへ移る。PAUSE中は始点Aと終点Bを保持し、新規有効位置による到着判定を続ける。

falseが `obstacle_clear_sec`（既定1秒）継続し、新しいfalseを受信した時点で、到着範囲外ならDRIVEへ復帰する。途中のtrueで解除待ち時間をリセットする。受信間隔ではリセットせず、最後のBoolを保持する。解除確認には待ち時間経過後の新しいfalse受信が必要。復帰時にも最新の有効位置が到着範囲内ならCOMPLETEとする。位置入力異常はERRORを優先する。終了処理中とIDLEでも障害物情報を更新し、次のGoalへ引き継ぐ。

### 6.2 独立したBoolによる接近停止

障害物回避と接近停止は独立した機能として構成する。

| 機能 | 入力と処理 | Pathコントローラでの扱い |
| --- | --- | --- |
| 回避 | グループ検出ノードが距離・角度を配信 | 最近点の斥力を経路速度に加算 |
| 接近停止 | Bool検出ノードがLaserScanから10 cm以内を判定 | trueでPAUSEに入り、全速度をゼロにする |

既存の `lidar_obstacle_detector` と `/lidar/obstacle_detected` を停止用に維持する。
LiDAR原点からの有効な計測距離rが0.10 m以下の点を1点以上検出した場合にtrue、
検出しない場合にfalseを周期配信する。グループ化や回避対象の選択結果には依存しない。
LaserScanの有効計測範囲外や無効値は、有効な近距離検出として扱わない。

停止距離はBool検出ノードの起動時パラメータ `obstacle_stop_distance_m` とし、
設定は検出ノード側で管理する（既定0.10 m、有限かつ正）。Pathコントローラのlaunchからは指定せず、回避計算にも停止距離判定を追加しない。
Bool検出ノードは計測距離rを用いて、全方向の有効な点を判定する。

Boolがtrueの間は、斥力の有無にかかわらず停止を優先する。
停止・復帰は既存の状態遷移を維持し、falseが `obstacle_clear_sec`（現行1.0秒）継続した後、
新しいfalseの受信時に復帰する。Bool受信途絶では状態を変更せず、最後のtrue/falseを保持する。
既存どおりBool監視は最初の受信から開始する。
位置情報異常時の停止と到着時の停止も、回避速度より優先する。

## 7. ERRORの条件と再実行

ERRORは、受信データの不正や経路計算の異常により停止している状態。並進・回転ともゼロ指令を出し、始点Aを破棄する。終了処理まで終点Bを保持する。

### 7.1 ERRORになる条件

| 対象 | 条件 | statusの `reason` |
| --- | --- | --- |
| 車体位置 | x・y・zにNaNまたは無限大がある | `nonfinite_pose` |
| 車体姿勢 | QuaternionにNaN・無限大がある、またはノルムの1からの誤差が0.01を超える | `invalid_quaternion` |
| Poseの座標系 | `header.frame_id` が `world_frame_id`（既定 `world`）と一致しない | `frame_mismatch` |
| Poseの時刻 | `header.stamp` が現在のROS時刻より未来 | `pose_timestamp` |
| Poseの時刻順序 | `header.stamp` が前回受け付けたPoseと同じ、または前回より前 | `duplicate_or_reversed_stamp` |
| 障害物の距離・角度 | 距離が0以下、距離または角度がNaN・無限大 | `invalid_obstacle_group` |
| 障害物の座標系 | `header.frame_id` が空、または初回に記録したframeから変わった | `obstacle_groups_frame_mismatch` |
| 障害物の時刻 | `header.stamp` が未来、前回受け付けた時刻と同じ、または前回より前 | `obstacle_groups_timestamp` |
| ROS時計 | 現在時刻が前回の処理時刻より巻き戻った | `clock_backwards` |
| 経路 | Goal受付済みIDLEで到着範囲外と判定後、またはDRIVEの制御周期で始点Aと終点Bの距離が1e-9 m未満 | `degenerate_path` |

Quaternionはノルム誤差が許容範囲内なら正規化して使用する。障害物グループは空配列でもframeと時刻を検証する。経路長がほぼゼロの場合でも、Goal受付後の最初の新規有効位置が到着範囲内ならCOMPLETEとなる。

### 7.2 ERROR後の再実行

ERRORになると即時ゼロ指令を配信し、実行中GoalをABORTEDで終了する。Resultの `reason` で原因を返し、IDLEへ移る。正常なPoseの受信だけで再走行は開始しない。再実行には新しいGoalを送信する。

障害物グループが原因の場合は正常なグループ情報も必要となる。異常が残る間に新しいGoalを送ると、そのGoalも失敗終了する。

ROS時計が巻き戻った場合は、Poseと障害物グループの前回時刻をリセットし、回避対象をクリアする。停止Boolは検知中として扱い、falseによる解除確認を待つ。

終了結果は先に処理された終了条件で一度だけ確定する。結果確定後は、後続のPose、不正入力、キャンセル要求で結果を変更しない。COMPLETE・ERRORは即時statusを配信するが、周期statusでの観測は保証しない。実行結果の判断にはAction Resultを使う。

IDLE中もセンサー情報は更新する。GoalなしのIDLEでは不正PoseでERRORへ遷移しない。Goal受付済みのIDLEでは不正入力によりERRORへ遷移し、Goalを失敗終了する。障害物グループの異常は次のGoalに向けて保持する。

### 7.3 PAUSE・受信待ちとの違い

| 状況 | 状態と動作 |
| --- | --- |
| 不正なデータを受信、時計の巻き戻り、経路計算の異常 | 実行中ならERRORでGoalを失敗終了。次のGoalで新規有効Pose待ちからやり直す |
| 停止Boolがtrue、またはfalseになって解除確認中 | Goal受付後の新規有効Poseによる到着・経路検証後はPAUSE。始点Aと終点Bを保持する |
| Goal受付後の新規有効Poseが未受信 | IDLEで速度ゼロを維持し、次の有効Poseを待つ |
| Pose・回避情報・停止Boolの受信が途絶 | 最後に受信した値と、その値による走行・停止状態を保持する |

受信したPoseや障害物情報は、計測時刻が古くても、上表の値・座標系・時刻順序の条件を満たせば使用する。到着判定は新しく受信した有効Poseで行う。

## 8. 状態遷移

| 状態 | 出力・処理 | 遷移 |
| --- | --- | --- |
| IDLE | ゼロ指令。Goalなしでは次のGoalを待つ。Goal受付済みでは指定A・Bを保持し、受付後の新規有効Poseを待つ | Goal受付ではIDLEを維持。受付後の新規有効Poseが範囲内→COMPLETE。範囲外で経路が有効、走行制限なし→DRIVE。走行制限あり→PAUSE。Goal受付済みで入力・経路異常→ERROR |
| DRIVE | 新規有効Poseで到着判定、経路追従 | 範囲内→COMPLETE。障害物制限→PAUSE。入力異常→ERROR |
| PAUSE | ゼロ指令、A・Bを保持、到着判定を継続 | 範囲内→COMPLETE。解除成立→DRIVE。入力異常→ERROR |
| COMPLETE | 即時ゼロ指令・成功Result | IDLE |
| ERROR | 即時ゼロ指令・失敗Result、始点Aを破棄 | IDLE |

INITとCANCELINGは設けない。Goalの受付・終了処理の有無はステートとは別に管理する。Goal受付済みのIDLE、DRIVE、PAUSEでは追加Goalを拒否し、キャンセルを受け付ける。キャンセル受付時は結果を一度だけ確定し、即時ゼロ指令を配信する。制御ステートはIDLEとし、ROS 2 Action側のキャンセル受付遷移後にCANCELEDのResult（reason: `client_cancel`）を返す。その後、A・BとGoalを破棄してGoalなしのIDLEへ戻る。終了処理完了までは追加Goalを拒否する。ROS 2 Action側のキャンセル手順は維持する。終了条件を先に処理した場合は結果を固定する。終了前の通常処理では入力異常、到着判定、障害物制限、速度生成の順に評価する。キャンセル受付後は速度ゼロを維持し、到着・異常で結果を上書きしない。

## 9. 更新周期・遅延と下位系

制御演算とTwist配信は20 Hz、位置情報は実効5 Hz。新規入力の間は最後の有効値を保持して制御する。更新レートを上げても位置計測そのものは増えない。

既存UWB位置推定は5点移動平均を使用する。5 Hzでは定常的な遅れが約0.4秒あり、0.15 m/s走行時に約0.06 mに相当する。平均位置には最新入力の時刻が付くため、この遅れは単純なstamp鮮度判定で検出できない。現在の方位との組み合わせによる時間的なずれも実機で評価する。

`uwb_robot_pose_publisher` の入力タイムアウトは0.5秒、方位時刻差上限は0.1秒、方位待機上限は0.1秒。Path Controlは出力Poseが途絶えても最後の値を保持する。

下位系ではTwist入力が0.5秒途絶えるとゼロRPMを配信する。RPM入力が0.5秒途絶えるとドライバが停止し、新しい有効なRPMで再開する。通信異常はラッチし、原因解消後のドライバ再起動を要する。

## 10. 未決定事項

- UWB軸とZED方位の整合、校正時の基準方向、π/2補正の実機確認。
- 5点移動平均の遅延に対する扱い。到着判定のヒステリシス等は実機評価後に検討する。
- 実停止の確認方法。停止・到着の優先順位は6章のとおり。
- 走行時間上限・進捗停滞の検知は将来検討とし、今回は追加しない。

- 実機の指令Y方向と、斥力を加算した際の左右の動作。

- 影響距離の有無。現行の回避成分は検出範囲内で働き、検出範囲の上端でもゼロにならない。
  検出範囲の境界では斥力が切り替わる。
- 最近点の切り替えで方向が急変する場合のヒステリシスや平滑化。
- 横方向成分による回り込みの実機評価。障害物を通過できることは保証しない。

## 11. 検証計画

1. 座標変換、横ずれ符号、角度折り返し、並進・回転の上限制限を単体検証する。
2. 指定したA・Bの保持、受付前のPoseでは開始しないこと、受付後1個の新規有効Poseでの走行準備、長時間の未受信待機と受信途絶時の値保持を検証する。PとAが異なる場合の追従、連続Goal・再実行でのAの更新も確認する。
3. 終点手前・通過後の速度符号、許容距離の境界を含む1回の到着判定、範囲外での追従継続を検証する。Goal受付済みIDLE・PAUSE中の到着、障害物より到着を優先すること、終了後に範囲外へ出ても次のGoalまで停止することも確認する。
4. 入力停止時は最後の値で制御を継続し、不正値ではゼロ出力になることを検証する。
5. 実機で方位基準と左右・回転符号を確認し、低速で各制御成分を個別評価する。
6. 合成走行で位置、姿勢、e_CT、e_theta、速度指令、状態、入力時刻を記録し、停止距離と1回判定による到着位置を評価する。

### 11.1 障害物回避と接近停止の検証

- Bool検出ノードが有効な距離0.10 m以下でtrueを配信し、全速度がゼロになる。
- 回避用のグループ配信が空でも、Boolがtrueなら停止する。
- Boolのfalseによる復帰確認と、受信途絶時の最後の値の保持を確認する。
- 障害物なしで従来の経路追従を維持する。
- 正面・左・右の障害物に対して、斥力と横方向成分を合成した指令の向きを確認する。
- 車体中心から正面0.5 m、K=0.12、横ずれゼロで、制限前の指令が (−0.33, −0.28) m/sとなり、合成速度上限で制限される。
- 斥力K/r²と横方向成分0.07/r²を加算し、近距離でも最終指令は合成速度上限を超えない。
- 障害物を通過して斥力がなくなると、横ずれ復帰成分で経路に戻る。
- 最近点の切り替え、空配列、受信途絶、既存の停止入力を区別して動作する。

元資料はユーザー提供の `path_control_spec.html`（ドラフトv1.0）。始点指定以外の本文は現行コードとYAMLを基準に記述する。実機動作は未検証。

## 12. 実装時の確定事項

- 統合Poseを購読する。異常時はGoalを失敗終了する。新しいGoalの指定A・Bを保持し、IDLEで受付後の新規有効Poseを待つ。
- 状態通知はJSON文字列。state、reason、error、init_samples、start、goalを20 Hzで配信する。init_samplesは互換用に常に0とし、startは指定A、goalは指定Bを示す。reasonはnonfinite_pose、pose_timestamp、duplicate_or_reversed_stamp、frame_mismatch、invalid_quaternion、clock_backwards、degenerate_path、obstacle_groups_timestamp、invalid_obstacle_group、obstacle_groups_frame_mismatch。PAUSE時はobstacle_detectedまたはobstacle_clearing、キャンセル結果のreasonはAction Resultで通知する。IDLE・正常走行・到着時のstatusのreasonは空文字列。
- 非ゼロの速度指令は20 Hz。停止状態への入力遷移時はゼロ指令を即時追加配信する。
- ゲイン・速度・トピックなどは起動時固定のread-onlyパラメーター。始点と終点はAction Goalごとに受信する。
- 経路長が1e-9 m未満なのに移動が必要になった場合はdegenerate_pathで停止する。
- ノード正常終了時はゼロ指令を送信する。終了時の配信到達は保証できないため、下位のタイムアウトも継続する。

## 13. Actionによる走行指示

### 13.1 構成

```mermaid
flowchart TD
    SEQ[Pathシーケンサ<br/>Action Client]
    CLI[ROS 2 CLI<br/>単体試験用Client]
    PC[Pathコントローラ<br/>Action Server]
    UWB[UWB位置推定]
    ZED[ZED方位配信]
    POSE[車体中心Pose推定]
    LIDAR[YDLIDARドライバ]
    FILTER[LiDAR自車体フィルタ]
    GROUP[障害物グループ化]
    STOP[接近停止判定]
    RPM[Twist→RPM変換]
    MOTOR[Roboteqドライバ]
    LOG[Path Controlロガー]

    SEQ -->|Goal・キャンセル要求| PC
    PC -->|受付応答・Result| SEQ
    CLI -->|Goal| PC
    PC -->|受付応答・Result| CLI
    UWB --> POSE
    ZED --> POSE
    POSE -->|/uwb/robot_pose| PC
    LIDAR -->|/scan| FILTER
    FILTER -->|/scan_filtered| GROUP
    LIDAR -->|/scan| STOP
    GROUP -->|/lidar/obstacle_groups| PC
    STOP -->|/lidar/obstacle_detected| PC
    PC -->|/rov_cmd_vel| RPM
    RPM --> MOTOR
    PC -->|/path_control/status| LOG
```

Path ControlがAction Server、シーケンサまたはCLIがAction Clientとなる。シーケンサは別ノードで、目的地の順序を管理する。既存launchはセンサー・Path Control・モーター系・ロガーを起動する。シーケンサ自体は本パッケージに含めない。

### 13.2 Actionインターフェース

- 名前：`/path_control/execute`（`action_name` で起動時に変更可能）
- 型：`path_control_interfaces/action/ExecutePath`
- 同時実行：1 Goal。受付予約中・実行中・終了処理中の追加Goalは拒否する。
- Feedbackは配信しない。監視・ログには `/path_control/status` を使い、完了の判断にはAction Resultを使う。

```text
# Goal
geometry_msgs/PointStamped start
geometry_msgs/PointStamped target
---
# Result
string reason
---
# Feedback: empty
```

| Goal項目 | 受付条件・意味 |
| --- | --- |
| `start.header.frame_id` / `target.header.frame_id` | `world_frame_id` と一致。座標変換はしない |
| `start.header.stamp` / `target.header.stamp` | 固定目標のため使用しない。CLIでは0でよい |
| `start.point.x/y` / `target.point.x/y` | 有限の平面座標 [m] |
| `start.point.z` / `target.point.z` | 0。NaN・無限大も拒否する |

startとtargetはともに必須とし、省略を現在位置で補完するモードは設けない。Action定義の変更には再ビルドと全Clientの更新が必要となる。

不正Goalは受付拒否とし、走行を開始しない。受付済みGoalは次のいずれかで一度だけ終了する。

| 終了 | Action標準状態 | Resultのreason |
| --- | --- | --- |
| 到着 | SUCCEEDED | `goal_reached` |
| 入力・経路異常 | ABORTED | 7章の異常理由 |
| キャンセル | CANCELED | `client_cancel` |

Goal受付時に指定A・Bを保持し、受付後の最初の新規有効Poseで走行準備と到着判定を行う。センサーの最後の値・時刻順序・障害物の検知状態は区間間で引き継ぐ。

成功・異常終了時はゼロ指令と終了状態のstatusを配信してからActionを終了する。キャンセル時は8章の手順で終了する。終了処理後はGoalなしのIDLEのstatusを配信する。Goal受付済みのIDLEでは `start` と `goal` に指定A・Bを保持する。GoalなしのIDLEでは `start` と `goal` はnull、`init_samples` は0、`reason` は空文字列。ロガーはstartの破棄を記録し、同じ始点座標の連続Goalも別区間として記録する。Goal目標はstatusのgoalを通じて記録する。

### 13.3 起動と単体走行

```bash
colcon build --packages-up-to path_control
source install/setup.bash
ros2 launch path_control path_control.launch.py
```

別ターミナルで始点と終点を送信する。

```bash
source install/setup.bash
ros2 action send_goal \
  /path_control/execute \
  path_control_interfaces/action/ExecutePath \
  "{start: {header: {frame_id: world}, point: {x: 0.0, y: 0.0, z: 0.0}}, target: {header: {frame_id: world}, point: {x: 2.0, y: 1.0, z: 0.0}}}"
```

キャンセルはAction Clientの `cancel_goal_async()` などで要求する。Clientの終了・通信断だけでは自動キャンセルされず、Goalを継続する。次の区間は前のResultを受信してから送信する。

### 13.4 検証

Goalなしの停止待機、Goal受付後のIDLE維持と新規有効Pose受信による遷移、Pose待ち中の追加Goal拒否、不正Goalの拒否、実行中Goalの拒否、正常到着、連続Goal、初期位置が到着範囲内、Goal受付済みIDLE・DRIVE・PAUSEからのキャンセル、到着とキャンセルの競合、障害物停止・復帰、入力異常時の失敗終了と再実行を検証する。
