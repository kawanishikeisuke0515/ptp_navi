# path_control

仕様書：[Path Control 全体仕様（Markdown）](docs/path_control_parameters_ja.md) ／ [HTML](docs/path_control_parameters_ja.html)

Actionインターフェース・走行制御・ERROR条件を一つの文書にまとめています。

始点A・終点BをAction Goalで指定する。Goal受付後はIDLEで新規有効Poseを待ち、条件が揃えばDRIVEへ移る。INIT・CANCELINGは設けない。

UWB由来の車体中心Poseから直線経路を追従し、`/rov_cmd_vel`に速度指令を出すROS 2パッケージ。

Action定義を変更したため、既存Clientも再ビルドし、Goalに`start`を追加する。`init_sample_count`は廃止した。

## 設定・起動

`config/path_control.yaml` でゲイン・速度・トピックを設定する。始点と終点はAction Goalで指定する。起動時は速度ゼロでGoalを待つ。

```bash
cd /path/to/ptp_navi
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to path_control
source install/setup.bash
ros2 launch path_control path_control.launch.py
```

別のYAMLを指定する場合：

```bash
ros2 launch path_control path_control.launch.py config_file:=/absolute/path/to/path_control.yaml
```

このlaunchで次をまとめて起動する。

- ZED公式wrapper（zed_wrapper_data_hub経由）
- ZED方位配信
- UWB距離取得・位置推定
- 車体中心位置・姿勢推定
- YDLIDARドライバ・LiDAR自車体フィルタ・障害物グループ化・接近停止判定
- Twist→RPM変換・Roboteqドライバ
- Jetson電力配信
- Path Control

ZED SDK・公式wrapper、UWBとRoboteqのポート、方位校正、アンカー座標は事前に準備する。
同じノードを別ターミナルから重複起動しない。
Goal受付後、新規有効Pose待ちはIDLEで停止待機する。受信途絶時は最後の値を保持し、不正入力のみ異常として扱う。

```bash
# モーターを起動せずセンサー・速度指令を確認
ros2 launch path_control path_control.launch.py start_locomotion:=false
# Jetson電力監視を省略
ros2 launch path_control path_control.launch.py start_power:=false
# 既存のセンサーを使用し、Path Control単体で起動
ros2 launch path_control path_control.launch.py start_sensors:=false start_locomotion:=false start_power:=false
```

車輪設定は `locomotion_config:=/absolute/path/to/config.yaml`、
中心姿勢補正設定は `robot_pose_config:=/absolute/path/to/config.yaml` で指定可能。

Goal受付後の最初の新規有効Poseで到着・経路・障害物制限を確認して走行する。指定始点Aは現在位置Pと区別し、走行中固定する。到着・異常・キャンセル後は停止して次のGoalを待つ。

```bash
ros2 action send_goal /path_control/execute path_control_interfaces/action/ExecutePath \
  "{start: {header: {frame_id: world}, point: {x: 0.0, y: 0.0, z: 0.0}}, target: {header: {frame_id: world}, point: {x: 2.0, y: 1.0, z: 0.0}}}"
```

Pose待ち中を含め、Goal受付済み・終了処理中の追加Goalは拒否する。Resultは成功時 `goal_reached`、キャンセル時 `client_cancel`、失敗時は異常理由を返す。Feedbackは配信しない。Clientの終了だけではキャンセルされない。

## トピック

| 方向 | 名前 | 型 | 内容 |
| --- | --- | --- | --- |
| 入力 | `/uwb/robot_pose` | geometry_msgs/PoseStamped | 車体中心位置・姿勢 |
| 入力 | `/lidar/obstacle_groups` | lidar_obstacle_interfaces/ObstacleGroupArray | 最近点の距離・角度による回避 |
| 入力 | `/lidar/obstacle_detected` | std_msgs/Bool | 周期配信する障害物検知（LiDAR距離10 cm以下でtrue、停止） |
| 出力 | `/rov_cmd_vel` | geometry_msgs/Twist | 20 Hz、停止・異常遷移時は追加の即時ゼロ指令 |
| 出力 | `/path_control/status` | std_msgs/String | 20 HzのJSON（state, reason, error, init_samples, start, goal） |

入力は有限値、単位Quaternion（ノルム誤差0.01以内）、指定frame_id、単調増加かつ未来でないstampを要求する。
Path Control内では受信停止・stampの古さによる停止は行わず、最後のPoseで制御を継続する。上流・下位ノードのタイムアウトは維持する。
パラメーターはすべて起動時固定。異常時はActionをABORTEDで終了し、IDLEで次のGoalを待つ。

## 障害物回避

`/lidar/obstacle_groups` の最近点から `K/r^n` の斥力と `0.07/r^n` の横方向成分を作り、既存座標変換後の経路速度へ加算する。
現行YAMLは `obstacle_repulsion_gain: 0.12`、`obstacle_repulsion_exponent: 2.0`。
斥力単独の上限は設けず、合成速度に `max_linear_speed_m_s` を適用する。
回避対象がある間は最低速度へ引き上げない。空配列を受信したら斥力をゼロにする。
回避情報は受信途絶時も最後の値を保持し、不正値ではGoalを失敗終了して停止する。
距離・角度は車体中心基準（グループ検出側で前方オフセット0.335 mを補正）、正面0 rad、反時計回りが正を前提とする。

launchは `ydlidar_ros2_driver/ydlidar_launch.py` と
`lidar_self_filter`・`lidar_obstacle_group`・`lidar_obstacle_detector` を起動する。
接続は `/scan → lidar_self_filter → /scan_filtered → obstacle_group`、
停止判定用 `obstacle_detector` は生の `/scan` を購読する。
`ydlidar_ros2_driver` を事前にインストールし、使用するポート・機種の設定で
`ros2 launch ydlidar_ros2_driver ydlidar_launch.py` が動作するよう準備する。
ドライバは子launchの既定設定で起動する。

`start_lidar` の既定値は `start_sensors` に従う。既存のLiDARドライバ・処理ノードを使う場合は
`start_lidar:=false` で重複起動を避ける。
`start_obstacle_detection`（停止判定）と `start_obstacle_group`（自車体フィルタ・グループ化）は
個別に指定でき、既定値はそれぞれ `start_lidar` に従う。
YDLIDARドライバ自体の起動は `start_lidar` で切り替える。

```bash
# ドライバと停止判定を起動し、回避用のグループ化は起動しない
ros2 launch path_control path_control.launch.py start_obstacle_group:=false
# ドライバとグループ化を起動し、停止判定は起動しない
ros2 launch path_control path_control.launch.py start_obstacle_detection:=false
```

```bash
# 他のセンサーを起動せず、LiDARドライバ・処理ノードを起動
ros2 launch path_control path_control.launch.py start_sensors:=false start_lidar:=true start_locomotion:=false start_power:=false
# 自車体フィルタ設定を指定
ros2 launch path_control path_control.launch.py lidar_filter_config:=/absolute/path/to/lidar_self_filter.yaml
```

LiDARの初回受信待ちは行わないため、走行前に `/scan` と両障害物トピックの配信を確認する。

## 障害物による一時停止

`obstacle_topic`（既定 `/lidar/obstacle_detected`）で true を受信すると、走行中は
`PAUSE` に遷移し、その受信コールバックでゼロ速度を送信する。
初期化中に検知した場合も、サンプル収集完了後は走行せず `PAUSE` に入る。
開始位置と目標は保持し、停止中も位置情報を更新する。
`DRIVE`・`PAUSE` 中は、新規有効位置が一度でもゴール許容範囲内に入ると
`COMPLETE` に遷移し、即時ゼロ指令を送信する。初期化完了時も同じ判定を行う。
入力異常を最優先とし、到着判定は障害物による走行制限より優先する。

false が `obstacle_clear_sec`（既定1秒）継続すると、新しい false の受信時に復帰する。
現在位置がゴール範囲外なら `DRIVE` に戻る。範囲内なら `COMPLETE` とする。
途中の true で解除待ち時間をリセットする。受信間隔ではリセットしない。
受信途絶時は最後のBoolを保持する。位置情報の不正入力は `ERROR` を優先する。終了処理中は確定済みの結果を維持する。

既存構成との互換性のため、障害物情報の監視は最初の受信から開始する。
一度も受信していない場合は障害物情報による走行制限を行わない。
障害物解除には、解除待ち時間経過後に新しい false を受信する必要がある。

## 検証と仕様

```bash
source install/setup.bash
ROS_LOG_DIR=/tmp/path_control_test_logs ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST \
  python3 -m pytest -q src/path_control/test
```

制御・状態遷移の単体テストと、実ROSトピックによる駆動指令・異常停止の統合テストを含む。
実機での座標整合・追従性は未検証。UWBの移動平均遅延はそのまま残る。

到着確認の保持時間は設けない。COMPLETE後は位置が許容範囲外に出ても再走行しない。

- [全体仕様（Markdown）](docs/path_control_parameters_ja.md)
- [全体仕様（HTML）](docs/path_control_parameters_ja.html)

## 実験ログ

Launchは既定で `path_control_logger` も起動する。保存先は
`~/path_control_logs/<UTC日時>_<一意なID>/`。`start_logger:=false` で無効化できる。
OptiTrack配信ノードはこのLaunchでは起動しない。配信済みのPoseを購読する。
`start_logger:=true`（既定）では中心位置への変換ノードも起動し、
`config/optitrack_center.yaml` のオフセットで補正した `/optitrack/robot_pose` をログに保存する。
変換設定は `optitrack_center_config` 引数で指定できる。

```bash
# 別のロガー設定を指定
ros2 launch path_control path_control.launch.py logger_config:=/absolute/path/to/logger.yaml
# ロガー単体で起動
ros2 run path_control path_control_logger --ros-args \
  --params-file /absolute/path/to/logger.yaml
```

設定の雛形は `config/path_control_logger.yaml`。OptiTrackのRigidBody名は
`config/optitrack_center.yaml` の `input_topic` に設定する。

| ファイル | 内容 |
| --- | --- |
| `status.csv` | 制御状態・理由・始点A・目標B・受信したJSON全文 |
| `events.csv` | Aの確定・破棄イベントと走行区間番号 |
| `cmd_vel.csv` | ローバー指令 linear.x/y [m/s]、angular.z [rad/s] |
| `optitrack.csv` | 補正後の中心位置xyz [m]、剛体Quaternion、OptiTrack座標系 |
| `uwb_position.csv` | 三辺測位位置xy [m]、valid、デバイス時刻 |
| `robot_pose.csv` | 制御入力となる補正後の車体中心位置・姿勢 |
| `timeline.csv` | 既定20 Hzで各ストリームの最新値・受信有無・鮮度を並べた表 |
| `metadata.yaml` | ロガー設定、単位、各ノードから取得した実パラメータ |

各受信CSVは受信ごとに1行保存する。共通列はROS受信時刻・単調増加時計の受信時刻
（いずれも整数ns）、元のheader時刻・frame_id、値の有効性、走行区間番号。
headerのない指令・statusの元時刻は空欄。未受信の値も空欄とし、ゼロで埋めない。
`timeline.csv` は補間・厳密な同期を行わず、最新受信値を保持する。
`age_sec` は単調増加時計による受信後経過時間で、既定0.6秒を超えると `stale=True`。
元の計測時刻の遅れは `source_stamp_ns` とROS受信時刻から別途確認する。

Aは `/path_control/status` の `start` を記録し、ロガーでは再推定しない。
Aが未確定から確定、または別座標へ変わると `segment_id` が増える。
Goal終了時のA破棄→次Goalでの再確定は、同じ座標でも別区間になる。
区間番号はロガーが観測した順序による。途中起動した場合の開始前データは復元できない。
各最新値にも受信時の区間番号が残るため、区間をまたいで保持された値を識別できる。

実パラメータは制御・UWB測位・車体Pose・ZED方位・RPM変換の各ノードから、
サービス接続後に非同期で1回取得する。アンカー位置・フィルタ・車体補正・制御ゲインなどを
含み、取得時刻も保存する。途中の設定変更履歴は対象外。
正常終了時は取得できなかったノードを `missing_parameter_snapshots` に記録する。
センサーが未接続でも他ストリームの記録は継続する。

OptiTrackはbest effort、他はreliableで購読する。ログは毎秒flushし、正常終了時にcloseする。
強制終了・電源断では最後のバッファが失われる可能性がある。
OptiTrackの中心補正オフセットを実測して設定し、
UWBとOptiTrackの座標系を揃えてから誤差を評価する。

### OptiTrackのロボット中心位置への補正

`path_control.launch.py` はロガーと一緒に変換ノードを起動する。
変換ノードだけを単独で使う場合は、以下で起動する（同時に二重起動しないこと）。

```bash
colcon build --packages-select path_control
source install/setup.bash
ros2 launch path_control optitrack_center.launch.py
```

`config/optitrack_center.yaml` の `center_to_rigid_body_x_m`,
`center_to_rigid_body_y_m`, `center_to_rigid_body_z_m` に、**ロボット中心から剛体原点へ向かうベクトルを、剛体ローカルXYZ軸で表した値 [m]** を設定する。
初期値はすべて0なので、実機で測定して設定すること。軸はMotiveの剛体定義に従うため、Xが車体前方とは限らない。

入力は `/vrpn_mocap/RigidBody_1/pose`、出力は `/optitrack/robot_pose`。
`中心位置 = 剛体原点位置 − R(剛体Quaternion) × オフセット` で3次元補正する。
測定時刻、座標系、剛体の姿勢は保持する。非有限値や不正なQuaternionは配信しない。
UWBのworld座標系への変換や、剛体軸から車体軸への姿勢補正は行わない。

`path_control_logger.yaml` の `optitrack_pose_topic` は既定で `/optitrack/robot_pose`。
`optitrack.csv` と `timeline.csv` の `optitrack_x/y/z` に補正後の中心位置が記録される。
既存の制御入力は引き続き `/uwb/robot_pose`。
