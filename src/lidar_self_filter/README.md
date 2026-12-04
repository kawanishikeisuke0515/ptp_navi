# lidar_self_filter

車体の自己反射をLaserScanから除去するROS 2ノード。
前方±80°は通し、それ以外ではLiDAR原点の矩形内にある点だけNaNにする。
判定用の内部座標はxが左、yが前。TFは使用しない。
初期の除去範囲は左右±0.35 m、後方0.70 m、前方0.05 m（前方±80°は通過）。

## ビルド・起動

ROS 2 Jazzyの環境を読み込んだ状態で実行する。

```bash
cd /home/keisuke-kawanishi/robotics/public/ptp_navi
colcon build --packages-select lidar_self_filter
source install/setup.bash
ros2 launch lidar_self_filter lidar_self_filter.launch.py
```

入力は `/scan`、出力は `/scan_filtered`。トピックや設定はlaunch引数で変更できる。

```bash
ros2 launch lidar_self_filter lidar_self_filter.launch.py \
  input_topic:=/scan output_topic:=/scan_filtered \
  config_file:=/absolute/path/to/lidar_self_filter.yaml
```

設定は起動時のみ読み込み、動的変更は拒否する。
既存のグループ化ノードは別途起動し、入力をremapする。

```bash
ros2 run lidar_obstacle_group obstacle_group --ros-args -r /scan:=/scan_filtered
```

統合launchと停止用ノードの接続は変更していない。
NaNは未観測を意味し、空き領域の証明にはならない。
実機では停止状態で生のスキャンと出力をRVizに重ねて確認する。

## テスト

```bash
colcon test --packages-select lidar_self_filter
colcon test-result --verbose
```

詳細は [設計仕様書](docs/lidar_self_filter_spec_ja.md) を参照。
