# path_sequencer

`config/path_sequencer.yaml`の絶対座標を順番に実行する。
起動すると自動で走行を開始するため、実行前に`segments`の各区間の始点`start`・終点`target`を編集する。
各Goalにはその区間に指定した始点・終点を渡す。前区間の終点から始点を補完しない。
旧形式の`start`＋`targets`は、区間ごとの`segments`形式への変更が必要。

```bash
source /opt/ros/jazzy/setup.bash
colcon build --packages-up-to path_sequencer
source install/setup.bash
# Controllerと関連ノード一式を含む起動
ros2 launch path_sequencer path_sequencer.launch.py
# Controllerが既に起動している場合はシーケンサーのみ
ros2 run path_sequencer path_sequencer
```

統合launchは既存の`path_control.launch.py`を利用し、UWB・ZED・LiDAR・
位置姿勢推定・モーター制御・電力監視・ロガーを既定で起動する。
既存launchの`start_sensors`、`start_locomotion`などの引数も利用可能。
同じノードを重複起動しない。

```bash
# モーターとセンサーを起動せず確認する場合
ros2 launch path_sequencer path_sequencer.launch.py \
  start_sensors:=false start_locomotion:=false start_power:=false start_logger:=false
# 別の座標列を使用
ros2 launch path_sequencer path_sequencer.launch.py route_file:=/absolute/path/route.yaml
```

単独起動でパスや座標系を変更する場合はROSパラメーター
`route_file`、`world_frame_id`、`action_name`を指定する。
統合launchではcontroller設定の座標系・Action名を自動で共有する。

`Ctrl+C`で後続送信を停止し、実行中のActionをキャンセルして終了する。
統合launch全体への`Ctrl+C`ではcontrollerも終了するため、キャンセル確認前に
接続先が消える場合がある。その場合は警告を出して終了する。
controller自身の終了時ゼロ速度指令も既存のまま利用する。
全地点完了時はシーケンサーのみ正常終了し、controller一式は停止状態で稼働を続ける。
再実行はシーケンサーを起動し直す。

[仕様書](doc/path_sequencer_spec_ja.md)
