# lidar_obstacle_group

`/scan_filtered` の連続点をグループ化して `/lidar/obstacle_groups` に配信する。

代表点は車体中心から最も近い点とし、distance_mは中心からの距離、angle_radは前方0・左が正の角度になる。入力の角度は前方0・左が正で、LiDARは車体前端中央に固定されている前提。

起動時パラメータ：

| 名前 | 初期値 | 意味 |
| --- | --- | --- |
| `lidar_forward_offset_m` | 0.335 | 車体中心からLiDARまでの前方距離［m］。除去範囲のバッファではなく車体実寸67cmの半分 |
| `output_frame` | `base_link` | 車体中心を原点とし、前方x・左方yの軸を持つ出力フレーム名 |

内部計算では左右x・前後yを使うが、出力の距離・角度は通常のROS平面極座標と同じ意味となる。TFは参照・配信しない。`base_link` が別の原点を表す構成では、実際の車体中心フレーム名を指定すること。

```bash
ros2 run lidar_obstacle_group obstacle_group --ros-args \
  -p lidar_forward_offset_m:=0.335 -p output_frame:=base_link
```

グループ分割に使う距離差0.3m、検出範囲0.1〜1.0mは従来どおりLiDAR基準。3点以上のグループから中心基準の最近点を選び、中心距離の近い順に最大3グループを配信する。NaN・Infは無効点となり、グループを区切る。入力headerの時刻は保持し、出力frame_idだけを指定した中心フレームに置き換える。

`/scan_filtered` 自体はLiDAR基準のまま。中心距離は車体表面とのすき間ではない。停止用ノードやその閾値は変更していない。path_controlが既にLiDAR基準のグループを受信している場合は、出力フレーム変更時にpath_controlも再起動する（受信フレーム変更の検出によるエラーを避けるため）。
