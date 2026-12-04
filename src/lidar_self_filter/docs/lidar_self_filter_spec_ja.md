# LiDAR Self Filter 設計仕様書

Version: 0.2 draft
Date: 2026-12-03
Status: 初版実装済み（実機未検証）

## 1. 目的と対象範囲

新規ROS 2ノード `lidar_self_filter` を作成し、LaserScanから車体自身の反射点を除去した `/scan_filtered` をpublishする。

前方−80°〜＋80°は無加工で通過させ、それ以外の方向では車体矩形内の反射点だけをNaNに置き換える。側方・後方を角度だけで一律に削除せず、車体の外にある障害物の点を保持する。

本ノードはフィルタ処理のみを担当する。LiDARドライバ、障害物グループ化、停止・復帰判断、遮蔽された領域の推定は担当しない。新規パッケージとして実装し、既存ノードや統合launchの挙動は変更しない。

## 2. 前提と座標定義

- 車体の実寸は一辺0.67 mの正方形とする。
- 除去矩形には余裕を持たせ、左右各0.35 m、後方0.70 m、前方0.05 mとする。実寸に対して左右各0.015 m、後方0.03 mのバッファを含む。
- LiDAR原点は車体前端の左右中央にある。
- LaserScanの0°は車体前方、正の角度は左方向とする。
- LiDARは車体に固定され、取り付け方向は上記の角度基準に一致する。
- 判定用の内部座標は **xが左右（左が正）、yが前後（前が正）** とする。
- この内部座標はROSのフレーム定義を変更するものではない。出力のframe_idとビーム角度は入力のまま維持する。
- `base_link`、TF、取り付け位置の変換パラメータは使用しない。

```text
                    前方（+y、0°）
                           ↑
     左（+x、+90°）← LiDAR → 右（−x、−90°）
                  ┌─────────────┐ y = 0
                  │    車体     │
                  │             │
                  └─────────────┘ y = −0.70
             x = +0.35    x = −0.35
                           ↓
                     後方（±180°）
```

前方約3.5cmに見える筐体反射（距離0.27 m、角度1.44 rad）への対策として、除去矩形をLiDAR原点より前方5cmまで広げる。前方±80°の通過条件を優先するため、この範囲内の点は除去しない。上図のy=0は車体前端の基準であり、除去矩形の前端はy=0.05となる。

矩形はLiDARの走査面における車体除去範囲として扱い、高さ方向の判定は行わない。実機の取り付け位置が前端中央からずれる場合は、実測に合わせて境界値を変更する。

## 3. ノードと入出力

| 項目 | 仕様 |
| --- | --- |
| パッケージ | `lidar_self_filter`（新規、ament_python） |
| ノード名・実行名 | `lidar_self_filter` |
| 実装言語 | Python / rclpy |
| 購読トピック | `scan`（ルート名前空間では `/scan`） |
| 配信トピック | `scan_filtered`（ルート名前空間では `/scan_filtered`） |
| メッセージ型 | 入出力とも `sensor_msgs/msg/LaserScan` |
| QoS | 入出力とも `qos_profile_sensor_data` |
| 配信契機 | 正常な入力スキャン1件につき出力1件 |

トピック変更はROS remappingで行う。入力と出力を同一の解決済みトピック名にする設定は、ループ防止のため起動時エラーとする。新規カスタムメッセージは作成しない。

## 4. パラメータ

距離の単位はm、設定上の角度の単位はdegとする。初版では起動時のみ設定可能とし、変更時はノードを再起動する。

| 名前 | 型 | 初期値 | 内容 |
| --- | --- | --- | --- |
| `x_min` | double | −0.35 | バッファ込みの除去範囲右端 |
| `x_max` | double | 0.35 | バッファ込みの除去範囲左端 |
| `y_min` | double | −0.70 | バッファ込みの除去範囲後端 |
| `y_max` | double | 0.05 | LiDAR原点より前方5cm（筐体反射対策） |
| `margin` | double | 0.0 | 矩形の各辺を外側に広げる距離 |
| `front_passthrough_half_angle_deg` | double | 80.0 | 前方通過範囲の半角。境界を含む |

全値を有限値とし、`x_min < x_max`、`y_min < y_max`、`margin >= 0`、`0 <= front_passthrough_half_angle_deg < 180` を満たすこと。不正な設定では起動せず、理由をログに出す。

境界値には上記のバッファを含めているため、`margin` は追加の余白として扱う。marginを広げても、前方通過範囲を優先する。余白を広げた範囲内にある車体外の物体も除去され得るため、初期値は0.0とする。

設定例：

```yaml
lidar_self_filter:
  ros__parameters:
    x_min: -0.35
    x_max: 0.35
    y_min: -0.70
    y_max: 0.05
    margin: 0.0
    front_passthrough_half_angle_deg: 80.0
```

## 5. フィルタ処理

入力メッセージの独立したコピーを作成する。入力そのものは変更しない。各ビームを次の順序で処理する。

1. 距離がNaN・Infまたは計測範囲外なら、元の値を保持する。
2. `angle_min + i * angle_increment` から角度を求め、−π〜＋πに正規化する。
3. 前方通過範囲内なら、元の距離を保持する。
4. 反射点を内部座標に変換する。
5. 余白込みの車体矩形内なら、そのビームの距離だけNaNにする。矩形境界上も除去する。
6. 全ビームの処理後にpublishする。

```python
filtered = deepcopy(scan)
half_angle = math.radians(front_passthrough_half_angle_deg)

for i, distance in enumerate(scan.ranges):
    if not math.isfinite(distance):
        continue
    if not scan.range_min <= distance <= scan.range_max:
        continue

    angle = scan.angle_min + i * scan.angle_increment
    angle = math.atan2(math.sin(angle), math.cos(angle))
    if abs(angle) <= half_angle:
        continue

    x = distance * math.sin(angle)  # 左右：左が正
    y = distance * math.cos(angle)  # 前後：前が正
    if (x_min - margin <= x <= x_max + margin
            and y_min - margin <= y <= y_max + margin):
        filtered.ranges[i] = math.nan

publisher.publish(filtered)
```

計算式は本書の内部座標用である。通常の「xが前方、yが左方」の式と取り違えないこと。float32の距離・角度表現と三角関数の丸め誤差を考慮し、矩形境界に1e-7 m、前方通過角の境界に1e-7 radの数値許容誤差を設ける。これは物理的な余白を表すmarginとは区別する。前掲の擬似コードではこの許容誤差を省略している。

## 6. メッセージの保持と異常時動作

変更するのは除去対象の `ranges[i]` だけとする。以下は入力のまま保持する。

- header全体（frame_id、stamp）
- angle_min、angle_max、angle_increment
- time_increment、scan_time
- range_min、range_max
- rangesの長さ、順番、除去対象外の値
- intensities全体（除去点に対応する値も変更しない）

空のrangesは空のままpublishする。角度メタデータが非有限、複数点のスキャンでangle_incrementが0、距離上下限が非有限または `0 <= range_min < range_max` を満たさない場合は、そのスキャンを破棄して頻度を制限した警告を出す。負のangle_incrementは処理可能とする。

角度計算と走査順序にはranges長・angle_min・angle_incrementを使用し、angle_maxから配列を作り直さない。時刻に依存した補間や動き補正はしない。入力が途絶した場合は出力も止め、古いスキャンを再配信しない。

## 7. 後段との接続

```text
LiDARドライバ
  /scan
    ↓
lidar_self_filter
  /scan_filtered
    ↓ remap: /scan → /scan_filtered
lidar_obstacle_group
  /lidar/obstacle_groups
```

既存の `lidar_obstacle_group` は `/scan` を直接購読しているため、接続時はlaunchのremappingで変更する。NaNは既存の距離比較でも無効点となる。NaN位置でグループが分割されることも確認する。

既存の `path_control.launch.py` には現状LiDAR関連ノードの起動定義がないため、新規ノード用の単独launchを用意し、統合時にLiDARドライバ・グループ化ノードの起動元と重複しないよう組み込む。

停止用 `lidar_obstacle_detector` の入力切り替えは、本ノード単体の導入と分けて検討する。グループ化ノードにも検出距離・最低点数・最大グループ数の制限があるため、フィルタ後の点が残ることと後段の検出成立は別に確認する。

## 8. 未観測領域と復帰判定

NaNは空き領域を意味しない。車体がビームを遮った場合、その自己反射を消しても奥の障害物は観測できない。また、LaserScan単体では元のNaNと本フィルタによるNaNを区別できない。

本ノードは空き判定や除去ビームの補間を行わず、除去マスクの別トピックも初版では提供しない。復帰判定に利用する際は、必要な方向の観測状況を後段で扱う設計が必要であり、グループが空であることだけで安全を判断しない。

ドライバが前方±90°しか出力していない場合、本ノードで後方の観測を追加することはできない。側方・後方の確認には、その方向を含む生のスキャンが必要である。

## 9. 想定ファイル構成

初版のファイル構成。フィルタ計算はROSノードの入出力処理から分離する。

```text
lidar_self_filter/
  package.xml
  setup.py
  setup.cfg
  resource/lidar_self_filter
  lidar_self_filter/
    __init__.py
    lidar_self_filter.py
    filter.py
  config/lidar_self_filter.yaml
  launch/lidar_self_filter.launch.py
  docs/lidar_self_filter_spec_ja.md
  test/test_filter.py
  test/test_node.py
```

主な実行依存は `rclpy`、`sensor_msgs`、launch用の `launch`、`launch_ros` とする。TF関連の依存は追加しない。

## 10. 受け入れ条件

### 10.1 自動確認

- 前方0°、±80°の点が矩形・marginに関係なく保持される。
- 側方・斜め後方・真後ろについて矩形内の点が除去され、外の点が保持される。
- 真後ろの0.70 mが除去され、それを明確に越えた点が保持される。
- 左右の±0.35 mを含む矩形境界が期待どおり判定される。
- 0〜2π表現の角度、負のangle_incrementでも方向判定が成立する。
- 元のNaN・±Inf・計測範囲外の値が保持される。
- 除去点以外のフィールドと配列長が保持され、入力が変更されない。
- 不正パラメータで起動に失敗し、不正なスキャンメタデータで出力しない。
- remapping後にグループ化ノードがフィルタ出力を受信する。

### 10.2 実機確認

ロボットを停止した状態で、生の `/scan` と `/scan_filtered` をRVizに重ねる。

1. 生のスキャンに側方・後方のビームが含まれることを確認する。
2. 箱を左真横・右真横・左右斜め後ろ・真後ろに配置する。
3. 車体の反射点が消え、車体のすぐ外にある箱の点が残ることを確認する。
4. 前方±80°の点が変化しないことを確認する。
5. 残る自己反射がある場合だけ、実測境界やmarginを調整する。
6. 後段のグループ出力も確認する。車体に遮られて箱が生のスキャンに映らない場合は、フィルタによる欠落と区別する。

停止・復帰動作の検証は、未観測領域を扱う後段仕様を確定してから別途実施する。
