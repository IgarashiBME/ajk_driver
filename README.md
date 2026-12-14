# ajk_driver

`/rc_pwm` の左右指令を AJK の指令フレームに変換し、
TWE-Lite（無線モジュール）経由で送信する ROS 2 Jazzy 用ドライバです。
ROS 1 版の AJK 制御ノード（`controller.py`）を置き換えます。

## 入出力

- Subscribe: `/rc_pwm` (`std_msgs/msg/UInt16MultiArray`, Best Effort)
  - `data[0]`: 左、`data[1]`: 右（`data[2]` 以降は無視）
  - `look_ahead_control` は `driver_mix=0.0`（roboteq_driver と同じ）で使用
- Subscribe: `/parameter_events`
  - `/mavlink_bridge_node` の `ajk_engine` を監視し、0.5 以上でエンジン ON
- Service client: `/mavlink_bridge_node/get_parameters`
  - `ajk_engine` を 1 秒ごとに問い合わせ、取りこぼした変更を補正する
- 出力: TWE-Lite へのシリアル送信のみ（受信機からの応答はない）

## 変換

左右の PWM を [-1, 1] に正規化してから次のように変換します。

```text
translation = 512 + round((left + right) / 2 * translation_max)
steering    = 512 + round((right - left) / 2 * steering_max)
```

両方とも最終的に 170〜852 にクランプします。右側が速い（ENU で反時計回り）と
steering が 512 を超え、AJK は左旋回します。ピボット旋回 `[1250, 1750]` は
translation 中立・steering のみになります。

AJK の steering は後退中も左右の意味が変わらない（車のハンドルと同じく、後退中は
上から見た回転方向が逆になる）ため、`reverse_steering_flip`（既定 true）のときは
translation が 512 未満（後退）の間だけ steering を 512 を中心に反転します。
これで `/rc_pwm` の `[L, R]` は前進・後退とも「上から見た回転方向」（R > L で反時計回り）
の意味になり、ROS 1 の `qgc_look_ahead.py`（後退時に steering の符号を反転）と同じ動作に
なります。ピボット旋回（translation 中立）は反転しません。

既定値 `translation_max=300`、`steering_max=288` は ROS 1 の
`FB_OPTIMUM` と `LEFT_PIVOT`/`RIGHT_PIVOT` に合わせています。

## フレーム

36 バイトの ASCII で、各フィールドは 4 桁の 16 進大文字です。

```text
ST <translation> <steering> <engine_speed> <engine> <autonomous>
   <maxspeed_limit> <correction_a> <correction_b> CR LF
```

| フィールド | 値 |
|---|---|
| engine | ON=`0080`、OFF=`0000` |
| autonomous, correction_a, correction_b | `0000` 固定 |
| engine_speed, maxspeed_limit | パラメータ（既定 `0E0E`、`0050`） |

送信は専用ループ（メインスレッド）で `frame_period`（60 ms）周期に行い、
1 バイトごとに flush して `char_interval`（0.8 ms）待ちます。
`/rc_pwm` の有無にかかわらず送り続け、指令がなければ中立を送ります。

## エンジン ON/OFF

QGC のパラメータ `ajk_engine` を 1 にすると ON、0 にすると OFF です
（mavlink_ros2_bridge を `enable_ajk_params:=true` で起動する必要があります）。

- 変更は `/parameter_events` ですぐに反映し、さらに `engine_poll_period`（1 秒）ごとに
  ブリッジへ値を問い合わせて補正します。ブリッジだけが再起動した場合の通知の取りこぼしも、
  この問い合わせで OFF に戻ります。
- 次の場合はエンジン OFF にします。
  - 本ドライバの起動時、シリアル再接続時
  - ブリッジが見つからないとき、`engine_poll_timeout`（2 秒）以内に応答がないとき
  - ブリッジに `ajk_engine` がないとき（`enable_ajk_params` が false）
- 本体再起動後に QGC の表示が 1 のまま残ることがあります。その場合は一度 0 にしてから
  1 にしてください。
- QGC のパラメータファイル読み込みに `ajk_engine=1` が含まれていると、
  読み込みで ON が送られます。保存ファイルから除外してください。

## フェイルセーフ

- `/rc_pwm` が `failsafe_timeout`（1.0 秒）途絶えると中立を送ります
  （エンジン状態はそのまま）。
- シリアル切断時は `reconnect_interval` ごとに再接続し、再接続後は中立・
  エンジン OFF から始めます。
- 終了時は中立・エンジン OFF を 3 フレーム送ってからポートを閉じます。
- 送信が止まった場合（PC 停止・USB 抜け）の停止は AJK 側の通信途絶処理に
  依存します。実機で動作を確認してください。

## ビルドと起動

```bash
source /opt/ros/jazzy/setup.bash
cd ~/ros2_ws
colcon build --symlink-install --packages-select ajk_driver
source install/setup.bash
ros2 launch ajk_driver ajk_driver.launch.py
```

`serial_port=auto` の場合は `/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_*` を検索し、
1 台だけ見つかったときに接続します。明示的に指定することもできます。

```bash
ros2 launch ajk_driver ajk_driver.launch.py \
  serial_port:=/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_XXXXXXXX-if00-port0
```

## キーボード操作によるテスト

`/rc_pwm` の意味が roboteq_driver と同じなので、`roboteq_teleop_node` を
そのまま使えます。自律側の `/rc_pwm` publisher を止めてから起動してください。

```bash
ros2 run roboteq_driver roboteq_teleop_node --ros-args -p pwm_offset:=100
```

## パラメータ

| 名前 | 既定値 | 説明 |
|---|---:|---|
| `serial_port` | `auto` | 明示的なポート、または自動検索 |
| `serial_port_pattern` | `/dev/serial/by-id/usb-TOCOS_TWE-Lite-R_*` | 自動検索パターン |
| `baud_rate` | `115200` | シリアル通信速度 |
| `reconnect_interval` | `1.0` | 再接続試行間隔（秒） |
| `pwm_center` | `1500` | 停止 PWM（us） |
| `pwm_range` | `500` | 最大指令に対応する中心からの PWM 幅（us） |
| `translation_max` | `300` | 最大指令時の translation の 512 からの差（0〜340） |
| `steering_max` | `288` | 最大指令時の steering の 512 からの差（0〜340） |
| `translation_reverse` | `false` | 前後進の符号反転 |
| `steering_reverse` | `false` | 旋回の符号反転 |
| `reverse_steering_flip` | `true` | 後退中だけ旋回を反転（上記「変換」参照） |
| `failsafe_timeout` | `1.0` | 指令途絶から中立までの時間（秒） |
| `engine_speed` | `0E0E` | エンジン回転数ワード |
| `maxspeed_limit` | `0050` | 最高速度制限ワード |
| `char_interval` | `0.0008` | バイト間の待ち時間（秒） |
| `frame_period` | `0.060` | フレーム送信周期（秒） |
| `engine_param_node` | `/mavlink_bridge_node` | エンジンパラメータを持つノード |
| `engine_param_name` | `ajk_engine` | エンジンパラメータ名 |
| `engine_poll_period` | `1.0` | ブリッジへの問い合わせ間隔（秒） |
| `engine_poll_timeout` | `2.0` | 応答がなければエンジン OFF にするまでの時間（秒） |

## テスト

```bash
colcon test --packages-select ajk_driver
colcon test-result --verbose
```
