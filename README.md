# servo_angle：草刈り・LiDAR首振り統合ファームウェア

Uno R3の1枚で草刈り用MD10CとLiDAR首振りサーボを制御します。
草刈りPWMは可変抵抗で操作します。ROS 2の`nodding_lidar/serial_angle_bridge`はUSBで
首振り角度と草刈り状態を受信します。停止はつまみを最小に戻すか、モータ電源を遮断します。

## 配線

| Uno | 接続 |
|---|---|
| D5 | 草刈りMD10CのPWM |
| D7 | 草刈りMD10CのDIR（LOW固定、逆転なし） |
| A0 | ボリュームの中央端子（両端は5 VとGND） |
| D9 | 首振りサーボ信号 |
| GND | ドライバ・サーボ外部電源のGND |

サーボとモータは定格に合う外部電源で給電してください。
ServoがTimer1を使うため、草刈りPWMにD9/D10を使わないでください。
A0とUnoのGNDの間に10 kΩのプルダウン抵抗を基板側で入れてください。
可変抵抗の中央線が外れたときにA0を0へ引きます。非常停止はモータ電源を遮断する回路で行ってください。

## 動作・通信

電源投入後、つまみを最小にして約0.3秒待つと操作できます。最小位置はA0が0〜8の範囲です。
つまみを上げるとD5に`A0の読取り値 × 191 / 1023`を整数にしたPWM値を設定します。
最大dutyは191/255（約75%）です。最小に戻すと10 ms以内を目安に出力指令が0になります。
刃は惰性で回転する場合があります。USBやROSを止めても可変抵抗による操作は継続します。
24 V電源のPWM上限75%は、モータ端子にかかる瞬時電圧を18 Vに制限する回路ではありません。

115200 baud、8N1で次の状態を送ります。

- 首振りは起動後に往復を始め、`timestamp_ms,angle_deg,angular_velocity_deg_s,saved_center_deg`を10 ms周期で送ります。
  未校正時の中心は90°、振幅は20°です。校正時は保存角を中心とし、振幅は中心から
  70°と110°のうち近い端点までの角度です。既定の往復は2秒、サーボの指令更新は20 ms周期です。
  `saved_center_deg` はEEPROMに保存した中心角 [deg] で、未校正時は0です。
- 草刈りは`P,timestamp_ms,command,volume_adc,volume_pwm_limit,applied_pwm,waiting_for_minimum`を
  50 ms周期で送ります。送信バッファに空きが戻るまで状態送信を待ち、出力更新は続けます。
  `command`はA0から求めた0〜255の操作量で、`volume_pwm_limit`はA0から求めたPWM値（0〜191）です。
  `waiting_for_minimum`が1の間は`applied_pwm`が0です。PWM波形・電流・実回転数は測定しません。

サーボ校正時はUSBから `S HOLD`、`S JOG -1`、`S JOG 1`、`S RESUME` を改行区切りで送れます。保持中のジョグは1度ずつ、70〜110度に制限します。保持中は通信が切れても保持が続きます。再開は保持位置に対応する位相から正方向へ動きます。指令角度であり実測値ではありません。草刈りの操作には影響しません。ROSでは `/servo_calibration/command`（`std_msgs/String`）に接頭辞 `S ` を除いた文字列を送ります。

`S ZERO 87` のように、保持中の指令角と一致する71〜109°の整数を送ると、その角度を
EEPROMのアドレス0に保存します。保持中は指令角を維持し、再開時から保存した中心を使います。
保持していない場合、角度が一致しない場合、または範囲外の場合は保存しません。
次の角度CSVの第4列で保存値を確認できます。電源投入時に保存値を読み込みます。

`S SWEEP 12 30` は、水平から両側へ12°ずつ振り、3.0秒で1往復する設定を保存します。
保持中だけ受け付けます。片側振幅は1〜20°の整数で、水平位置の両側の指令角が70〜110°に
収まる値を指定します。往復時間は0.1秒単位の整数で10〜100を指定します。
EEPROMのアドレス1〜3に振幅・往復時間・検査値を記録します。検査に失敗した場合は
既定の振幅・往復時間で起動します。水平位置を変更して保存済みの振幅が可動範囲を越える
場合は、可動範囲内に収まる振幅を使います。

Unoは約100 ms周期で `S,amplitude_deg,period_ds,held,requested_amplitude_deg,saved` を送ります。
振幅の単位は度、往復時間の単位は0.1秒です。`held` は保持中に1、`saved` は有効な
EEPROM設定があるときに1です。`requested_amplitude_deg` は可動範囲で制限する前の振幅です。

ROSでは草刈り状態を`/md10c/state`で確認できます。時刻のstampはPCでの受信時刻です。

## ビルド・起動

```sh
pio run -e uno
# 配線と機構を確認してから実施
pio run -e uno -t upload
```

ROS側：

```sh
colcon build --symlink-install --packages-select nodding_lidar
source install/setup.bash
export ROS_DOMAIN_ID=90
ros2 run nodding_lidar serial_angle_bridge --ros-args -p serial_port:=/dev/ttyACM0
```

既存LiDAR launchが`serial_angle_bridge`を起動する場合は、上の単独ノードを重ねて起動しません。

可変抵抗・PWMの確認と記録は次のコマンドで行います。

```sh
ros2 topic echo /md10c/state
ros2 bag record /md10c/state
```

## ホスト検証

```sh
g++ -std=c++17 -Wall -Wextra -Werror -I test/stubs test/test_control.cpp -o /tmp/servo_mower_test
/tmp/servo_mower_test
doxygen Doxyfile
```

ホスト検証は起動条件、可変抵抗の反映、送信周期、水平位置の保存・再読込を確認します。
実機のタイマ、PWM、サーボ動作やUSB通信の遅延を検証するものではありません。
