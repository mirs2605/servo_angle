# servo_angle

マイコンボードでサーボを動かす独立PlatformIOプロジェクトです。micro-ROSは使わず、USBシリアルのCSVをROS 2側の `nodding_lidar/serial_angle_bridge` で読み取ります。

## UART protocol

- マイコン→ROS側: `<timestamp_ms>,<angle_deg>,<angular_velocity_deg_s>` (例: `12345,90.0,0.0`)

角度範囲は既定で70〜110度（中央90度から±20度）、往復周期は2秒（片道1秒）です。サーボ目標角度は通信とは独立して50Hzで更新し、正弦波から計算した角度[deg]と角速度[deg/s]を角度CSVとして10Hzで送ります。これはサーボへの指令値で、PWMサーボの実際の軸位置を読み取っているわけではありません。ROS側では中央角を0 radとしてJointStateへ変換し、マイコンとROSの時計が同期していないため受信時刻をstampにします。

`src/main.cpp` の `SERVO_PIN`、`MIN_ANGLE_DEG`、`MAX_ANGLE_DEG`、`servo.attach()` のパルス幅は、機構に干渉しないことを確認してから実機に合わせて調整してください。既定角度でも機構に対する安全は保証されません。

```bash
pio run -e uno
pio run -e uno --target upload
```

ROS起動例は `ws/src/original/nodding_lidar/README.md` を参照してください。
