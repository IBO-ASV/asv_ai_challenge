# Njord への接続

対応元は IBO-ASV/njord2026_ws の master、コミット `9608ca043d0538a6e4870cd0cec2d48f01c56237` です。MS-7C71 にある既存の Njord ワークツリーと艇側の設定は別管理です。

|方向|トピック|ROS 2 型・単位|
|---|---|---|
|艇 → アダプター|/sensor/vehicle_gnss/fix/raw|sensor_msgs/NavSatFix、緯度・経度は度|
|艇 → アダプター|/odometry/filtered/global|nav_msgs/Odometry、map の ENU 姿勢・角速度 rad/s|
|アダプター → 方策|/asv/observation|asv_interfaces/BoatObservation|
|方策 → アダプター|/asv/command|asv_interfaces/BoatCommand。velocity_mode=true、surge_mps は前進速度、yaw_rate_rps は左旋回が正|
|アダプター → 確認用出力|/asv/shadow/cmd_vel_nav|geometry_msgs/Twist。既定出力|
|アダプター → 艇の自動操縦入力|/cmd_vel_nav|geometry_msgs/Twist。明示的に --drive で有効化|

Njord は 4 基のスラスタを独自の制御器で配分します。船上では速度指令を既存の自動操縦入力に渡します。手動入力の優先順位・速度フィードバック・ウォッチドッグ・モータ配分は Njord 側の設定を使用します。対象ワークスペースの [入力切り替え](https://github.com/IBO-ASV/njord2026_ws/blob/9608ca043d0538a6e4870cd0cec2d48f01c56237/src/bringup/robot/config/twist_mux.yaml) と [推進器設定](https://github.com/IBO-ASV/njord2026_ws/blob/9608ca043d0538a6e4870cd0cec2d48f01c56237/src/control/thruster_controller/config/config.yaml) を参照してください。

## シャドー試験

Jazzy で検証しています。端末ごとに艇で使用する ROS 環境と DDS 設定を読み込み、競技リポジトリ直下で次を実行します。

```bash
colcon build --base-paths ros2/asv_interfaces --packages-select asv_interfaces
source install/setup.bash
python3 ros2/velocity_controller.py
```

別端末でも install/setup.bash を読み込み、実際に使用する目標の緯度・経度を指定します。

```bash
python3 ros2/njord_adapter.py --lat "$TARGET_LAT" --lon "$TARGET_LON" --yaw 0
ros2 topic echo /asv/shadow/cmd_vel_nav  # 確認用の別端末
```

方位目標は東を 0 とする rad です。map の方位基準は艇のローカライゼーション設定と照合してください。raw GNSS と global odometry が揃う構成を対象とします。別の GNSS 入力は ROS の通常のトピック remap で指定できます。

走行に使う場合は実艇側の手動切り替え、自動入力の接続先、方位、実際の操船範囲と速度上限を艇の担当者が確認し、同じコマンドに --drive を付けます。同じ自動入力を使う Nav2 は同時起動しないでください。既定上限は前後 0.4 m/s、旋回 0.4 rad/s です。GNSS の fix 喪失、古いオドメトリ、応答の途絶で直前の指令をゼロにします。艇側のウォッチドッグを有効にした構成を前提とします。

## シミュレーションで同じ方策を試す

ROS SDK イメージを README の手順でビルドし、速度方策を選ぶ派生イメージを作ります。Gazebo では WAM-V 用の速度フィードバックから左右推力を生成します。

```bash
docker build -t ibo-njord-policy - <<'EOF'
FROM ibo-ros-participant
ENV ASV_ROS_POLICY=/opt/ibo/velocity_controller.py
EOF
python3 challenge.py stationkeeping --controller-image ibo-njord-policy --output runs/njord-1
```

MS-7C71 上の独立した DDS ネットワークで GNSS・オドメトリを生成し、シャドー出力の速度制限、古いセンサ入力での停止、実船用トピックへの発行がないことを検査できます。

```bash
docker run --rm --network none -v "$PWD/ros2/test_njord.py:/opt/ibo/test_njord.py:ro" \
  --entrypoint /bin/bash ibo-ros-participant -c \
  'source /opt/ibo/install/setup.bash && python3 /opt/ibo/test_njord.py'
```

実艇上のセンサ時刻、DDS 到達性、低速域の制御応答、手動切替と推進器配線の現物確認が残っています。
