# IBO ASV AI Challenge

ROS 2 Jazzy、Gazebo Harmonic、VRX v3.1.2 の WAM-V を使った操船競技です。参加者は Python で左右の推力を返します。シミュレーション、提出コード、採点記録は別プロセスで動きます。

[公開サイト](https://ibo-asv.github.io/asv-ai-challenge-site/) · [Unity バックエンドの設定・対応種目](UNITY.md)

## ローカルで参加する

Linux、Python 3.10 以降、Docker Engine を使用します。初回はコンテナイメージと Gazebo Fuel のモデルを取得するため、ネットワーク接続が必要です。

```bash
git clone --recurse-submodules https://github.com/IBO-ASV/asv_ai_challenge.git
cd asv_ai_challenge
docker pull "$(python3 -c 'from challenge import SIM; print(SIM)')"
python3 challenge.py stationkeeping --seed 1 --policy baseline.py --output runs/practice-1
python3 replay.py runs/practice-1/replay.jsonl runs/practice-1/replay.html
```

出力先には新しいディレクトリ名を指定します。完走時に result.json が生成されます。航跡は replay.html をブラウザで開いて確認できます。シミュレータの起動と ROS の診断は simulator.log に記録されます。

## 競技規則

|種目|目標|順位|
|---|---|---|
|stationkeeping|指定位置・方位を維持|VRX の平均姿勢誤差が小さい順|
|wayfinding|指定された複数の位置・方位へ航行|VRX の各目標への最小誤差の平均が小さい順|
|navigation|公開海図のゲートを順に通過|VRX のゲート・連続通過・衝突を加味した得点が大きい順|
|perception|カメラに映ったブイの種別と緯度経度を報告|VRX の平均位置誤差が小さい順|
|regatta|同じ水面で 2 艇が 3 地点を順に通過|通過地点数と完走時刻から求めた相手との点差が大きい順|
|survey|12 区画を航行して模擬音響測深値を取得|カバー率と水深の推定誤差に基づく得点が大きい順|
|delivery|積込・荷卸地点で半径 3 m 以内に 3 秒滞在|荷役 1 回につき 100 点、衝突 1 回につき 10 点減点|
|inspection|3 地点で半径 3 m・目標方位差 25 度以内を 4 秒連続保持|点検 1 件 100 点、衝突 1 回につき 10 点減点|
|rescue|通知される漂流位置で 2 秒間接近を維持し、収容後に帰還地点で 2 秒保持|収容と帰還各 100 点、衝突 1 回につき 10 点減点|
|tracking|移動する仮想船から南 8 m の位置を追従|許容半径 3 m 以内の時間率 × 100、衝突 1 回につき 5 点減点|
|gnss_dropout|GNSS が周期的に途切れる条件で定点保持|VRX の平均姿勢誤差が小さい順|

同一種目・評価シード集合で全試行の算術平均を取り、チームの最良提出をランキングに表示します。途中失敗や規定外の応答は採点失敗です。定点保持のように終了時刻まで継続する種目では、制限時間到達も VRX の正常な終了条件です。シードで風向・風速・波の方向・周期・ゲイン、目標位置、認識対象の位置が変わります。ゲート種目ではコースの向きも変わります。物理演算やセンサの並列実行に由来するばらつきは残ります。

## 操船インターフェース

標準入力に UTF-8 JSON が 1 行ずつ届きます。GPS は緯度・経度（度）、yaw は ENU の東をゼロとする反時計回りの方位（rad）、yaw_rate は IMU の Z 軸角速度（rad/s）です。goals は緯度・経度・方位の配列で、elapsed は競技経過秒です。

```json
{"gps":[-33.72,150.67],"yaw":0.4,"yaw_rate":0.02,"goals":[[-33.721,150.672,0]],"elapsed":3.2}
```

1 観測につき 2 秒以内に、左・右スラスタの推力（各 −1000〜1000 N）を JSON 配列 1 行で標準出力へ書き、flush します。標準コードは baseline.py です。入力例の応答は次の形式です。

```json
[90,110]
```

認識種目では rgb に 96×64 ピクセル、RGB 8 bit の前方カメラ画像を Base64 で格納します。報告は {"type":"mb_marker_buoy_red","latitude":-33.72,"longitude":150.67} の形式です。red、green、black の 3 色を採点し、標準コードは赤・緑を識別します。報告を送らないステップは通常の推力応答を返します。

認識用の cloud_xyz_m は LiDAR センサ座標系の反射点を最大 192 個収めます。gnss_dropout は 40 秒周期の 12〜26 秒に gps が null になります。regatta の traffic は相手艇の緯度経度です。ポータルでは標準艇と対戦します。ローカルでは `--opponent another_policy.py` で相手を変更できます。

survey の sounder_depth_m はシードに応じた水深分布に観測雑音を加えた模擬測深値です。各区画中心から 4 m 以内の観測値を平均し、得点を 100 × カバー率 / (1 + 水深 RMSE) − 5 × 衝突回数で計算します。delivery の cargo は積載の有無です。船体質量と慣性は荷役中も一定です。

ROS 側は /wamv/sensors/gps/gps/fix、/wamv/sensors/imu/imu/data、種目別の VRX 目標トピックを購読します。推力は /wamv/thrusters/{left,right}/thrust に Float64 で配信します。VRX 種目は /vrx/task/info の最終値を使い、対戦・測量・輸送は運営側ブリッジで追加指標を計算します。参加者コンテナはネットワークを無効化し、読み取り専用ファイルシステム、1 CPU、512 MiB、128 プロセスに制限します。

### Nav2 プラグインで操船する

ROS 2 コンテナでは `nav2_controller.py` が Nav2 の `NavigateToPose` アクションを呼び出します。標準設定は NavFn プランナーと DWB コントローラーです。最初の GNSS fix をローカル原点として、GNSS・ENU 方位から `map`/`odom` の TF と `/odom` を作り、目標を map 座標に変換します。Nav2 controller の `/cmd_vel_nav` は BoatCommand に変換され、relay が既存の左右推力インターフェースに変換します。Nav2 が起動中、目標がない場合、または velocity が 0.35 秒より古い場合は速度 0 で応答します。

```bash
docker build -t ibo-nav2 -f ros2/Dockerfile \
  --build-arg ASV_ROS_POLICY=/opt/ibo/nav2_controller.py .
python3 challenge.py stationkeeping --controller-image ibo-nav2 --output runs/nav2-stationkeeping
python3 challenge.py wayfinding --controller-image ibo-nav2 --output runs/nav2-wayfinding
```

デフォルトの `baseline.py` と `controller.py` は引き続き使用できます。Nav2 設定は Dockerfile の build arg `ASV_NAV2_OVERRIDES` で選択します。もう一つの同梱プロファイルは次のように指定できます。

```bash
docker build -t ibo-nav2-smac-rpp -f ros2/Dockerfile \
  --build-arg ASV_ROS_POLICY=/opt/ibo/nav2_controller.py \
  --build-arg ASV_NAV2_OVERRIDES=/opt/ibo/nav2_overrides_smac_rpp.yaml .
```

このプロファイルは Smac 2D プランナーと Regulated Pure Pursuit コントローラーを使います。どちらの標準プロファイルも、LiDAR を含まない観測で Nav2 costmap を current に保つため、障害物レイヤーを使わない空の rolling costmap です。障害物回避を使う場合は、センサー入力を供給する costmap layer を選択した override に追加してください。

## 提出サイトを運営する

ROS 2 ノードとして開発する場合、同梱のコンテナで asv_interfaces をビルドできます。ノードは /asv/observation の BoatObservation を購読し、同じ sequence を持つ BoatCommand を /asv/command に返します。カメラ画像・LiDAR・GNSS の欠損状態も型付きメッセージに含まれます。ros2/controller.py を自分のノードに置き換えられます。

```bash
docker build -t ibo-ros-participant -f ros2/Dockerfile .
python3 challenge.py stationkeeping --controller-image ibo-ros-participant --output runs/ros-1
```

```bash
# 各端末で同じ作業ディレクトリと環境変数を使用
export ASV_STATE="$PWD/state"
export ASV_SEEDS=1,2,3
python3 portal.py register team-a
python3 portal.py serve --port 8080
# 別端末
python3 portal.py worker
```

register が発行する提出トークンをチームに渡します。Web サイトは 127.0.0.1:8080 にバインドします。遠隔利用は SSH ポート転送で利用できます。公開運用時は運営者のドメインと TLS 終端が必要です。受付サーバーは Docker ソケットを使いません。ワーカーのみ Docker 実行権限が必要です。複数ワーカーは同じホストの保存領域で試行を分担できます。ワーカー停止後は再起動で未完了の提出を再試行します。

練習は公開シード、本番は運営側で選んだ非公開の ASV_SEEDS を使用します。状態ディレクトリには提出ソース、試行ログ、航跡が入るため公開対象から除きます。認証トークンのダイジェストと順位は SQLite に保存されます。公開 Web ページに表示するのはチーム、提出 ID、状態、成績です。

## 開発・検証

MS-7C71 では user systemd の asv-portal と asv-worker で運用できます。配置先は ~/asv_ai_challenge です。次のコマンドで有効化します。

```bash
systemctl --user enable --now "$PWD/deploy/asv-portal.service" "$PWD/deploy/asv-worker.service"
```

ワーカーは提出されたソースと運営側の固定 Dockerfile から隔離評価用イメージを作成します。同じ形式のビルドコンテキストを手元に保存できます。

```bash
python3 submission.py baseline.py baseline.tar
docker build -t ibo-reference - < baseline.tar
```

試行結果から種目別の平均・中央値・標準偏差・最悪値、航行距離、平均絶対推力を集計できます。`--dataset` を付けると観測・操作ペアを JSONL で出力します。非公開問題の試行は運営側で保管してください。

```bash
python3 benchmark.py runs/practice-1 --dataset runs/practice-data.jsonl
```

training.py は定点保持の Gymnasium 環境です。Gymnasium 1.2.3 と NumPy をインストールした Linux 環境で動きます。reset で新しい VRX を起動し、step で正規化した左右推力（−1〜1）を送ります。観測は目標までの東・北距離、方位の sin・cos、目標方位差、ヨー角速度の 6 要素です。Gazebo は実時間進行で、学習側の 1 ステップの応答期限は 10 秒です。

```python
from training import StationkeepingEnv

env = StationkeepingEnv()
try:
    obs, info = env.reset(seed=1)
    obs, reward, terminated, truncated, info = env.step([0.15, 0.15])
finally:
    env.close()
```

```bash
python3 -m unittest -v
```

単体テストではシナリオ、操船、通信制限、提出から順位集計、リプレイ出力を確認します。全種目の Gazebo 結合試験は ASV_LIVE_TEST=1 python3 -m unittest -v test_integration で実行します。試験用の採点時間は各 25 秒、本番の時間は上流の競技設定に従います。上流のモデル・プラグインの出典とライセンスは vendor/vrx 内にあります。

実船用の Njord アダプターは [Njord 接続手順](NJORD.md) に従って起動できます。MS-7C71 では隔離した ROS グラフで検証しました。実艇での航行、Unity バックエンド、複数ホストのクラウド配備、実大会開催は未検証です。

