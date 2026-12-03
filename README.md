# IBO ASV AI Challenge

ROS 2 Jazzy、Gazebo Harmonic、VRX v3.1.2 の WAM-V を使った操船競技です。参加者は Python で左右の推力を返します。シミュレーション、提出コード、採点記録は別プロセスで動きます。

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

同一種目・評価シード集合で全試行の算術平均を取り、チームの最良提出をランキングに表示します。途中失敗や規定外の応答は採点失敗です。定点保持のように終了時刻まで継続する種目では、制限時間到達も VRX の正常な終了条件です。シードで風向・風速・風の乱数系列が変わります。ゲート種目ではコースの向きも変わります。物理演算やセンサの並列実行に由来するばらつきは残ります。

## 操船インターフェース

標準入力に UTF-8 JSON が 1 行ずつ届きます。GPS は緯度・経度（度）、yaw は ENU の東をゼロとする反時計回りの方位（rad）、yaw_rate は IMU の Z 軸角速度（rad/s）です。goals は緯度・経度・方位の配列で、elapsed は競技経過秒です。

```json
{"gps":[-33.72,150.67],"yaw":0.4,"yaw_rate":0.02,"goals":[[-33.721,150.672,0]],"elapsed":3.2}
```

1 観測につき 2 秒以内に、左・右スラスタの推力（各 −1000〜1000 N）を JSON 配列 1 行で標準出力へ書き、flush します。標準コードは baseline.py です。入力例の応答は次の形式です。

```json
[90,110]
```

ROS 側は /wamv/sensors/gps/gps/fix、/wamv/sensors/imu/imu/data、種目別の VRX 目標トピックを購読します。推力は /wamv/thrusters/{left,right}/thrust に Float64 で配信します。採点は運営側が /vrx/task/info で受け取る最終値に従います。参加者コンテナはネットワークを無効化し、読み取り専用ファイルシステム、1 CPU、256 MiB、48 プロセスに制限します。

## 提出サイトを運営する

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

```bash
python3 -m unittest -v
```

単体テストではシナリオ、操船、通信制限、提出から順位集計、リプレイ出力を確認します。Gazebo を含む結合試験には上記ローカル実行コマンドを使用してください。上流のモデル・プラグインの出典とライセンスは vendor/vrx 内にあります。

この版の対象は Basic 操船競技です。共有構想のうち、専用の画像・点群認識競技、複数艇対戦、実船接続、クラウド常設運用および実大会の開催はこの版の実装範囲外です。

