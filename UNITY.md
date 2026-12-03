# Unity Linux バックエンド

Unity 2022.3.76f1 の Linux Standalone (Mono) 向けです。選択できる種目は stationkeeping、wayfinding、gnss_dropout、survey、delivery、inspection、rescue、tracking の 8 種です。ブイ画像認識・ゲート航行・2 艇対戦には VRX を使用します。

## ビルドと利用

MS-7C71 で、Unity Hub から利用条件に適合する Editor ライセンスを有効にして実行します。

```bash
cd ~/asv_ai_challenge
~/Unity/Hub/Editor/2022.3.76f1/Editor/Unity -batchmode -nographics -quit \
  -projectPath "$PWD/unity" -executeMethod BuildTrial.Linux -logFile /tmp/asv-unity-build.log
python3 challenge.py rescue --backend unity --seed 13 --output runs/unity-rescue-13
```

実行ファイルの既定位置は unity/Build/ASV.x86_64 です。他の配置先を使う場合は ASV_UNITY_PLAYER に絶対パスを設定します。ポータルには実行可能ファイルが存在する場合に unity/種目名 が表示されます。VRX の既存順位と Unity の順位は別集計です。参加者コンテナ、入力・出力形式、リプレイ、提出トークンは共通です。

## モデルと採点

240 m 四方の仮想水域で単一の剛体を水平面内で積分します。Unity の x が東、z が北で、観測 yaw は東から反時計回りが正です。標準艇の仮定値は質量 200 kg、外形 4.5 × 2.4 m、左右推力の腕長各 1 m です。縦・横方向の線形および二次抵抗、ヨー減衰、シード別の一定外力を加えます。制御周期 0.2 秒につき PhysX を 0.02 秒ずつ 10 ステップ進めます。プログラムは 300 秒の模擬時間で終了します。水域の壁への接触開始を 1 衝突と数えます。

定点保持は位置距離と絶対方位誤差の和の時系列平均、wayfinding は各目標への同指標の最小値の平均です。産業種目の判定は VRX と同じ mission.py を使用します。船体寸法・抵抗・外力はこの簡易競技用の仮定値です。VRX の波浪・浮力・光学センサや、実船の運動特性を再現するモデルではありません。

## 検証

`python3 -m unittest -v test_backends` は新種目の採点境界と Unity 入出力契約を検査します。契約試験は固定状態を返すプロセスを使用します。Linux Player がビルドできたら `ASV_UNITY_LIVE_TEST=1 python3 -m unittest -v test_unity_player` で無入力時の静止・直進の移動量・差動推力による旋回方向を検査します。その後、上記のローカル試行で採点まで確認します。
