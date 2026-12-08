# SBG Logger Workspace

SBG Systems製INSとEV seriesを同時利用し、生のserial RX、比較用ROS 2 topic、
ROS 2 bag、カメラ映像を一つのログフォルダへ保存するワークスペースです。

## システム構成

```text
SBG実機
  ↕ 物理シリアル（双方向）
SBG Logger
  ├─ 受信バイト列をsbg_<name>.binへ保存
  └─ PTY仮想シリアルを作成
        ↕ 双方向
     sbg_ros2_driver

Image topic ─→ プレビュー／MP4
ROS 2 topics ─→ rosbag
Compare Fusion/Euler ─→ OSM・衛星写真上の現在位置／軌跡
```

SBG Loggerが物理シリアルを占有し、実機とPTY間を双方向中継します。
`sbg_ros2_driver`は物理デバイスではなくPTYを使用するため、ログ取得と
ドライバのコマンド通信を共存できます。

Loggerは`sbg_ros2_driver`より先に起動します。driver接続前にPTY bufferが満杯に
なってもserial receiverは停止せず、raw保存とparseを継続します。driverから最初の
コマンドを受信して接続を確認した後のPTY write timeoutは通信異常として扱います。
driver接続前とSBG出力設定コマンドの処理中は`startup_timeout_sec`および
`driver_configuration_grace_sec`を適用し、その後に通常の`rx_timeout_sec`へ
切り替えます。

EV seriesはPTYを使わず、Loggerが物理serialを直接受信します。全デバイスで
physical `read()`直後にROS時刻を取得し、そのreadで完成したframeの
比較用message `header.stamp`へ使用します。rawファイルにはtimestampや
metadataを挿入せず、受信byte列だけを保存します。

各physical serialはexclusive openし、別プロセスとの競合readを起動時に検出します。
serial RX、parser、ROS publishはqueueで分離し、高周期EV seriesのDDS publishがSBG/EV seriesの
physical readや受信timestamp取得を遅延させない構造です。

## ディレクトリ構成

```text
sbg_logger_ws/
├── startup.sh                 # tmuxによる一括起動
├── .venv/                    # Logger用Python環境
├── sbg_logger/
│   ├── src/                  # Qt UI、ROS通信、記録・後処理
│   ├── ui/sbg_logger.ui      # Qt Designer UI
│   ├── web/                  # Leaflet地図画面とローカルassets
│   ├── config/config.toml    # SBG・PTY・ログ保存先設定
│   ├── logs/                 # ログ出力先
│   └── requirements.txt
└── ros2_ws/
    └── src/sbg_bringup_with_logger/
        ├── launch/           # SBG・カメラbringup
        └── config/           # sbg_ros2_driver・カメラ設定
```

## 前提環境

- ROS 2 Humble
- `sbg_ros2_driver`
- `gscam2`
- tmux
- Qt 5 / PyQt5
- Pythonパッケージは`sbg_logger/requirements.txt`を参照
- DDS設定ファイル: `~/dds/shm_1gb.xml`

Loggerは`rclpy`、`sensor_msgs`、`cv_bridge`も使用します。venvを作る場合は
ROS 2のPythonパッケージを参照できるよう`--system-site-packages`を付けます。

依存導入とcustom message buildは次でまとめて実行できます。

```bash
cd ~/sbg_logger_ws
chmod +x setup.sh
./setup.sh
```

`setup.sh`は`ROS_DISTRO`が設定済みならそのdistroを使用し、未設定なら
`/opt/ros/*/setup.bash`を検出します。pipで導入できない`rclpy`、`cv_bridge`、
ROS messageはROS環境とcolcon workspaceから読み込みます。


```bash
cd ~/sbg_logger_ws
python3 -m venv --system-site-packages .venv
source .venv/bin/activate
pip install -r sbg_logger/requirements.txt
```

ROS 2ワークスペースを初回またはlaunch変更後にビルドします。

```bash
cd ~/sbg_logger_ws/ros2_ws
source /opt/ros/humble/setup.bash
colcon build --symlink-install
```

## SBG設定

`sbg_logger/config/config.toml`で物理デバイスとPTYを設定します。

```toml
[logging]
root = "../logs"

[[serial_devices]]
name = "usb_base"
type = "sbg"
device = "/dev/sbg_base"
baudrate = 921600
virtual_device = "/tmp/sbg_logger_usb_base"
enabled = true

[[serial_devices]]
name = "usb_rtk"
type = "sbg"
device = "/dev/ttyUSB_RTK"
baudrate = 921600
virtual_device = "/tmp/sbg_logger_usb_rtk"
enabled = true

[[serial_devices]]
name = "ev_series"
type = "ev_series"
device = "/dev/wow_main"
baudrate = 1500000
dtr = true
rts = true
rx_timeout_sec = 2.0
startup_timeout_sec = 15.0
frame_id = "ev_series_link_ned"
enabled = true
```

`[[serial_devices]]`は任意数追加できます。`type`は`sbg`または`ev_series`です。
`name`には英数字、`_`、`-`を使用し、全デバイスで一意にします。
`device`は物理シリアルのパスです。このリポジトリの`rules.d/99-sbg-wow.rules`を
udevへ配置すると、対象個体を`/dev/sbg_base`と`/dev/wow_main`で参照できます。
`virtual_device`はLoggerが作成するPTYへの固定symlinkです。
`virtual_device`はSBGだけで使用します。EV seriesは8N1、flow controlなし、DTR/RTS Highで
openします。

## 比較topic

登録した全デバイスについて、アプリ起動中は常時以下をpublishします。

```text
/compare/<device_name>/euler
/compare/<device_name>/quaternion
/compare/<device_name>/imu
/compare/<device_name>/gnss
/compare/<device_name>/fusion
```

同じカテゴリはSBG/EV seriesで同じ`sbg_compare_msgs`型です。EV seriesはPDF記載値を
無変換で保持するnative topicもpublishします。

```text
/ev_series/<device_name>/euler
/ev_series/<device_name>/quaternion
/ev_series/<device_name>/imu
/ev_series/<device_name>/gnss
/ev_series/<device_name>/fusion
```

比較topicの単位はrad、rad/s、m/s²、m/s、degree（緯度経度）です。
EV series IMU軸は設定（上=-X、前=-Y）からFRDへ`x=-Y, y=-Z, z=+X`で変換します。
EV series native topicは軸・単位を変換しません。`header.stamp`はhost RX時刻、
`device_timestamp_ns`または`device_timestamp_ms`はdevice内部時刻です。

## 走行軌跡マップ

GUIの「走行軌跡」タブでは、各デバイスの`CompareFusion`位置と最新の
`CompareEuler`方位を使用し、現在位置を二等辺三角形、軌跡を同色の線で表示します。
地図更新は最大10 Hzに制限し、表示用軌跡は5 cm以上の移動または1秒経過時に追加します。
raw serialとrosbagの記録内容は間引きません。

- センサ別チェック: 現在位置と軌跡の表示・非表示
- 自動追尾: ON中は`config.toml`で最初に有効なセンサを地図中心へ追尾
- センサ別／全体リセット: GUI上に蓄積した軌跡だけを消去
- 背景地図: OpenStreetMapまたはEsri World Imagery
- PNG保存: 現在表示中の地図、軌跡、マーカー、attributionを保存

OpenStreetMap tileは表示範囲だけを取得し、Qt WebEngineのHTTP cacheを使用します。
一括取得やoffline prefetchは行いません。Leaflet 1.9.4は`sbg_logger/web/leaflet`へ
ライセンスとともに配置しています。

現在のsbg_ros2_driver設定は次のPTYを使用します。

| 用途 | Namespace | 物理デバイス | driver側ポート |
|---|---|---|---|
| Egomotion | `sbg_for_egomotion` | `/dev/ttyUSB_BASE` | `/tmp/sbg_logger_usb_base` |
| Validation | `sbg_for_validation` | `/dev/ttyUSB_RTK` | `/tmp/sbg_logger_usb_rtk` |

対応するdriver設定:

- `ros2_ws/src/sbg_bringup_with_logger/config/sbg_ellipse_d_for_egomotion.yaml`
- `ros2_ws/src/sbg_bringup_with_logger/config/sbg_ellipse_d_for_validation.yaml`

## 一括起動

`startup.sh`は相対パスを含むため、ワークスペース直下から起動します。

```bash
cd ~/sbg_logger_ws
chmod +x startup.sh
./startup.sh
```

起動処理は次の順序です。

1. `ros2_launches` tmuxセッションを作成
2. Loggerを起動し、物理シリアルを開いてPTYを作成
3. 10秒待機後、`sensors_bringup.launch.py`を起動
4. 2台のsbg_ros2_driverがPTYへ接続
5. 現在有効なfront gscam2ノードを起動

`sensors_bringup.launch.py`では、現状arena camera、left/right/back gscamは
コメントアウトされています。

### tmux操作

| キー | 動作 |
|---|---|
| `F4` | 前のwindow |
| `F5` | 次のwindow |
| `F8` | tmuxセッション終了 |
| `Esc` + 矢印 | pane移動 |

## 手動起動

自動起動を使わない場合も、必ずLoggerを先に起動します。

ターミナル1:

```bash
cd ~/sbg_logger_ws
source /opt/ros/humble/setup.bash
source .venv/bin/activate
FASTRTPS_DEFAULT_PROFILES_FILE=~/dds/shm_1gb.xml \
  python sbg_logger/src/main.py
```

PTY生成を確認します。

```bash
ls -l /tmp/sbg_logger_usb_base /tmp/sbg_logger_usb_rtk
```

ターミナル2:

```bash
cd ~/sbg_logger_ws
source /opt/ros/humble/setup.bash
source ros2_ws/install/setup.bash
FASTRTPS_DEFAULT_PROFILES_FILE=~/dds/shm_1gb.xml \
  ros2 launch sbg_bringup_with_logger sensors_bringup.launch.py
```

## Logger UI

1. Image topicのプルダウンからプレビュー対象を選択
2. 必要なら更新アイコンで`sensor_msgs/msg/Image`一覧を再取得
3. ログ名を入力
4. MP4、rosbag、SBG位置・Yaw PNGの保存有無を選択
5. 「ログ開始」
6. 「ログ終了」後、保存・後処理が完了するまで待機

進捗欄には`スタンバイ`、`ログ取得中`、`保存中`、`後処理中`が表示されます。

## ログ出力

デフォルトでは`sbg_logger/logs/<ログ名>/`へ保存します。

```text
<ログ名>/
├── sbg_usb_base.bin       # BASEのsbgECom受信バイト列
├── sbg_usb_rtk.bin        # RTKのsbgECom受信バイト列
├── ev_series_ev_series.bin       # EV seriesの無加工受信バイト列
├── image.mp4              # 選択Image topic（有効時）
├── rosbag/                # ros2 bag record -a（有効時）
├── rosbag_record.log
├── ros_logs/
└── session.json           # 設定、開始・終了時刻、成否
```

### 旧WOW名で取得したrosbag

新規記録はデバイス名・typeが`ev_series`、native topicが
`/ev_series/ev_series/<kind>`、比較topicが`/compare/ev_series/<kind>`、
frame IDが`ev_series_link_ned`になります。native message型は
`sbg_compare_msgs/msg/EvEuler`、`EvQuaternion`、`EvImu`、`EvGnss`、`EvFusion`です。
物理シリアルの`/dev/wow_main`は変更しません。

取得済みbagの新名称への変換は可能です。2026-09-14にローカルの7 bagを確認し、
5つのMCAP bagに旧名の10 topicずつ（native 5種＋比較5種）、2つのSQLite3 bagには
旧名topicがないことを確認しました。MCAP内の旧`Wow*`定義と新`Ev*`定義の
フィールド構成は一致し、各bag・各対象topicの先頭1件（計50件）について、
新型でのdeserialize、値を保持した再serialize、frame IDの変更を確認済みです。
全件変換・再生試験は未実施で、取得済みファイルは変更していません。

変換時は元bagを保持し、別bagへ次の変更を反映して書き出します。

- `/wow/wow_main/<kind>` → `/ev_series/ev_series/<kind>`
- `/compare/wow_main/<kind>` → `/compare/ev_series/<kind>`
- `sbg_compare_msgs/msg/Wow*` → `sbg_compare_msgs/msg/Ev*`
- 対象messageの`header.frame_id` → `ev_series_link_ned`

書き出しには新型のmessage定義・型ハッシュを使用し、記録時刻、header時刻、
センサー値、QoS、対象外topicを維持します。MCAP内にもtopicとschemaがあるため、
`metadata.yaml`の文字置換だけでは変換できません。
[rosbag2の再生remap](https://github.com/ros2/rosbag2#remapping-topics)はtopic名の変更に使えますが、
message型やframe IDは変わりません。未変換bagを旧型で扱うには、旧`Wow*`型を
ビルドした別環境を使用してください。新しいソースでは旧型を生成しません。

生serialの`.bin`は形式が変わらないためファイル名変更だけで対応できます。
その際は`session.json`内の`file`・`name`・`type`も整合させます。

### MP4の時間処理

MP4は30 fpsで保存します。`sensor_msgs/msg/Image.header.stamp`を動画時間軸へ
割り当て、欠けた区間は直前フレームで補完し、同じフレーム区間の過剰画像は
間引きます。header timestampがゼロの場合は受信時のmonotonic時刻を使用します。

### SBG後処理

PNGはログ終了後に保存済み`.bin`を読み直して生成します。

- 複数SBGは同じPNG上へ重ねて表示

## 終了

Logger上でログ取得中の場合は「ログ終了」を使用してください。
`Ctrl+C`またはwindow closeでも、1回目はログ保存と後処理を行ってから終了します。
保存処理自体が停止した場合のみ、2回目の`Ctrl+C`が緊急終了になります。

`startup.sh`は終了時にtmuxセッション、ROS daemon、Fast DDS共有メモリを
cleanupします。

## Parserテスト

```bash
cd ~/sbg_logger_ws
python3 -m unittest discover -s sbg_logger/tests -v
```

EV seriesの5 CMD、partial frame、連結frame、garbage、CRC failure、unknown CMD、
frame完成readのtimestampを検証します。workspace直下に`ev_series_capture.bin`があれば、
実capture全体のCRCとdecodeも検証します。

## トラブルシュート

### SBGプロキシエラー

- `sbg_ros2_driver`が物理デバイスを直接使用していないか確認
- Loggerを先に起動する
- `/dev/ttyUSB_BASE`、`/dev/ttyUSB_RTK`の存在と権限を確認
- 別のLoggerが同じ`/tmp/sbg_logger_*`を使用していないか確認

### Image topicが表示されない

```bash
ros2 topic list -t
```

対象topicの型が`sensor_msgs/msg/Image`であることを確認します。

### PNGが生成されない

- UIで「SBG位置・YawのグラフをPNGで保存する」が有効か確認
- `.bin`にEKF_NAV、EKF_EULERまたはEKF_QUATが含まれるか確認
- `session.json`とUIの警告表示を確認

### rosbagが保存されない

`rosbag_record.log`と`ros_logs/`を確認します。

## シリアルログのJSON・航跡動画変換

```bash
.venv/bin/python script/analyze.py
```

ログフォルダを番号で選択し、SBG・EVごとのJSONと30秒の航跡MP4を生成します。
旧WOW名のログも対応します。操作・出力形式は[script/README.md](script/README.md)を参照してください。
