# シリアルログ解析

workspace直下で実行します。ROSの起動・sourceは不要です。

```bash
.venv/bin/python script/analyze.py
```

`sbg_logger/logs/` の `.bin` を含むログフォルダを番号付きで表示します。
番号を入力しEnterで選択します。`q`で終了、処理中はCtrl+Cで中止できます。
別のPython環境では `numpy` と `opencv-python` が必要です。

```bash
# ログルートを変更
.venv/bin/python script/analyze.py --log-root /path/to/logs
# 選択を省略
.venv/bin/python script/analyze.py --log sbg_logger/logs/20260831_162624
# 地図通信なし（地図キャッシュがなければ緯度経度グリッド）
.venv/bin/python script/analyze.py --log sbg_logger/logs/20260831_162624 --offline
# 動画なし・標準ライブラリのみで実行可能
python3 script/analyze.py --log sbg_logger/logs/20260831_162624 --json-only
```

選択したログ内に毎回新規の `analysis_年月日_時分秒_マイクロ秒/` を作成します。
`--output /path/to/new-directory` で出力先を変更できます。既存出力は上書きしません。
元の `.bin`、`session.json`、rosbagは変更しません。

```text
analysis_.../
  sbg_usb_base.json
  sbg_usb_base_trajectory.mp4
  ev_series_ev_series.json
  ev_series_ev_series_trajectory.mp4
  summary.json
```

複数台のSBG/EVはデバイスごとに出力します。旧 `wow` / `wow_main` 名、
旧 `sbg_devices` 形式のsession.jsonも対応します。session.jsonがない場合は
`sbg_*.bin`、`wow_*.bin`、`ev_*.bin`、`ev_series_*.bin`を検出します。

## JSONの内容

`records` は受信順の `{ "kind": "imu", "values": {...} }` 配列です。
姿勢、クォータニオン、IMU、GNSS、融合航法など、既存パーサーの対応データを
元のデバイス単位で保持します。`units` に単位、`summary` に種類別件数、
CRCエラー、破棄バイト、末尾の不完全フレーム、航法データ件数を記録します。
SBGは未対応のメッセージも `ecom_<class>_<id>` として保存し、全SBGフレームの
`payload_hex` に未デコードのフィールドも含むpayloadを保持します。
EVの未対応commandは `unknown_commands` に集計します。
数値のNaN/Infinityは標準JSONに合わせて `null` にします。

生シリアル `.bin` にhost受信時刻はありません。架空の受信時刻は生成せず、
SBGの `device_timestamp_us`、EVの `device_timestamp_ms` を保存します。
JSONは全件を順次書き出します。JSONサイズは元のバイナリより大きくなります。
未完了JSON/動画は `.partial` / `.partial.mp4` のまま残り、完成品と区別します。

## 動画と取得状態の確認

デバイスごとに **1280×720、30 fps、900フレーム＝30秒** のMP4を生成します。
navのデバイス時刻に合わせて全区間を30秒へ圧縮または伸長します。
SBGとEVのデバイス時計を相互同期した比較動画ではありません。

- `fusion` を優先し、足りなければSBG `gps_position` / EV `gnss` を使用します。
- NaN、範囲外、緯度経度がともに0の座標は除外します。
- SBGはposition-validフラグ、GPS positionはstatus/typeを確認して無効fixを除外します。
- EVのconfidence/reliabilityは閾値の仕様が不明なため独自の閾値で除外しません。
  座標が描画できても良好なfixを保証するものではなく、JSONの品質値も確認してください。
- 初期位置は緑、現在位置は赤、通過済み航跡は橙、全体航跡は灰色です。
- uint32の時計wrapを補正します。時計の逆行はresetとして集計し、その間を線で結びません。
  reset中の実際の経過時間は復元できないため加算しません。
- navのデバイス時刻差をそのまま動画の時間軸に反映し、次のnavの時刻まで直前位置を保持します。
  例えば20秒のnav区間に10秒の欠測があれば、30秒動画では15秒間同じ位置に留まります。
- nav間隔が1秒を超える区間、または無効な位置が続く区間は `NAV GAP` と表示します。
  再開時に新しい位置へ切り替え、欠測をまたぐ移動線は描きません。
  これは「実際に停止していた」という判定ではありません。
- `--nav-gap-sec 0.5` のように欠測表示の閾値を変更できます。
  この閾値は表示・航跡分割用で、閾値以下でも次のnav時刻まで位置を保持します。
- 最初と最後のnavフレーム時刻を動画範囲に使うため、冒頭・末尾に無効navがある区間も含めます。
  最初の有効位置までは `WAITING FOR FIRST VALID NAV` と表示します。
  navフレーム自体が存在しない記録開始前後の時間や、時計reset中の時間は復元しません。
- 欠測区間はJSONの `summary.navigation.<kind>.hold_intervals_seconds` と動画のsummaryに保存します。
  時刻は最初のnavフレームを0秒とするデバイス経過時間です。
- 長いログでは動画用の座標だけを間引き、メモリ使用を抑えます。欠測直前・再開直後の位置は
  間引かず保持するため、欠測が多いほど追加のメモリを使用します。JSONは間引きません。
- 有効navがない場合も `NO VALID NAVIGATION DATA` の30秒診断動画を出力します。
- 出力後にフレーム数、fps、先頭・末尾フレームの再読込を検証します。

背景は[地理院タイルの淡色地図](https://maps.gsi.go.jp/development/ichiran.html)です。
描画範囲だけを取得し、`script/.map_cache/` にキャッシュします。
地図取得に失敗した部分は緯度経度グリッドへ切り替え、使用背景を動画・summaryに表示します。
地図出典は動画下部に表示しています。
SBGの位置valid判定は[SBGのstatus定義](https://developer.sbg-systems.com/sbgECom/4.0/sbg_e_com_log_ekf_8h_source.html)に従います。

`summary.json` と端末出力で件数・CRC・nav不足を確認してください。
終了コードは正常完了0、処理エラー・データ0件・navなし1、中止130です。
CRCエラー等は件数を通知し、回復可能なデータの変換を続けます。

## テスト

```bash
.venv/bin/python -m unittest discover -s script -v
```
