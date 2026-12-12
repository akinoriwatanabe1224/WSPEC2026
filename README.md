# SELECT4

## pigpioによるサーボPWM安定化

`main.py`、`main_auto.py`、`main_manual.py`は起動時にpigpioへ接続し、
GPIO13のブレーキサーボを安定したPWMで制御します。pigpioへ接続できない場合は、
ソフトウェアPWMへ切り替えずエラー停止します。`main_manual.py`は内部で`main.py`を
呼ぶため、同じ設定が適用されます。

Raspberry Pi OS Trixieではpigpiodをソースからインストールした後、リポジトリにある
systemd設定を次のように登録します。現在手動起動中のpigpiodは再起動で終了するため、
登録後にRaspberry Piを再起動する方法が確実です。

```bash
cd ~/SELECT4
sudo install -m 0644 systemd/pigpiod.service /etc/systemd/system/pigpiod.service
sudo systemctl daemon-reload
sudo systemctl enable pigpiod
sudo reboot
```

再起動後に次を確認します。

```bash
systemctl is-enabled pigpiod
systemctl is-active pigpiod
systemctl status pigpiod --no-pager
```

`enabled`、`active`と表示されれば、環境変数の指定なしで起動できます。

```bash
cd ~/SELECT4
python3 main.py
python3 main_auto.py
python3 main_manual.py
```

## Counter Click（LS7366R）配線

GPIO番号はすべてBCM番号です。`WSPEC_2026_V1`基板で確認した接続は次のとおりです。

| Raspberry Pi Zero 2 W | 物理ピン | Counter Click | LS7366Rでの役割 |
|---|---:|---|---|
| GPIO26 | 37 | RST（mikroBUS 2番） | `CNT_EN`。Highでカウント、Lowで停止 |
| GPIO8 / CE0 | 24 | CS（mikroBUS 3番） | SPIチップセレクト（Active Low） |
| GPIO11 / SCLK | 23 | SCK（mikroBUS 4番） | SPIクロック |
| GPIO9 / MISO | 21 | MISO（mikroBUS 5番） | Counter ClickからRaspberry Piへのデータ |
| GPIO10 / MOSI | 19 | MOSI（mikroBUS 6番） | Raspberry PiからCounter Clickへのデータ |
| 3.3V | 1または17 | 3V3（mikroBUS 7番） | 3.3V電源 |
| GND | 6など | GND（mikroBUS 8/9番） | 共通GND |
| 5V | 2または4 | 5V（mikroBUS 10番） | Click基板へ接続される5V電源 |
| GPIO19 | 35 | INT（mikroBUS 15番） | 割り込み。現在のプログラムでは未使用 |

Counter Clickの「RST」端子は、LS7366Rではリセットではなくカウント有効入力`CNT_EN`です。GPIO26をLowにしてもカウンタ値はゼロになりません。ゼロ化にはSPIの`CLEAR_CNTR`コマンドを使用します。

### エンコーダー側

Counter Click上の2x5エンコーダー端子には、一般に次のように接続します。エンコーダーの線色や端子番号は製品ごとに異なるため、実物のデータシートで確認してください。

| エンコーダー信号 | Counter Click |
|---|---|
| A相 | ENCA |
| B相 | ENCB |
| Z相／インデックス（使用する場合） | ENCI |
| 電源 | VCC |
| 0V | GND |

Counter Clickを3.3Vで使用する場合は、基板上の`PWR SEL`を3V3側に設定します。5Vプッシュプル出力のエンコーダー信号を、3.3V動作のLS7366Rへ直接入力しないでください。エンコーダーの型番、電源電圧、出力形式（プッシュプル／オープンコレクタ）を確認し、必要ならレベル変換または3.3Vへのプルアップを使用します。

## Raspberry PiのSPI設定

SPI0を有効化します。

```bash
sudo raspi-config
```

`Interface Options` → `SPI` → `Yes`を選びます。

新基板は標準のSPI0 CE0（GPIO8）を使用します。`/boot/firmware/config.txt`はSPIを有効にします。

```ini
dtparam=spi=on
```

旧配線で使用していた次の設定が残っている場合は、削除またはコメントアウトして再起動してください。

```ini
dtoverlay=spi0-1cs,cs0_pin=27
```

再起動後、`/dev/spidev0.0`が存在することを確認します。

```bash
ls -l /dev/spidev0.0
```

Pythonでは`spidev.open(0, 0)`を使用し、CE0のGPIO8が自動的に制御されます。

## エンコーダー読み取り

Raspberry Pi OSでは、必要なパッケージを次のようにインストールできます。

```bash
sudo apt update
sudo apt install python3-spidev python3-gpiozero python3-lgpio
```

単体試験ではモーターを駆動せず、エンコーダーを手で回して増減を確認します。

```bash
python3 -m src.encoder.encoder --zero
```

使用するAMT10E2-Vは5120 PPRを既定値としています。LS7366Rを4逓倍で使用するため、1回転は20480カウントです。`--ppr`を指定しなくても、実行開始からの符号付き回転数`RunRevs`とRPMが表示されます。正方向へ回すと`RunRevs`が増え、逆方向へ回すと減ります。

```bash
python3 -m src.encoder.encoder --zero
```

AMT10E2-VのDIPスイッチで分解能を変更した場合だけ、`--ppr`で新しいPPRを指定してください。

```text
Count:       20480 | RunRevs:     1.0000 | Delta:      512 | Count/s:      5120.0 | RPM:     15.00
```

`RunRevs`は`--zero`の有無に関係なく、プログラムを起動した時点を0回転として表示します。`Count`にはLS7366Rが保持している生のカウント値が表示されます。

プログラムから利用する場合は次のように読み込みます。

```python
from src.encoder.encoder import Encoder

with Encoder() as encoder:
    count = encoder.read_count()
```

初期値は新基板に合わせて、`CNT_EN=GPIO26`、SPI0、CS0（GPIO8）、Mode 0、500 kHz、32 bit、4逓倍です。INT（GPIO19）はポーリング読み取りでは使用しません。

## I2Cセンサー単体試験

`WSPEC_2026_V1`基板ではGPIO2（SDA）とGPIO3（SCL）へ、BNO055、BME280、ADS1015を接続しています。最初にI2Cを有効化し、OS標準のSMBusと確認ツールをインストールします。

```bash
sudo raspi-config
sudo apt update
sudo apt install -y python3-smbus i2c-tools
```

`raspi-config`では`Interface Options` → `I2C` → `Yes`を選び、必要なら再起動します。認識アドレスを確認します。

```bash
i2cdetect -y 1
```

通常はBNO055=`0x28`、BME280=`0x76`または`0x77`、ADS1015=`0x48`が表示されます。BME280をI2Cで使用するには、AE-BME280側のI2C用はんだジャンパ設定も必要です。

各センサーを単独で読み取るコマンドは次のとおりです。

```bash
cd ~/SELECT4
python3 -m src.sensors.bno055
python3 -m src.sensors.bme280
python3 -m src.sensors.ads1015
```

BNO055は姿勢角、加速度、角速度、地磁気、温度、校正状態を表示します。校正表示`SYS/GYR/ACC/MAG`は各0～3で、3が校正完了です。

BME280は温度、気圧、湿度と海面気圧から換算した高度を表示します。高度の基準を変える場合は、例えば次のように指定します。

```bash
python3 -m src.sensors.bme280 --sea-level-hpa 1013.25
```

ADS1015はA0=`6S_1`、A1=`6S_2`、A2=`2S_1`として、ADC端子電圧と分圧補正後のバッテリー電圧を表示します。基板V1ではA2と2S分圧点の導通に問題がある可能性があるため、A2が0 V付近または不安定な値なら電源を切って導通を確認してください。

## TWELITEメッセージ送受信試験

基板V1ではRaspberry PiのGPIO14/TXD（物理ピン8）をTWELITEのRXへ、TWELITEのTXをGPIO15/RXD（物理ピン10）へ接続しています。通信条件は`115200 bps / 8 bit / parityなし / 1 stop bit`です。

現在は基板上のTWELITE DIPと受信側MONOSTICKの両方をシリアル通信アプリ`App_Uart`へ書き換えて使用します。両方のApplication ID、周波数チャンネル、通信モードを一致させます。初期値はApplication ID=`0x67720103`、チャンネル=`18`、ヘッダ付き透過モード=`E`です。CRLFまでの文字列を1回の無線パケットとして送り、1メッセージはUTF-8変換後80 byte以内とします。

Raspberry Piのシリアルコンソールを無効、UARTハードウェアを有効にします。

```bash
sudo raspi-config
```

`Interface Options` → `Serial Port`で、ログインシェルは`No`、シリアルポートは`Yes`を選び、再起動後に確認します。

```bash
ls -l /dev/serial0
```

MONOSTICKを接続したPCでTWELITE STAGE APPを起動し、MONOSTICKのシリアルポートを選択して、`1: ビューア` → `1: ターミナル`を開きます。受信表示を開始してから、Raspberry Pi側で1回送ります。

```bash
cd ~/SELECT4
python3 -m src.twelite.twelite_uart --message "SELECT4 TEST 001"
```

`App_Uart`が既定値なので`--firmware`は省略できます。明示する場合は`--firmware app-uart`を追加します。MONOSTICK側に`;U;...;SELECT4 TEST 001;...;`が表示されれば無線通信成功です。

受信側PCへSELECT4を入れられる場合は、TWELITE STAGEの代わりに次のコマンドでも受信できます。最初にMONOSTICKのCOM番号を確認します。

```powershell
python -m serial.tools.list_ports
python -m src.twelite.twelite_uart --receive-only --firmware app-uart --port COM4
```

`COM4`は表示されたMONOSTICKのポートへ置き換えます。

工場出荷の標準アプリ`App_Twelite`へ戻した場合だけ、テストコマンドへ`--firmware app-twelite`を追加します。この場合は宛先・コマンド・LRC8を含むASCIIフレームへ自動変換します。

### センサテレメトリ

BNO055、BME280、ADS1015を読み取り、1秒ごとに5個の短いメッセージとして送信できます。同じ測定周期には同じ6桁の連番が付きます。TWELITEの1パケット80 byte制限を超えないよう、データ種類ごとに分割しています。

```bash
cd ~/SELECT4
python3 -m src.twelite.sensor_telemetry
```

最初は5周期だけ送って確認できます。

```bash
python3 -m src.twelite.sensor_telemetry --count 5
```

送信周期を変更する場合は秒単位で指定します。実機の初期値は1秒です。

```bash
python3 -m src.twelite.sensor_telemetry --interval 2.0
```

| 先頭 | 内容 | 単位・並び |
|---|---|---|
| `I` | BNO055姿勢・校正・状態 | Heading, Roll, Pitch [deg]、SYS/GYR/ACC/MAG、Status、Error |
| `A` | BNO055加速度・角速度 | X/Y/Z [m/s²]、X/Y/Z [deg/s] |
| `M` | BNO055地磁気 | X/Y/Z [µT] |
| `B` | BME280環境 | 温度[℃]、気圧[hPa]、湿度[%]、換算高度[m] |
| `V` | ADS1015バッテリー | A0=`6S_1`、A1=`6S_2`、A2=`2S_1`の補正後電圧[V] |

受信例は次のとおりです。実際にはApp_Uartの`;U;...`ヘッダとチェックサムが前後に付きます。

```text
I,000042,E,123.45,-6.78,9.01,C,3210,S,5,X,0
A,000042,0.12,-0.34,9.81,G,1.20,-3.40,5.60
M,000042,12.30,-45.60,78.90
B,000042,T,23.45,P,1013.25,H,45.67,Z,12.34
V,000042,25.200,25.100,8.400
```

この単体試験ではセンサー読取りまたはUART送信に失敗するとエラーを表示して終了します。Autoへの組込みは、単体で受信値を確認した後に行います。

`/dev/serial0`が開けない場合は、シリアルコンソールが残っていないか、別プログラムがUARTを使用していないかを確認します。現在のVESC USB版とは競合しませんが、`src/motor_controller/vesc_uart`のテストとは同時に実行できません。

## 安全入力とVESC Kill

ソフトウェアではVESCのADC2 Kill入力をBCM GPIO20（物理ピン38）から制御します。ただし基板V1ではGPIO20からJ11 `VESC_KILL`への配線がないため、Kill出力を使用するには基板側の改修が必要です。GPIO12はPC817からEM状態を読む入力のままとし、Kill出力には変更しません。

| 機能 | BCM GPIO | 物理ピン | 論理 |
|---|---:|---:|---|
| EM入力 | 12 | 32 | 通常HIGH、非常停止LOW |
| ブレーキサーボ | 13 | 33 | 110°解除、0°作動 |
| VESC Kill | 20 | 38 | HIGH停止、LOW許可 |
| front／上端 | 5 | 29 | 押下HIGH |
| back／下端 | 6 | 31 | 押下HIGH |

入力とKill出力の単体試験では、スイッチを離すとKillもLOWへ戻ります。テスト終了時はKill HIGHにして終了します。

```bash
python3 -m src.micro_switch.micro_switch
python3 -m src.emergency.emergency
```

## manual運転

manual運転ではモーター指令をVESCのPPM入力に任せ、プログラムはEM・バンパー、機械ブレーキ、VESCテレメトリ、エンコーダー、CSV保存を担当します。EMは即時、front/backバンパーはHIGHが0.5秒連続した場合に、GPIO20をHIGHにしてブレーキを0°へ動かし、再起動まで停止をラッチします。

VESC Toolは`APP to Use = PPM and UART`にします。manualプログラムからDuty指令は送りません。

```bash
python3 main_manual.py
```

## auto運転

auto運転を開始するとブレーキを110°へ解除します。この時点ではVESC KillをHIGHに保ちます。ターミナルへ目標上昇距離[m]を入力し、内容を確認して`y`を入力すると運転を開始します。

autoではUSBからDuty指令を送ります。PPMアプリとの指令競合を避けるため、VESC Toolを`APP to Use = UART`へ変更するか、PPMの`Control Type = Off`にしてください。プロポは中立にして、auto中は操作しません。

```bash
python3 main_auto.py
```

駆動輪直径30 mm、エンコーダー5120 PPR、4逓倍、駆動輪との比率1対1として、約217299.5 count/mで距離を計算します。LS7366Rの生値はゼロにせず、開始時の安定値から差分を積算します。Scorpion HK5-4030-1005は10極（5極対）、動力伝達は17歯から57歯なので減速比は約3.3529です。56歯は左右へ伝達する中継用で減速比には含めません。

通常の上昇・復帰ではDutyを2%から開始し、実経過時間に応じて20%/sで変化させます。制御周期20 Hzでは約0.05秒ごとに最大1%の変化です。上昇中は、現在Dutyから0%まで下げる理論走行距離へ入ると減速を開始し、位置を追い込まずDuty 0まで下げ切ります。Duty 0確認後にKill HIGHと機械ブレーキを掛け、VESCのUSB通信を行わず5秒待ちます。待機後はKill HIGH・ブレーキ0°を維持したままVESC通信を確認し、必要なら`auto`／`/dev/serial/by-id/...`からポートを再検出します。通信とテレメトリの確認に成功した場合だけブレーキとKillを解除し、実際に停止した位置から復帰します。再接続できなければ復帰せず安全停止を保持します。復帰は低Dutyへ減速せず、開始時の相対0 mへ到達または通過した時点でDuty 0とブレーキを掛けます。

エンコーダー異常値判定は、5 mm移動するまでは固定1.50 m/sを使用します。その後は、6S満充電25.2 V、1005 KV、減速比57/17、駆動輪径30 mm、各区間のMaxDutyから無負荷理論速度を計算し、安全率1.5を掛けた動的上限を使用します。MaxDuty 20%では約3.56 m/sが判定上限です。上限を超える読取りが1回あってもすぐ停止せず、短間隔で最大3回再読します。正常範囲の値が2回連続すれば最初の値だけをノイズとして破棄し、再読しても戻らない場合は安全停止します。

上昇到着時、復帰到着時、温度一時停止時は、最初にDuty 0%を送信します。VESCテレメトリの`duty_now`が±0.5%以内になったことを確認し、0.5秒待ってから機械ブレーキを0°へ動かします。2秒以内にDuty 0を確認できない場合は重大異常としてKill HIGHにします。EMは即時に、backおよび上昇中以外のfrontは0.5秒連続確認後に、通信状態にかかわらずKill HIGHとブレーキを作動させます。

auto上昇中のfront（GPIO5）は衝突検知として扱います。HIGHが0.5秒連続したらDuty 0へ移行し、Duty 0確認後にブレーキとKillを掛けます。その後、下降方向へ1回最大0.05 m、最大Duty 10%の解除動作を最大3回行います。frontが0.20秒連続LOWになれば解除成功として、実際の位置から起動時の相対0 mへ通常復帰します。3回で解除できなければ安全停止を保持します。0.5秒未満のHIGHはノイズとして無視します。

main、manual、autoは起動直後のfront/backノイズを停止履歴として残さないよう、初期値3秒後にバンパー監視を開始します。この3秒間は運転を許可せず、Kill HIGH・ブレーキ0°を維持します。EMは待たずに起動直後から監視します。監視開始後、frontまたはbackのHIGHが0.5秒途切れずに続いた場合だけ有効な安全入力として停止します。途中でLOWになれば確認時間をリセットします。

front解除動作中はfrontが押されたままでも下降できます。一度解除成功した後の再検知は、0.5秒連続で通常の安全停止です。解除動作中にモーター温度が70℃以上になった場合はDuty 0とブレーキで待機し、60℃以下になったら試行回数を消費せず同じ解除動作を再開します。back（GPIO6）は下端検知として0.5秒連続で安全停止し、backからの自動復帰は行いません。

GPIO、モーター、バッテリー、歯数、駆動輪、エンコーダー、回転方向、ブレーキサーボなど、機体を変更しない限り変わらない値は`config.py`にまとめています。別のクライマーへ転用するときは、原則として`config.py`を機体に合わせて変更します。

移動・実験ごとに調整する値は`main_auto.py`の先頭にまとめています。

- `UP_MAX_DUTY_PERCENT`: 上昇時の最大Duty。初期値20%
- `RETURN_MAX_DUTY_PERCENT`: 復帰時の最大Duty。初期値20%
- `STARTUP_INITIAL_DUTY_PERCENT`: 始動ランプ開始Duty。初期値2%
- `DUTY_RAMP_UP_PERCENT_PER_SECOND`: Duty上昇速度。初期値20%/s
- `DUTY_RAMP_DOWN_PERCENT_PER_SECOND`: Duty下降速度。初期値20%/s
- `DUTY_RAMP_MAX_DT_SECONDS`: 通信遅延時のDuty飛びを防ぐ計算時間上限。初期値0.10秒
- `DUTY_RAMP_DISTANCE_CORRECTION_FACTOR`: KV・電圧・減速比・駆動輪径から求めるランプ距離の実機補正。初期値1.0
Auto上昇の加減速は固定距離ではなく、現在Dutyから0%まで一定速度で
下げる間の理論走行距離を毎周期計算します。残距離が理論減速距離以下になると
減速を開始し、その後はエンコーダー位置に関係なくDuty 0まで下げ切ります。
距離が短く最大Dutyへ到達できない場合は、途中のDutyを頂点とする三角
プロファイルになります。停止位置の精密な追込みは行いません。
開始確認画面には、22.2 Vでの理論加速距離・減速距離と、台形／三角の判定を
表示します。走行中はVESCの実測入力電圧（最低22.2 V）を使います。
- `STARTUP_ENCODER_LIMIT_EXIT_DISTANCE_M`: エンコーダー異常判定の始動区間。初期値0.005 m
- `STARTUP_ENCODER_SPEED_LIMIT_M_S`: 始動中の固定上限。初期値1.50 m/s
- `ENCODER_SPEED_SAFETY_MARGIN`: MaxDutyから計算した通常走行上限の安全率。初期値1.5
- `ENCODER_ANOMALY_RETRY_COUNT`: 異常値検出後の最大再読回数。初期値3回
- `ENCODER_ANOMALY_REQUIRED_VALID_READS`: ノイズとして破棄するために必要な連続正常回数。初期値2回
- `ENCODER_ANOMALY_RETRY_DELAY_SECONDS`: 再読間隔。初期値0.001秒
- `VESC_RECONNECT_ATTEMPTS`: 復帰前のVESC通信確認回数。初期値10回
- `VESC_RECONNECT_DELAY_SECONDS`: VESC再接続試行間の待ち時間。初期値0.5秒
- `RETURN_ORIGIN_TOLERANCE_M`: 復帰時の原点判定幅。初期値0 m（原点到達または通過で停止）
- `TIME_SAFETY_FACTOR`: 推定時間の安全率。初期値1.5
- `MOTOR_TEMPERATURE_PAUSE_C`: 70℃で一時停止
- `MOTOR_TEMPERATURE_RESUME_C`: 60℃で運転再開
- `FRONT_RELEASE_MAX_ATTEMPTS`: front解除を試す最大回数。初期値3回
- `FRONT_RELEASE_STEP_DISTANCE_M`: 1回の解除試行距離。初期値0.05 m
- `FRONT_RELEASE_MAX_DUTY_PERCENT`: front解除時の最大Duty。初期値10%
- `FRONT_RELEASE_RAMP_SECONDS`: front解除Dutyを2%から10%へ上げる時間。初期値2秒
- `FRONT_RELEASE_TIMEOUT_SECONDS`: 1回の解除試行時間。初期値3秒（冷却待機を除く）
- `FRONT_RELEASE_CONFIRM_SECONDS`: frontのLOWを解除成功とする時間。初期値0.20秒
- `BUMPER_STARTUP_DELAY_SECONDS`: 起動後にバンパー監視を始めるまでの時間。初期値3秒
- `BUMPER_CONFIRM_SECONDS`: front/backを有効とする連続HIGH時間。初期値0.5秒

EM・back、上昇中以外のfront、エンコーダー異常値、VESC通信エラー、VESC fault、制限時間超過、プログラム例外では、理由をターミナルとCSVへ記録してKill HIGH・ブレーキ0°にします。重大異常後はプロセスをすぐ終了せず、オペレーターが確認して`Ctrl+C`を押すまで停止出力を保持します。

## tmuxでの実行

tmuxを使うとSSH接続が切れてもプログラムを継続できます。autoは距離入力と確認があるため、tmuxを開始してから実行します。

```bash
cd ~/SELECT4
tmux new -s select_auto
python3 main_auto.py
```

`Ctrl+B`を押してから`D`で画面を切り離します。再接続は次のコマンドです。

```bash
tmux attach -t select_auto
```

manualの場合はセッション名を変えます。

```bash
cd ~/SELECT4
tmux new -s select_manual
python3 main_manual.py
```

tmuxが継続できるのはSSH切断時だけです。ラズパイの電源断、OS停止、プログラム異常終了を継続させる機能ではありません。

## VESCとUSBメモリを同時に接続する場合

USBハブの2ポートへVESCとUSBメモリを接続できます。ただし、Linux上での扱いは異なります。

- VESC：`/dev/serial/by-id/...`または`/dev/ttyACM0`などのUSBシリアル
- USBメモリ：`/media/select/ラベル名`などへマウントされる保存装置

`main_auto.py`、`main_manual.py`、`main.py`では両方を別々に自動検出します。VESCは接続順で番号が変わりにくい`/dev/serial/by-id`を優先し、USBメモリには自動的に`log`フォルダを作ります。

接続状態は次のコマンドで確認できます。

```bash
ls -l /dev/serial/by-id/
lsblk -o NAME,TRAN,FSTYPE,LABEL,UUID,MOUNTPOINTS
python3 main_auto.py --list-ports
```

通常は指定なしで実行できます。

```bash
python3 main_auto.py
python3 main_manual.py
```

自動検出できない場合だけ、VESCとUSBメモリを別々に指定します。

```bash
python3 main_auto.py \
  --port /dev/serial/by-id/usb-STMicroelectronics_... \
  --usb-root /media/select/USB_LABEL
```

VESCらしいシリアルが複数見つかった場合や、識別できない`ttyACM`/`ttyUSB`が複数ある場合は、誤接続を避けるため自動選択せず候補を表示して停止します。
