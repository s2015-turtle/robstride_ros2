# robstride_ros2

RobStrideアクチュエータをprivate CAN protocolで制御する、非公式・コミュニティ管理のROS 2 `ros2_control` Hardware Componentです。
CAN frameの送受信には`can_msgs/msg/Frame` topicを使用します。core packageは`can_msgs`に依存し、特定のSocketCAN bridgeを必要としません。

本プロジェクトはRobStride社とは提携しておらず、同社による承認を受けたものではありません。protocolと型番別profileは、RobStride公式[`Product_Information`](https://github.com/RobStride/Product_Information) repositoryの英語版manualと照合しています。英語版READMEは[`README.md`](../README.md)を参照してください。

## 主な機能

- 1つのCAN bus上にある複数のアクチュエータを、1つの`ros2_control` SystemInterfaceで管理
- 各jointでMIT、PP、CSP、速度、電流モードを選択可能
- モーターごとに異なるcommand modeを同時に使用可能
- RS00、RS01、RS02、RS03、RS04、RS05、RS06、EL05の型番別profile
- 位置、速度、トルク、温度、faultのfeedback
- 起動時のparameter読み戻しとモーター有効化確認
- feedback timeoutと終了時の停止指令再送
- 継続的な送信障害を`ros2_control` lifecycleへ通知
- activateのたびにmotor側CAN watchdogを非ゼロ値へ設定
- CAN traffic、command coalescing、モーター別feedbackのdiagnostics

## 0.3.xから0.4.0への更新

4パッケージと依存するC++クライアントをまとめて再ビルドしてください。既存のMIT設定とプラグインIDは引き続き使えます。サポートが終了したKiltedはCI対象から外しました。

PP・CSP・速度・電流モードは実験機能です。後述の「関節ごとの制御モード」を確認してください。付属サンプルとインターフェース用XacroマクロはMIT向けです。ほかのモードを使う場合はjointを直接記述し、システム全体で`set_zero_on_activate`をfalseにします。混在テストには模擬モーターを使用しています。実機ではファームウェアの挙動とCAN負荷を確認してください。

## 0.2.xから0.3.0への更新

範囲外指令はclampされず、全joint分の指令送信が拒否されます。指令を修正してhardware/controllerを再有効化してください。位置制御の有効化には、運用範囲内の新しい位置feedbackも必要です。

サンプルでは`set_zero_on_activate`が有効になり、hardwareをactivateするたびに機械ゼロを再設定します。driver自体の既定値は`false`のままです。校正済みの基準位置を使用するロボットでは、サンプルの設定を確認してください。plugin IDと自動Run-mode復帰方針は変更していません。変更点と残る制約は[CHANGELOG](../CHANGELOG.rst)を参照してください。

## パッケージ構成

repositoryには4つのROS 2 packageが含まれます。

| package | 役割 |
|---|---|
| `robstride_driver` | private protocolと`can_msgs` topic transport |
| `robstride_ros2_control` | `ros2_control` Hardware Component |
| `robstride_examples` | 型番別Xacro、controller設定、example launch |
| `robstride_ros2` | 上記packageをまとめてインストールするaggregate package |

既存のrobot descriptionとの互換性を保つため、plugin IDは`robstride_ros2/RobStrideSystem`を使用します。

## CAN bridgeとの互換性

`robstride_driver`と`robstride_ros2_control`は`can_msgs/msg/Frame` topicだけを使って通信します。互換性のある送受信topicを提供するCAN bridgeであれば、`ros2_socketcan`以外とも組み合わせられます。

[`ros2_socketcan`](https://github.com/autowarefoundation/ros2_socketcan)へ直接依存するのは、そのbridgeを起動するlaunchを含む`robstride_examples`だけです。aggregate packageの`robstride_ros2`はexampleもまとめてインストールします。bridge非依存のHardware Componentとdriverだけをインストールする場合は、`robstride_ros2_control`までをbuildします。

```bash
colcon build --packages-up-to robstride_ros2_control --symlink-install
```

## 対応ROS 2ディストリビューション

同じsource branchで以下のROS 2ディストリビューションに対応し、それぞれのTier 1 Ubuntu環境でCIを実行します。

| ROS 2 | Ubuntu |
|---|---|
| Humble | 22.04（Jammy） |
| Jazzy | 24.04（Noble） |
| Lyrical | 26.04（Resolute） |
| Rolling | 26.04（Resolute） |

ディストリビューションごとのsource branchは必要ありません。Rollingは開発版であり、将来の安定版リリース前に互換性のない変更が入る場合があります。Rolling CIは、テスト対象revisionにおける互換性の確認結果です。

## protocolとfirmwareの前提

本packageはRobStride公式manualに記載された29-bit extended frameのprivate protocolを使用します。モーターをCANopenや11-bit MIT protocolではなく、private protocolに設定してください。

以下はCAN値のencode・decodeに使う範囲であり、推奨する機械的な動作範囲ではありません。必要に応じてrobot description側に、より狭いjoint・速度・effort制限を設定してください。

| 型番 | 位置 | 速度 | トルク | Kp | Kd |
|---|---:|---:|---:|---:|---:|
| RS00 | ±4π rad | ±33 rad/s | ±14 Nm | 0..500 | 0..5 |
| RS01 | ±4π rad | ±44 rad/s | ±17 Nm | 0..500 | 0..5 |
| RS02 | ±4π rad | ±44 rad/s | ±17 Nm | 0..500 | 0..5 |
| RS03 | ±4π rad | ±20 rad/s | ±60 Nm | 0..5000 | 0..100 |
| RS04 | ±4π rad | ±15 rad/s | ±120 Nm | 0..5000 | 0..100 |
| RS05 | ±4π rad | ±50 rad/s | ±5.5 Nm | 0..500 | 0..5 |
| RS06 | ±4π rad | ±50 rad/s | ±36 Nm | 0..5000 | 0..100 |
| EL05（EduLite-05） | ±4π rad | ±50 rad/s | ±6 Nm | 0..500 | 0..5 |

## インストール

対応するROS 2 workspaceの`src`内へ配置し、依存packageを解決してbuildします。

```bash
rosdep update
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to robstride_ros2 --symlink-install
source install/setup.bash
```

exampleを起動する前にSocketCAN interfaceを準備します。RobStride private protocolは1 Mbit/s CANとextended frameを使用します。

```bash
sudo ip link set can0 down 2>/dev/null || true
sudo ip link set can0 type can bitrate 1000000 restart-ms 100
sudo ip link set can0 up
```

## exampleの起動

exampleはEL05 profile、CAN ID 1のモーターを使用し、position controllerを起動します。

```bash
ros2 launch robstride_examples robstride_example.launch.py interface:=can0
```

読み込まれたHardwareとfeedbackを確認します。

```bash
ros2 control list_controllers
ros2 control list_hardware_interfaces
ros2 topic echo /joint_states
```

位置をrad単位で指定します。

```bash
ros2 topic pub --rate 20 \
  /robstride_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.2]}"
```

## Hardware parameters

`ros2_control` descriptionの`<hardware>`内に記述します。

| parameter | default | 説明 |
|---|---:|---|
| `host_can_id` | `253` | host CAN ID。範囲は`0..255` |
| `can_tx_topic` | `to_can_bus` | 送信する`can_msgs/msg/Frame` topic |
| `can_rx_topic` | `from_can_bus` | 受信する`can_msgs/msg/Frame` topic |
| `can_rx_qos_depth` | `32` | reliable・volatileなfeedback QoS depth（`1`〜`4096`）。多数のモーターを使う場合は増加を検討 |
| `feedback_timeout_ms` | `3000` | feedbackを受信できない状態でERRORを返すまでの時間 |
| `fail_on_feedback_timeout` | `true` | feedback timeout時にHardwareを停止 |
| `transmit_failure_timeout_ms` | `1000` | 送信endpointの消失またはsender停滞をERRORにするまでの猶予時間 |
| `run_mode_recovery_timeout_ms` | `500` | active中のモーターがRunへ復帰するまで待つ時間 |
| `run_mode_recovery_retry_interval_ms` | `100` | 自動有効化を再試行する最小間隔 |
| `clear_faults_on_activate` | `true` | activate時にモーターのfaultをclear |
| `set_zero_on_activate` | `false` | activate時の現在位置を機械ゼロに設定 |
| `shutdown_stop_repetitions` | `3` | 終了時にゼロ指令と停止指令を送る回数 |
| `shutdown_stop_interval_ms` | `20` | ゼロ指令と停止指令の送信セット間隔 |
| `shutdown_confirmation_timeout_ms` | `300` | Reset modeのfeedbackを待つ時間。`0`で確認を無効化 |
| `startup_connection_timeout_ms` | `3000` | CAN bridgeのtopic endpointを待つ時間 |
| `startup_confirmation_timeout_ms` | `500` | parameterと有効化確認の1試行あたりのtimeout |
| `startup_retries` | `3` | 起動時のparameter設定と有効化の最大試行回数 |

Hardwareがactiveの間は、各モーターの動作状態を監視します。MITモードのモーターが意図せずRun以外へ移行するとWARNを出力し、自動的に再度有効化します。Runへの復帰を確認すると指令送信を再開します。`run_mode_recovery_timeout_ms`以内に復帰しない場合はHardwareがERRORを返し、すべてのモーターを停止します。

active中は送信経路も監視します。CAN bridgeの送信topic endpointが一時的に消失した
場合は、間引いたWARNを出して復帰を待ちます。endpointの消失または送信workerの停滞が
`transmit_failure_timeout_ms`を超えると、`write()`が`ros2_control`へERRORを返します。
送信worker自体が予期せず終了した場合は、直ちにERRORを返します。

既定値を使う最小構成は次のとおりです。

```xml
<hardware>
  <plugin>robstride_ros2/RobStrideSystem</plugin>
</hardware>
```

## 関節ごとの制御モード（MIT以外は実験機能）

`control_mode`は設定時に選択します。省略時は従来どおりMITです。ほかのモードではjointを直接記述し、状態は共通でposition、velocity、effortを宣言します。

| control_mode | 必要なcommand interface | 必須のモード別設定 |
|---|---|---|
| `mit` | position, velocity, effort | `kp`, `kd` |
| `pp` | position | `limit_cur`, `vel_max`, `acc_set` |
| `csp` | position | `limit_cur`, `limit_spd` |
| `velocity` | velocity | `limit_cur`, `acc_rad` |
| `current` | current | `limit_cur` |

速度と加速度はモーター側のrad/sとrad/s²、`limit_cur`はAで正の値を指定します。電流モードではForwardCommandControllerの`interface_name`を`current`にします。指令はA単位で、ドライバが符号と電流上限を処理します。減速比による換算は行いません。effortの状態値はNmです。

PP・CSPでは起動時に`mechPos`を取得し、位置指令の送信ごとにType 17の要求と応答が追加されます。CAN通信量を見積もる際に含めてください。多回転には関節の可動範囲に合わせて`command_position_min/max`を設定します。コントローラー解除時は実測位置を保持し、速度・電流モードではゼロを指令します。以下の数値は記述例です。

```xml
<joint name="lift">
  <param name="model">EL05</param>
  <param name="can_id">3</param>
  <param name="can_timeout_ticks">4000</param>
  <param name="control_mode">csp</param>
  <param name="limit_cur">2</param>
  <param name="limit_spd">3</param>
  <param name="command_position_min">-25</param>
  <param name="command_position_max">25</param>
  <command_interface name="position"/>
  <state_interface name="position"/>
  <state_interface name="velocity"/>
  <state_interface name="effort"/>
</joint>
```

MIT以外を含む構成では`set_zero_on_activate`をfalseにしてください。Enable前にReset状態と初期目標・読み出し可能な制限値の一致を確認します。Reset中の書き込みに対応したファームウェアが必要です。EL05ではPPの速度と加速度、速度モードの加速度は書き込み専用のため、Enable後に送信し、読み戻し検証は行いません。混在構成ではEnableは1回だけ試みます。MIT以外では`fail_on_feedback_timeout`の値にかかわらず通信途絶、異常、Run状態からの離脱時にエラーを返し、再有効化が必要です。設定の自動保存は行いません。

## Joint parameters

各`<joint>`にモーター設定を記述します。

| parameter | default | 説明 |
|---|---:|---|
| `can_id` | 必須 | 一意なmotor CAN ID。範囲は`1..255` |
| `can_timeout_ticks` | 必須 | motor側CAN watchdog。非ゼロ必須。20,000 ticksで1秒 |
| `model` | custom | 型番名、または数値を明示する`custom` |
| `position_min/max` | custom時必須 | CAN positionのencode・decode範囲 `[rad]` |
| `velocity_min/max` | custom時必須 | CAN velocityのencode・decode範囲 `[rad/s]` |
| `effort_min/max` | custom時必須 | モーター側effortの指令範囲 `[Nm]` |
| `effort_wire_min/max` | effort制限と同じ | モーター側CAN effortのencode・decode範囲 `[Nm]` |
| `kp_max` / `kd_max` | custom時必須 | gainのencode上限 |
| `kp` / `kd` | MITのみ必須 | position・velocity command interfaceで使用するgain |
| `direction` | `1` | jointの方向。`1`または`-1` |
| `gear_ratio` | `1.0` | ROS joint回転に対する追加のprotocol側回転比 |
| `position_offset` | `0.0` | ROS joint位置offset `[rad]` |
| `command_position_min/max` | position全範囲 | ROS joint座標での運用上の位置指令範囲 `[rad]` |
| `command_velocity_min/max` | velocity全範囲 | ROS joint座標での運用上の速度指令範囲 `[rad/s]` |
| `command_effort_min/max` | effort制限から算出 | ROS joint座標での運用上のeffort指令範囲 `[Nm]` |

`gear_ratio`は、robot側に追加されたtransmissionの変換比です。アクチュエータ内蔵減速機の減速比ではありません。private protocolの角度がROS jointとして使用する出力軸角度を表す場合は、`1.0`のまま使用してください。

effortにも同じ理想transmission変換を適用します。モーターへのeffort指令はROS joint effortを`gear_ratio`で割り、ROS jointへ返すfeedback effortはモーター側effortに`gear_ratio`を掛けます。`direction`は両方向の変換に適用されます。transmission効率は考慮しません。

数値パラメータは全体が有限の数値である必要があります。末尾の余計な文字や途中の空白は拒否し、前後の空白と先頭の`+`は許可します。整数パラメータの負号（`-0`を含む）は拒否します。CAN IDと`can_timeout_ticks`は従来どおり10進、`0x`付き16進、先頭ゼロ付き8進表記に対応し、それ以外の整数は10進表記です。タイムアウト・試行回数の上限は`2147483647`で、終了時の送信間隔と停止確認タイムアウトのみゼロを許可します。`can_timeout_ticks`の範囲は`1`〜`4294967295`です。

PP・CSPの多回転位置を除き、任意指定の`command_*`は、型番固有のCAN encode範囲を変更せず、ロボットの運用範囲を狭めるための制限です。値はROS joint座標で指定します。有限値でない、最小値と最大値が逆、または`direction`・`gear_ratio`・`position_offset`の変換後にCAN範囲外となる設定は、設定読み込み時に拒否されます。
速度・トルクの範囲（運用制限とCAN範囲の両方）は、有効化時や中立のゼロ指令が非ゼロにクランプされないよう、ゼロを含む必要があります。ゼロが範囲の端でも構いません。位置範囲にはこの条件はありません。

位置制御の有効化には、新しく受信した有限の位置フィードバックが`command_position_min/max`内にあることが必要です。切替の準備時と実行時に確認し、拒否された場合は以前のモードを維持します。`fail_on_feedback_timeout`を無効にしていても、位置切替には`feedback_timeout_ms`以内のフィードバックが必要です。最初の位置目標には最新の実測位置を使用し、範囲の境界へ丸めません。動作中も位置・速度・トルクの指令が`command_*`範囲または変換後のモーター範囲を超えた場合、クランプせず、全joint分のCAN指令を送信せずに`write()`からros2_controlへエラーを返します。指令を修正してhardware/controllerを再有効化してください。

MITの各jointは3つのcommand interfaceと、position・velocity・effortのstate interfaceをすべてexportする必要があります。`temperature`と`fault`は省略できます。

```xml
<command_interface name="position"/>
<command_interface name="velocity"/>
<command_interface name="effort"/>

<state_interface name="position"/>
<state_interface name="velocity"/>
<state_interface name="effort"/>
<state_interface name="temperature"/>
<state_interface name="fault"/>
```

## 型番別Xacro macro

型番はjointの`model`に`RS00`〜`RS06`、`EL05`（別名`EduLite05`）を指定できます。
この場合、数値の通信範囲は`robstride_driver`から設定され、省略できます。
併記した数値が型番の定義と異なる場合は起動エラーになります。
運用上の制限には`command_*`を使用してください。
`model="custom"`または`model`省略時は、従来どおり数値の通信範囲を指定します。
ゲインとwatchdogの指定は引き続き必要です。

既存のマクロ名・引数とexamples側のincludeパスは維持します。
展開後のXacroは数値の通信範囲の代わりに`model`を出力するため、対応する新しいdriverが必要です。

定義は[`robstride_ros2_control/description/robstride_motor_profiles.xacro`](../robstride_ros2_control/description/robstride_motor_profiles.xacro)にあります。

| 型番 | macro | default watchdog ticks |
|---|---|---:|
| RS00 | `robstride_rs00_params` | `4000` |
| RS01 | `robstride_rs01_params` | `4000` |
| RS02 | `robstride_rs02_params` | `4000` |
| RS03 | `robstride_rs03_params` | `4000` |
| RS04 | `robstride_rs04_params` | `4000` |
| RS05 | `robstride_rs05_params` | `4000` |
| RS06 | `robstride_rs06_params` | `4000` |
| EL05 | `robstride_edulite05_params` | `4000` |

使用例：

```xml
<xacro:include filename="$(find robstride_ros2_control)/description/robstride_motor_profiles.xacro"/>

<joint name="wheel_joint_1">
  <xacro:robstride_edulite05_params
    can_id="1" direction="1" kp="20.0" kd="0.8"
    command_velocity_min="-5.0" command_velocity_max="5.0"
    command_effort_min="-2.0" command_effort_max="2.0"/>
  <xacro:robstride_joint_interfaces/>
</joint>
```

`kp`と`kd`はmodelの既定値ではなく、実際に使用されるcontrol gainであるため必須引数です。robotの機構と負荷に合わせて選定・検証してください。上記の値は使用例であり、推奨値ではありません。

`4000`は本packageの安全上の既定値であり、モーターのfactory defaultではありません。公式manualでは`0`がfactory defaultでwatchdog無効、`20000` ticksが1秒です。本packageはhostからの指令が失われた場合にモーターをResetへ移行させるため、`0`を受け付けません。

## Controllerとcommand mode（MIT）

| command interface | controller type | 単位 | モーター指令 |
|---|---|---|---|
| position | `forward_command_controller/ForwardCommandController`（`interface_name: position`） | rad | position、Kp、Kd |
| velocity | `forward_command_controller/ForwardCommandController`（`interface_name: velocity`） | rad/s | velocity、Kd。Kpは0 |
| effort | `forward_command_controller/ForwardCommandController`（`interface_name: effort`） | Nm | torque feed-forward。KpとKdは0 |

HardwareはactiveなROS command interfaceをモーター指令へ変換します。1つのjointで複数のcommand interfaceを同時に使用することはできませんが、別々のjointでは異なるmodeを同時に使用できます。

position controllerからvelocity controllerへ切り替える例：

```bash
ros2 run controller_manager spawner robstride_velocity_controller \
  --inactive --controller-manager /controller_manager

ros2 control switch_controllers \
  --deactivate robstride_position_controller \
  --activate robstride_velocity_controller \
  --controller-manager /controller_manager

ros2 topic pub --rate 20 \
  /robstride_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [1.0]}"
```

effort指令では同様に`robstride_effort_controller`を使用します。

## CAN trafficの確認

Hardware Componentがconfigureされている間、driverは標準の
`diagnostic_msgs/msg/DiagnosticArray`を1秒ごとに`/diagnostics`へpublishします。

```bash
ros2 topic echo /diagnostics
```

`robstride_driver/CAN traffic`には、transport health、motion frame、recovery frame、
lifecycle/parameter transaction frameそれぞれの送信数と、
latest-command-wins queueで未送信motion commandが新しい値へ置き換えられた回数が表示されます。
各`robstride_driver/<joint_name>`には、motor mode、温度、rawおよび名称付きfault、
recovery状態と試行回数、認識したfeedback数、平均feedback rate、現在のfeedback age、
最大feedback ageが表示されます。

diagnostic levelは次のように解釈します。

| level | motor entry | CAN traffic entry |
|---|---|---|
| `OK` | feedbackが新しくfaultがなく、active中ならRun mode | transportが正常 |
| `WARN` | feedback未受信、Run mode復帰中、またはactive中にRun以外 | endpoint消失が猶予時間内、またはHardwareがinactive |
| `ERROR` | feedbackが古い、またはmotor faultあり | activeなHardwareに影響する継続的なtransport障害 |

通常feedbackの6つのfault flagは、undervoltage、overcurrent、over-temperature、
encoder fault、stall overload、encoder uncalibratedとして表示します。
firmware単位の調査用に`fault_flags_raw`も保持します。名称は末尾に記載した
RobStride manualのprivate protocol feedback定義に従います。

rateはCAN transportをopenしてからの平均実測値であり、controller managerの
update rateから推定した値ではありません。command生成がtransportの送信より速い場合は、
そのモーターの未送信commandが置き換えられるため、controllerの要求rateと実際の
CAN送信rateは一致せず、coalesced counterが増加します。

複数モーターでは低めのupdate rateから開始し、実際の負荷でdiagnosticsを確認してください。
coalesced countの継続的な増加、モーター別feedback rateの低下、feedback ageの増加が
見られる場合は、update rateまたは他のCAN trafficを減らします。これらはdriver境界の
実測値であり、bit stuffing、bitrate、モーターの応答動作、無関係なCAN trafficを含む
bus utilizationの推定値ではありません。

## 複数モーター

モーターごとに一意なjoint名とCAN IDを設定し、controller設定の`joints`でグループ分けします。例えばCAN ID 1～4を速度制御、5～6を位置制御にできます。

```yaml
wheel_velocity_controller:
  ros__parameters:
    joints: [joint_1, joint_2, joint_3, joint_4]

steering_position_controller:
  ros__parameters:
    joints: [joint_5, joint_6]
```

```bash
ros2 topic pub --rate 20 \
  /wheel_velocity_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [1.0, 1.0, 1.0, 1.0]}"

ros2 topic pub --rate 20 \
  /steering_position_controller/commands \
  std_msgs/msg/Float64MultiArray "{data: [0.2, -0.2]}"
```

## Timeoutと停止動作

| 設定 | 動作 |
|---|---|
| `can_timeout_ticks` | hostからの指令が途絶えるとモーターがReset modeへ移行 |
| `feedback_timeout_ms` | モーターからのfeedbackが途絶えるとHardwareがERRORを返す |
| `transmit_failure_timeout_ms` | 送信endpoint消失またはsender停滞が続くとHardwareがERRORを返す |
| `shutdown_stop_repetitions` | ゼロ指令と停止指令を繰り返し送信 |
| `shutdown_confirmation_timeout_ms` | Reset modeのfeedbackを待機 |

deactivate、shutdown、error、またはactive中のdestructionでは、MITのモーターに中立指令を送り、全モーターに停止指令を送ります。ROS transportが指令を配送できなかった場合は、設定済みのmotor側CAN watchdogが最終的な停止手段になります。

指令の送信には、それぞれ独立して観測できる段階があります。controllerの更新は、まず
driver内の最新値queueを置き換えます。ROS topicのpublish成功は、bridge subscriberが
存在する状態でframeをDDSへ渡したことを意味しますが、物理CAN busへの送信やモーターでの
実行完了までは保証しません。本driverが得られるend-to-endの根拠は認識済みmotor feedback
であり、その消失は送信経路とは独立して`feedback_timeout_ms`が検出します。

CIではLinuxの`vcan` interfaceと`ros2_socketcan`を使い、仮想RobStrideモーターとの
送受信を実frame IDとpayloadまで検証します。起動時parameter確認、enable、指令と
feedback、Run mode自動復帰、feedback timeout、停止確認が得られない場合のshutdownを
確認します。物理CAN adapterやモーターを必要としませんが、実機のtimingやモーター
動作を確認するhardware-in-the-loop testの代替ではありません。
仮想モーターの測定位置は指令と分離し、zero-gain起動指令で位置を変更しません。
monotonic clockと50µs単位の設定値でCAN watchdogを模擬し、指令消失でResetに移ります。
2つのmotor IDで片側だけの通信障害、復帰先のrouting、feedback timeout設定の両動作、
可動範囲外からの起動と通信再開を確認します。待機は期限付きで、失敗時もRAIIで終了処理します。
これらはfirmware適合性や物理的安全性を保証するものではありません。

## License

[MIT](../LICENSE)

## 参考資料

- [RobStride Product Information revision `6ad12f5`（2026年9月9日）](https://github.com/RobStride/Product_Information/tree/6ad12f50006273b7ea4eea88980f927d97c22f0d)
- [`ros2_socketcan`](https://github.com/autowarefoundation/ros2_socketcan)
