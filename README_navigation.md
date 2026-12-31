# zx200 走行系(ナビゲーション)README

zx200 の走行系は、[Nav2](https://docs.nav2.org/)(ROS 2 Humble)に自己位置推定・通信断時の停止処理・**直線追従用プラグイン**を組み合わせたものです。
このドキュメントでは、起動方法、Nav2 の構成、直線追従の仕組み、TMS との連携、シミュレータでの使い方を説明します。作業機(MoveIt)や実機の立ち上げは [README.md](README.md) を参照してください。

- 対象ブランチ: `feature/add_navigation_for_TMS`

## 目次

1. [走行モード](#1-走行モード)
2. [ビルドと起動](#2-ビルドと起動)
3. [パッケージ構成](#3-パッケージ構成)
4. [全体のデータの流れ](#4-全体のデータの流れ)
5. [自己位置推定](#5-自己位置推定)
6. [Nav2 の構成](#6-nav2-の構成)
7. [直線追従プラグイン](#7-直線追従プラグイン)
8. [TMS との連携](#8-tms-との連携)
9. [シミュレータ(OperaSim)での使用](#9-シミュレータoperasimでの使用)
10. [既知の注意点](#10-既知の注意点)

## 1. 走行モード

| | 通常走行 | 直線追従 |
| --- | --- | --- |
| 経路 | コストマップ上で障害物を避ける経路 | ゴールへの直線(障害物は考慮しない) |
| 走行中の再計画 | あり(1 Hz) | なし(開始時に 1 回だけ計画) |
| 失敗時の回復動作 | あり(コストマップ消去、旋回、待機、後退) | なし(失敗をそのまま返す) |
| 到達判定 | 位置と向き | 進行方向の残り距離と横ずれ(向きは見ない) |

> **注意:** 直線追従は障害物を検知・回避しません。走行経路上の安全を確認してから使用してください。

どちらのモードも同じ Nav2 のノード群で動きます。違いは、ゴールごとに使う Behavior Tree(BT)だけです。

| ゴールの与え方 | `straight_only:=false`(既定) | `straight_only:=true` |
| --- | --- | --- |
| RViz または `/zx200/goal_pose` トピック | 通常走行 | 直線追従 |
| TMS の `primitive_excavator_follow_straight` | 直線追従 | 直線追従 |

## 2. ビルドと起動

### ビルド

直線追従用の 3 パッケージは実行時に読み込まれるプラグインなので、明示的に指定してビルドします。

```bash
cd ~/ros2-tms-for-construction_ws
colcon build --symlink-install --packages-up-to \
  zx200_bringup zx200_unity zx200_navigation \
  straight_line_planner linear_path_controller goal_checker
source install/setup.bash
```

### 起動

自己位置の取得方法に合わせて launch ファイルを選びます。

```bash
# GNSS を使用する場合
ros2 launch zx200_bringup remote_navigation.launch.py

# ArUco マーカーを使用する場合
ros2 launch zx200_bringup remote_navigation_for_aruco.launch.py
```

RViz やトピックで与えたゴールも必ず直線追従させる場合は、`straight_only:=true` を付けます。

```bash
ros2 launch zx200_bringup remote_navigation.launch.py straight_only:=true
ros2 launch zx200_bringup remote_navigation_for_aruco.launch.py straight_only:=true
```

### コマンドラインからゴールを送る例

```bash
ros2 topic pub --once /zx200/goal_pose geometry_msgs/msg/PoseStamped \
  "{header: {frame_id: map}, pose: {position: {x: 5.0, y: 0.0}, orientation: {w: 1.0}}}"
```

### 主な launch 引数

| 引数 | 既定値 | 説明 |
| --- | --- | --- |
| `straight_only` | `false` | `true` にすると `navigate_to_pose` の既定 BT が直線追従用になる |
| `robot_name` | `zx200` | 名前空間。現状は `zx200` のまま使用する([注意点](#10-既知の注意点)) |
| `use_sim_time` | `false` | 一部のノードにのみ反映される([注意点](#10-既知の注意点)) |

## 3. パッケージ構成

| パッケージ | 役割 |
| --- | --- |
| `zx200_bringup` | 走行系全体を起動する `remote_navigation*.launch.py` |
| `zx200_navigation` | Nav2 の launch・パラメータ・BT・地図、EKF の設定、補助ノード |
| `zx200_straight_navigation/straight_line_planner` | 直線経路を生成する Planner プラグイン |
| `zx200_straight_navigation/linear_path_controller` | 直線追従の Controller プラグインと BT(`straight_navigation.xml`) |
| `zx200_straight_navigation/goal_checker` | 直線追従用の到達判定プラグイン |

launch ファイルの呼び出し関係は次のとおりです。

```text
zx200_bringup/remote_navigation.launch.py            (GNSS)
├─ zx200_navigation/ekf_localization.launch.py       自己位置推定、safety_node
├─ zx200_navigation/zx200_navigation.launch.py       Nav2
└─ world_coodinate_converter, robot_state_publisher, rviz2

zx200_bringup/remote_navigation_for_aruco.launch.py  (ArUco)
├─ zx200_navigation/ekf_localization_for_aruco.launch.py
├─ zx200_navigation/zx200_navigation.launch.py
└─ (同上)
```

## 4. 全体のデータの流れ

トピック名の先頭の `/zx200` は省略しています。

```mermaid
flowchart LR
  GNSS["global_pose<br/>(GNSS)"] --> LOC["座標変換"]
  ARUCO["odometry/global/marker<br/>(ArUco)"] --> LOC
  ODOM["odom_pose<br/>(車体オドメトリ)"] --> EKF
  LOC --> EKF["ekf_global"]
  EKF -- "TF: map→odom" --> NAV["Nav2<br/>controller_server"]
  ODOM -- "odom_broadcaster<br/>TF: odom→base_link" --> NAV
  NAV -- nav2_cmd_vel --> SAFE["safety_node"]
  GNSS -. 受信監視 .-> SAFE
  ARUCO -. 受信監視 .-> SAFE
  SAFE -- cmd_vel_nav --> VS["velocity_smoother"]
  VS -- cmd_vel --> M["車体 / OperaSim"]
```

GNSS と ArUco は、起動した launch ファイルに応じてどちらか一方だけを使用します。

### 速度指令の経路

| 順 | ノード | 出力トピック | 処理 |
| --- | --- | --- | --- |
| 1 | `controller_server` | `nav2_cmd_vel` | 経路に追従する速度を 10 Hz で計算 |
| 2 | `safety_node`(`connection_ditector`) | `cmd_vel_nav` | 自己位置の受信が 0.5 秒を超えて途絶えたら速度 0 に置き換え。それ以外は最後の指令を 100 Hz で送る |
| 3 | `velocity_smoother` | `cmd_vel` | 速度を ±1.0 m/s・±1.0 rad/s に制限し、加減速をなめらかにする |

## 5. 自己位置推定

| 入力 | GNSS | ArUco |
| --- | --- | --- |
| 絶対位置の入力 | `global_pose`(`PoseStamped`) | `odometry/global/marker`(`Odometry`) |
| EKF に渡すまでの処理 | `poseStamped2Odometry` で `Odometry` に変換し、`world_coodinate_converter` で原点オフセットを引く | `odom_frame_setter` で `frame_id` を `map`、`child_frame_id` を `base_link` に設定 |
| EKF への入力(`odom1`) | `global_pose_odom_map` | `odometry/global/aruco_add_frame` |
| 車体オドメトリ(`odom0`) | `odom_pose` | `odom_pose` |

- EKF は `robot_localization` の `ekf_node` です。設定は `zx200_navigation/config/zx200_ekf.yaml` にあります。
- `odom0` は差分(移動量)として、`odom1` は絶対値として融合されます。
- TF は `map → odom`(EKF)、`odom → base_link`(`odom_broadcaster`)の順につながります。
- **GNSS の原点オフセット**は `remote_navigation.launch.py` の `offset_x / offset_y / offset_z`(現在 21395.178 / 14034.450 / 28.552)です。別の現場で使う場合は、その現場の `map` 原点の平面直角座標に変更してください。

## 6. Nav2 の構成

### 6.1 ノードの役割

すべて `zx200_navigation/launch/zx200_navigation.launch.py` から起動します。

| ノード | 役割 | 本パッケージでの設定 |
| --- | --- | --- |
| `bt_navigator` | ゴールを受け取り、BT に従って他のサーバを順に呼び出す | `navigate_to_pose`、`navigate_through_poses` |
| `planner_server` | ゴールまでの経路を計画する | `GridBased`、`StraightPlan` |
| `controller_server` | 経路に追従する速度を計算し、到達を判定する | `FollowPath`、`LinearPath` |
| `behavior_server` | 回復動作を実行する | `spin`、`backup`、`wait` など |
| `smoother_server` | 経路を平滑化する | 起動はするが、現在の BT からは使用していない |
| `waypoint_follower` | 複数の経由点を順に走行する | 各点で待機する設定 |
| `velocity_smoother` | 速度指令をなめらかにする | [速度指令の経路](#速度指令の経路) |
| `map_server` | 静的地図を配信する | `zx200_navigation/map/map.yaml`(250 m 四方、0.05 m/px) |
| `lifecycle_manager_*` | 上記ノードを順に起動・有効化する | 自動起動 |

自己位置は EKF から得るため、AMCL は起動しません(パラメータファイルに記述だけが残っています)。

### 6.2 ゴールを受けてから走行するまで

```mermaid
sequenceDiagram
  participant U as RViz / TMS
  participant B as bt_navigator
  participant P as planner_server
  participant C as controller_server
  U->>B: navigate_to_pose(ゴール、BT の指定)
  Note over B: BT の指定が空なら既定の BT を使用
  B->>P: 経路計画(planner_id)
  P-->>B: 経路
  B->>C: 経路追従(controller_id, goal_checker_id)
  loop 10 Hz
    C->>C: 速度を計算して出力し、到達を判定
  end
  C-->>B: 成功 / 失敗
  B-->>U: 結果
```

BT に書かれた `planner_id`、`controller_id`、`goal_checker_id` が、使用するプラグインを決めます。

| | 通常走行 | 直線追従 |
| --- | --- | --- |
| BT ファイル | `zx200_navigation/params/`<br/>`zx200_navigate_to_pose_w_replanning_and_recovery.xml` | `linear_path_controller/straight_navigation.xml` |
| `planner_id` | `GridBased`(Theta\*) | `StraightPlan`(`StraightLinePlanner`) |
| `controller_id` | `FollowPath`(DWB) | `LinearPath`(`LinearPathController`) |
| `goal_checker_id` | `general_goal_checker`(`SimpleGoalChecker`) | `linear_goal_checker`(`YGoalChecker`) |

複数の点を通る `navigate_through_poses` は、`straight_only` の値によらず通常走行用のプラグインを使います。

直線追従用の BT は、経路計画と経路追従を 1 回ずつ実行するだけの構成です。

```xml
<Sequence>
  <ComputePathToPose goal="{goal}" path="{path}" planner_id="StraightPlan"/>
  <FollowPath path="{path}" controller_id="LinearPath" goal_checker_id="linear_goal_checker"/>
</Sequence>
```

### 6.3 コストマップ

| | global_costmap | local_costmap |
| --- | --- | --- |
| 用途 | 経路計画(`GridBased`) | 経路追従(DWB)、回復動作 |
| 基準フレーム | `map` | `odom` |
| 範囲・解像度 | 静的地図の範囲 | 車体を中心に 20 m 四方、0.05 m |
| レイヤ | 静的地図、障害物(`front/scan`)、膨張 | 静的地図、膨張 |

`front/scan` を配信するノードは走行系の launch に含まれません。LiDAR などを別途用意しない限り、避けられるのは地図に描かれた障害物だけです。

### 6.4 パラメータファイル

`zx200_navigation/params/` にあります。

| ファイル | 使用される条件 |
| --- | --- |
| `navigation_parameters_test.yaml` | `straight_only:=false`(実機・シミュレータ共通) |
| `navigation_parameters_straight_only.yaml` | `straight_only:=true` |
| `navigation_parameters.yaml`、`navigation_parameters_sim.yaml` | 現在の launch では使用されない |

- 直線追従のパラメータは上の 2 つのファイルの両方にあります。**調整するときは両方を変更してください。**
- 次の値は launch 時に上書きされるため、yaml を変更しても反映されません。
  - `default_nav_to_pose_bt_xml`、`default_nav_through_poses_bt_xml`
  - `general_goal_checker` の `xy_goal_tolerance`、`yaw_goal_tolerance`(launch 引数 `navigation_xy_goal_tolerance`、`navigation_yaw_goal_tolerance` で指定。既定はどちらも 0.30)

## 7. 直線追従プラグイン

### 7.1 StraightLinePlanner(経路生成)

始点からゴールまでを直線で結び、`interpolation_resolution` の間隔で点を並べます。

- **始点:** 起動後の最初のゴールでは現在位置、2 回目以降は**前回指定されたゴール**です。停止位置の誤差が次の直線に持ち越されるのを防ぎます。
- 経路の先頭の点だけは、常に現在位置に置き換えます。

| パラメータ | 設定値 | 説明 |
| --- | --- | --- |
| `interpolation_resolution` | 0.05 | 経路点の間隔 [m] |
| `goal_update_threshold` | 0.01(既定値) | これより大きく動いたら新しいゴールとみなす [m] |

### 7.2 LinearPathController(速度計算)

経路の**最後の点(ゴール)だけ**を `base_link` 座標系に変換し、そこへ向かう速度を計算します。途中の経路点は使わないため、直線からの横ずれを直接打ち消す制御ではありません。

1. ゴールが前方なら前進、後方なら後進を選びます。旋回して向きを変えることはしません。ほぼ真横にあるときは、直前の進行方向を維持します。
2. 並進速度は、残り距離 `d` に応じて減速させます。

   ```text
   v = min( sqrt(2 × 0.1 × d), desired_linear_vel )
   ```

3. 角速度は、ゴール方向との角度差 `theta` と、ゴールの横方向位置 `y` から求め、`±max_angular_vel` に制限します。

   ```text
   前進: w = k1 × theta + k2 × y
   後進: w = k1 × theta − k2 × y
   ```

4. ゴールまでの距離が `goal_tolerance` 未満になると、速度 0 を出力します。

| パラメータ | 設定値 | 説明 |
| --- | --- | --- |
| `desired_linear_vel` | 0.50 | 最大並進速度 [m/s] |
| `max_angular_vel` | 0.5 | 最大角速度 [rad/s] |
| `k1` | -0.05 | 角度差に対するゲイン。`theta` は「車体の向き − ゴール方向」なので、負の値でゴールの方を向く |
| `k2` | 0.250 | 横方向位置に対するゲイン。大きいほど強く曲がる |
| `goal_tolerance` | 0.30 | 速度 0 を出力し始める距離 [m] |

yaml の `LinearPath` にあるこれ以外の項目(`critics`、`sim_time` など)は DWB 用の記述の名残で、使用されません。

### 7.3 YGoalChecker(到達判定)

始点とゴールを結ぶ直線を基準に、次の**両方**を満たすと到達とします。

- 進行方向の残り距離が `tolerance` 以下(ゴールを通り過ぎた場合も満たす)
- 直線からの横ずれが `lateral_tolerance` 以下

始点は**最後に到達したゴール**です。まだ一度も到達していなければ現在位置を使います。中断されたゴールは始点になりません。

| パラメータ | 設定値 | 説明 |
| --- | --- | --- |
| `tolerance` | 0.100 | 進行方向の許容値 [m] |
| `lateral_tolerance` | 0.500 | 横方向の許容値 [m]。省略時は `tolerance` と同じ |

走行中は、残り距離(`remaining`)と横ずれ(`cross_track`)が `controller_server` のログに 1 秒ごとに出力されます。調整時に参照してください。

## 8. TMS との連携

TMS からは、次の順にゴールが渡されます。

```text
タスク(BT)の primitive_excavator_follow_straight
  → tms_if_for_opera の excavator_follow_straight(/zx200/tms_rp_navigate_follow_straight)
  → Nav2 の /zx200/navigate_to_pose(直線追従用 BT を指定)
```

### 使用するブランチ

| リポジトリ | ブランチ |
| --- | --- |
| [ros2_tms_for_construction](https://github.com/irvs/ros2_tms_for_construction) | `feature/primitive` |
| [tms_if_for_opera](https://github.com/irvs/tms_if_for_opera) | `feature/primitive` |

### 直線追従用 BT のパス設定(必須)

`tms_if_for_opera` は BT のパスを絶対パスで指定しています。使用する launch ファイルの `straight_navigation_bt` を、**Nav2 を起動する PC 上のパス**に書き換えてください。BT を読み込むのは Nav2 の `bt_navigator` です。

- `tms_if_for_opera/launch/tms_if_for_opera.launch.py`
- `tms_if_for_opera/launch/tms_if_for_opera_excavator.launch.py`

```python
straight_navigation_bt = ( '<ワークスペース>/src/.../zx200_ros2/zx200_straight_navigation/linear_path_controller/straight_navigation.xml' )
```

タスクの例は、`ros2_tms_for_construction` の `tms_ts/tms_ts_manager/config/samples/Excavator/sample_zx200_straight_navigation.xml` にあります。

## 9. シミュレータ(OperaSim)での使用

本プログラムは実機に合わせて作られているため、OperaSim には自己位置を出力する機能を追加する必要があります。使用する launch に合わせて、[付録](#付録-operasim-用スクリプト)の C# スクリプトを作成し、zx200 にアタッチしてください。

| 起動する launch | スクリプト | 配信トピック |
| --- | --- | --- |
| `remote_navigation.launch.py` | `PosePublisher` | `/zx200/global_pose` |
| `remote_navigation_for_aruco.launch.py` | `ArucoPublisher` | `/zx200/odometry/global/marker` |

- `PosePublisher` を使う場合、受信側で[原点オフセット](#5-自己位置推定)が引かれます。Inspector の `OffsetX / OffsetY / OffsetZ` を、引いた後の値が `map` 座標になるように設定してください。
- `Noise`、`RotNoise` を有効にすると、位置と向きに正規分布のノイズを加えられます。

## 10. 既知の注意点

現在のコードと設定を読んで確認した内容です(実機・シミュレータでの再現確認はしていません)。

### 走行に影響するもの

- **ゴール手前で停止し、失敗になる可能性があります。** `LinearPath` はゴールの 0.30 m 手前で速度 0 を出力しますが、`linear_goal_checker` は残り 0.100 m 以下にならないと到達とみなしません。惰性で届かない場合は、約 10 秒後に進捗なしと判断されて失敗します。`goal_tolerance` を `tolerance` より小さくすると避けられます。
- **`safety_node` は自己位置の途絶だけを監視します。** 走行中に `controller_server` が異常終了した場合は、最後の速度指令を送り続けます。非常停止の手段を必ず別に確保してください。
- **回復動作の速度指令は `safety_node` を通りません。** 通常走行の旋回・後退は、`behavior_server` が `cmd_vel` に直接出力します。自己位置が途絶えても止まらず、`velocity_smoother` の出力とも競合する可能性があります。
- **中断後は、経路と到達判定の始点が異なる場合があります。** 経路の始点は「前回指定されたゴール」、到達判定の始点は「最後に到達したゴール」です。手動で移動させた後も以前のゴールが始点に使われます。始点を初期化するには Nav2 を再起動してください。
- **到達判定は `odom` 座標系で行われます。** 走行中に EKF の補正で `map → odom` が変化し、ゴールの座標が 1 cm を超えて動くと、ゴールが変わったとみなされて基準の直線が作り直されます。

### 設定に関するもの

- `robot_name` は変更できません。EKF の設定(`zx200_ekf.yaml`)、`world_coodinate_converter`、Nav2 の `odom_topic` に `zx200` が直接書かれています。
- `use_sim_time:=true` にしても、Nav2 の各ノードと EKF には反映されません(yaml の `False` が使われます)。
- `zx200_unity/launch/zx200_standby_ekf.launch.py` は `world_coodinate_converter` を起動しないため、EKF に GNSS の位置が入りません。シミュレータでも `remote_navigation*.launch.py` を使用してください。
- `ekf_localization.launch.py` のリマップに誤字(`odometry/filterd`)があり、GNSS 使用時の EKF の出力は `odometry/global_output` ではなく `odometry/filtered` になります。TF には影響しません。

## 付録: OperaSim 用スクリプト

<details>
<summary>PosePublisher.cs(GNSS 用)</summary>

```csharp
using RosMessageTypes.BuiltinInterfaces;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using Unity.Robotics.ROSTCPConnector;
using UnityEngine;
using System.Collections;

public class PosePublisher : MonoBehaviour
{
    ROSConnection ros;
    public string topicName = "/zx200/global_pose";
    ROSClockPublisher ROSClockPublisher;
    public GameObject ClockObject;
    public float OffsetX;
    public float OffsetY;
    public float OffsetZ;

    public float OffsetRotY;


    public float noiseStdDevPoint = 0.1f;   // ノイズの強さ
    public float noiseStdDevRot = 0.1f;   // ノイズの強さ
    public float updateInterval = 0.1f; // 更新間隔（秒）

    private Vector3 basePosition;
    private Vector4 currentNoise;

    public Quaternion MachineRotation;

    public bool Noise;
    public bool RotNoise;

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<PoseStampedMsg>(topicName);

        ClockObject = GameObject.Find("WorldClock");
        ROSClockPublisher = ClockObject.GetComponent<ROSClockPublisher>();
        //////
        basePosition = transform.position;

        // コルーチン開始
        StartCoroutine(NoiseRoutine());
    }

    void Update()
    {
        PoseStampedMsg poseMsg = new PoseStampedMsg();

        // Header
        poseMsg.header = new HeaderMsg();
        poseMsg.header.stamp = new TimeMsg(
        (int)System.DateTimeOffset.Now.ToUnixTimeSeconds(),
        (uint)(System.DateTime.Now.Millisecond * 1000000)
        );
        //
        poseMsg.header.stamp = new TimeMsg(
            (int)ROSClockPublisher.second,
            (uint)ROSClockPublisher.nanosecond
            );
        //
        poseMsg.header.frame_id = "";

        poseMsg.pose.position.x = transform.position.x + OffsetX;
        poseMsg.pose.position.y = transform.position.z + OffsetY;
        poseMsg.pose.position.z = transform.position.y + OffsetZ;

        if (Noise == true)
        {
            // Position
            poseMsg.pose.position.x = transform.position.x + OffsetX + currentNoise.x;
            poseMsg.pose.position.y = transform.position.z + OffsetY + currentNoise.y;
            poseMsg.pose.position.z = transform.position.y + OffsetZ + currentNoise.z;
        }

        // Rotation
        MachineRotation = Quaternion.Euler(transform.rotation.eulerAngles - new Vector3(0.0f, OffsetRotY, 0.0f));
        if (RotNoise == true)
        {
            MachineRotation = Quaternion.Euler(transform.rotation.eulerAngles - new Vector3(0.0f, OffsetRotY+ currentNoise.w, 0.0f));
        }
        poseMsg.pose.orientation.x = MachineRotation.z;
        poseMsg.pose.orientation.y = -MachineRotation.x;
        poseMsg.pose.orientation.z = MachineRotation.y;
        poseMsg.pose.orientation.w = -MachineRotation.w;

        ros.Publish(topicName, poseMsg);
    }

    IEnumerator NoiseRoutine()
    {
        while (true)
        {
            currentNoise = new Vector4(
                Gaussian(0f, noiseStdDevPoint),
                Gaussian(0f, noiseStdDevPoint),
                Gaussian(0f, noiseStdDevPoint),
                Gaussian(0f, noiseStdDevRot)
            );

            yield return new WaitForSeconds(updateInterval); // 例: 0.1秒（10Hz）
        }
    }

    float Gaussian(float mean, float stdDev)
    {
        float u1 = 1.0f - Random.value;
        float u2 = 1.0f - Random.value;

        float randStdNormal = Mathf.Sqrt(-2.0f * Mathf.Log(u1)) *
                              Mathf.Sin(2.0f * Mathf.PI * u2);

        return mean + stdDev * randStdNormal;
    }
}
```

</details>

<details>
<summary>ArucoPublisher.cs(ArUco 用)</summary>

```csharp
using UnityEngine;
using Unity.Robotics.ROSTCPConnector;
using RosMessageTypes.Nav;
using RosMessageTypes.Geometry;
using RosMessageTypes.Std;
using RosMessageTypes.BuiltinInterfaces;

public class ArucoPublisher : MonoBehaviour
{
    ROSConnection ros;
    ROSClockPublisher ROSClockPublisher;
    public GameObject ClockObject;
    public float OffsetX;
    public float OffsetY;
    public float OffsetZ;
    public float OffsetRotY;
    public Quaternion MachineRotation;

    public string topicName = "/zx200/odometry/global/marker";

    void Start()
    {
        ros = ROSConnection.GetOrCreateInstance();
        ros.RegisterPublisher<OdometryMsg>(topicName);

        ClockObject = GameObject.Find("WorldClock");
        ROSClockPublisher = ClockObject.GetComponent<ROSClockPublisher>();
    }

    void Update()
    {
        var msg = new OdometryMsg();

        // Header
        msg.header = new HeaderMsg
        {
            stamp = new TimeMsg
            {
                sec = (int)ROSClockPublisher.second,
                nanosec = (uint)ROSClockPublisher.nanosecond
            },
            frame_id = "map"
        };

        msg.child_frame_id = "base_link";

        // Pose
        MachineRotation = Quaternion.Euler(transform.rotation.eulerAngles - new Vector3(0.0f, OffsetRotY, 0.0f));
        
        msg.pose = new PoseWithCovarianceMsg();
        msg.pose.pose = new PoseMsg
        {
            position = new PointMsg
            {
                x = transform.position.x + OffsetX,
                y = transform.position.z + OffsetY,
                z = transform.position.y + OffsetZ
            },
            orientation = new QuaternionMsg
            {
                x = MachineRotation.z,
                y = -MachineRotation.x,
                z = MachineRotation.y,
                w = -MachineRotation.w
            }
        };

        // covariance (36要素)
        msg.pose.covariance = new double[36];

        // Twist
        msg.twist = new TwistWithCovarianceMsg();
        msg.twist.twist = new TwistMsg
        {
            linear = new Vector3Msg
            {
                x = 0.0,
                y = 0.0,
                z = 0.0
            },
            angular = new Vector3Msg
            {
                x = 0.0,
                y = 0.0,
                z = 0.0
            }
        };

        msg.twist.covariance = new double[36];

        ros.Publish(topicName, msg);
    }
}
```

</details>
