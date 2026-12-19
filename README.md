<a name="readme-top"></a>

[JA](README.md) | [EN](README.en.md)

[![Contributors][contributors-shield]][contributors-url]
[![Forks][forks-shield]][forks-url]
[![Stargazers][stars-shield]][stars-url]
[![Issues][issues-shield]][issues-url]
[![License][license-shield]][license-url]

# SOBIT PRO

<!-- 目次 -->
<details>
  <summary>目次</summary>
  <ol>
    <li>
      <a href="#概要">概要</a>
    </li>
    <li>
      <a href="#セットアップ">セットアップ</a>
      <ul>
        <li><a href="#環境条件">環境条件</a></li>
        <li><a href="#インストール方法">インストール方法</a></li>
      </ul>
    </li>
    <li>
    　<a href="#実行操作方法">実行・操作方法</a>
      <ul>
        <li><a href="#頭部カメラの切り替え"> 頭部カメラの切り替え</a></li>
        <li><a href="#シミュレータの実行方法"> シミュレータの実行方法</a></li>
        <li><a href="#mujocoでの実行方法"> MuJoCoでの実行方法</a></li>
        <li><a href="#移動機構のみを使用する場合">移動機構のみを使用する場合</a></li>
        <li><a href="#カメラのみを使用する場合">カメラのみを使用する場合</a></li>
        <li><a href="#rviz上の可視化">Rviz上の可視化</a></li>
      </ul>
    </li>
    <li>
    　<a href="#ソフトウェア">ソフトウェア</a>
      <ul>
        <li><a href="#ジョイントコントローラ">ジョイントコントローラ</a></li>
        <li><a href="#ホイールコントローラ">ホイールコントローラ</a></li>
      </ul>
    </li>
    <li>
    　<a href="#ハードウェア">ハードウェア</a>
      <ul>
        <li><a href="#パーツのダウンロード方法">パーツのダウンロード方法</a></li>
        <li><a href="#電子回路図">電子回路図</a></li>
        <li><a href="#ロボットの組み立て">ロボットの組み立て</a></li>
        <li><a href="#ロボットの特徴">ロボットの特徴</a></li>
        <li><a href="#部品リストbom">部品リスト（BOM）</a></li>
      </ul>
    </li>
    <li><a href="#マイルストーン">マイルストーン</a></li>
    <!-- <li><a href="#contributing">Contributing</a></li> -->
    <!-- <li><a href="#license">License</a></li> -->
    <li><a href="#参考文献">参考文献</a></li>
  </ol>
</details>



<!-- レポジトリの概要 -->
## 概要

![SOBIT PRO](sobit_pro/docs/img/sobit_pro.png)

SOBITSが開発した4輪独立ステアリング駆動式のモバイルマニピュレータ（SOBIT PRO）を動かすためのライブラリである．

> [!WARNING]
> 初心者の場合，実機のロボットを扱う際に，先輩方に付き添ってもらいながらロボットを動かしましょう．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- セットアップ -->
## セットアップ

ここで，本レポジトリのセットアップ方法について説明する．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 環境条件

まず，以下の環境を整えてから，次のインストール段階に進んでください．

| System  | Version |
| ------------- | ------------- |
| Ubuntu | 24.04 (Noble Numbat) |
| ROS | Jazzy Jalisco |
| Python | 3.12 |


<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### インストール方法

1. ROSの`src`フォルダに移動する．
   ```sh
    cd ~/colcon_ws/src/
   ```
2. 本レポジトリをcloneする．
   ```sh
    git clone -b jazzy-devel https://github.com/TeamSOBITS/sobit_pro
   ```
3. レポジトリの中へ移動する．
   ```sh
    cd sobit_pro/
   ```
4. 依存パッケージをインストールする．
   ```sh
    bash install.sh
   ```
5. パッケージをコンパイルする．
   ```sh
    cd ~/colcon_ws/
    colcon build --symlink-install
    source ~/colcon_ws/install/setup.sh
   ```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- 実行・操作方法 -->
## 実行・操作方法

実機のロボットを起動する場合は[real_minimal.launch.py](sobit_pro_bringup/launch/real_minimal.launch.py)を実行する．`enable_viz:=rviz`（または`rerun`，`foxglove`）で[sobits_viz](https://github.com/TeamSOBITS/sobits_viz)のビューアも起動する（sobits_vizは`install.sh`ではcloneされないため，先にワークスペースの`src`にcloneしておく）．
```sh
ros2 launch sobit_pro_bringup real_minimal.launch.py head_cam_type:=xtion enable_viz:=rviz
```
<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### 頭部カメラの切り替え

頭部カメラは`head_cam_type`で選ぶ（Gazeboと実機．IsaacのUSDとMuJoCoのMJCFはXtionを持つ）．機種ごとに[camera_head_&lt;head_cam_type&gt;.urdf.xacro](sobit_pro_description/urdf/sensor/)があり，同じ`camera_head`マクロを定義する．`head_cam_type`はURDFのカメラ，Gazeboのセンサ（解像度，画角，距離範囲）と実機のドライバを切り替える．トピックは機種によらず`head_camera/color/`，`head_camera/depth/`（カラーに位置合わせ済み），`head_camera/depth/points`，`head_camera/aligned_depth_to_color/`である．フレームは各機種のURDFのカラー光学フレーム．

| `head_cam_type` | カメラ | カラー光学フレーム | Gazebo |
| --- | --- | --- | --- |
| `xtion`（デフォルト） | ASUS Xtion PRO LIVE | `head_camera_rgb_optical_frame` | 640x480，58°，0.8〜3.5 m |
| `femtobolt` | Orbbec Femto Bolt | `head_camera_color_optical_frame` | 1280x720，80°，0.5〜3.86 m |

実機のドライバのパラメータは`head_cam_config_file`で変更できる（空なら[config/head_camera_&lt;head_cam_type&gt;.yaml](sobit_pro_bringup/config/)）．ハンド（D405）とプレート上（D415）のRealSenseは`enable_hand_cam_*`，`enable_plate_cam_*`に従い，全シミュレータと実機で同じトピック（`hand_camera/`，`plate_camera/`）を配信する．
```sh
ros2 launch sobit_pro_bringup sim_minimal.launch.py head_cam_type:=femtobolt
```
<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### シミュレータの実行方法
[sim_minimal.launch.py](sobit_pro_bringup/launch/sim_minimal.launch.py)でGazebo Harmonic（`simulator:=gz`，デフォルト），Isaac Sim（`simulator:=isaac`）またはMuJoCo（`simulator:=mujoco`，[MuJoCoでの実行方法](#mujocoでの実行方法)を参照）を起動する．全SOBITSロボット共通の引数（`world_model`，`world_closed`，出現位置，`headless`，`enable_viz`など）は`sobits_sim_worlds.sim_launch`で定義され，SOBIT HOMEやSOBIT LIGHTと同じである（`--show-args`で一覧を確認できる）．`robot.launch.py`自体も同じ`simulator`引数（`none`，`gz`，`isaac`，`mujoco`．デフォルトは実機の`none`で，SOBIT HOMEやSOBIT LIGHTと同じ）を持つ．旧`enable_gz`引数は廃止され，渡すと起動を中止する．
```sh
ros2 launch sobit_pro_bringup sim_minimal.launch.py world_model:=rcw2026_arena enable_viz:=rviz
```

Isaac Simの場合は，先にホスト側でランナーを起動し（`~/colcon_ws/src/urdf2usd_ros/scripts/isaac_sim.sh`．ホスト側の準備は[sobits_sim_worldsのREADME](https://github.com/TeamSOBITS/sobits_sim_worlds/blob/jazzy-devel/README.ja.md#isaac-sim)を参照），`sim_minimal.launch.py simulator:=isaac`を実行する．ワールドの読み込み，`<asset_root>/usd/robots/sobit_pro/sobit_pro.usd`（または`robot_usd`）の出現，ROS側の起動まで自動で行われる．`spawn_only:=true`ではIsaac GUIで開いているワールドをそのまま使い，`wait_timeout`（デフォルト`120`）はランナーを待つ秒数である．センサの引数を`false`にすると，Isaac内でもそのセンサが無効になる．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### MuJoCoでの実行方法

MuJoCoはSOBITS版の[mujoco_ros2_control](https://github.com/TeamSOBITS/mujoco_ros2_control)（ブランチ`main`，sobits_sim_worldsの`install.sh`がcloneしてソースからビルド．`ros-jazzy-mujoco-ros2-control`のリリースには`mujoco_sim_server`がない）によりコンテナ内で動作するため，ホスト側の準備は不要である．
ワールドが先，ロボットは後：`mujoco_sim_server`（sobits_sim_worldsの`sim_world.launch.py`）がワールドを読み込み，物理を進め，`/clock`を配信し，`/mujoco_sim_server`で`simulation_interfaces`を提供する．`robot.launch.py simulator:=mujoco`がロボットのMJCFをそこへ出現させて自身の`controller_manager`を動かし，終了時にロボットを削除する．Simulateウィンドウはない．ロボットのカメラかビューア（`enable_viz`）で確認する．

```sh
# ワールドとロボットを一緒に起動
ros2 launch sobit_pro_bringup sim_minimal.launch.py simulator:=mujoco world_model:=rcw2026_arena

# ワールドを先に，ロボットを後から（同じワールドで停止・再起動できる）
ros2 launch sobits_sim_worlds sim_world.launch.py simulator:=mujoco world:=rcw2026_arena
ros2 launch sobit_pro_bringup robot.launch.py simulator:=mujoco mujoco_robot:=<asset_root>/mjcf/robots/sobit_pro/sobit_pro.xml
```

`sim_minimal`は`sim_world.launch.py`をワールド（`<asset_root>/mjcf/<world>[_closed]/`）で，`robot.launch.py`をロボットのMJCF（`<asset_root>/mjcf/robots/sobit_pro/sobit_pro.xml`）と出現位置で起動する．
ロボットのMJCFはurdf2usd_rosがIsaac用USD（デュアルサーボ統合済み）から出力し（`scripts/usd2mjcf.py --robot sobit_pro`，MuJoCo専用の設定は`config/sobit_pro.yaml`の`mjcf:`），`sobits_sim_worlds/scripts/import_robot_assets.py --robot sobit_pro`で`export/`にコピーする．

[sim_minimal.launch.py](sobit_pro_bringup/launch/sim_minimal.launch.py) `simulator:=mujoco`は出現位置，モジュール・センサの引数（Isaacと同様に`enable_hand_cam_*`・`enable_plate_cam_*`を含み，`head_cam_type`はない．MJCFはXtionを持つ），`enable_viz`，`world_model`，`world_closed`，`asset_root`（Isaacと同じ），`robot_mjcf`（空の場合は`<asset_root>/mjcf/robots/sobit_pro/sobit_pro.xml`），`mujoco_plugins_config`（空の場合は[mujoco_plugins.yaml](sobit_pro_bringup/config/mujoco_plugins.yaml)）を持つ．

URDFの`ros2_control`ブロックは`SimEntitySystem`（サーバ内の出現したロボットと関節状態・位置／速度指令をやり取りする）に切り替わり（`simulator:=mujoco`，Isaacと同じく`merge_dual_servos:=true`），各ジョイントは同名のMJCFアクチュエータを駆動する．コントローラはGazeboと同じ6つ（`controllers_merged.yaml`）．スワーブ台車は実機と同様に`sobit_pro_control`が`cmd_vel`をステアの軌道（位置アクチュエータ）とホイール速度（速度アクチュエータ）に変換する．`angular.z`はREP-103の符号のまま（Gazeboのような反転はない）．
出現前に，[mujoco_plugins.yaml](sobit_pro_bringup/config/mujoco_plugins.yaml)（トピックは`sobit_pro.robot.yaml`に従う）のカメラとLiDARのトピックとフレームをサーバに設定する．無効にしたストリームはトピックを持たず，カラーとデプスの両方を無効にしたカメラは描画されない（`policy: disabled`）．`enable_lidar:=false`ではLiDARをROSに配信しない．カメラはすべてワールドの`camera_rate`（`sim_world.launch.py`）で描画される．

**既知の違い**：

- MJCFのステアサーボのトルクはURDFのシミュレーション用100倍ではなくXM430-W350のストールトルク（4.1 N m）である．100倍のままではステアの急な指令で台車が転倒した．このトルク制限下ではステアサーボ（USDのゲイン2865 / 286.5）が90°の向き替えで関節限界付近まで行き過ぎ，約2 sで収束するため，進行方向の変更（例：xからy）ではホイールが回り始めるまでGazeboと同様に約2.4 sかかる．向きが揃った後は指令どおりの速度で走行する．
- `mujoco/ground_truth`（`nav_msgs/Odometry`，フレーム`world`，子フレームは`base_footprint`ではなく自由ボディ`plate_bottom_link`）：物理エンジンから直接得た位置と速度（子フレーム表現．ホイールオドメトリ`odom`とは別）．
- `<cam>/depth/image_raw`は実機のドライバと同じ`16UC1`（ミリメートル）で，フレームはカラーの光学フレームである（1つのMuJoCoカメラがカラーとデプスを描画するため）．MuJoCoは`32FC1`（メートル）を`depth/image_float`に描画し，`sobits_sim_worlds`の`sim_depth_to_mm`が実機のカメラと同様に距離範囲（記述子の`range_m`）外を0として変換して配信する（GazeboとIsaacも同様）．そのため`compressedDepth`は可逆である．`<cam>/depth/camera_info`はカラーのものを中継し，`depth/points`は3台とも`depth_image_proc`で生成する．
- MuJoCoとIsaac Simでは，`<cam>/aligned_depth_to_color/image_raw`と`<cam>/aligned_depth_to_color/camera_info`（頭部，ハンド，プレート）を生のデプスとカラーの`camera_info`の中継として配信する．どちらのシミュレータもカラーカメラからデプスを描画するため，生のデプスはすでにカラー画像の画素グリッド上にある．カラー画像の画素でデプスを参照する場合に使うこと．Gazeboも同様に配信する（デプスはカラーに位置合わせ済み）．
- 全カメラをワールドの`camera_rate`で描画する．実際のレートは描画で決まる．
- LiDARは実機のHokuyo UST-20LXの値を実機ドライバの設定範囲（±90°）で再現した`mujoco.plugin.lidar`センサで，Gazeboと同じ（721本，0.25°刻み，±1.5708 rad，0.06〜20 m，10 Hz．実機は40 Hz），トピック`scan`，`scan/points`なし．検出なしは`-1`となる．
- 指のmimicジョイントはMJCFの等式拘束で`hand_joint`に従う．状態のみ登録している．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 移動機構のみを使用する場合

SOBIT PROの移動機構単体で動かすことができる．他のモジュールを起動引数で無効にする．

```sh
# 実機（use_serial_urgは下の注記を参照）
ros2 launch sobit_pro_bringup real_minimal.launch.py enable_arm:=false enable_hand:=false enable_head:=false
# シミュレータ
ros2 launch sobit_pro_bringup sim_minimal.launch.py enable_arm:=false enable_hand:=false enable_head:=false
```

> [!NOTE]
> 実機では，URG（LiDAR）をLANで接続する場合は`use_serial_urg`を`False`（デフォルト，[ethernet_urg_node_params.yaml](sobit_pro_bringup/config/ethernet_urg_node_params.yaml)）に，USBで接続する場合は`True`（[serial_urg_node_params.yaml](sobit_pro_bringup/config/serial_urg_node_params.yaml)）に設定してください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### カメラのみを使用する場合

SOBIT PROに取り付けられたカメラ単体で動かすことができる．Xtionの場合は以下のとおりである．
```sh
ros2 launch sobit_pro_bringup xtion.launch.py
```

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>

### Rviz上の可視化

実機を動かす前段階として，Rviz上でSOBIT PROを可視化し，ロボットの構成を表示できる．

```sh
ros2 launch sobit_pro_description display.launch.py
```

正常に動作した場合は，次のようにRvizが表示される．
![SOBIT PRO Display with Rviz](sobit_pro/docs/img/sobit_pro_display.png)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


## ソフトウェア

<details>
<summary>SOBIT PROと関わるソフトの情報まとめ</summary>


### ジョイントコントローラ

SOBIT PROのパンチルト機構とマニピュレータを動かすための情報である．

#### 動作関数

1.  `move_to_pose()` : [pose_list](sobit_pro_library/config/pose_list.yaml)に決められたポーズに動かせる．
    ```cpp
    # MoveToPose.action
    # Goal
    string pose_name                                # Predefined pose name
    builtin_interfaces/Duration time_allowance      # Limmit time
    ---
    # Result
    bool success                                    # SUCCESS/FAILED
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # the time required
    ---
    # Feedback
    string[] current_joint_names                    # Current list of active joint names
    float32[] current_joint_rad                     # Current list of active joint angles
    # float32[] current_joint_vel                     # Current list of active joint angle vellocity
    builtin_interfaces/Duration move_time           # Time taken to date
    ```

> [!NOTE]
> 既存のポーズは[pose_list.yaml](sobit_pro_library/config/pose_list.yaml)に確認できます．ポーズの作成方法については[ポーズの設定方法](#ポーズの設定方法)をご参照ください．

2.  `move_joint` : 指定されたジョイント(複数でも可)を任意の角度に動かします．
    ```cpp
    # MoveJoint.action
    # Goal
    string[] target_joint_names                     # List of joint names to move
    float64[] target_joint_rad                      # List of joint angles to move
    builtin_interfaces/Duration time_allowance      # Limmit time
    ---
    # Result
    bool success                                    # SUCCESS/FAILED
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # the time required
    ---
    # Feedback
    string[] current_joint_names                    # Current list of active joint names
    float32[] current_joint_rad                     # Current list of active joint angles
    # float32[] current_joint_vel                     # Current list of active joint angle vellocity
    builtin_interfaces/Duration move_time           # Time taken to date
    ```

> [!NOTE]
> `ジョイント名`は[ジョイント名](#ジョイント名)をご確認ください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


#### ジョイント名

SOBIT PROのジョイント名は以下の通りです．
- arm_shoulder_1_tilt_joint
- arm_elbow_upper_1_tilt_joint
- arm_elbow_lower_tilt_joint
- arm_elbow_lower_pan_joint
- arm_wrist_tilt_joint
- hand_inner_l_joint
- hand_finger_l_joint
- hand_joint
- hand_finger_r_joint
- hand_outer_l_joint
- hand_outer_r_joint
- arm_elbow_upper_2_tilt_joint
- arm_shoulder_2_tilt_joint
- head_pan_joint
- head_tilt_joint
- wheel_b_l_steer_joint
- wheel_b_l_drive_joint
- wheel_b_r_steer_joint
- wheel_b_r_drive_joint
- wheel_f_l_steer_joint
- wheel_f_l_drive_joint
- wheel_f_r_steer_joint
- wheel_f_r_drive_joint


<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


#### ポーズの設定方法

[pose_list.yaml](sobit_pro_library/config/pose_list.yaml)というファイルでポーズの追加・編集ができる．以下のようなフォーマットである．

```yaml
/**:
  ros__parameters:
    poses:
     - pose_name

    pose_name:
      arm_shoulder_1_tilt_joint     : 1.57
      arm_elbow_upper_1_tilt_joint  : 1.57
      arm_elbow_lower_tilt_joint    : -1.57
      arm_elbow_lower_pan_joint     : 0.00
      arm_wrist_tilt_joint          : -1.57
      hand_joint                    : 0.00
      head_pan_joint                : 0.00
      head_tilt_joint               : 0.00
```  
定義したいポーズ名を`poses`に追加し，その後ポーズ名の下に各ジョイントの角度を設定する．

### ホイールコントローラ

SOBIT PROの移動機構を動かすための情報まとめである．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


#### 動作関数

1.  `move_wheel_linear` : 並進（前進・後退・左右並進のみ）に移動させる．(単位：m)
    ```cpp
    # MoveWheelLinear.action
    # Goal
    geometry_msgs/Point target_point                # Distance to be moved （ differential-wheel:x,  omni-direction:(x,y) ）
    builtin_interfaces/Duration time_allowance      # Limmit time
    ---
    # Result
    bool success                                    # SUCCESS/FAILED
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # the time required
    ---
    # Feedback
    geometry_msgs/Point current_point               # Distance traveled to date
    builtin_interfaces/Duration move_time           # Time taken to date
    ```  
2.  `move_wheel_rotate` : 回転運動を行う．(単位：rad)
    ```cpp
    # MoveWheelRotate.action
    # Goal
    float32 target_yaw                              # Angle to be rotated
    builtin_interfaces/Duration time_allowance      # Limmit time
    ---
    # Result
    bool success                                    # SUCCESS/FAILED
    string message                                  # Result message
    builtin_interfaces/Duration total_elapsed_time  # the time required
    ---
    # Feedback
    float32 current_yaw                             # Angle rotated to date
    builtin_interfaces/Duration move_time           # Time taken to date
    ```

</details>

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


## ハードウェア
SOBIT PROはオープンソースハードウェアとして[OnShape](https://cad.onshape.com/documents/4acbecde07fba120a62ec033/w/c6217b66947274dee4e8f911/e/c2e5c16292d7dfc11ee3cc01)にて公開している．

![SOBIT PRO in OnShape](sobit_pro/docs/img/sobit_pro_onshape.png)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<details>
<summary>ハードウェアの詳細についてはこちらを確認してください．</summary>

### パーツのダウンロード方法

1. Onshapeにアクセスしましょう．

> [!NOTE]
> ファイルをダウンロードするために，`OnShape`のアカウントを作成する必要はありません．ただし，本ドキュメント全体をコピーする場合，アカウントの作成を推薦します．

2. `Instances`の中にパーツを右クリックで選択します．
3. 一覧が表示され，`Export`ボタンを押してください．
4. 表示されたウィンドウの中に，`Format`という項目があります．`STEP`を選択してください．
5. 最後に，青色の`Export`ボタンを押してダウンロードが開始されます．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 電子回路図

TBD

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### ロボットの組み立て

TBD

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### ロボットの特徴

| 項目 | 詳細 |
| --- | --- |
| 最大直進速度 | 0.7[m/s] |
| 最大回転速度 | 0.229[rad/s] |
| 最大ペイロード | 0.35[kg] |
| サイズ (長さx幅x高さ) | 450x450x1250[mm] |
| 重量 | 16[kg] |
| リモートコントローラ | PS3/PS4 |
| LiDAR | UST-20LX |
| RGB-D | ASUS Xtion PRO LIVE / Orbbec Femto Bolt (頭部)，RealSense D405 (アーム)，RealSense D415 (プレート上) |
| IMU | LSM6DSMUS |
| スピーカー | モノラルスピーカー |
| マイク | コンデンサーマイク |
| アクチュエータ (アーム) | 2 x XM540-W150, 6 x XM430-W320 |
| アクチュエータ (移動機構) | 4 x XM430-W320, 4 x XM430-W210 |
| 電源 | 2 x Makita 6.0Ah 18V |
| PC接続 | USB |

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


### 部品リスト（BOM）

| 部品 | 型番 | 個数 | 購入先 |
| --- | --- | --- | --- |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |
| --- | --- | 1 | [link]() |


</details>

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- マイルストーン -->
## マイルストーン

- [ ] 電子回路図の追加
- [ ] ロボットの組み立て方の追加
- [ ] 部品リストのlink先の追加

現時点のバッグや新規機能の依頼を確認するために[Issueページ][issues-url] をご覧ください．

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>


<!-- CONTRIBUTING -->
<!-- ## Contributing

Contributions are what make the open source community such an amazing place to learn, inspire, and create. Any contributions you make are **greatly appreciated**.

If you have a suggestion that would make this better, please fork the repo and create a pull request. You can also simply open an issue with the tag "enhancement".
Don't forget to give the project a star! Thanks again!

1. Fork the Project
2. Create your Feature Branch (`git checkout -b feature/AmazingFeature`)
3. Commit your Changes (`git commit -m 'Add some AmazingFeature'`)
4. Push to the Branch (`git push origin feature/AmazingFeature`)
5. Open a Pull Request

<p align="right">(<a href="#readme-top">上に戻る</a>)</p> -->


<!-- LICENSE -->
<!-- ## License

Distributed under the MIT License. See `LICENSE.txt` for more NOTErmation.

<p align="right">(<a href="#readme-top">上に戻る</a>)</p> -->


<!-- 参考文献 -->
## 参考文献

* [Dynamixel SDK](https://emanual.robotis.com/docs/en/software/dynamixel/dynamixel_sdk/overview/)
* [ROS Jazzy](https://docs.ros.org/en/jazzy/index.html#)
* [ROS Control](http://wiki.ros.org/ros_control)

<p align="right">(<a href="#readme-top">上に戻る</a>)</p>



<!-- MARKDOWN LINKS & IMAGES -->
<!-- https://www.markdownguide.org/basic-syntax/#reference-style-links -->
[contributors-shield]: https://img.shields.io/github/contributors/TeamSOBITS/sobit_pro.svg?style=for-the-badge
[contributors-url]: https://github.com/TeamSOBITS/sobit_pro/graphs/contributors
[forks-shield]: https://img.shields.io/github/forks/TeamSOBITS/sobit_pro.svg?style=for-the-badge
[forks-url]: https://github.com/TeamSOBITS/sobit_pro/network/members
[stars-shield]: https://img.shields.io/github/stars/TeamSOBITS/sobit_pro.svg?style=for-the-badge
[stars-url]: https://github.com/TeamSOBITS/sobit_pro/stargazers
[issues-shield]: https://img.shields.io/github/issues/TeamSOBITS/sobit_pro.svg?style=for-the-badge
[issues-url]: https://github.com/TeamSOBITS/sobit_pro/issues
[license-shield]: https://img.shields.io/github/license/TeamSOBITS/sobit_pro.svg?style=for-the-badge
[license-url]: LICENSE
