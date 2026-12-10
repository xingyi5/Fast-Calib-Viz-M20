# FAST-Calib 相机与雷达离线标定

从 ROS 1 bag 生成相机内参、雷达到相机光学坐标的外参，以及可离线查看的投影和误差报告。

<a id="bag-calibration"></a>

## 从 rosbag 录制到一键内参、外参标定

以下命令在 **Linux 宿主机的项目根目录**、同一个 Bash 终端中执行。需要 Python 3、Docker 和包含 `calibrate_intrinsics`、`calibrate_bags` 的本仓库。ROS 1 Noetic 和标定依赖由镜像提供。已有 bag 的机器也可以只做离线求解。

### 1. 准备容器和本次标定目录

首次在新机器上运行时，先创建挂载目录，再从当前代码构建镜像。这里使用主机网络连接传感器已有的 ROS master，容器仅提供录包和计算环境。

```bash
mkdir -p output calib_data
docker build -t fast-calib:bag -f docker/Dockerfile .
docker run -d --name fastcalib --network host \
  -v "$PWD/output:/output" -v "$PWD/calib_data:/data:ro" \
  fast-calib:bag
```

也可以在仓库根目录执行 `mkdir -p output calib_data && docker compose up -d --build` 来创建同样的容器。已有同名容器、挂载相同且能访问传感器时，运行 `docker start fastcalib` 即可。每次给一套相机和雷达做标定时，创建一个独立目录。下面的 `RUN` 同时用于录包和传递标定结果。

```bash
RUN="run_$(date +%Y%m%d_%H%M%S)"
WORK="output/$RUN"
mkdir -p "$WORK/intrinsics_bags" "$WORK/bags"
cp config/qr_params.yaml "$WORK/sensor.yaml"
echo "本次标定目录 $WORK"
```

### 2. 核对传感器话题和标定板

启动传感器驱动。从能访问驱动的 ROS 环境继承 `ROS_MASTER_URI`；master 在本机时默认使用 `127.0.0.1:11311`。跨机器录制时，先用 `export ROS_MASTER_URI=...` 设置机器人 master 的实际 URI，再用 `export ROS_IP=...` 设置机器人能访问的**录制机**局域网地址；若已设置 `ROS_HOSTNAME`，确保它也能从机器人解析。在当前终端定义以下函数，后面的录制命令会复用它。

```bash
ros_in_calib() {
  docker exec -i -e ROS_MASTER_URI="${ROS_MASTER_URI:-http://127.0.0.1:11311}" \
    -e ROS_IP -e ROS_HOSTNAME fastcalib bash -c \
    'cmd=("$@"); set --; source /opt/ros/noetic/setup.bash && exec "${cmd[@]}"' bash "$@"
}
ros_in_calib rostopic list -v
```

用文本编辑器打开本次的 `$WORK/sensor.yaml`，按本机驱动、标定板和安装方向填写下表。后续命令直接从这份配置读取话题。

| 配置项 | 填写内容 |
|---|---|
| `camera_topic`、`lidar_topic` | 相机原图 `sensor_msgs/Image`、雷达点云 `sensor_msgs/PointCloud2`（含 x/y/z）。 |
| `marker_size`、`delta_width_qr_center`、`delta_height_qr_center` | 单个 ArUco 边长、左右标记中心间距的一半、上下标记中心间距的一半，单位米。面向板面，左上、右上、右下、左下 ID 依次为 1、2、4、3。 |
| `delta_width_circles`、`delta_height_circles`、`circle_radius` | 水平、垂直两孔中心的完整间距，以及单孔半径，单位米。 |
| `lidar_to_cam_axes` | 用于四孔排序的粗略轴向映射，按行填写 3×3 矩阵。相机光学轴为右、下、前。若雷达为前、左、上且相机朝前，可用 `[0,-1,0, 0,0,-1, 1,0,0]`。 |

```bash
CFG="/output/$RUN/sensor.yaml"
read_topic() {
  docker exec fastcalib python3 -c \
    'import sys,yaml; print(yaml.safe_load(open(sys.argv[1]))[sys.argv[2]])' "$CFG" "$1"
}
CAM=$(read_topic camera_topic)
LIDAR=$(read_topic lidar_topic)
ros_in_calib rostopic type "$CAM"
ros_in_calib rostopic type "$LIDAR"
ros_in_calib rostopic echo -n 1 "$CAM/width"
ros_in_calib rostopic echo -n 1 "$LIDAR/width"
```

最后两条各收到一个宽度值，就确认容器能收到实际消息。两次标定都使用相同的相机分辨率、取景模式和焦距。

### 3. 录相机 bag，求内参

录 **120 秒**。移动板或相机，让标定板覆盖画面中心、四边和角落，改变距离并向左右、上下倾斜。采集约 15～20 个清晰姿态，每次停稳约 1 秒，尽量让四个标记完整入镜。一个 bag 可以容纳全部姿态。

```bash
ros_in_calib rosbag record --lz4 --duration=120 \
  -o "/output/$RUN/intrinsics_bags/camera" "$CAM"
```

录制完成后，在宿主机运行：

```bash
./calibrate_intrinsics "$WORK/intrinsics_bags" \
  --config "$WORK/sensor.yaml" --output "$WORK/intrinsics"
```

打开 `$WORK/intrinsics/report.html`，检查角点覆盖范围、训练和留出视图的重投影 RMS（像素）。`intrinsics.yaml` 是相机内参；同目录的 **`qr_params.yaml`** 同时包含新内参、话题、标定板尺寸和雷达轴向，供第 4 步直接使用。

### 4. 每个静止场景录一个 bag，求相机–雷达外参

让标定板的四孔和标记都在两个传感器的共同视野内。**每摆好一个场景，执行一次下面的命令**，20 秒内保持相机、雷达和板静止。录完再换距离或倾角，建议录 3～5 个场景。文件名自动带时间戳。

```bash
ros_in_calib rosbag record --lz4 --duration=20 -b 512 \
  -o "/output/$RUN/bags/scene" "$CAM" "$LIDAR"
```

录完全部场景后，执行一次：

```bash
./calibrate_bags "$WORK/bags" \
  --config "$WORK/intrinsics/qr_params.yaml" --output "$WORK/extrinsics"
```

程序自动搜索板面和四孔，筛选有效窗口，每个有效场景等权参与求解，无需手动裁剪。一个有效场景也会出结果，但只能检查该姿态。没有有效场景时，可在报告和逐场景日志中查看失败原因。打开 `$WORK/extrinsics/report.html` 查看哪些 bag 被采用、四个投影圆心是否对准图像中的孔，以及拟合 RMS（毫米）。最终外参位于 `$WORK/extrinsics/calibration.yaml`，方向为 **雷达 → 相机光学坐标**，满足 `p_camera = Rcl · p_lidar + Pcl`，平移单位为米。

**异机离线使用。** 在计算机上准备步骤 1 的容器和目录，把已完成的相机 `.bag` 放入 `$WORK/intrinsics_bags/`，把双传感器场景 `.bag` 放入 `$WORK/bags/`，并核对 `sensor.yaml`。随后直接运行步骤 3、4 的两个 `./calibrate_*` 命令。也可以用 `rosbag info` 核对文件里实际记录的话题、类型和消息数。报告和图片均在宿主机的 `$WORK` 下，复制整个结果目录即可在另一台机器上离线查看。

---

## Offline mode (original FAST-Calib usage)

The original ROS launch entry points remain available and use configured distance
filters. Their shared detection implementation includes this fork's changes.
Prerequisites: PCL ≥ 1.10,
OpenCV ≥ 4.0.

1. Prepare the static acquisition data in the `calib_data` folder (see
   [Single-scene Calibration Sample Data](https://connecthkuhk-my.sharepoint.com/:f:/g/personal/zhengcr_connect_hku_hk/Eq_k_4Mf_11Eggg4a5lbRzgBHwd0EivtCJd2ExtcNlu1FA?e=vjm4gH)
   from Mid360, Avia and Ouster, and
   [Multi-scene Calibration Sample Data](https://pan.baidu.com/s/1Mkw7EWfiFT68LEzdkQnxeg?pwd=nyuh)
   from Avia): a rosbag containing point cloud messages + the corresponding
   image.
2. Run the single-scene calibration:
   ```bash
   roslaunch fast_calib calib.launch
   ```
3. After completing step 2 for at least three different scenes, run the
   multi-scene joint calibration:
   ```bash
   roslaunch fast_calib multi_calib.launch
   ```

To run on your own sensor suite: customize the calibration target below (CAD
model [here](https://pan.baidu.com/s/14Q2zmEfY6Z2O5Cq4wgVljQ?pwd=2hhn), PDF
with absolute scale [here](./calib_target/calib_target.pdf)), collect three
scenes, provide the intrinsics in `qr_params.yaml`, set the distance filter,
and calibrate.

<p align="center">
  <img src="./pics/calibration_target.jpg" width="100%">
  <font color=#a0a0a0 size=2>Left: Actual calibration target | Right: Technical drawing with annotated dimensions.</font>
</p>
<p align="center">
  <img src="./pics/multi-scene.jpg" width="100%">
  <font color=#a0a0a0 size=2>Placement of the calibration target for multi-scene data collection: (a) facing forward, (b) oriented to the right, (c) oriented to the left.</font>
</p>
<p align="center">
  <img src="./pics/calib.jpg" width="100%">
  <font color=#a0a0a0 size=2>Left: Example of circle extraction from Mid360 point cloud | Right: Point cloud colored with calibrated extrinsic.</font>
</p>

For further details on the original algorithm workflow, see
[this document](https://github.com/xuankuzcr/FAST-Calib/blob/main/workflow.md).

## Acknowledgments

This project builds on **[FAST-Calib](https://github.com/hku-mars/FAST-Calib)**
— many thanks to its author Chunran Zheng (zhengcr@connect.hku.hk) and the
HKU MaRS Lab for open-sourcing it. Special thanks to
[Jiaming Xu](https://github.com/Xujiaming1) for his support,
[Haotian Li](https://github.com/luo-xue) for the equipment, and the
[velo2cam_calibration](https://github.com/beltransen/velo2cam_calibration)
algorithm for the target design.

If you use this work, please cite the original [FAST-Calib paper](https://www.arxiv.org/pdf/2507.17210).
