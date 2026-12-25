## module_navsat_launch.py
用 robot_localization 把 GPS 和 IMU 融合成里程计，给 LIO-SAM 当 GPS 因子。室内用不到。

### 运行前
有 `/gps/fix`（`sensor_msgs/NavSatFix`）和 `/imu`。本仓库的仿真车没有 GPS，要在真车或者数据包上用。

### 运行

```bash
ros2 launch xju_slam module_navsat_launch.py
```

一般随 LIO-SAM 一起启动：

```bash
ros2 launch xju_slam lio_sam_mapping_launch.py navsat:=true
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `use_sim_time` | `true` | 真车上改成 `false` |

其余参数在 `config/navsat.yaml`。

### 启动的节点

| 节点 | 作用 |
| --- | --- |
| `navsat` | `navsat_transform_node`，把经纬度转成平面坐标，发布 `/odometry/gps` |
| `ekf_gps` | `ekf_node`，融合 IMU 和 `/odometry/gps`，发布 `/odometry/navsat` |

### 注意
LIO-SAM 里 `gpsTopic` 要和这里的输出一致。`config/lio_sam.yaml` 沿用原来的 `odometry/gpsz`，相当于不接 GPS；要启用时改成 `odometry/gps`，并把 `useImuHeadingInitialization` 改成 `true`。

### 对应原工程
`slam/launch/module_navsat.launch`
