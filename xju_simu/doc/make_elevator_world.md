## make_elevator_world.py
按 `config/elevator_building.yaml` 生成带电梯的多层楼场景，以及每一层的地图。场景和地图用同一份数据，墙的位置完全一致。

### 运行
在仓库的根目录下运行，直接覆盖原来的文件：

```bash
ros2 run xju_simu make_elevator_world.py --config xju_simu/config/elevator_building.yaml \
  --world xju_simu/worlds/elevator.sdf --map-dir xju_slam/map
```

再编译一遍 `xju_simu` 和 `xju_slam` 就能用了。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--config` | 装好的 `config/elevator_building.yaml` | 楼的描述 |
| `--world` | `elevator.sdf` | 生成的场景文件 |
| `--map-dir` | 当前目录 | 地图放在哪里，每层一个 `.pgm` 和一个 `.yaml` |

### 改楼的布置
`elevator_building.yaml` 里都有注释：每层的高度、隔墙、柱子和家具、标签的位置，电梯的尺寸、速度，乘客站在哪里。改完以后还要改这几处：

| 改了什么 | 还要改 |
| --- | --- |
| 楼层高度 | `xju_elevator/config/elevator.yaml` 的 `height` |
| 电梯位置、`map_origin` | 同一个文件里的 `elevator_pose`，脚本运行完会打印出来 |
| 电梯尺寸 | 同一个文件里的 `cabin_length`、`door_width` 等 |
| 乘客的起点、楼层高度 | `elevator_passenger_node` 里的路线和 `floor_heights` |

地图里电梯门是开着的，轿厢停在这一层，相当于开着门建图。
