## voice_node
把机器人对人说的话念出来：放事先录好的音，不用联网。没有喇叭、没有录音都不影响乘梯，只是没有声音。

什么时候说哪一句，由 [elevator_coordinator_node](elevator_coordinator_node.md#对人说的话) 决定，这个节点只管出声。

### 运行前

```bash
sudo apt install alsa-utils pulseaudio-utils
```

先确认电脑本身能出声，听到两声就可以：

```bash
aplay -q $(ros2 pkg prefix --share xju_elevator)/voice/entering_F5.wav
aplay -q $(ros2 pkg prefix --share xju_elevator)/voice/exiting_F5.wav
```

### 运行
[elevator_launch.py](elevator_launch.md) 已经启动它，不想出声就加 `voice:=false`。单独试一试：

```bash
# 终端 1
ros2 run xju_elevator voice_node --ros-args \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator_voice.yaml
# 终端 2：让它说一句。type 11 是“要进电梯了”，13 是“要出电梯了”，编号见 xju_interfaces/msg/ElevatorPrompt.msg
ros2 topic pub --once /elevator/prompt xju_interfaces/msg/ElevatorPrompt "{type: 11, text: '我要进电梯了，去五楼，请注意。'}"
```

`text` 要和录音的文字一模一样，标点也算。加上 `--list` 就列出这栋楼里它会说的每一句，列完就退出：

```bash
ros2 run xju_elevator voice_node --list --ros-args \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator.yaml \
  --params-file $(ros2 pkg prefix --share xju_elevator)/config/elevator_voice.yaml
```

### 几句话挤在一起
同一时间只说一句：

- **要紧的先说**：求助最要紧；其次是自己马上要动的，比如进出电梯、伸机械臂；最后是礼貌的话。更要紧的来了，打断正在说的
- **一样要紧的**：等前一句说完，两句之间停半秒
- **过时的不说**：等了 3 s 还没有轮到，就不说了。比如“您先请”，过几秒再说已经不对了
- **只留最新的一句等着**，不会攒下一串

### 改说法
每一句都写在 [config/elevator_voice.yaml](../config/elevator_voice.yaml) 里，`{floor}` 会换成要去的楼层，写成 `""` 就不说这一句。改了以后要重新录音，见 [make_voice.py](make_voice.md)。

`F5`、`5F`、`L5`、`5` 都念“五楼”，`B1`、`-1` 念“负一楼”。想念别的，在 `elevator.yaml` 那一层里加上 `say`：

```yaml
    F1:
      say: "大堂"
```

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `voice_dir` | 功能包里的 `voice` | 录音放在哪里 |
| `play_commands` | `["paplay {file}", "aplay -q {file}"]` | 用什么程序放录音。前面的不行就换后面的，记住能用的那个 |
| `speak_commands` | 空 | 没有录音的句子用什么程序念，`{text}` 是要说的话。空的就不出声，启动时会列出是哪几句 |
| `max_wait` | 3.0 | 一句话最多等多久，超过就不说了 s |
| `prompts.*` | 见 `elevator_voice.yaml` | 每一句的说法。`elevator_coordinator_node` 也用它们 |

### 话题
- 订阅 `/elevator/prompt`（`xju_interfaces/ElevatorPrompt`）
- 发布 `/voice/speaking`（`std_msgs/String`）：正在说的话，说完了是空的。可以用它让屏幕上的字和声音对上

### 用在真车上
- **喇叭**：接上以后用 `aplay -l` 看有没有找到。有好几个声卡，就在 `elevator_voice.yaml` 的 `ros__parameters` 下面加一行，指定用哪个：`play_commands: ["aplay -q -D plughw:1,0 {file}"]`
- **音量**：`alsamixer` 或者系统设置里调。轿厢很小，太响会吓到人；大厅里吵，要听得见。到现场试了再定
- **开机自动启动时没有声音**：多半是启动的那个用户用不了声卡。把它加到 `audio` 组：`sudo usermod -aG audio 用户名`，重新登录
