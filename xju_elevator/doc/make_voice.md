## make_voice.py
录音：把机器人会说的每一句话合成成 wav，给 [voice_node](voice_node.md) 放。

仓库里已经有 `F1` 到 `F5` 的录音，直接就能用。只有下面几种情况才要运行它：

- 改了 [config/elevator_voice.yaml](../config/elevator_voice.yaml) 里的说法
- 换成了自己的楼，楼层不是 `F1` 到 `F5`
- 想换一个声音

### 运行前
用 [sherpa-onnx](https://github.com/k2-fsa/sherpa-onnx) 合成，不用联网，也不用显卡。模型是 [Kokoro v1.1](https://huggingface.co/hexgrad/Kokoro-82M-v1.1-zh) 中文版，Apache-2.0 许可，压缩包 365 MB：

```bash
pip install sherpa-onnx --break-system-packages
wget https://github.com/k2-fsa/sherpa-onnx/releases/download/tts-models/kokoro-multi-lang-v1_1.tar.bz2
tar xf kokoro-multi-lang-v1_1.tar.bz2
```

### 运行

```bash
# 放到源码里，再编译一次就会装好
ros2 run xju_elevator make_voice.py --model kokoro-multi-lang-v1_1 --output ~/ros2_ws/src/elevator-robot-ros2/xju_elevator/voice
colcon build --packages-select xju_elevator
```

用自己的配置，换成女声：

```bash
ros2 run xju_elevator make_voice.py --model kokoro-multi-lang-v1_1 --output ~/my_voice --speaker 3 \
  --params-file ~/my_building.yaml ~/my_voice.yaml
# 播报时用这些录音
ros2 launch xju_elevator elevator_launch.py params_file:=$HOME/my_building.yaml voice_file:=$HOME/my_voice.yaml voice_dir:=$HOME/my_voice
```

五层楼一共 66 句，普通电脑两三分钟。

### 参数

| 参数 | 默认值 | 说明 |
| --- | --- | --- |
| `--model` | 必须写 | 模型的目录，里面有 `model.onnx` 和 `voices.bin` |
| `--output` | 必须写 | 录音放在哪里。里面以前录的、现在不说了的会删掉 |
| `--params-file` | 功能包里的 `elevator.yaml`、`elevator_voice.yaml` | 楼层和说法的配置，可以写多个 |
| `--speaker` | 75 | 用谁的声音：3 到 57 是女声，58 到 102 是男声 |
| `--speed` | 1.0 | 大于 1 说得快一些。调慢反而听不清 |
| `--lead` | 0.3 | 每一句开头留多少秒空白。喇叭安静了几秒再响时，开头会吞掉一点；总是听不见第一个字，就调大一些 |

### 生成的文件
- 每一句一个 wav，16 kHz、单声道，调成一样响。名字和配置里的一样，带楼层的加上楼层名，比如 `entering_F5.wav`
- `index.txt`：一行一段录音，文件名和文字用制表符隔开。`voice_node` 按文字找录音

想用真人的声音，照 `index.txt` 里的文字录好，换掉同名的 wav 就行。

### 听得清吗
换了说法以后最好自己听一遍。中文里读音相近的容易听错，比如“我挡着您了”会听成“我等着您了”，改成“我挡住您了”就好了。仓库里的录音用两种语音识别转回文字核对过，结果见 [验证情况](../../doc/verification.md#语音播报)。
