#!/usr/bin/env python3
"""
    录音: 把机器人会说的每一句话合成成 wav, 给 voice_node 放
    ---改了 elevator_voice.yaml 里的说法, 或者换了楼层以后运行一次
    ---用 sherpa-onnx 合成, 不用联网。模型是 kokoro-multi-lang-v1_1, 下载办法见 doc/make_voice.md
"""
import argparse
import os
import subprocess
import wave
import numpy as np
from ament_index_python.packages import get_package_share_directory

RATE = 16000    # 录音的采样率, 说话够用了, 文件小


def get_sentences(params_files):
    """每一句的名字和文字, 由 voice_node 按配置列出来"""
    command = ["ros2", "run", "xju_elevator", "voice_node", "--list", "--ros-args"]
    for file in params_files:
        command += ["--params-file", file]
    output = subprocess.run(command, check=True, capture_output=True, text=True).stdout
    return [line.split("\t") for line in output.splitlines() if "\t" in line]


def load_model(folder):
    import sherpa_onnx
    files = {name: os.path.join(folder, file) for name, file in (("model", "model.onnx"), ("voices", "voices.bin"), ("tokens", "tokens.txt"),
                                                                 ("lexicon", "lexicon-zh.txt"), ("data_dir", "espeak-ng-data"), ("dict_dir", "dict"))}
    kokoro = sherpa_onnx.OfflineTtsKokoroModelConfig(**files)
    model = sherpa_onnx.OfflineTtsModelConfig(kokoro=kokoro, num_threads=os.cpu_count() or 1)
    return sherpa_onnx.OfflineTts(sherpa_onnx.OfflineTtsConfig(model=model))


def resample(sound, rate):
    """先滤掉新采样率装不下的高音, 再插值"""
    cutoff = 0.45 * min(rate, RATE) / rate
    t = np.arange(-64, 65)
    kernel = 2.0 * cutoff * np.sinc(2.0 * cutoff * t) * np.hamming(len(t))
    sound = np.convolve(sound, kernel, mode="same")
    return np.interp(np.arange(0.0, len(sound), rate / RATE), np.arange(len(sound)), sound)


def polish(sound, lead):
    """去掉头尾多余的空白, 每一句调成一样响。开头留 lead 秒空白, 喇叭刚响的时候会吞掉一点"""
    frame = RATE // 100
    level = np.sqrt(np.mean(sound[:len(sound) // frame * frame].reshape(-1, frame) ** 2, axis=1))
    voiced = np.nonzero(level > 0.03 * level.max())[0]
    sound = sound[max(voiced[0] - 2, 0) * frame:(voiced[-1] + 10) * frame]
    sound = sound * 0.12 / np.sqrt(np.mean(sound ** 2))
    sound = sound * min(1.0, 0.9 / np.abs(sound).max())
    return np.concatenate([np.zeros(int(lead * RATE)), sound])


def save(path, sound):
    with wave.open(path, "wb") as file:
        file.setnchannels(1)
        file.setsampwidth(2)
        file.setframerate(RATE)
        file.writeframes((sound * 32767.0).astype("<i2").tobytes())


def main():
    config = os.path.join(get_package_share_directory("xju_elevator"), "config")
    parser = argparse.ArgumentParser(description="合成机器人会说的每一句话")
    parser.add_argument("--model", required=True, help="模型的目录, 里面有 model.onnx 和 voices.bin")
    parser.add_argument("--speaker", type=int, default=75, help="用谁的声音: 3 到 57 是女声, 58 到 102 是男声")
    parser.add_argument("--output", required=True, help="录音放在哪里, 一般是源码里的 xju_elevator/voice")
    parser.add_argument("--params-file", nargs="+", default=[os.path.join(config, "elevator.yaml"), os.path.join(config, "elevator_voice.yaml")],
                        help="楼层和说法的配置")
    parser.add_argument("--speed", type=float, default=1.0, help="大于 1 说得快一些")
    parser.add_argument("--lead", type=float, default=0.3, help="每一句开头留多少秒空白")
    args = parser.parse_args()

    model = load_model(args.model)
    os.makedirs(args.output, exist_ok=True)
    index = os.path.join(args.output, "index.txt")
    old = []
    if os.path.exists(index):
        with open(index, encoding="utf-8") as file:
            old = [line.split("\t")[0] for line in file if "\t" in line]
    lines = []
    for name, text in get_sentences(args.params_file):
        audio = model.generate(text, sid=args.speaker, speed=args.speed)
        sound = polish(resample(np.array(audio.samples), audio.sample_rate), args.lead)
        save(os.path.join(args.output, name + ".wav"), sound)
        lines.append((name + ".wav", text))
        print(f"{name}.wav  {len(sound) / RATE:.1f} s  {text}", flush=True)
    # 以前录的、现在不说了的, 删掉
    for file in set(old) - {name for name, _ in lines}:
        if os.path.exists(os.path.join(args.output, file)):
            os.remove(os.path.join(args.output, file))
    with open(index, "w", encoding="utf-8") as file:
        file.writelines(f"{name}\t{text}\n" for name, text in lines)
    print(f"一共 {len(lines)} 句, 放在 {args.output}")


if __name__ == "__main__":
    main()
