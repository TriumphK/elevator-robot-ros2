## xju_robot
元功能包，本身没有代码，依赖本仓库的其他全部功能包，方便一次编译、安装：

```bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-up-to xju_robot
source install/setup.bash
```

各功能包的说明见[仓库首页](../README.md)。
