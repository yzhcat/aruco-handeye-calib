# Hand-eye Calibration Standalone

基于[fishros/handeye-calib](https://gitee.com/fishros/handeye-calib),
把核心功能脱离 ROS 的手眼标定工具集，包含三个脚本：

| 脚本 | 功能 |
|---|---|
| `handeye_calib_standalone.py` | 核心标定引擎（零外部依赖，除 numpy + opencv） |
| `aruco_to_handeye.py` | 将 aruco-tools 输出转为 handeye CSV 格式 |
| `merge_handeye_data.py` | 合并机械臂位姿与标记位姿为标定输入 CSV |

## 依赖

```bash
pip install numpy opencv-python
```

无需 ROS、无需 transforms3d、无需 tabulate。

## 完整工作流

```
┌─────────────────────┐
│ aruco-tools         │  检测 ArUco 标记
│ markers.csv         │  输出: quaternion 位姿
└────────┬────────────┘
         │ aruco_to_handeye.py
         ▼
┌─────────────────────┐
│ eye_poses.csv       │  eye,x,y,z,rx,ry,rz (欧拉角 度)
└────────┬────────────┘
         │              ┌─────────────────────┐
         │              │ hand_poses.csv      │  机械臂示教器/SDK 导出
         │              │ x,y,z,rx,ry,rz      │
         │              └────────┬────────────┘
         │         merge_handeye_data.py
         ▼                       ▼
┌─────────────────────────────────────────┐
│ calibration_data.csv                    │
│ hand,...  (机械臂末端在基座坐标系)      │
│ eye,...   (标记在相机坐标系)            │
└────────────────────┬────────────────────┘
                     │ handeye_calib_standalone.py
                     ▼
┌─────────────────────────────────────────┐
│ handeye_result_*.txt                    │
│ 4种算法结果 + 统计验证 + 每点残差       │
└─────────────────────────────────────────┘
```

## 脚本用法

### 1. aruco_to_handeye.py — 格式转换

将 standalone aruco 输出的四元数位姿转为手眼标定所需的欧拉角（度）CSV。

```bash
# 从 markers.csv 提取
python3 aruco_to_handeye.py -i markers.csv -m 23 -o eye_poses.csv

# 从 _pose.txt 文件目录提取
python3 aruco_to_handeye.py -d ./aruco_output -m 23 -o eye_poses.csv
```

| 参数 | 说明 |
|---|---|
| `-i` | standalone aruco 的 `markers.csv` 路径 |
| `-d` | standalone aruco 输出目录（含 `*_pose.txt`） |
| `-m` | 目标标记 ID |
| `-o` | 输出 CSV 路径 |

**输出格式** (`eye_poses.csv`):
```
eye,0.01,0.02,0.15,90.0,90.0,0.0
eye,-0.02,0.03,0.16,85.0,88.0,5.0
```

### 2. merge_handeye_data.py — 合并数据

将机械臂位姿和标记位姿配对，生成标定输入 CSV。

```bash
python3 merge_handeye_data.py -H hand_poses.csv -E eye_poses.csv -o calibration_data.csv
```

`hand_poses.csv` 支持两种格式：
```csv
# 格式A: 纯数字 (x,y,z,rx,ry,rz)，每行一组
0.5,0.0,0.3,180.0,0.0,90.0
0.4,0.2,0.3,170.0,10.0,85.0

# 格式B: 带 hand 前缀
hand,0.5,0.0,0.3,180.0,0.0,90.0
hand,0.4,0.2,0.3,170.0,10.0,85.0
```

**输出格式** (`calibration_data.csv`):
```
hand,0.5,0.0,0.3,180.0,0.0,90.0
eye,0.01,0.02,0.15,90.0,90.0,0.0
hand,0.4,0.2,0.3,170.0,10.0,85.0
eye,-0.02,0.03,0.16,85.0,88.0,5.0
```

### 3. handeye_calib_standalone.py — 标定计算

```bash
# 眼在手上 (eye-in-hand)
python3 handeye_calib_standalone.py calibration_data.csv --mode hand_on_eye

# 眼在手外 (eye-to-hand)
python3 handeye_calib_standalone.py calibration_data.csv --mode hand_to_eye

# 指定输出文件
python3 handeye_calib_standalone.py calibration_data.csv -o result.txt
```

## 手眼标定数据采集流程

### 眼在手上 (hand-on-eye)

相机固定在机械臂末端，标定板（ArUco 标记）固定在世界中。

1. 将标定板放在相机视野内固定位置
2. 移动机械臂到不同姿态（确保始终能看到标定板）
3. 每个姿态记录：
   - **hand**: 机械臂末端在基座坐标系下的位姿（从示教器/SDK 获取）
   - **eye**: 标记在相机坐标系下的位姿（从 standalone aruco 获取）

### 眼在手外 (hand-to-eye)

相机固定在世界中，标定板（ArUco 标记）固定在机械臂末端。

1. 将相机对准机械臂工作区域
2. 移动机械臂到不同姿态（确保标记始终在相机视野内）
3. 每个姿态记录：
   - **hand**: 机械臂末端在基座坐标系下的位姿
   - **eye**: 标记在相机坐标系下的位姿

> **注意**: 眼在手外模式下，标定脚本自动对 eye 位姿取逆（与 `base_hand_to_eye_calib.py` 一致）。

## 输出解读

标定结果包含：

1. **各算法计算结果** — Tsai-Lenz、Park、Horaud、Daniilidis 四种算法的 `(x,y,z,rx,ry,rz)` 结果
2. **统计验证** — 各算法的均值、方差、标准差（越小越好）
3. **逐点验证** — 用标定结果反算标定板在基座坐标系中的位置，各点位置一致性反映标定质量

### 判断标定质量

观察 `std` 行：标准差越小，数据越集中，标定结果越可靠。对比不同算法的 `distance` 标准差，选择最小值对应的算法。

## 许可

基于 handeye-calib 项目，保留原始作者署名。
