# ArUco 手眼标定工具包

手眼标定工具集。包含 ArUco 标记检测器和 OpenCV 手眼标定引擎，
支持**眼在手上 (eye-in-hand)** 和**眼在手外 (eye-to-hand)** 两种模式。

## 目录结构

```
aruco-handeye-calib/
├── README.md                   # 本文件 — 完整使用指南
├── aruco-tools/                # ArUco 标记检测工具 (C++，仅依赖 OpenCV + Eigen3)
│   ├── aruco/                  #   aruco v3 核心库（已内置）
│   ├── aruco_standalone.cpp    #   主程序
│   ├── CMakeLists.txt          #   构建文件
│   ├── config.yaml             #   配置文件（相机内参、标记参数等）
│   ├── input/                  #   放置待检测图片
│   └── output/                 #   检测结果（默认仅输出 markers.csv）
└── handeye-calib-tools/        # 手眼标定工具 (Python，仅依赖 numpy + opencv-python)
    ├── aruco_to_handeye.py     #   格式转换：markers.csv → eye_poses.csv
    ├── merge_handeye_data.py   #   数据合并：hand + eye → calibration_data.csv
    └── handeye_calib_standalone.py  # 标定计算：四种算法 + 统计验证
```

## 依赖

| 工具 | 依赖 |
|---|---|
| `aruco-tools` | CMake >= 3.8, OpenCV >= 4.2.0, Eigen3, C++17 |
| `handeye-calib-tools` | Python 3, numpy, opencv-python |

## 快速开始

```bash
# 1. 编译 ArUco 检测器
cd aruco-tools
cmake -S . -B build && cmake --build build

# 2. 安装 Python 依赖
pip install numpy opencv-python
```

## 获取 / 生成 ArUco 标记

### 方式一：在线生成（推荐）

访问 [https://chev.me/arucogen/](https://chev.me/arucogen/)，选择字典（如 `Original ArUco`）、输入 ID，下载 SVG/PNG 后打印。

### 方式二：程序生成

```bash
cd aruco-tools

# 生成单个标记
./build/aruco_standalone --generate 23 --gen-size 500 --gen-output marker_23.png

# 指定字典（默认 ARUCO）
./build/aruco_standalone --generate 5 --gen-dict ARUCO_MIP_36h12 --gen-size 400
```

| 参数 | 说明 | 默认值 |
|---|---|---|
| `--generate <id>` | 标记 ID（从 0 开始） | — |
| `--gen-size <px>` | 输出图片边长（像素） | 500 |
| `--gen-dict <dict>` | 字典名称 | ARUCO |
| `--gen-output <path>` | 输出 PNG 路径 | marker_<id>.png |

支持的字典：`ARUCO`、`ARUCO_MIP_36h12`、`ARUCO_MIP_25h7`、`ARUCO_MIP_16h3`、`ARTAG`、`TAG16h5`、`TAG25h7`、`TAG25h9`、`TAG36h11`、`TAG36h10`。

---

## 完整工作流

```
┌──────────────────────────────────────────────────────────────┐
│  aruco-tools                                                 │
│  ./build/aruco_standalone config.yaml                        │
│                                                              │
│  输入: input/*.png (标定板照片)                              │
│  输出: output/markers.csv (四元数位姿)                       │
└────────────────────────────┬─────────────────────────────────┘
                             │
                             │ handeye-calib-tools/aruco_to_handeye.py
                             │ -i output/markers.csv -m 23
                             ▼
┌──────────────────────────────────────────────────────────────┐
│  eye_poses.csv                                               │
│  eye,x,y,z,rx,ry,rz  (欧拉角, 度)                            │
└────────────────────────────┬─────────────────────────────────┘
                             │
   ┌─────────────────────────┼─────────────────────────┐
   │                         │                         │
   ▼                         ▼                         │
┌──────────────────┐  ┌──────────────────┐             │
│机械臂 SDK/示教器 │  │ 手动记录         │             │
│导出位姿 CSV      │  │ hand_poses.csv   │             │
└────────┬─────────┘  └────────┬─────────┘             │
         │                     │                       │
         └─────────┬───────────┘                       │
                   │                                   │
                   │ handeye-calib-tools/merge_handeye_data.py
                   │ -H hand_poses.csv -E eye_poses.csv
                   ▼
┌──────────────────────────────────────────────────────────────┐
│  calibration_data.csv                                        │
│  hand,x,y,z,rx,ry,rz  (机械臂末端在基座坐标系)               │
│  eye,x,y,z,rx,ry,rz   (标记在相机坐标系)                     │
└────────────────────────────┬─────────────────────────────────┘
                             │
                             │ handeye-calib-tools/handeye_calib_standalone.py
                             │ calibration_data.csv --mode hand_on_eye
                             ▼
┌──────────────────────────────────────────────────────────────┐
│  handeye_result_*.txt                                        │
│  Tsai-Lenz / Park / Horaud / Daniilidis 四种算法结果         │
│  + 统计验证（均值/方差/标准差）+ 逐点残差                    │
└──────────────────────────────────────────────────────────────┘
```

---

## 分步操作

### 第一步：准备相机内参

编辑 `aruco-tools/config.yaml`，填入相机标定结果：

```yaml
camera_matrix: !!opencv-matrix
  rows: 3
  cols: 3
  dt: d
  data: [ 525.0, 0.0, 320.0, 0.0, 525.0, 240.0, 0.0, 0.0, 1.0 ]
distortion_coeffs: !!opencv-matrix
  rows: 4
  cols: 1
  dt: d
  data: [ 0.0, 0.0, 0.0, 0.0 ]
image_width: 640
image_height: 480
use_rectified: 1          # 已校正图像设为 1
marker_id: 23             # 你的 ArUco 标记 ID
marker_size: 0.05         # 标记边长（米）
```

### 第二步：采集标定图像和机械臂位姿

1. 将 ArUco 标定板放在相机视野内的固定位置
2. 移动机械臂到不同姿态（至少 5-10 组，越多越好）
3. 每个姿态拍摄一张图片，同时记录机械臂末端位姿

> **图片命名规范**（重要！）：
> 图片按文件名字典序排序，顺序决定与机械臂位姿的配对关系。
> ```
> 推荐: 001.png, 002.png, ... 010.png  （零填充数字）
> 避免: 1.png, 2.png, 10.png           （10 排在 2 前面）
> ```

将所有图片放入 `aruco-tools/input/`。

### 第三步：运行 ArUco 检测

```bash
cd aruco-tools
./build/aruco_standalone config.yaml
```

> 如需调试检测效果，可在 `config.yaml` 中临时开启：
> ```yaml
> save_result_image: 1    # 查看标注图
> save_debug_image: 1     # 查看阈值图
> ```

检测完成后，`output/markers.csv` 包含所有标记位姿。

### 第四步：准备机械臂位姿数据

创建 `hand_poses.csv`，每行一组机械臂末端位姿（欧拉角，度）：

```csv
0.5, 0.0, 0.3, 180.0, 0.0, 90.0
0.4, 0.2, 0.3, 170.0, 10.0, 85.0
0.6, -0.1, 0.35, -175.0, -5.0, 95.0
```

> 位姿数据来源：机械臂示教器、SDK 导出、或手动记录。
> **行顺序必须与图片顺序严格对应**（第一行对应第一张图片）。

### 第五步：格式转换与合并

```bash
cd handeye-calib-tools

# 5.1 将 ArUco 输出转为 eye 位姿 CSV（四元数 → 欧拉角）
python3 aruco_to_handeye.py -i ../aruco-tools/output/markers.csv -m 23 -o eye_poses.csv

# 5.2 合并机械臂位姿和标记位姿
python3 merge_handeye_data.py -H hand_poses.csv -E eye_poses.csv -o calibration_data.csv
```

### 第六步：运行标定

```bash
# 眼在手上 (eye-in-hand)
python3 handeye_calib_standalone.py calibration_data.csv --mode hand_on_eye

# 眼在手外 (eye-to-hand)
python3 handeye_calib_standalone.py calibration_data.csv --mode hand_to_eye
```

---

## 输出解读

### 标定结果示例

```
 algorithm         x        y        z       rx       ry       rz  distance
 Tsai-Lenz    1.95609  0.59259  0.03690  -5.4336   16.360   88.898    2.0442
      Park    1.51555  0.46060  0.02202  -3.9750   12.227   89.389    1.5841
    Horaud    1.51539  0.46055  0.02202  -3.9762   12.226   89.389    1.5840
Daniilidis   0.699832  0.21217 -0.00299  -2.4295   7.2852   89.633   0.73129

 name         x         y         z       rx       ry       rz  distance
 mean   1.42172   0.43148   0.01949  -3.9536   12.025   89.327    1.4859
  var  0.206064  0.01894  0.000205   1.1286   10.335  0.07127   0.2251
  std  0.453943  0.13761  0.014329  1.06236  3.21478  0.26697   0.4745
```

- **各行**：四种算法计算的相机到末端的变换矩阵 `(x,y,z,rx,ry,rz)`，单位米+度
- **mean**：四种算法的均值
- **std**：标准差，**越小标定质量越高**
- **distance**：平移向量的模长

接着输出逐点验证——用标定结果反算标定板在基座坐标系中的位置，各采样点位置应该集中。观察 std 判断标定质量。

### 选择建议

`Daniilidis` 算法通常对噪声鲁棒性最好，`Tsai-Lenz` 是经典方法。若各算法结果差异较大，说明数据质量不足，需要增加采样点或提高数据精度。

---

## 眼在手上 vs 眼在手外

| | 眼在手上 (hand_on_eye) | 眼在手外 (hand_to_eye) |
|---|---|---|
| 相机安装位置 | 机械臂末端 | 固定在世界中 |
| 标定板位置 | 固定在世界中 | 固定在机械臂末端 |
| `hand` 数据 | 机械臂末端在基座坐标系 | 同左 |
| `eye` 数据 | 标记在相机坐标系 | 标记在相机坐标系（**脚本自动取逆**） |
| `--mode` 参数 | `hand_on_eye` | `hand_to_eye` |

> `hand_to_eye` 模式下，`handeye_calib_standalone.py` 会对 eye 位姿自动取逆

---

## 常见问题

**Q: 提示 "hand pose count (N) does not match eye pose count (M)"？**
A: 机械臂位姿行数与检测到的标记数量不一致。检查图片是否全部检测到标记，或 hand_poses.csv 是否缺少行。

**Q: 某张图片没有检测到标记？**
A: 开启 `save_result_image: 1` 和 `save_debug_image: 1` 查看标注图和阈值图调试。常见原因：光照不足、标记太小、相机未对焦。

**Q: 标定结果标准差很大？**
A: 采样点太少或机械臂运动范围不够。建议采集 10-15 组数据，且机械臂姿态要有足够的旋转变化（不要只平移）。

**Q: 不确定使用哪种算法？**
A: 观察 `std` 行中 `distance` 列的标准差，选择最小值对应的算法。通常 Daniilidis 或 Tsai-Lenz 结果较稳定。
