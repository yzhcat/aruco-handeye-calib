# ArUco Standalone Detector (aruco-tools)

修改自[aruco_ros](https://github.com/pal-robotics/aruco_ros/tree/humble-devel)但脱离 ROS 独立运行的 ArUco 标记检测与位姿估计工具。基于 `aruco` v3 库，仅依赖 OpenCV + Eigen3。

## 文件结构

```
aruco-tools/
├── aruco/                    # ARUCO库
├── CMakeLists.txt            # 构建文件
├── config.yaml               # 配置文件
├── aruco_standalone.cpp      # 主程序
├── input/                    # 放置待检测图片
├── output/                   # 输出结果
│   ├── markers.csv           # 全部标记汇总（总是生成）
│   ├── <name>_result.png     # 标注图（可选，默认关闭）
│   ├── <name>_debug.png      # 二值化阈值图（可选，默认关闭）
│   └── <name>_pose.txt       # 目标标记位姿（可选，默认关闭）
└── build/                    # 编译产物
```

## 依赖

- CMake >= 3.8
- OpenCV >= 4.2.0
- Eigen3
- C++17 编译器

## 编译

```bash
cd aruco-tools
cmake -S . -B build
cmake --build build
```

## 生成 ArUco 标记

### 方式一：在线生成（推荐）

访问 [https://chev.me/arucogen/](https://chev.me/arucogen/)，选择字典、输入 ID，下载 SVG/PNG 后打印。

### 方式二：程序生成

```bash
# 生成 ARUCO 字典标记 23，输出 500px PNG
./build/aruco_standalone --generate 23

# 指定尺寸、字典、输出路径
./build/aruco_standalone --generate 5 --gen-size 400 --gen-dict ARUCO_MIP_36h12 --gen-output my_marker.png
```

| 参数 | 说明 | 默认值 |
|---|---|---|
| `--generate <id>` | 标记 ID（从 0 开始） | — |
| `--gen-size <px>` | 输出图片边长（像素） | 500 |
| `--gen-dict <dict>` | 字典名称 | ARUCO |
| `--gen-output <path>` | 输出 PNG 路径 | marker_<id>.png |

支持的字典：`ARUCO`、`ARUCO_MIP_36h12`、`ARUCO_MIP_25h7`、`ARUCO_MIP_16h3`、`ARTAG`、`TAG16h5`、`TAG25h7`、`TAG25h9`、`TAG36h11`、`TAG36h10`。

## 运行

```bash
./build/aruco_standalone config.yaml
```

程序会先打印图片命名规范提示，然后按文件名字典序扫描 `input_dir` 下的图片并显示处理顺序。

## 配置说明

```yaml
# ---------- 相机内参 ----------
camera_matrix: !!opencv-matrix     # 3x3 内参矩阵 [fx, 0, cx; 0, fy, cy; 0, 0, 1]
  rows: 3
  cols: 3
  dt: d
  data: [525.0, 0.0, 320.0, 0.0, 525.0, 240.0, 0.0, 0.0, 1.0]

distortion_coeffs: !!opencv-matrix # 4x1 畸变系数 [k1, k2, p1, p2]
  rows: 4
  cols: 1
  dt: d
  data: [0.0, 0.0, 0.0, 0.0]

image_width: 640
image_height: 480
use_rectified: 1                   # 1=已校正图像（畸变归零）, 0=原始图像

# ---------- 标记参数 ----------
marker_id: 582                     # 要追踪的目标标记 ID
marker_size: 0.05                  # 标记边长（米）

# ---------- 检测参数 ----------
detection_mode: "DM_FAST"          # DM_NORMAL | DM_FAST | DM_VIDEO_FAST
min_marker_size: 0.02              # 最小标记占比（0=不限制）

# ---------- I/O ----------
input_dir: "./input"               # 输入图片目录
output_dir: "./output"             # 输出目录

# ---------- 可选输出文件（0=关闭, 1=开启，默认全0以节约磁盘） ----------
save_result_image: 0               # 标注图 (*_result.png)
save_debug_image: 0                # 阈值二值图 (*_debug.png)
save_pose_file: 0                  # 单图位姿文件 (*_pose.txt)
```

| 参数 | 类型 | 默认值 | 说明 |
|---|---|---|---|
| `camera_matrix` | 3×3 double | — | 相机内参矩阵 |
| `distortion_coeffs` | 4×1 double | — | 畸变系数 [k1,k2,p1,p2] |
| `image_width` | int | 640 | 图像宽度 |
| `image_height` | int | 480 | 图像高度 |
| `use_rectified` | int | 1 | 1=已校正，0=原始图像 |
| `marker_id` | int | 582 | 目标标记 ID |
| `marker_size` | double | 0.05 | 标记边长（米） |
| `detection_mode` | string | DM_FAST | DM_NORMAL / DM_FAST / DM_VIDEO_FAST |
| `min_marker_size` | float | 0.02 | 最小标记占比（0=不限制） |
| `input_dir` | string | ./input | 输入图片目录 |
| `output_dir` | string | ./output | 输出目录 |
| `save_result_image` | int | 0 | 是否保存标注图 |
| `save_debug_image` | int | 0 | 是否保存阈值图 |
| `save_pose_file` | int | 0 | 是否保存单图位姿文件 |

### 检测模式

| 模式 | 阈值方法 | 适用场景 |
|---|---|---|
| `DM_NORMAL` | 自适应阈值，全分辨率 | 单张图片，不关心速度 |
| `DM_FAST` | 全局阈值 + `min_marker_size` 过滤 | 通用场景（推荐） |
| `DM_VIDEO_FAST` | 同 FAST，根据上一帧自动缩放 | 视频序列 |

## 图片命名规范

程序按**文件名字典序**对图片排序后依次处理，该顺序决定与 hand-pose CSV 行的配对关系。

**推荐命名**（排序可预测）：
```
001.png, 002.png, 003.png          # 零填充数字
20240528_120000.png, ..._120100     # 统一时间戳格式
pose_01.png, pose_02.png            # 统一前缀 + 数字后缀
```

**不推荐命名**（排序混乱）：
```
1.png, 10.png, 2.png               # 无零填充：10 排在 2 前面
img_abc.png, 20240528_120000.png    # 混合命名规则，顺序不明
```

## 输出说明

### `markers.csv`（总是生成）

所有图片中检测到的全部标记汇总：

| 列 | 说明 |
|---|---|
| `image` | 图片文件名（不含扩展名） |
| `marker_id` | 标记 ID |
| `tx, ty, tz` | 平移（米） |
| `qx, qy, qz, qw` | 旋转四元数 |
| `px, py` | 标记中心像素坐标 |

### `<name>_result.png`（需 `save_result_image: 1`）

带标注的彩色图像。所有检测到的标记用**蓝色边框**标出，有有效位姿的标记叠加**3D 坐标轴**（红=X, 绿=Y, 蓝=Z）。等价于 ROS 版 `/aruco_single/result`。

### `<name>_debug.png`（需 `save_debug_image: 1`）

检测器内部阈值化后的二值图，用于调试检测过程。等价于 `/aruco_single/debug`。

### `<name>_pose.txt`（需 `save_pose_file: 1`）

目标标记的位姿信息（仅当目标标记 ID 被检测到时生成）：

```
marker_id: 582
translation: [0.012, -0.005, 0.134]
rotation_quat: [0.50, 0.50, -0.50, 0.50]
pixel_center: [320.0, 240.0]
```

等价于 ROS 版 `/aruco_single/pose`（PoseStamped 消息）。

## 与 ROS 版的对应关系

| Standalone 输出 | ROS 话题 |
|---|---|
| `markers.csv` | `/marker_publisher/markers` |
| `_result.png` | `/aruco_single/result` |
| `_debug.png` | `/aruco_single/debug` |
| `_pose.txt` | `/aruco_single/pose` |

## 许可

本项目基于 [aruco_ros](https://github.com/pal-robotics/aruco_ros)（MIT），底层 `aruco` 库为 GPLv3。
