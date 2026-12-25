# Week4 实验报告

队伍：组5　姓名：乔一　学号：2025010077　日期：2026-12-25

本稿完成 Week4 任务 1–4：conda 开发环境与可复现、图像/光照/脊响应、单应矩阵与尺度换算、消失点与相机姿态。任务 2、3 使用**小车相机（640×480）**拍摄的两张蓝色车道图（`14af56….png` 与 `a20769….png`）；任务 4 因小车相机固定安装无法改变姿态，使用此前**手机拍摄的抬高/镜头上抬前后对照图**完成“变换相机重拍”，小车相机两张不同位置图作为补充（见 2.4.4 节）。

## 1. 实验任务

| 序号 | 任务 | 交付物 |
|---|---|---|
| 1 | 开发环境与可复现 | `lane` 环境（Python 3.8.20）、`code/environment.yml`、`imgs/task1_conda_envs.png`、四库版本输出（见 2.1.2） |
| 2 | 图像、光照与脊响应 | `code/week4_vision.py`、四联图、d 扫描图、uint8/int16 对照图、两组工况掩膜统计表与结论 |
| 3 | 单应矩阵与尺度换算 | `code/week4_homography.py`、DLT/共线/尺度换算数据与 BEV 图 |
| 4 | 消失点与相机姿态 | `code/week4_pose.py`、两张图的消失点与角度估计、对照表、结论 |

实验素材：任务 2、3 用小车相机图（640×480 PNG），任务 4 用手机拍摄的抬高前后对照图（另有小车两张不同位置图作补充），放置在 `imgs/input/` 目录：

| 文件 | 来源 | 用途 |
|---|---|---|
| `imgs/input/clear.png` | 小车相机 `14af56ab6f656550f6cb3caa1ed855e6.png`（离桥较远，正常光照） | 任务 2 normal 工况、任务 3 标定图 |
| `imgs/input/shade.png` | 小车相机 `a20769d40790c008eb2ee7fbaef0ed43.png`（桥下阴影处） | 任务 2 shade 对比工况 |
| `imgs/input/calibration.png` | 同 `clear.png` | 任务 3 单应矩阵 |
| `imgs/input/pose1_phone.jpg` | 手机 vivo X200s `IMG_20261224_170807.jpg`（原姿态） | 任务 4 抬高前后对照 before |
| `imgs/input/pose2_phone.jpg` | 手机 vivo X200s `IMG_20261224_170811.jpg`（抬高高度+镜头上抬） | 任务 4 抬高前后对照 after |
| `imgs/input/pose1.png` / `imgs/input/pose2.png` | 同 `clear.png` / `shade.png`（小车相机两张不同位置图） | 任务 4 补充对照（无姿态变化） |

> 小车相机内参取自组内参考资料（第五组参考资料 / baseline）：`fx=570.64, fy=570.02, cx=329.20, cy=251.58`，640×480，bgr8，无畸变；手机内参由 EXIF 估算（见 2.4 节）。

---

## 2. 实现过程（含主要步骤与截图）

### 2.1 任务 1：开发环境与可复现

#### 2.1.1 安装与建环境

安装 Miniconda 到 `~/miniconda3`，执行 `conda init bash`，并设置 `auto_activate_base=false`，避免每次打开终端都进入 conda base 而遮住系统 ROS 的 Python 3.8。创建 `lane` 环境并安装四个库：

```bash
conda create -n lane --override-channels -c defaults python=3.8 -y
conda activate lane
pip install "opencv-python==4.10.0.84" numpy matplotlib onnxruntime
```

说明：pip 默认解析到的 opencv-python 最新版是 5.1.0.95，为与课程资料及 UFLDv2 惯用的 OpenCV 4.x 行为一致，固定为 4.10.0.84；Python 3.8 下 numpy 自动解析为 1.24.4（1.x）。

#### 2.1.2 版本核对

| 库 | 版本 |
|---|---|
| Python | 3.8.20 |
| numpy | 1.24.4 |
| opencv-python | 4.10.0.84（cv2 4.10.0） |
| matplotlib | 3.7.5 |
| onnxruntime | 1.19.2 |

核对命令与输出：

```text
$ conda list -n lane numpy
numpy                      1.24.4           pypi_0           pypi
$ pip list | grep -i numpy
numpy                         1.24.4
```

`conda list` 中 numpy 只有一行，来源列为 `pypi`（由 pip 安装），版本与 `pip list` 完全一致，确认环境中只存在一份 numpy，没有 conda/pip 两份冲突。

#### 2.1.3 环境文件与边界说明

- 导出：`conda env export -n lane > environment.yml`，删除本机 `prefix:` 行后保存为 `code/environment.yml`；文件 `channels: defaults`，pip 段带全部 `==` 版本号。
- 边界：本机系统 Python 3.8.10 是 Ubuntu 自带、供 ROS Noetic 使用的，不能往里装 pip 包；`lane` 是独立 conda 环境，只在跑视觉脚本时 `conda activate lane` 使用。本机 shell 的 `PYTHONPATH` 含有 `/opt/ros/noetic/lib/python3/dist-packages` 与 catkin 工作空间路径，运行视觉脚本时用 `env -u PYTHONPATH` 或 `unset PYTHONPATH` 避免系统包混入。
- `conda info --envs` 截图：`imgs/task1_conda_envs.png`（显示 base 与 lane 两个环境）；四库版本与核对输出见 2.1.2 及下方命令输出（`conda list` 与 `pip list` 中 numpy 均为 1.24.4，来源 pypi，仅一份）。

![conda info --envs 截图](../imgs/task1_conda_envs.png)

```text
$ conda list -n lane | grep -E "^(python |numpy |opencv-python |onnxruntime |matplotlib )"
matplotlib                 3.7.5            pypi_0           pypi
numpy                      1.24.4           pypi_0           pypi
onnxruntime                1.19.2           pypi_0           pypi
opencv-python              4.10.0.84        pypi_0           pypi
python                     3.8.20           he870216_0
$ pip list | grep -Ei "^(numpy|opencv-python|onnxruntime|matplotlib) "
matplotlib                    3.7.5
numpy                         1.24.4
onnxruntime                   1.19.2
opencv-python                 4.10.0.84
```

---

### 2.2 任务 2：图像、光照与脊响应

源文件：`code/week4_vision.py`（统计结果由脚本输出，整理如下）。

#### 2.2.1 图像读取与预处理

- 输入为小车相机图 640×480（`clear.png` 正常光照，`shade.png` 桥下阴影；小车的 5 张输入图虽早期为 PNG 内容，已统一改为 `.png` 扩展名），`cv2.imread` 读入为 uint8、BGR、(H, W, 3)；每张总像素 307200；
- `cv2.imread` 的 BGR 与 Matplotlib 的 RGB 混用不报错但颜色错误：正确显示需先 `rgb = cv2.cvtColor(img, cv2.COLOR_BGR2RGB)`；四联图中的“通道错序图”是对正确 RGB 图再做 `rgb[:, :, ::-1]`（把 RGB 图当 BGR 解读后直接显示，红蓝通道互换），而非对 BGR 原数组翻转（`normal[:, :, ::-1]` 实际等价于正确显示，两图会完全一样）；
- HLS 的 L 通道：`cv2.cvtColor(img, cv2.COLOR_BGR2HLS)[:, :, 1]`。

#### 2.2.2 脊响应算子

实现（逐行水平搜索，边界左右各复制 `d` 列）：

```python
def ridge_response(L, d, mode="int16"):
    H, W = L.shape
    P = np.pad(L, ((0, 0), (d, d)), mode="edge")
    if mode == "int16":
        P = P.astype(np.int16)      # 先转有符号，避免 uint8 相减回绕
    else:
        P = P.astype(np.uint8)      # 对照：uint8 直接相减（按模 256 回绕）
    c = P[:, d:d + W]
    l = P[:, 0:W]
    r = P[:, 2 * d:2 * d + W]
    res = np.minimum(c - l, c - r)  # ridge(x) = min(L(x)-L(x-d), L(x)-L(x+d))
    if mode == "int16":
        return np.clip(res, 0, 255).astype(np.uint8)
    return res
```

- 取 `min` 使只有一侧亮的阶跃边缘响应被压为 0，只保留“中间亮、两侧暗”的窄脊（白线）；
- 光照乘性模型 `I = a·R`：局部差值 `L(x)-L(x-d)` 中同一位置附近的光照因子 a 近似相同而被消去，因此比绝对阈值更抗光照变化；`d` 取线宽量级，过小判为平坦、过大跨线。

#### 2.2.3 d 扫描（normal，clear.png）

小车图整体偏暗（傍晚/阴天），车道白线 L 约 110～150、路面约 50～70，故 ROI（y ≥ 0.80H，车道所在底部区域）内以 `L>95 且 S<70` 的像素作参考白线（共 5916 px），统计 `ridge > 40` 掩膜对其命中率（retention）：

| d (px) | 脊掩膜像素数(全图) | ROI 内 | 参考白线像素 | 命中 | retention |
|---:|---:|---:|---:|---:|---:|
| 10 | 7606 | 418 | 5916 | 295 | 4.99% |
| 30 | 13549 | 3134 | 5916 | 2951 | 49.88% |
| 50 | 17183 | 5620 | 5916 | 5357 | **90.55%** |

**工作点选 d = 50**：retention 最高（白线最连续完整）；且任务书给出本车图像底边白线宽约 55 px，d=50 与之同量级；d=10 落在白线内部附近，只保留边缘，d=30 仍有较多断裂。

![normal d 扫描](../imgs/task2_dsweep_normal.png)

#### 2.2.4 uint8 直接相减 vs 转 int16 后相减（d=50，阈值 40）

| 指标 | 数值 |
|---|---:|
| uint8 脊像素数 | 106754 |
| int16 脊像素数 | 17183 |
| 两图不同像素数 | 192525（62.67%） |
| 平均绝对差 | 57.151 |
| 最大绝对差 | 255 |
| uint8 伪脊像素（int16 无响应但 uint8 超阈值） | 89571 |
| uint8 漏检像素（int16 有响应但 uint8 未超阈值） | 0 |

原因：uint8 相减按模 256 回绕（10−30 = 236），本应为负的差分变成 200 多的“假亮脊”，大量铺到地面/树影噪点上；先 `.astype(np.int16)` 再相减得到正确有符号差分，负值裁剪为 0。

![uint8 vs int16](../imgs/task2_uint8_vs_int16_normal.png)

#### 2.2.5 四联图

![任务 2 四联图（normal，d=50）](../imgs/task2_quad_normal.png)

#### 2.2.6 两种掩膜像素统计

掩膜定义：绝对阈值 `L > 200`；脊响应掩膜 `ridge(int16, d=50) > 40`。

| 工况 | 总像素 | `L>200` 像素数 | 占比 | 脊响应掩膜像素数 | 占比 | 交集 | 仅绝对阈值 | 仅脊响应 |
|---|---:|---:|---:|---:|---:|---:|---:|---:|
| normal（离桥较远） | 307200 | 65674 | 21.38% | 17183 | 5.59% | 1155 | 64519 | 16028 |
| shade（桥下阴影） | 307200 | 45141 | 14.69% | 13853 | 4.51% | 2394 | 42747 | 11459 |

![两种掩膜对比（normal）](../imgs/task2_masks_normal.png)

![两种掩膜对比（shade）](../imgs/task2_masks_shade.png)

（图中红=仅 `L>200`，绿=仅脊响应，黄=交集。）

#### 2.2.7 结论（≤5 行）

1. 小车相机图整体照度低，白线 L 仅约 110～150：`L>200` 掩膜在 normal 保留 65674 px（21.38%）、shade 保留 45141 px（14.69%），绝大部分落在天空、桥面和树叶亮斑上，与脊响应几乎不重合（交集仅 1155 / 2394 px），固定绝对阈值在户外失效。
2. 脊响应掩膜 normal 保留 17183 px（5.59%）、shade 保留 13853 px（4.51%），靠局部亮度差抵消光照因子 a，在两幅图中都能覆盖底部白线；剩余噪点主要来自树冠纹理，需配合 ROI/直线拟合筛选。
3. d=10/30/50 的 retention 依次为 4.99%/49.88%/90.55%，d=50 保留白线最完整，且与任务书本车底边白线宽约 55 px 同量级，选 d=50、脊阈值 40。
4. uint8 直接相减产生 89571 个伪脊像素，62.67% 像素与 int16 版不同，差分前必须先转 int16。
5. 阴影工况下白线与路面亮度整体下降，但脊响应仍能提取白线（掩膜像素数仅由 17183 降至 13853），说明局部差值对乘性光照变化更鲁棒。

---

### 2.3 任务 3：单应矩阵与尺度换算

源文件：`code/week4_homography.py`（验证结果由脚本输出，整理如下）。

#### 2.3.1 图像与已知物理量

- 标定图 `imgs/input/calibration.png`（小车相机图 1，640×480）；
- **车道宽（白线内边到内边，卷尺实测，与此前标定图同一蓝色车道）W_real = 0.85 m**；
- 相机内参（组内参考参数）：`fx=570.64, fy=570.02, cx=329.20, cy=251.58`，640×480，无畸变。

#### 2.3.2 白线内边界拟合与地面尺度推导

对 HLS-L 通道高斯平滑后逐行检测白线亮带并跟踪，得到左线内边（左亮带右端）与右线内边（右亮带左端），迭代最小二乘拟合直线 `x = a·y + b`：

| 边界 | a (px/px) | b (px) | 内点数 | 中位残差(px) | 最大残差(px) |
|---|---:|---:|---:|---:|---:|
| 左白线内边 | −1.9799 | 1087.16 | 19 | 0.35 | 1.05 |
| 右白线内边 | 2.3673 | −605.55 | 18 | 0.48 | 1.25 |

两内边直线交点（消失点）：`(316.21, 389.38) px`，由此得镜头俯仰：
`theta = atan((vp_y − cy) / fy) = atan((389.38 − 251.58)/570.02) = 13.59°`（光轴上抬为正）。

由于小车图没有把卷尺铺在画面中，沿路长度用**相机内参 + 已知车道宽**按地面几何推导（小孔相机模型）：

```text
对每一行 y：du = 右内边 x − 左内边 x（像素）；s = W_real · fx / du
b = (y − cy) / fy
相机高度 h = s · (b·cosθ − sinθ)
地面纵向距离 Y = s · (b·sinθ + cosθ)
```

在 y=405…475 多行计算：相机高度 `h = 0.1903 m`（各行标准差 1.2×10⁻¹⁶ m；该恒定由直线模型与投影关系在代数上自然成立，属参数自洽性检查而非独立验证；推导纵向范围与组内参考 BEV 纵向长度 7.612 m 同一量级，可作量级旁证）。

取远端截面 y_far=420、近端截面 y_near=474：

| 截面 | 内边 x 范围 (px) | 像素间距 du (px) | 地面纵向距离 Y (m) |
|---|---:|---:|---:|
| y_far=420 | 255.59 ～ 388.70 | 133.1 | 3.795 |
| y_near=474 | 148.67 ～ 516.53 | 367.9 | 1.403 |

两截面真实纵向长度 `L_real = 3.795 − 1.403 = 2.3924 m`。

#### 2.3.3 梯形四角点与 BEV 目标矩形

| 角点 | 原图坐标 (x, y) px | BEV 目标坐标 (u, v) px |
|---|---:|---:|
| 远左 far-left | (255.59, 420.00) | (60.0, 0.0) |
| 远右 far-right | (388.70, 420.00) | (400.0, 0.0) |
| 近右 near-right | (516.53, 474.00) | (400.0, 957.0) |
| 近左 near-left | (148.67, 474.00) | (60.0, 957.0) |

BEV 目标矩形按各向同性比例：内边间距 340 px 对应 0.85 m，纵向 957 px 对应 2.3924 m（400 px/m），左右各留 60 px 余量以容纳白线（输出 460×958）。

![四点与梯形标注](../imgs/task3_source_corners.png)

#### 2.3.4 自行实现 DLT

Hartley 归一化 → 构造 8×9 矩阵 A → SVD 取最小奇异值对应右奇异向量 → 反归一化：

```python
def dlt_homography(src, dst):
    src_n, Ts = normalize_points(src)
    dst_n, Td = normalize_points(dst)
    A = []
    for (x, y), (u, v) in zip(src_n, dst_n):
        A.append([-x, -y, -1, 0, 0, 0, u * x, u * y, u])
        A.append([0, 0, 0, -x, -y, -1, v * x, v * y, v])
    _, _, Vt = np.linalg.svd(np.asarray(A))
    Hn = Vt[-1].reshape(3, 3)
    H = np.linalg.inv(Td) @ Hn @ Ts
    return H / H[2, 2]
```

#### 2.3.5 三项检查结果

**验证 1：DLT 与 `cv2.getPerspectiveTransform` 对比**

| 项目 | 结果 | 要求 |
|---|---:|---|
| 自行 DLT 四点重投影最大残差 | 5.187×10⁻¹³ px | < 0.5 px |
| cv2 四点重投影最大残差 | 1.929×10⁻⁵ px | < 0.5 px |
| 两矩阵归一化后最大元素差 | 2.507×10⁻⁹ | — |

**验证 2：共线验证**（在梯形远边上取 10 个等分点，用 H 映射到 BEV）

| 项目 | 结果 | 要求 |
|---|---:|---|
| 相邻三点归一化叉积面积最大值 | 0.000 px | < 0.01 |
| 叉积面积原始最大值 | 0.000 px² | — |
| 10 点到拟合直线最大距离 | 0.000 px | — |

**尺度换算与 BEV 车道宽端到端自洽复核（非独立验证）**

```text
x_per_pix = W_real / W_px = 0.85 m / 340 px = 0.00250000 m/px
y_per_pix = L_real / L_px = 2.3924 m / 957 px = 0.00250000 m/px
理论车道宽像素数 = W_real / x_per_pix = 340.00 px
BEV 实测车道宽像素数（314 行有效）：中位 340.00 px，均值 340.18 px，std 2.76 px
反算真实宽度 = 340.00 px × 0.00250000 m/px = 0.8500 m
相对误差 = (0.8500 − 0.85) / 0.85 = +0.00%   （要求 |误差| < 5%）
```

![BEV 俯视图](../imgs/task3_bev.png)

![BEV 中车道宽测量](../imgs/task3_bev_width.png)

![共线验证](../imgs/task3_collinearity.png)

说明：DLT 重投影残差与共线残差由构造（四点映射、在梯形边上取点）保证接近 0，只能说明矩阵求解与实现正确，不是独立精度证明；BEV 目标矩形本来就按 `W_real = 0.85 m × 400 px/m` 定义，回量宽度 340 px → 0.8500 m（误差 0.00%）属于端到端自洽复核，同样不能算独立标定。尺度上唯一的独立物理依据是卷尺实测的车道宽 0.85 m；相机高度 h=0.1903 m 的恒定性也是代数上必然的，仅说明公式使用一致，推导纵向范围与组内参考 BEV 7.612 m 同量级可作为量级旁证。

---

### 2.4 任务 4：消失点与相机姿态

源文件：`code/week4_pose.py`（手机抬高前后对照，主结果）；`code/week4_pose_car.py`（小车相机两张不同位置图，补充对照）。统计结果由脚本输出，整理如下。

> **素材说明**：小车相机固定安装、无法改变安装姿态，无法得到“抬高/改变相机姿态后重拍”的小车对照图。因此本任务主结果采用此前手机（vivo X200s）在同一车位拍摄的抬高/镜头上抬前后两张图；同段蓝色车道的两张小车相机图（车辆沿车道位置不同、相机姿态不变）作为补充，用于说明消失点与车辆位置无关。


#### 2.4.1 图像与相机内参

- `pose1_phone.jpg`：IMG_20261224_170807（原姿态）；`pose2_phone.jpg`：IMG_20261224_170811（相机抬高高度 + 镜头上抬，位置基本不变）；均为 vivo X200s 3072×4096 竖图，工作分辨率 1280×1707；
- 内参由 EXIF 35mm 等效焦距 23 mm 估算（`DigitalZoomRatio=1.0`）：

```text
f_full = 23 × √(3072²+4096²) / √(36²+24²) = 23 × 5120 / 43.2666 ≈ 2721.9 px
工作分辨率缩放 × (1280/3072)：fx = fy ≈ 1134.05 px，cx = 640.0，cy = 853.5
```

主点取图像中心、未做畸变校正，报告注明为 EXIF 近似（若需更高精度可用棋盘格标定相机内参）。

#### 2.4.2 算法与符号约定

1. 对 HLS-L 通道做脊响应（int16，d=40），逐行取脊峰作为候选点；
2. 对候选点分别做带斜率约束的 RANSAC：左线 a∈[−2.5,−0.3]，右线 a∈[0.3,2.5]，模型 `x = a·y + b`，内点容差 8 px；
3. 在左右线候选组合中要求交点位于画面中部合理区域（200<u<1080，0.28H<v<0.85H），取内点权重和最大的一组，两线交点即消失点（VP）；直线拟合只用内点行范围，远端弯道不参与；
4. 零俯仰时的地平线行号为主点行 `cy`（小孔模型、光轴水平时地平线过主点）；
5. 角度公式与符号约定：

```text
俯仰 pitch = atan2(vp_v − cy, fy)    光轴上抬为正（地平线落在主点下方即 vp_v > cy 为正）
偏航 psi   = atan2(vp_u − cx, fx)    车头相对车道方向偏左为正
                                      （光轴左偏时车道方向在光轴右侧，消失点在 cx 右侧，vp_u − cx > 0）
```

同时给出 `K⁻¹[u, v, 1]ᵀ` 归一化方向向量的写法；它与上面的 atan2 公式**代数等价**（d_z 约掉），仅作一致性检查，不是独立验证。

#### 2.4.3 两张图像的消失点与角度估计（抬高前后）

| 量 | 原姿态 pose1 (before) | 抬高+镜头上抬 pose2 (after) | 变化 (after−before) |
|---|---:|---:|---:|
| 消失点 u (列) | 612.695 px | 618.190 px | +5.495 px |
| 消失点 v (行) | 598.036 px | 888.989 px | +290.954 px |
| 零俯仰地平线行号 cy | 853.5 px | 853.5 px | 0.0 px |
| vp_v − cy | −255.464 px | +35.489 px | +290.954 px |
| 俯仰角 pitch | −12.695° | +1.792° | **+14.487°** |
| 偏航角 psi | −1.379° | −1.102° | **+0.277°** |
| 俯仰（K⁻¹ 等价写法） | −12.695° | +1.792° | +14.487° |
| 偏航（K⁻¹ 等价写法） | −1.379° | −1.102° | +0.277° |
| 画面底边行左右线(延长线)间距 | 1533.5 px | 1101.5 px | −432.0 px |
| 底边处左右线是否在画面内 | 否（延长线） | 是 | — |

直线拟合质量：

| 图像 | 左线内点数 | 右线内点数 | 左线中位/最大残差(px) | 右线中位/最大残差(px) |
|---|---:|---:|---:|---:|
| pose1 (before) | 108 | 131 | 2.07 / 7.96 | 3.64 / 7.95 |
| pose2 (after) | 109 | 98 | 3.63 / 7.85 | 1.79 / 7.78 |

![pose1 消失点与车道线拟合](../imgs/task4_pose1.png)

![pose2 消失点与车道线拟合](../imgs/task4_pose2.png)

（图中绿线=拟合的左右车道线及延长线，蓝线=零俯仰地平线 cy，红点/红线=消失点及其行。）

#### 2.4.4 抬高前后对照与结论

- **发生变化的量**：消失点行号 598.0 → 889.0 px（Δ=+291.0 px）；俯仰角 −12.69° → +1.79°（Δ=**+14.49°**，光轴上抬）；画面底边行左右线间距 1533.5 → 1101.5 px（Δ=−432.0 px）；
- **基本不变的量**：偏航角 −1.38° → −1.10°（Δ=+0.28°）；消失点列号 612.7 → 618.2 px（Δ=+5.5 px）；
- 结论：pose2 相对 pose1 相机被抬高且镜头上抬，消失点行号明显下移，俯仰角由负（低头）变为 +1.79°（略微上仰），符合“光轴上抬为正”的符号约定；偏航几乎不变，说明重拍主要改变了相机俯仰。消失点位置只由相机相对车道的朝向决定，与相机横向位置无关。

**补充：小车相机两张不同位置图**（`pose1.png`/`pose2.png`，相机固定安装、仅车辆沿车道位置不同，内参组内参考参数）。结果：pose1 VP=(313.91, 388.01)、pitch=+13.46°、yaw=−1.53°；pose2 VP=(269.30, 385.07)、pitch=+13.18°、yaw=−5.99°。消失点行号与俯仰几乎不变（Δ=−0.28°），偏航差 −4.46°（车辆相对车道方向未完全对正或远端弯道影响）。这印证了“消失点位置只由相机朝向决定、与车辆位置无关”；标注图如下：

![小车补充 pose1 消失点与车道线拟合](../imgs/task4_car_pose1.png)

![小车补充 pose2 消失点与车道线拟合](../imgs/task4_car_pose2.png)

#### 2.4.5 能否区分“相机装歪”与“车辆未摆正”

**单帧消失点不能区分。** 消失点位置只反映相机光轴相对车道方向的夹角（俯仰、偏航之和）：相机安装偏航与车辆航向相对车道偏航在几何上完全等价，都会产生相同的消失点偏移；俯仰同理，单消失点也无法观测横滚（roll）。要区分需引入独立于视觉的参考：车辆 IMU/里程计航向或 yaw rate、已知的相机-车身安装外参（标定结果）、直线稳态行驶（yaw rate≈0、车辆居中）下的多次观测统计。此外，消失点位置与车辆横向位置无关，因此“消失点位置正常而横向误差 e≠0”说明车辆未摆正（或相机安装偏航存在偏差），而不是相机位置移动。

---

## 3. 问题与说明

1. **素材说明**：任务 2、3 使用两张小车相机图（640×480），内参采用组内参考参数；任务 4 因小车相机固定安装无法改变姿态，使用手机拍摄的抬高/镜头上抬前后两张图完成“变换相机重拍”对照（偏航为手机镜头相对车道方向，内参由 EXIF 23 mm 等效焦距估算），小车相机两张不同位置图作为“消失点与车辆位置无关”的补充对照。
2. **低照度处理**：小车图整体偏暗，任务 2 的 d 扫描参考白线改用 `L>95 & S<70`（在底部车道 ROI 内）；脊响应阈值取 40；结论主要依据相对亮度差。
3. **任务 3 纵向尺度**：小车图未铺卷尺，车道宽 0.85 m 来自卷尺实测（同一车道），纵向长度由相机内参 + 消失点俯仰 + 车道宽按地面几何推导；推导相机高度 0.1903 m 恒定是代数上必然的（参数自洽性检查），纵向范围与组内参考 BEV 长度 7.612 m 量级一致；BEV 宽度回量属端到端自洽复核（非独立验证），尺度唯一独立依据为卷尺实测 0.85 m。
4. **软件版本**：opencv-python 固定 4.10.0.84；numpy 1.24.4 仅一份（pip 安装），未出现 conda/pip 双重安装。

---

## 4. 文件清单

```text
Week4/
├── code/
│   ├── week4_vision.py        # 任务 2：四联图、d 扫描、uint8/int16、掩膜统计
│   ├── week4_homography.py    # 任务 3：DLT、共线检查、BEV 与尺度换算
│   ├── week4_pose.py          # 任务 4：消失点与俯仰/偏航估计（手机抬高前后）
│   ├── week4_pose_car.py      # 任务 4 补充：小车相机两张不同位置图对照
│   └── environment.yml        # 任务 1：conda 环境导出
├── doc/
│   └── team5_乔一_week4_final.md   # 本报告（终稿）
└── imgs/
    ├── task1_conda_envs.png                        # conda info --envs 截图
    ├── task2_dsweep_normal.png
    ├── task2_quad_normal.png
    ├── task2_uint8_vs_int16_normal.png
    ├── task2_masks_normal.png
    ├── task2_masks_shade.png
    ├── task3_source_corners.png / task3_bev.png / task3_bev_width.png / task3_collinearity.png
    ├── task4_pose1.png / task4_pose2.png          # 手机抬高前后标注图
    ├── task4_car_pose1.png / task4_car_pose2.png  # 小车补充标注图
    └── input/                                     # 输入图像：clear.png/shade.png/calibration.png（小车相机 PNG）、
                                                   # pose1_phone.jpg/pose2_phone.jpg（手机 JPEG）、pose1.png/pose2.png（小车补充 PNG）
```

运行命令（`lane` 环境中，或 `env -u PYTHONPATH`；`--docs-dir /tmp/week4_stats` 让脚本输出的统计文件写到临时目录，保持 `doc/` 只有报告）：

```bash
cd ~/桌面/weekly_tasks/Week4
env -u PYTHONPATH ~/miniconda3/envs/lane/bin/python code/week4_vision.py --normal imgs/input/clear.png --shade imgs/input/shade.png --out-dir imgs --docs-dir /tmp/week4_stats --width 640 --roi-top-frac 0.80 --ref-l-thr 95 --ridge-thr 40 --d 50
env -u PYTHONPATH ~/miniconda3/envs/lane/bin/python code/week4_homography.py --docs-dir /tmp/week4_stats
env -u PYTHONPATH ~/miniconda3/envs/lane/bin/python code/week4_pose.py --docs-dir /tmp/week4_stats
env -u PYTHONPATH ~/miniconda3/envs/lane/bin/python code/week4_pose_car.py --docs-dir /tmp/week4_stats
```
