# VAD-Base 迁移到 CARLA 0.9.16

2026-12-04。目标：把 Bench2DriveZoo 的 VAD-Base 从原来的 CARLA 0.9.13 / py3.8
迁到本机已在用的 **CARLA 0.9.16 / py3.10**，让 V1 一维扫描的两个模型跑在同一套
CARLA 上，去掉跨版本混杂。

## 结论

- ✅ 模型可以完整跑在 0.9.16 上：6 路 1600×900 相机、IMU/GNSS/速度传感器、
  leaderboard + srunner 场景、VAD 推理与 PID 控制全部闭环。
- 代价：推理速度约 **0.055× 实时**（每 tick ≈ 0.9 s，其中预处理 ~0.32 s、
  collate ~0.07 s、模型 ~0.42 s）。20 s 仿真的一条约 6 分钟，30 s 约 10 分钟。
- 与旧的 0.9.13 VAD 结果不可逐点对齐；旧的 VAD 数据只保留作锚点参考。

## 环境

| 项 | 值 |
|---|---|
| CARLA | `/root/autodl-tmp/CARLA_0.9.16`（Town05_Opt 由 DefaultEngine.ini 预设） |
| Python | 3.10，conda env `/root/autodl-tmp/envs/vad-b2d-310` |
| torch | 2.0.1+cu117（PyPI） + torchvision 0.15.2 |
| carla | `carla-0.9.16-cp310-cp310-manylinux_2_31_x86_64.whl` |
| 代码 | Bench2Drive `0.0.4` + Bench2DriveZoo `uniad/vad-0.0.4` |
| 权重 | `vad_b2d_base.pth`（668 MB）+ `resnet50-19c8e357.pth` |
| setuptools | **69.5.1**（torch 2.0.1 的 `cpp_extension` 依赖 `pkg_resources.packaging`，>=70 会失败） |

安装摘要（全部直连国内镜像，无代理）：

```bash
conda create -y -p envs/vad-b2d-310 python=3.10
pip install torch==2.0.1 torchvision==0.15.2 -i https://pypi.tuna.tsinghua.edu.cn/simple
pip install numpy==1.26.4 pillow==9.5.0 opencv-python-headless scipy matplotlib \
    tabulate networkx shapely==1.8.5 xmlschema ephem transforms3d dictor requests \
    psutil pexpect py-trees==0.8.3 numba==0.58.1 pyquaternion timm einops pandas \
    pyyaml six terminaltables prettytable addict tqdm scikit-image \
    simple-watchdog-timer setuptools==69.5.1 wheel ninja yapf ipython \
    lyft_dataset_sdk nuscenes-devkit torchmetrics==1.3.2 casadi trimesh \
    motmetrics similaritymeasures seaborn -i https://pypi.tuna.tsinghua.edu.cn/simple
pip install carla-0.9.16-cp310-cp310-manylinux_2_31_x86_64.whl
CUDA_HOME=/usr/local/cuda PATH=/usr/local/cuda/bin:$PATH MAX_JOBS=8 \
    pip install --no-build-isolation --no-deps -e Bench2DriveZoo
```

## 为 0.9.16 / py3.10 打的补丁

| 补丁 | 原因 |
|---|---|
| `leaderboard_evaluator.py`：`VAD_EXTERNAL_CARLA` 复用外部 CARLA | 本机 0.9.16 无头构建 `load_world()` 会崩服务端 |
| 同上：`VAD_KEEP_MAP` 当前地图==路线 town 时不 load_world | 同上；地图由 DefaultEngine.ini 预设 |
| 同上：crashed 分支不再 kill 外部服务端 | 复用外部 CARLA 时不应误杀 |
| `vad_b2d_agent.py`：`VAD_SAVENAME` | 非 Bench2Drive 分支引用未定义的 `now` |
| 同上：`VAD_USE_BEV` 默认关 bev 相机 | bev z=50 m 超出 leaderboard 的 3 m 外参检查 |
| 同上：`VAD_BEV_OPTIONAL` tick 里 bev 可缺省 | 关掉 bev 后 `input_data['bev']` 不存在 |
| 同上：`VAD_ROADOPTION` | `command_near` 是 `carla.RoadOption` 枚举 |
| 同上：`VAD_TRACE_JSONL` | 逐帧 JSONL 控制轨迹 |
| `background_activity.py`：TM 调用 hasattr 守卫 | 0.9.13 缺 13 个方法；0.9.16 无害 |
| `route_parser.py` / `scenario_parser.py`：`getchildren()` → `list()` | Python 3.9+ 移除了 `Element.getchildren` |
| `mmcv/datasets/eval_utils/map_api.py`：`seaborn-whitegrid` 回退 `seaborn-v0_8-whitegrid` | matplotlib ≥3.6 改名 |

补丁脚本在本目录 `patches/`（`setup_vad_0916.py` 会以幂等方式打到
`third_party/` 下的副本）。

## 运行

```bash
bash /root/autodl-tmp/vad_setup/run_test.sh <route.xml> <tag> <agent.py> "none"
```

环境变量：`VAD_EXTERNAL_CARLA=1`、`IS_BENCH2DRIVE=1`、
`PYTHONPATH` 含 `CARLA_0.9.16/PythonAPI/carla`（`agents` 包）、Bench2Drive、
Bench2DriveZoo、scenario_runner。

## 与 0.9.13 的差异

- 传感器、触发几何、权重都不变；变的是 CARLA 渲染版本与 Python/torch。
- 旧的 0.9.13 结果（20 m 下 VAD 3/3 不撞、触发源是 SUV）只作为现象参考，
  不与本轮 k/n 合并。
- 0.9.16 的渲染速度、光照与 0.9.13 不同，E5（太阳高度角）只做模型内部比较。
