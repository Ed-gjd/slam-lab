# repro/ —— slam-repro 脚本真本（D 盘）

> 这一坨是 **ORB-SLAM3 复现全链**的可执行真本。
> 技能说明书在 `cc/.claude/skills/slam-repro/SKILL.md`（那边只管调度与判据，脚本住这里 —— 合"代码产物一律落 D 盘"规矩）。

## 一句话用法

```bash
cd slam-lab/repro

./repro.sh status               # 只出幂等表，零副作用
./repro.sh all   --seq fr1_xyz  # 幂等全链：跳过已完成的段，跑完 S3–S5
./repro.sh s3    --seq fr1_desk # 单跑某段
```

Win 侧对应：`slam-lab\repro\`（WSL 里才能跑，Win 下只读文件）。

## 文件表

| 文件 | 职责 |
|---|---|
| `repro.env` | **可插拔变量集中处**：路径 / 默认序列 / 基线 / 阈值 / 报批闸开关。改这里，别改脚本 |
| `repro-lib.sh` | 公共库：日志、路径助手、**幂等谓词**、**报批闸**、退出码 |
| `repro.sh` | 调度器：`status` / `s1..s5` / `all` + 参数解析 |
| `s1_fetch.sh` | S1 下载：依赖 / Pangolin / 源码+补丁 / 数据集（四子闸，各自独立跳过） |
| `s2_build.sh` | S2 编译：DBoW2 → g2o → Sophus → 词表 → 主工程 |
| `s3_run.sh` | S3 演示：建 run 目录 → `cd` → 跑 `rgbd_tum` → `run.log` |
| `s4_eval.sh` | S4 评估：`evo_ape`（主）+ `evo_rpe`（旁证） |
| `s5_verify.sh` | S5 验证：三道硬门 + 精度分档 → `verdict.md`（草稿） |
| `yaml/` | 五个 yaml 变体真本（源码树重装后可一键铺回） |

## 退出码

| 码 | 含义 |
|---|---|
| 0 | 成功 / 幂等跳过 |
| 10 | **被报批闸拦下**（打印了待批命令，等人） |
| 20 | 执行失败 |
| 30 | S5 判黄（量级一致，待人工） |
| 40 | S5 判红（复现失败） |

## 报批闸

`sudo` / `apt` / `pip install` / 网络下载 / `rm` 一律先过闸，**默认拒绝**并打印命令原文，退出码 10。

放行方式（**须人工确认**）：

```bash
SLAM_REPRO_APPROVED=1 ./repro.sh s1
```

## 产物落点

```
slam-lab/runs/<seq>/<run-id>/     Win: slam-lab\runs\<seq>\<run-id>\
├── run.log                  rgbd_tum 完整输出
├── CameraTrajectory.txt     输出轨迹（TUM 八列，evo 的输入）
├── KeyFrameTrajectory.txt   关键帧轨迹
├── ape.zip / evo_ape.log    evo_ape 结果
├── rpe.zip / evo_rpe.log    evo_rpe 旁证
└── verdict.md               判决书**草稿**（带盖章空行）
```

`run-id` 默认 `default` —— **刻意稳定**，这样重跑才会命中幂等。
要留多次运行（比如收方差）就 `--run-id v2`。

## 为什么产物要按序列隔离

因为 `rgbd_tum` 的轨迹文件名是**硬编码的相对路径**，写到当前工作目录；
而 `${ORB}/` 根目录里现在躺着的是 **fr1_desk** 的旧文件（首行 ts 1305031453.36），
fr1_xyz 的成果被人工改名成了 `CameraTrajectory.loop.txt`。

所以判"跑过了没"**绝不能**用文件存在性 —— 那会报成功却给错数字。
本工具的判据一律是「run 目录内 + 首行 ts 落在该序列真值窗内」，并且每次跑前先 `rm -f` 清残留。

## 换机自解释

1. 源码/数据/Pangolin 的重建全在 S1+S2，跑 `./repro.sh all` 会自动补齐（危险动作会停下来报批）
2. 五个 yaml 变体在 `yaml/`，源码树重装后 `cp yaml/*.yaml $ORB/Examples/RGB-D/` 即可
3. 详细坑清单：技能目录 `references/01-build-pitfalls.md`、`references/02-network-sources.md`
