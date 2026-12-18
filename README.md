# SeekDelta · 机械臂运动方案变更影响分析与回归验证系统

> **项目名称：** SeekDelta。**首版工作台：** AXIS-6R（0.1.0），是用户指定先行交付的可运行 6R 3D 运动学仿真平台。  
> **论文题目：**《基于 Three.js 的机械臂运动方案变更影响分析与回归验证系统的设计与实现》。  
> **本项目许可证：** [Apache License 2.0](LICENSE)。  
> 首版不代表 V1.0 或后续阶段已经验收。

![SeekDelta 首版工作台 AXIS-6R 蓝图界面](assets/seekdelta-axis-6r-blueprint.png)

> `AGENTS.md` 与 `docs/` 是本地协作与规划材料，已列入 `.gitignore`，不随公开仓库发布；下文提及这些路径时均指本地工作区。

## 首版能做什么

- **一套真实可回放的 6R 抓取—放置作业单元**：原创程序化机械臂（6 个转动关节与平行夹爪）、工作台、物料箱、传送带、工件、固定障碍物、目标点、作业区域与底座坐标系，共 9 类对象。
- **运动学闭环**：逐节齐次变换 FK → 几何雅可比 → 位置与姿态联合阻尼最小二乘 IK；显示真实残差、迭代次数、种子序号，并区分几何不可达与数值未收敛；失败不改变当前机械臂姿态。
- **可复现的搬运演示**：10 条结构化指令（4 条 `MoveJ`、4 条 `MoveL`、2 条夹爪动作），预编译为 519 个离散样本、10.10 s；支持播放/暂停、0.5×/1×/2×、时间轴点击/拖拽/键盘定位、复位，以及随工件状态变化的 3D 搬运。
- **工程化交互**：6 个关节滑块 + 数值输入；取件/放置/越障高位 IK 预设；对象图层显隐；ISO/FRONT/TOP 视角；坐标轴与 TCP 轨迹叠加；实时 TCP 位置/姿态遥测。
- **目录配色方案的完整应用**：直接复用 `css/theme-blueprint.css` 与 `css/theme-paper.css`；默认深色蓝图，可即时切换纸面，3D 材质、标签、警示斜纹、传送带纹与光照同步更新。
- **可复查交付**：21 项 Vitest 单测、浏览器 12 步走查 67 项断言，以及 16 张截图和验收记录（本地 `docs/` 留档，不随公开仓库发布）；公开仓库保留可运行源码、测试、参考资料与许可证声明。

首版的明确边界（无连续碰撞检测、无工作空间点云、无方案编辑/持久化等）见本地 `docs/首版平台说明.md`。

## 快速开始

已在本机 Windows 11、Node.js **v26.15.0**、npm **11.21.3** 下验证。

```powershell
npm ci
npm run dev
# 打开 http://127.0.0.1:5690/
```

其他命令：

```powershell
npm test            # Vitest，3 个文件 21 项
npm run typecheck   # vue-tsc --noEmit
npm run build       # 类型检查 + Vite 生产构建 -> dist/
npm run verify      # npm test && npm run build
npm run preview     # 预览 dist/，默认 http://127.0.0.1:5691/
npm run notices     # 根据已安装的生产依赖重新生成 THIRD_PARTY_NOTICES.md
```

浏览器自动走查（会启动本机 Edge，不下载浏览器）：

```powershell
# 先在另一个终端保持 npm run preview 运行
$env:APP_URL = 'http://127.0.0.1:5691/'     # 固定预览端口；也可覆盖为实际地址
npm run test:browser                        # Playwright Core + 本机 Microsoft Edge
```

默认端口集中在 [vite.config.ts](vite.config.ts)：开发服务 `5690`、生产预览 `5691`，均只监听 `127.0.0.1` 并启用 `strictPort`（端口被占用时明确报错，不会静默改用其他端口）。需要临时更换端口时，用 `npm run dev -- --port 5692`（或 `npm run preview -- --port 5692`），走查时把 `APP_URL` 设为对应地址。

脚本默认查找 `C:/Program Files (x86)/Microsoft/Edge/Application/msedge.exe`；路径不同可用 `$env:BROWSER_PATH` 指定。截图与 JSON 默认写入 `test-results/visual` 与 `test-results/browser-walkthrough.json`；本次验收证据留档在本地 `docs/验收记录/证据/首版仿真平台/`（不随公开仓库发布）。未做移动端专门适配，桌面推荐 **1440×900 及以上**（1366×768 可运行，左右侧栏需内部纵向滚动）。

## 交互速查

| 操作 | 效果 |
| --- | --- |
| 底部播放按钮 / 复位 | 执行或暂停预置任务；复位回 00.00 s、安全位与料箱内工件 |
| 时间轴点击、拖动或 `←/→/Home/End` | 跳转到任意模拟时间，按已编译样本读取位姿与工件状态 |
| 0.5× / 1× / 2× | 改变回放速率，不改变预编译轨迹 |
| 左侧场景对象行 | 切换机械臂、夹爪、工作台、料箱、传送带、工件、障碍物、目标点、作业区域的 3D 显示 |
| 左侧六关节滑块 / 数值 | 手动点动；越界输入钳位到关节限位；自动进入 MANUAL 并停止自动播放 |
| “安全位” | 手动回到默认安全位 `[6, −16, 78, 0, −142, 0]°` |
| 右侧 X/Y/Z/YAW 滑块 / 数值 | 编辑基座系工具朝下目标位姿（m/°），“求解并应用”执行 DLS-IK |
| 取件位 / 放置位 / 越障高位 | 自动填入预设目标并立即求解；失败时显示原因且保持当前姿态 |
| ISO / FRONT / TOP | 相机视角预设；左键旋转、右键平移、滚轮缩放，用户拖拽会接管相机 |
| 坐标轴 / 轨迹 | 叠加基座坐标系或完整预计算 TCP 轨迹 |
| 顶栏 蓝图 / 纸面 | 切换两套目录配色 |

## 模型与算法摘要

- 世界系 Y-up（X 右、Y 上、Z 前）；核心单位为 m、rad、s，界面角度为 °；TCP 读数与目标输入均在基座系。
- 关节局部轴 **Y–Z–Z–X–Z–X**；`F_i = F_{i−1} · T(offset_i) · R(axis_i, q_i)`，`TCP = F_6 · T([0.115,0,0])`。详细数表与限位见本地 `docs/首版平台说明.md` 第 3 节。
- IK：`(JᵀWJ + λ²I)Δq = JᵀWe`；位置权重 1、姿态权重 0.38、阻尼 0.025、单步限幅与步长回溯；收敛阈值 0.5 mm 与 0.002 rad。求解细节见本地 `docs/首版平台说明.md` 第 4 节。
- 预置序列：MoveJ 使用三次平滑标量 `u²(3−2u)`；MoveL 位置线性 + 姿态四元数球面插值并逐帧连续逆解。实测 MoveL 最大位置误差 0.0817 mm、最大姿态误差 0.00366°，无编译警告。
- 运动学、场景、序列均为纯 TypeScript 模块（只借用 `three` 的纯数学类），不依赖 Vue 或 Three.js 渲染对象；界面按时间读取已计算样本。

## 目录地图

```text
assets/                       README 使用的公开预览图
css/                          原始 theme-blueprint.css / theme-paper.css 配色 token（直接引用）
references/                    opensource 参考、论文 DOI、许可证原文出处与采用边界（英文目录）
src/domain/                    robot.ts / cell.ts / motion.ts / math.ts：可序列化数据与配置
src/simulation/                kinematics.ts / sequence.ts / preset.ts：FK、IK、连续逆解、离散回放
src/rendering/                 WorkcellScene.ts / robotRig.ts / workcellObjects.ts / palette 等
src/composables/useWorkcell.ts 回放、手动、IK、主题、图层与设备状态
src/components/                Vue 界面组件（顶栏、对象、关节、3D 舞台、检查器、时间轴）
tests/                         Vitest：kinematics 10 / sequence 9 / cell 2
scripts/                       Edge 12 步走查脚本 / 第三方许可证声明生成脚本
package.json / package-lock.json / vite.config.ts / vitest.config.ts / LICENSE / THIRD_PARTY_NOTICES.md

本地协作材料（已列入 .gitignore，不随公开仓库发布）：
AGENTS.md                      每次会话自动加载的极小路由（仅指向按需文档）
docs/README.md                 按需文档导航；项目状态、协作规则、技术说明、阶段计划与验收记录
docs/项目状态.md                唯一动态真源：当前阶段、门禁、范围调整
docs/首版平台说明.md            参数表、坐标、算法、场景、交互、验证与首版边界
docs/验收记录/首版仿真平台.md    首版范围验证的实际命令、结果、截图与未验证范围
```

## 验证与证据

- **2026-12-18 最终验证：** `npm ci` 退出 0（85 包、0 漏洞）；`npm run verify` 退出 0（21/21 测试、类型检查、构建成功）；浏览器走查 12 步、67 项断言、16 张截图全部通过，无未捕获异常与应用 console 错误。
- 关键实测：初始与完成状态、手动点动、取件/放置 IK 残差、超界目标诊断、工件状态、对象显隐、主题切换与 1366/1440/1920 布局均在本地 `docs/验收记录/首版仿真平台.md` 中逐条列出；原始结果见本地 `docs/验收记录/证据/首版仿真平台/browser-walkthrough.json`。
- 已知工程提示：Vite 主 JS chunk 约 754 kB，超过 500 kB 提示线；首版未做代码分割，保留为后续优化项。
- 未做/未验证：连续碰撞检测、工作空间采样、近奇异系统化数值验收、真实 GPU 帧率、Firefox/Safari、完整移动端与屏幕阅读器走查。不要把首版范围通过写成 V0.1/V1.0 阶段通过。

## 开源参考与许可证

- **本项目自身许可证：[Apache License 2.0](LICENSE)。本轮复核结论：无需更换。** 生产依赖闭包全部为宽松许可（MIT、ISC、BSD-2-Clause、BSD-3-Clause、Apache-2.0），没有 GPL/AGPL/LGPL 运行时依赖；仅作概念参考的 Orocos KDL（LGPL-2.1-or-later）未被安装、链接或复制，不构成本项目的 Copyleft 义务。开发期工具中的 MPL-2.0 组件不随运行时分发，也不改变本项目许可证。
- **第三方声明：[THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md)** 列出 25 个生产依赖（含传递依赖）的版本、许可证及随包原文；`npm run notices` 可依据已安装依赖重新生成。
- 入口：[references/README.md](references/README.md)（英文目录；含 7 个开源仓库、2 篇经典论文、11 个直接 npm 依赖的许可证核实）。
- 逐条来源与可借鉴点：[kinematics-sources.md](references/kinematics-sources.md)；模型/配色原创声明与依赖许可：[asset-and-license-notes.md](references/asset-and-license-notes.md)；机读清单：[sources.json](references/sources.json)。
- 准确表述：**Three.js（MIT）是唯一实际采用的运行时三维开源依赖**；6R 外观、场景几何、界面、标签与配色实现为本项目原创。Robotics Toolbox for Python、Pinocchio、Orocos KDL、Universal Robots 描述包、THREE.IK、IKPy 只作概念参考，未安装、未导入、未复制；两篇论文仅理论引用。未使用任何第三方模型、网格或美术资产。

## 本地协作文档

- `AGENTS.md` 与 `docs/` 是本地协作与规划材料，已列入 `.gitignore`，**不随公开仓库发布**。公开仓库的项目说明以本 README、[references/README.md](references/README.md) 与 [THIRD_PARTY_NOTICES.md](THIRD_PARTY_NOTICES.md) 为准。
- 本地工作区仍按需阅读 `docs/README.md`；当前阶段与范围调整在本地 `docs/项目状态.md`，稳定技术基线在本地 `docs/实施方案.md`，首版实现细节与证据在本地 `docs/首版平台说明.md` 与 `docs/验收记录/`。

## 当前阶段与路线

当前仍为 **V0.1 · 技术预研（进行中，尚未验收）**：首版是用户指定的先行交付，不等同于阶段通过。后续按 V0.1 计划补齐碰撞与采样边界、近奇异/限位 IK 诊断、工作空间采样和统一执行入口，再评审 V1.0。长期路线为：

```text
V0.1 技术预研 → V1.0 基础仿真 → V2.0 运动方案编辑 → V3.0 差异分析
  → V4.0 自动化回归验证（保底） → V5.0 变更影响分析与异常溯源（主线） → 发布与答辩
  → 可选：V6.0 差分调试
```

各阶段原始规划与验收约定仍保存在本地 `docs/阶段路线图.md`、`docs/阶段计划/` 与 `docs/项目状态.md`（不随公开仓库发布）。
