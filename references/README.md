# References：设计参考、来源核实与许可证边界

> 核实日期：2026-12-18（Asia/Shanghai）  
> 服务范围：首版「6R 机械臂 3D 运动学仿真平台」与 V0.1 技术预研  
> 本目录只保存调研记录和来源清单，不保存第三方源码、模型、网格、贴图或美术资源。

## 阅读前先明确

**本项目声明：下列资料仅作设计参考；除按各自许可证正常安装、使用的 npm 依赖外，未复制第三方参考仓库的源码，也未使用任何第三方模型或美术资产。** 机器人外观、程序化几何、配色方案、界面布局与 3D 可视化样式由本项目自行设计和生成。

本目录中的“参考”不等于“依赖”：

- **实际采用**：`three` 是通过 npm 安装的运行时依赖，用于 Three.js 的场景图、渲染、三维数学与内置程序化几何；本项目不采用第三方 IK 求解库。
- **仅概念参考**：Robotics Toolbox for Python、Pinocchio、Orocos KDL、THREE.IK、IKPy 均未安装、未导入、未复制代码；Universal Robots 描述包只用于理解 URDF/xacro 描述结构，未复制任何文件、模型或参数表。
- **仅文献引用**：两篇 1986 年论文只提供阻尼最小二乘／近奇异数值 IK 的理论背景，不转载全文、图表。

## 目录导航

| 文件 | 内容 | 什么时候看 |
| --- | --- | --- |
| [kinematics-sources.md](kinematics-sources.md) | 7 个开源仓库 + 2 篇经典论文；逐条列出仓库 URL、许可证证据、核实到的可借鉴点、本项目采用边界 | 写技术选型、论文相关工作、算法说明或做代码评审时 |
| [asset-and-license-notes.md](asset-and-license-notes.md) | 原创程序化模型/配色/界面声明、直接 npm 依赖许可证表、混合许可证与再分发注意事项 | 审阅资源来源、依赖变更或准备交付/答辩材料时 |
| [sources.json](sources.json) | 机器可读来源清单；包含 7 条开源参考、2 条论文、10 条其他直接 npm 依赖（共 19 条；`three.js` 条目同时标记为 npm 依赖，不重复计数） | 自动汇总、引用检查或生成 bibliography 时 |

## 一眼看清

| id | 名称 | 许可证 | 用途与本项目实际状态 |
| --- | --- | --- | --- |
| `threejs` | three.js | MIT | 渲染、场景图、数学对象与程序化几何；**实际采用**：npm 运行时依赖 |
| `robotics-toolbox-python` | Robotics Toolbox for Python | MIT | LM 数值 IK、几何雅可比与结果字段参考；仅概念参考，未安装/导入 |
| `pinocchio` | Pinocchio | BSD-2-Clause | 雅可比参考系与官方 CLIK 示例参考；仅概念参考，未安装/导入 |
| `orocos-kdl` | Orocos Kinematics and Dynamics Library (KDL) | LGPL-2.1-or-later | 分层求解器、加权 DLS 与诊断参考；仅概念参考，未安装/链接 |
| `universal-robot-description` | ROS-Industrial Universal Robots 描述包 | 混合（`NOASSERTION`）：其余内容分别按 BSD-3-Clause 或 Apache-2.0；指定网格另受 UR 图形文档条款约束 | URDF/xacro 描述结构参考；仅概念参考，未复制任何 URDF、xacro、参数或网格 |
| `three-ik` | THREE.IK | MIT | Three.js IK 的链/约束集成对照（FABRIK）；仅概念参考，未安装/导入，算法路线不采用 |
| `ikpy` | IKPy | Apache-2.0 | 多起点、轨迹热启动与残差检查参考；仅概念参考，未安装/导入 |
| `wampler-1986-dls` | Wampler (1986), DLS 逆运动学 | 未核实到开放许可证；仅书目引用 | DLS 的理论背景；仅文献引用 |
| `nakamura-hanafusa-1986` | Nakamura & Hanafusa (1986), 奇异性鲁棒逆解 | 未核实到开放许可证；仅书目引用 | 近奇异 SR-inverse 理论背景；仅文献引用 |

**结论：7 个开源仓库中只有 three.js 是实际采用的依赖；另外 6 个均为概念参考。** 两篇论文不构成代码或数据依赖。`sources.json` 中另 10 条是 [asset-and-license-notes.md](asset-and-license-notes.md) 所列的其他直接 npm 依赖（Vue、TypeScript、Vite、Vitest 及开发辅助包），状态均为 `adopted-dependency`，它们不属于运动学参考。

**本项目自身许可证：SeekDelta 以 [Apache License 2.0](../LICENSE) 发布，经 2026-12-18 复核无需更换。** 生产依赖闭包 25 个第三方包全部为宽松许可（MIT、ISC、BSD-2-Clause、BSD-3-Clause、Apache-2.0），无 GPL/AGPL/LGPL 运行时依赖；仅概念参考的 Orocos KDL（LGPL-2.1-or-later）未安装、未链接、未复制。逐包版本与许可原文见 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)，决策依据见 [asset-and-license-notes.md](asset-and-license-notes.md) 第 5 节。

## 核实方法与证据口径

1. 先用 `web_search` 找到候选，再用 `web_fetch` **实际读取**仓库主页、许可证文件、官方源码/文档页以及已声明依赖的相关页面；关键许可证同时由 GitHub API 元数据或包清单交叉核对。列出的许可证以核实日读取的原文为准，不按记忆填写。
2. 许可证证据以仓库中的许可证文本或包清单为准。例如 KDL 采用 `orocos_kdl/package.xml` 的 `LGPL-2.1-or-later` 与其源码头、`COPYING` 原文互证；Universal Robots 包含混合许可，不能用一个 SPDX 标识概括。
3. 对 Universal Robots 的网格许可作了单独标记：仓库 README 明说相关 UR 图形文档条款“不完全符合 OSI 的开源定义”。本项目不采用这些网格，详见 [asset-and-license-notes.md](asset-and-license-notes.md)。
4. 论文 DOI 用 DOI 落地页与 Crossref 元数据核实。其中 Nakamura & Hanafusa 的出版社落地页在本次 `web_fetch` 中未能取回；其题名、作者、卷期、页码、摘要已由 Crossref API HTTP 200 的元数据确认，并另有 `web_search` 返回的 ASME 页面佐证。这一访问限制已在 [kinematics-sources.md](kinematics-sources.md) 与 `sources.json` 中明确标注，不声称直接读取了出版社页面。
5. 以上是截至核实日的来源快照，不是法律意见；仓库默认分支和许可证页面以后可能变化，正式发布前应重新核对实际使用版本及随包许可证文件。

## `sources.json` 字段约定

顶层是 JSON 数组，每条均含任务要求的 `id`、`name`、`url`、`license`、`use`、`usage`，并附有机读辅助字段：

- `use`：在本项目中拟借鉴或使用的具体内容（中文说明）。
- `usage`：实际采用状态枚举，取值只能是：
  - `adopted-dependency`：按 npm 正常安装的直接依赖（含 three.js，以及开发工具）；不代表复制了其源码。
  - `concept-only`：仅阅读参考，未安装、未导入、未链接、未复制。
  - `citation-only`：仅引用论文的理论与书目信息。
- `kinds`：`open-source-reference`、`classic-paper`、`npm-dependency` 的数组；`threejs` 同时是开源参考与 npm 运行时依赖，因此标为 `["open-source-reference","npm-dependency"]`。
- `usageDetail`：采用边界的中文说明；`licenseEvidence`：实际读取的许可证或许可元数据 URL；`verifiedOn`：核实日期。
- npm 依赖条目另带 `dependencyType`（`dependencies` 或 `devDependencies`）；`threejs` 的 npm 包名由 `npmPackage: "three"` 给出。
- 论文条目额外带 `doi`、`verifiedVia`、`accessNote`。

## 与项目写作的衔接

推荐在技术选型、开题/论文或答辩材料中使用如下准确表述：

> 前端使用 Three.js 作为三维渲染与数学基础；6R 机械臂的逐节齐次变换正运动学、几何雅可比与阻尼最小二乘逆运动学由本项目自主实现。Robotics Toolbox for Python、Pinocchio、Orocos KDL、IKPy、THREE.IK 与 Universal Robots 描述包仅作为设计调研和概念对照，不构成本系统的运行依赖；机器人外观与界面未使用上述仓库的模型或美术资产。

不要把概念参考写成“集成了 Pinocchio/KDL/Robotics Toolbox”，也不要将 Universal Robots 描述包中的模型称为本项目的程序化原创模型。资源与依赖的更完整边界见 [asset-and-license-notes.md](asset-and-license-notes.md)。
