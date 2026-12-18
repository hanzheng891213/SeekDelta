# 资产、直接依赖与许可证注意事项

> 核实日期：2026-12-18（Asia/Shanghai）  
> 适用范围：**SeekDelta** 项目及其首版 AXIS-6R 6R 机械臂 3D 运动学仿真工作台。本文是工程侧的来源与许可证记录，不是法律意见。

## 1. 原创程序化模型、配色与界面声明

**本项目的机械臂外观、程序化几何、配色方案、界面布局与可视化样式不包含第三方模型或美术资源。**

- **模型**：基座、连杆、关节、夹爪、TCP、坐标轴、目标标记以及工作台、料箱、传送带、工件、障碍物、作业区域等首版可见几何，由项目代码以 Three.js 的内置原始几何体、扩展几何、线/点及材质程序化组合生成；外观尺寸由本项目自己的参数表驱动，不加载任何厂商或开源仓库提供的 `.glb`、`.gltf`、`.fbx`、`.obj`、`.stl`、`.dae`、URDF mesh 等模型文件。实际使用 `BoxGeometry`、`CylinderGeometry`、`TorusGeometry`、`RingGeometry`、`PlaneGeometry`、`ConeGeometry`、`OctahedronGeometry`、`RoundedBoxGeometry`、`ExtrudeGeometry`、`TubeGeometry` 与 Canvas 2D 生成的标签/纹路贴图；这些是 Three.js 自带或自绘的运行时资源，不是外部模型资产。**首版未实现完整的连续碰撞检测，也未绘制碰撞胶囊体。**
- **配色与界面**：配色、材质、背景、灯光、排布、文案、图表与 3D 视口样式由本项目自行设计；不复用参考仓库的 logo、插图、图标、截图、机器人外观渲染或 README 图片，也不包含第三方付费素材。
- **模型来源边界**：没有使用 Universal Robots、Pinocchio、Robotics Toolbox、KDL、IKPy 或 THREE.IK 附带的机器人模型、网格、点云、贴图、测试图片或标志。UR 的 `meshes/` 更是明确未使用，见 [kinematics-sources.md](kinematics-sources.md) 第 5 节。
- **目录事实**：`references/` 只包含本项目的调研文档和清单，不打包任何第三方源码、3D 模型或图片。实际 Three.js 等 npm 包按各自许可证由 npm 正常安装，不属于“复制进参考目录”的活动。

若后续外观设计增加贴图、图标库、字体文件、生成式图片或外部模型，应在本文件追加来源、许可证与作者署名，不应继续沿用“全部原创程序化”的表述。

## 2. 当前直接 npm 依赖的许可证

以下为截至核实日从项目 `package.json` 读到的**全部直接依赖**（2 个 `dependencies` + 9 个 `devDependencies`）的名称、用途与许可证。按照任务约定，不在本参考页固定版本；实际版本以项目 `package.json`、`package-lock.json` 与已安装包的 `LICENSE` 为准。表中每项的许可证均与官方仓库许可证原文或 GitHub API/包元数据核对。

| npm 包 | 依赖类别 | 项目用途 | 许可证 | 许可证核实依据 |
| --- | --- | --- | --- | --- |
| `three` | dependencies | Three.js 渲染、场景图、三维数学与内置几何体 | MIT | [LICENSE](https://github.com/mrdoob/three.js/blob/dev/LICENSE) |
| `vue` | dependencies | Vue 3 前端界面框架 | MIT | [LICENSE](https://github.com/vuejs/core/blob/main/LICENSE) |
| `typescript` | devDependencies | TypeScript 编译器/类型系统 | Apache-2.0 | [LICENSE.txt](https://github.com/microsoft/TypeScript/blob/main/LICENSE.txt) |
| `vite` | devDependencies | 开发服务器与生产构建 | MIT | [LICENSE](https://github.com/vitejs/vite/blob/main/LICENSE) |
| `vitest` | devDependencies | 单元测试运行器 | MIT | [LICENSE](https://github.com/vitest-dev/vitest/blob/main/LICENSE) |
| `@vitejs/plugin-vue` | devDependencies | Vite 的 Vue 单文件组件插件 | MIT | [LICENSE](https://github.com/vitejs/vite-plugin-vue/blob/main/LICENSE) |
| `vue-tsc` | devDependencies | Vue 模板/脚本类型检查命令行工具 | MIT | [LICENSE](https://github.com/vuejs/language-tools/blob/master/LICENSE) |
| `tsx` | devDependencies | 在 Node.js 中直接运行 TypeScript 脚本 | MIT | [LICENSE](https://github.com/privatenumber/tsx/blob/master/LICENSE) |
| `playwright-core` | devDependencies | 开发期浏览器自动化核心库 | Apache-2.0 | [LICENSE](https://github.com/microsoft/playwright/blob/main/LICENSE) |
| `@types/node` | devDependencies | Node.js 的 TypeScript 类型声明 | MIT（DefinitelyTyped，各定义文件版权归贡献者） | [types/node 目录](https://github.com/DefinitelyTyped/DefinitelyTyped/tree/master/types/node)、[DefinitelyTyped LICENSE](https://github.com/DefinitelyTyped/DefinitelyTyped/blob/master/LICENSE) |
| `@types/three` | devDependencies | Three.js 的 TypeScript 类型声明 | MIT（DefinitelyTyped，各定义文件版权归贡献者） | [types/three 目录](https://github.com/DefinitelyTyped/DefinitelyTyped/tree/master/types/three)、[DefinitelyTyped LICENSE](https://github.com/DefinitelyTyped/DefinitelyTyped/blob/master/LICENSE) |

### 核对说明与限制

- 直接依赖的许可证均为宽松开源许可：MIT 或 Apache-2.0。当前直接依赖清单中**没有 GPL/LGPL 包**；KDL 的 LGPL-2.1-or-later 仅是“查阅过的概念参考”，不在 `package.json` 中。
- `playwright-core` 仅由开发期的浏览器走查脚本 `scripts/browser-walkthrough.mjs` 调用，驱动本机已有的 Microsoft Edge；项目未下载、未打包任何 Playwright 浏览器二进制。若未来分发时携带浏览器二进制，应另行核对对应条款。
- **传递依赖已按发布范围核对**：上表核实直接声明。2026-12-18 公开仓库前，另用 `npm ls --omit=dev --all --parseable` 核对生产依赖闭包的 25 个第三方包（含传递依赖）的 `package.json` `license` 字段和随包许可文件：全部为 MIT、ISC、BSD-2-Clause、BSD-3-Clause 或 Apache-2.0，无 GPL/AGPL/LGPL。版本、许可证清单与许可原文见 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)；完整安装树（86 个目录，含项目自身）另有 2 个 `lightningcss` 包为 MPL-2.0，仅用于开发构建，不在运行时闭包或本次第三方声明中。若单独分发构建产物，应随附 `THIRD_PARTY_NOTICES.md` 与 `LICENSE`；传递依赖或分发方式变化后须重新核对。
- 表中 “MIT（DefinitelyTyped）” 的仓库级 LICENSE 确实为 MIT，但每个 `.d.ts` 的具体版权归其贡献者。GitHub 对 DefinitelyTyped 仓库的自动 license 检测可能显示 `Other`，不能覆盖仓库 `LICENSE` 与包自身 `license` 字段的 MIT 声明；再分发类型声明时应保留相应版权与许可声明。

### 直接的许可证义务提醒

- **MIT**（Three.js、Vue、Vite、Vitest、插件、`tsx`、`vue-tsc`、DefinitelyTyped 类型等）：允许使用、复制、修改、合并、发布、分发、再许可及销售；复制或分发软件及实质部分时需保留版权声明与许可声明。Three.js 的实际使用应随发行物保留其 MIT 许可和版权声明。
- **Apache-2.0**（TypeScript、`playwright-core`）：允许商用和分发，但需按条款保留许可证与适用版权/NOTICE、说明修改文件，并受其专利条款约束。若发行包含这些组件，应由发布者提供对应许可文本与所需声明。
- 以上是常见义务的工程提示，不替代对实际发行方式的合规审查；以各依赖包随附的许可证原文为准。

## 3. 参考资料许可证的再使用边界

本节针对 [kinematics-sources.md](kinematics-sources.md) 的参考仓库。**除 three.js 是实际 npm 依赖外，其余参考仓库均为仅概念参考、未复制；未将它们的代码、模型或文档资产纳入构建产物。以下说明用于防止未来误用。**

| 参考 | 许可证 | 当前处理与后续注意 |
| --- | --- | --- |
| three.js | MIT | 当前实际 npm 依赖；正常使用需遵守 MIT 并保留版权/许可声明。不得把其附加示例或文档插图误当作项目原创内容。 |
| Robotics Toolbox for Python | MIT | 当前未安装/未复制。若未来复制其源码片段，应保留版权与许可声明并记录出处；其自带机器人模型/数据可能另有各自背景，不因工具箱 MIT 就自动当作本项目原创。 |
| Pinocchio | BSD-2-Clause | 当前未安装/未复制。若复制其源码，需保留版权、条件列表与免责声明，不得暗示原作者背书；其外部模型/依赖也不在本项目使用范围。 |
| Orocos KDL | LGPL-2.1-or-later | **当前未安装、未链接、未复制。** LGPL 对复制、修改、链接及再分发通常有源码获取、声明和许可证附带等义务；若未来改变技术路线引入 KDL，应先重新做合规评估，不能直接贴代码片段进 MIT/私有仓库。 |
| Universal Robots 描述包 | 混合：其他内容 BSD-3-Clause 或 Apache-2.0；UR8LONG/UR15/UR18/UR20/UR30 网格另受 UR 图形文档条款约束 | **当前未复制任何文件。** 其 README 明言相关图形文档条款不完全符合 OSI 开源定义；不得仅凭“GitHub 公开仓库”就把全部内容当作统一开源素材。特别是任何 UR 网格、URDF/xacro、图片、商标均不得进入本项目“原创程序化模型”目录；如确需复用其他内容必须逐文件核对。 |
| THREE.IK | MIT | 当前未安装/未复制。若未来采用代码需保留版权和许可声明；README 的 logo/artwork 另有作者，不在代码 MIT 声明覆盖的当然范围，本项目不使用。README 自述为 WIP/可能 breaking，也不构成生产技术选型依据。 |
| IKPy | Apache-2.0 | 当前未安装/未复制。若未来引入其代码或模型，应履行 Apache-2.0 的许可、修改声明、NOTICE/专利等条款，并分别核对示例或 `resources/` 中第三方数据的许可。 |
| 两篇论文（Wampler 1986；Nakamura & Hanafusa 1986） | 未核实到开放许可证，按受版权保护的学术文献处理 | 仅引用书目信息与公开摘要，不复制正文、图表、公式版面或 PDF；答辩材料引用时按学校格式标注。不得将论文表述为“开放获取代码”。 |

### 参考仓库中“整体开源”不等于“所有内容都可随便用”

1. **Universal Robots 是真实的风险样例**：根 README 已经声明部分网格受非 OSI 的图形文档条款约束，`ur_description/package.xml` 中也有单独 `<license file="...">` 条目；不能只看仓库主页的 badge 或默认分支就得出统一 BSD 结论。本项目采取了最简单的规避方式：**任何 UR 文件都不复制**。
2. **模型/图片可能不在主代码许可内**：RTB 的示例机器人、Pinocchio 依赖的模型/coal、IKPy 的 `resources/` 或 body models、THREE.IK 的 logo/README 图片等，都不因主库许可证就自动归本项目使用。本项目未采用它们。
3. **参考不等于引用**：如果论文或报告需要列“参考方案”，可列 Pinocchio、KDL、Robotics Toolbox、IKPy、THREE.IK；如果列“依赖/集成/使用”，只能列 Three.js（渲染）和项目自己实现的 FK/几何雅可比/DLS IK（以及实际用到的核心 npm 依赖），两者不要混写。

## 4. 变更时的最低检查清单

- [ ] 新增或复制任何第三方源码前：记录仓库 URL、具体文件、许可证、是否修改，并保留许可/版权声明；把该条目补进 [kinematics-sources.md](kinematics-sources.md) 或本文及 `sources.json`。
- [ ] 新增外部模型/贴图/图标/字体前：确认来源与许可证，记录作者与署名；不可将其放入“原创程序化模型”的表述。
- [ ] 变更 `package.json` 依赖后：以实际安装版本和 `node_modules/<pkg>/LICENSE` 重新核对，必要时刷新本文和 `sources.json`；对外发布前检查传递依赖并生成第三方声明。
- [ ] 引用论文前：只使用已实际核实的 DOI、作者、卷期页码；不要复用未核实的检索摘要中的括注或 DOI。
- [ ] 对外声明前：避免写“使用了 Pinocchio/KDL/IKPy/THREE.IK/Universal Robots 模型”；准确表述为“调研/概念参考；Three.js 用于渲染；FK、几何雅可比与 DLS IK 自主实现；模型与界面原创”。

## 5. 本项目自身许可证决策与发布核验（2026-12-18）

- **项目名与选择：** 项目正式名称为 **SeekDelta**。仓库 `LICENSE` 为 **Apache License 2.0**，`package.json` 与 `package-lock.json` 的 `license` 字段均为 `Apache-2.0`。项目原创源码、文档、程序化模型与配色可按 Apache-2.0 发布。
- **是否需要更换：不需要。** 理由：
  1. 生产依赖闭包共 25 个第三方包：21 个 MIT、1 个 Apache-2.0、1 个 BSD-2-Clause、1 个 BSD-3-Clause、1 个 ISC，全部为宽松许可，与 Apache-2.0 项目兼容；只需保留相应版权与许可声明。
  2. 完整安装树含 85 个第三方包（加项目自身 1 个）；其中 2 个 `lightningcss` 包为 MPL-2.0，是仅用于开发构建的文件级 Copyleft 工具，不进入运行时或项目源代码，不要求本项目改用 MPL-2.0。完整安装树无 GPL、AGPL 或 LGPL 包。
  3. 参考仓库中唯一的 LGPL-2.1-or-later 是 Orocos KDL，仅作概念参考，未安装、未链接、未复制；两篇论文仅作书目引用。两者均不构成本项目的 Copyleft 义务。
- **公开仓库配套：** 根 [LICENSE](../LICENSE) 保留 Apache-2.0 全文；[THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md) 记录 25 个生产依赖的版本、许可证与随包原文；`npm run notices` 可依据已安装的锁定版本重新生成。`dist/` 等构建产物如单独分发，应随附这两份文件；`node_modules/` 不提交。开发期 `playwright-core` 仍仅驱动本机已有 Edge，不下载或打包浏览器二进制。
- **边界：** 以上为 2026-12-18 对已安装版本与随包许可文件的工程核对，不是法律意见；依赖升级、引入新参考源码或改变分发方式后需重新核对。

## 6. 关联条目

- 导航与总声明：[README.md](README.md)
- 开源参考与论文的核实证据：[kinematics-sources.md](kinematics-sources.md)
- 机读记录：[sources.json](sources.json)。其中 `threejs` 同时标记为 `open-source-reference` 与 `npm-dependency`；其余直接依赖单列为 `npm-dependency` 条目，状态均为 `adopted-dependency`。
- 项目自身许可证全文：[LICENSE](../LICENSE)；第三方许可证清单与原文：[THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)。

## 7. 增量修订（2026-12-18）：浏览器刚体物理依赖

- 自物理交互增量起，项目新增直接生产依赖 **`cannon-es` 0.20.0，MIT**（浏览器内刚体物理求解）。该包许可证原文已随 `npm run notices` 校验并收录到 [THIRD_PARTY_NOTICES.md](../THIRD_PARTY_NOTICES.md)；未安装新的 GPL / AGPL / LGPL 依赖。
- 当前直接生产依赖为 **3 个**：`vue`、`three`、`cannon-es`；最新生产依赖闭包共 **26 个第三方包**（22 MIT、1 Apache-2.0、1 BSD-2-Clause、1 BSD-3-Clause、1 ISC），原第 2–4 节关于 25 个包 / 2 个直接生产依赖的计数为增量前快照，以本节与重新生成的第三方声明为准。
- 计算边界：`cannon-es` 与自研 FK / DLS-IK / 碰撞 / RRT 代码一样在访问者浏览器中本地执行；项目没有新增后台计算服务。Three.js 仍是唯一实际采用的运行时三维渲染开源依赖；`cannon-es` 是唯一新增的运行时物理开源依赖。
- 对外表述可写：“Three.js 用于三维渲染，cannon-es 用于浏览器内刚体物理；6R 参数模型、FK、几何雅可比与 DLS-IK、连杆 / 夹爪碰撞与确定性避障规划由本项目自主实现；Orocos KDL、Pinocchio、Robotics Toolbox、IKPy、THREE.IK 仅为概念参考。”
