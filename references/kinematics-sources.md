# 运动学开源参考与经典论文

> 核实日期：2026-12-18（Asia/Shanghai）。核实方式：`web_search` 发现候选，`web_fetch` 实际读取仓库主页、许可证原文/API 元数据与相关源码或官方示例；论文同时核对 DOI 落地页与 Crossref 元数据。以下只记录核实到的内容，不把“看过”写成“已采用”。

## 总览

| # | id | 参考 | 许可证（已核对原文） | 本项目实际状态 |
| --- | --- | --- | --- | --- |
| 1 | `threejs` | three.js | MIT | **实际采用**：npm 运行时依赖，用于渲染/场景图/数学与程序化几何 |
| 2 | `robotics-toolbox-python` | Robotics Toolbox for Python | MIT | 仅概念参考；未安装、未导入 |
| 3 | `pinocchio` | Pinocchio | BSD-2-Clause | 仅概念参考；未安装、未导入 |
| 4 | `orocos-kdl` | Orocos Kinematics and Dynamics Library (KDL) | LGPL-2.1-or-later | 仅概念参考；未安装、未链接 |
| 5 | `universal-robot-description` | ROS-Industrial Universal Robots 描述包 | 混合：其他内容 BSD-3-Clause 或 Apache-2.0；指定网格另受 UR 图形文档条款约束 | 仅概念参考；未复制 URDF、xacro、参数或任何网格 |
| 6 | `three-ik` | THREE.IK | MIT | 仅概念参考；未安装、未导入；算法路线不采用 |
| 7 | `ikpy` | IKPy | Apache-2.0 | 仅概念参考；未安装、未导入 |

补充的 2 条经典论文（均仅文献引用）：

| id | 文献 | DOI | 核实结果 |
| --- | --- | --- | --- |
| `wampler-1986-dls` | C. W. Wampler, “Manipulator Inverse Kinematic Solutions Based on Vector Formulations and Damped Least-Squares Methods” | [10.1109/TSMC.1986.289285](https://doi.org/10.1109/TSMC.1986.289285) | DOI 落地页 HTTP 200；Crossref 元数据 HTTP 200；题名、卷期页码一致 |
| `nakamura-hanafusa-1986` | Y. Nakamura, H. Hanafusa, “Inverse Kinematic Solutions With Singularity Robustness for Robot Manipulator Control” | [10.1115/1.3143764](https://doi.org/10.1115/1.3143764) | Crossref 元数据 HTTP 200，含题名、作者、卷期页码、摘要；出版社落地页本次未能由工具取回，已标注 |

---

## 1. three.js

- **仓库**：<https://github.com/mrdoob/three.js>
- **许可证**：[MIT](https://github.com/mrdoob/three.js/blob/dev/LICENSE)。实际读取的原文为 “The MIT License”，版权行是 `Copyright © 2010-2026 three.js authors`；GitHub API 的许可证元数据也为 `MIT`。
- **已核实可借鉴点**：
  - 官方 README 最小示例使用 `THREE.Scene`、`THREE.PerspectiveCamera`、`THREE.WebGLRenderer`、`THREE.BoxGeometry`、`THREE.Mesh`、`THREE.MeshNormalMaterial`，并通过 `renderer.setAnimationLoop(animate)` 驱动渲染。
  - 官方 [`src/geometries/`](https://github.com/mrdoob/three.js/tree/dev/src/geometries) 目录含 `BoxGeometry.js`、`CapsuleGeometry.js`、`CylinderGeometry.js`、`SphereGeometry.js`、`ConeGeometry.js`、`TorusGeometry.js`、`LatheGeometry.js` 等内置原始几何体。本项目首版实际使用 `BoxGeometry`、`CylinderGeometry`、`TorusGeometry`、`RingGeometry`、`PlaneGeometry`、`ConeGeometry`、`OctahedronGeometry`，以及扩展几何 `RoundedBoxGeometry` 与 `ExtrudeGeometry`；**未使用第三方模型，也未在本首版中实现胶囊体碰撞检测或碰撞示意几何**。
  - 官方 [`src/math/`](https://github.com/mrdoob/three.js/tree/dev/src/math) 目录含 `Matrix4.js`、`Quaternion.js`、`Vector3.js`、`Euler.js` 等，可作为渲染层的坐标变换与姿态表示基础。
- **本项目采用情况：实际采用，npm 运行时直接依赖。** 用于 Three.js 场景图、渲染、三维数学对象以及以参数生成的原始几何体/材质；机器人外观不走外部模型文件路线。具体调用与版本由项目源码及依赖清单决定，本文不写死版本。
- **边界（必须保持）**：
  - Three.js 只承担渲染与可视化层；逐节齐次变换 FK、几何雅可比与阻尼最小二乘 IK 是本项目自主实现的 TypeScript 运动学逻辑，不能写成由 Three.js 求解。
  - 不采用 `three-ik` 等第三方 IK 求解器，不引入第三方模型/纹理。Three.js 作为 npm 依赖按 MIT 正常使用；这不属于“复制参考仓库源码”。

## 2. Robotics Toolbox for Python

- **仓库**：<https://github.com/petercorke/robotics-toolbox-python>
- **许可证**：[MIT](https://github.com/petercorke/robotics-toolbox-python/blob/main/LICENSE)。许可证原文载明 `Copyright (c) 2020 Peter Corke (petercorke) and Jesse Haviland (jhavl)`；GitHub API 元数据为 `MIT`。
- **已核实可借鉴点**：
  - README 展示用 ETS/齐次变换表示串联机械臂、以 `robot.fkine(q)` 求末端位姿，并用 `robot.ik_LM(...)` / `robot.ikine_LM(...)` 做数值逆解。
  - 官方 [`src/roboticstoolbox/robot/RobotKinematics.py`](https://github.com/petercorke/robotics-toolbox-python/blob/main/src/roboticstoolbox/robot/RobotKinematics.py) 的源码文档给出：
    - `jacob0(q)` 是“在 start/base 坐标系表达的几何雅可比”，`jacobe(q)` 是在 end-effector 坐标系表达的几何雅可比；二者把末端空间速度写成平移 + 角速度的 6 维向量。
    - `ik_LM` 是 Levenberg–Marquardt 数值 IK；文档明确写出步长中由对角阻尼矩阵保证正定，可调 `k`（damping gain）、`method`（`chan` / `wampler` / `sugihara` 三种阻尼矩阵计算法）以及 `tol`、`ilimit`、`slimit`。
    - 结果 `IKSolution` 含 `q`、`success`、`iterations`、`searches`、`residual`；`joint_limits` 可拒绝违反关节限位的解，另有 `mask` 为笛卡尔各自由度赋权。
  - README 的 `ik_LM` 示例用回代 FK 展示目标位姿，并提供残差与迭代信息；这足以支撑“数值解要报告残差与迭代状态，而不是只返回一组角度”的设计。
- **可借鉴到本项目的点**：FK/雅可比/IK 的接口分层；分别定义基坐标系与末端坐标系雅可比，避免坐标系混用；IK 结果同时记录 `success`、迭代数、残差、搜索次数、终止原因；把关节限位与位姿残差分开检验；把 LM 的阻尼策略做成可比较选项而不是硬编码。
- **本项目采用情况：仅概念参考。未安装、未导入、未复制任何代码。** 也不采用其自带机器人模型、测试数据或示例资产；不把它列为技术栈依赖。

## 3. Pinocchio

- **仓库**：<https://github.com/stack-of-tasks/pinocchio>
- **许可证**：[BSD-2-Clause](https://github.com/stack-of-tasks/pinocchio/blob/devel/LICENSE)。原文首行为 “BSD 2-Clause License”，版权行含 CNRS 与 INRIA；GitHub API 元数据为 `BSD-2-Clause`。
- **已核实可借鉴点**：
  - README 将 forward kinematics 及其解析导数、URDF/SDF/MJCF 等描述格式列为主要特性；官方 `examples/` 还提供 `forwardKinematics`、`computeJointJacobian` 等用法。
  - 官方 [`include/pinocchio/algorithm/jacobian.hpp`](https://github.com/stack-of-tasks/pinocchio/blob/devel/include/pinocchio/algorithm/jacobian.hpp) 明确区分 `LOCAL`、`LOCAL_WORLD_ALIGNED`、`WORLD` 三种参考系，并注明 6D 向量顺序是**先三个线速度、后三个角速度**，同时说明 WORLD 下的“空间速度”与 LOCAL/LOCAL_WORLD_ALIGNED 的物理含义不同。
  - 官方 [`examples/inverse-kinematics.py`](https://github.com/stack-of-tasks/pinocchio/blob/devel/examples/inverse-kinematics.py) 是一个完整的迭代 IK 示例：先 `forwardKinematics`，在当前关节坐标系用 `log` 计算位姿误差，先判断残差范数是否小于阈值，再计算关节雅可比并做阻尼最小二乘更新；同时设有最大迭代次数和步长 `DT`，并在未收敛时明确打印警告。其更新核心是 `J.T · (J·J.T + damp·I)^-1 · err` 的形式（示例中 Jacobian 已经过 `Jlog6` 变换）。
- **可借鉴到本项目的点**：在文档与测试中固定“雅可比表达在哪个坐标系、线速度在前还是角速度在前”；平移误差（米）与姿态误差（弧度）量纲不同，应分别归一化/加权并报告；迭代 IK 以位姿残差范数为收敛判据，同时限制最大迭代次数；区分“未收敛”和“目标不可达/限位冲突”。官方示例的 `eps`、`IT_MAX`、`DT`、`damp` 只是演示值，**不能直接当成本项目的验收参数**。
- **本项目采用情况：仅概念参考。未安装、未编译、未导入、未复制代码。** Pinocchio 是 C++ 库并带 Python 绑定，与本项目纯 TypeScript 的自研求解器边界不同；其 `coal` 碰撞模块、示例机器人模型与可视化依赖也均未采用。

## 4. Orocos Kinematics and Dynamics Library（KDL）

- **仓库**：<https://github.com/orocos/orocos_kinematics_dynamics>
- **许可证**：**LGPL-2.1-or-later**。核实依据：
  - 仓库子目录 `orocos_kdl/package.xml` 明确声明 `<license>LGPL-2.1-or-later</license>`；
  - `orocos_kdl/src/chainiksolvervel_wdls.hpp`、`chainiksolverpos_lma.hpp` 的文件头写有 “either version 2.1 of the License, or (at your option) any later version”；
  - `orocos_kdl/COPYING` 是 GNU Lesser General Public License Version 2.1 的正文。
  - **核实注记**：GitHub API 在该仓库根返回 `license: null`，这只是因为许可证文件不在自动识别的位置，不能据此判断无许可证；上述子目录文件已实际读取并互证。
- **已核实可借鉴点**：
  - README 将 KDL 描述为 C++ 运动学/动力学库，包含刚体运动学结构及正/逆运动学求解器，并有 `python_orocos_kdl` 绑定。
  - `src/` 中实际存在分层的求解器文件：`chainfksolverpos_recursive`、`chainjnttojacsolver`、`chainiksolvervel_wdls`、`chainiksolvervel_pinv`、`chainiksolverpos_nr_jl`、`chainiksolverpos_lma` 等。
  - [`chainiksolvervel_wdls.hpp`](https://github.com/orocos/orocos_kinematics_dynamics/blob/master/orocos_kdl/src/chainiksolvervel_wdls.hpp) 说明 `ChainIkSolverVel_wdls` 是“加权伪逆 + 阻尼最小二乘（DLS）”的速度级 IK，使用 SVD；可设置关节空间权重 `setWeightJS`、任务空间权重 `setWeightTS`、`setLambda`、`setEps`；`CartToJnt` 有显式返回码，其中 `E_CONVERGE_PINV_SINGULAR` 表示收敛但伪逆病态；还提供 `getSigma`、`getNrZeroSigmas` 等奇异值诊断信息。
  - [`chainiksolverpos_lma.hpp`](https://github.com/orocos/orocos_kinematics_dynamics/blob/master/orocos_kdl/src/chainiksolverpos_lma.hpp) 说明 `ChainIkSolverPos_LMA` 是位置级 Levenberg–Marquardt 求解器，会自动调整阻尼，支持任务空间权重、`eps`、`maxiter`、`eps_joints`，并暴露 `lastNrOfIter`、`lastDifference`、`lastTransDiff`、`lastRotDiff`、`lastSV` 等诊断量。
- **可借鉴到本项目的点**：将 FK、雅可比、速度级 DLS、位置级迭代求解拆成清晰模块；在 DLS 中显式区分任务空间权重与关节权重；不要只报“收敛/不收敛”，还应对近奇异、迭代次数用尽、增量为零等状态给出可解释的诊断（对应返回码与奇异值信息）；可用 `eps_joints` 类停止条件避免在数值精度附近空转。
- **本项目采用情况：仅概念参考。** 未安装、未编译、未链接、未复制任何 KDL/PyKDL 代码或模型。由于 KDL 为 LGPL-2.1-or-later，若未来改变路线要复制其代码或链接其库，必须重新评估许可证义务；当前不存在这类引入。

## 5. ROS-Industrial Universal Robots 描述包

- **仓库**：<https://github.com/ros-industrial/universal_robot>（核实日默认分支为 `noetic-devel`）
- **许可证：混合，不能简写为单一开源许可证。**
  - 仓库 [README.md](https://github.com/ros-industrial/universal_robot/blob/noetic-devel/README.md) 的 License 段写明：UR8LONG、UR15、UR18、UR20、UR30 的网格属于 Universal Robots 的 “Graphical Documentation”，受其 “Terms and Conditions for use of Graphical Documentation” 约束，并明确说该条款 **不完全符合 OSI 的开源定义**；其余内容按 BSD-3-Clause 或 Apache-2.0 分别授权（原文 “All other content is licensed under the BSD-3-Clause license or Apache-2.0 respectively.”）。
  - `ur_description/LICENSE` 的实际内容是 BSD-3-Clause 正文；[`ur_description/package.xml`](https://github.com/ros-industrial/universal_robot/blob/noetic-devel/ur_description/package.xml) 声明 `<license>BSD</license>`，并另列出 `meshes/ur20`、`ur8long`、`ur15`、`ur18`、`ur30` 的 `LICENSE.txt` 为 Universal Robots 图形文档条款。
  - 因此本记录的 `license` 使用描述性混合文本，并在 `sources.json` 中标记 `spdx: "NOASSERTION"`；**不得**把整个仓库简单标成 BSD-3-Clause、Apache-2.0 或“可自由使用”。
- **已核实可借鉴点**：
  - `ur_description/package.xml` 将包描述为面向 UR3(e)、UR5(e)、UR7e、UR10(e)、UR12e、UR16e、UR8 Long、UR15、UR18、UR20、UR30 的 URDF 描述。
  - [`ur_description/`](https://github.com/ros-industrial/universal_robot/tree/noetic-devel/ur_description) 分有 [`urdf/`](https://github.com/ros-industrial/universal_robot/tree/noetic-devel/ur_description/urdf)（`ur.xacro` 与各型号的 `ur5.xacro`、`ur5e.xacro` 等）、`config/`（各型号配置目录）、`meshes/`、`launch/` 与 `tests/`；即把机构描述、参数配置、可视网格和验证分开组织。
  - 可用来理解工业 6R 描述的文档结构：每个关节的父/子连杆、关节轴、限位、视觉/碰撞几何与名义运动学参数应分别记录、可追溯；这对本项目自行编写 6R 参数表与坐标约定说明有参考价值。
- **本项目采用情况：仅概念参考。未安装、未加载任何 ROS 包，未复制或使用任何 URDF/xacro、YAML 参数、网格文件、图片或型号参数数值。** 本项目外观必须由 Three.js 内置几何体程序化生成，不得改用该仓库的 `meshes/`。概念参考不触发该仓库的资产使用；但若以后要复用任何文件，须逐文件核对上述混合许可（特别是网格条款），不能仅凭根 README 或仓库主页判断。

## 6. THREE.IK（npm 包名 `three-ik`）

- **仓库**：<https://github.com/jsantell/THREE.IK>
- **许可证**：[MIT](https://github.com/jsantell/THREE.IK/blob/master/LICENSE)，原文版权行 `Copyright © 2018 Jordan Santell`；GitHub API 元数据为 `MIT`。
- **已核实可借鉴点**：
  - README 明确说明这是 three.js 的逆运动学库，支持多链、多 effector，采用 **FABRIK** 迭代求解器和球关节约束；它把 `THREE.Bone` 包装为 `IKJoint`，通过 `IKChain`、`IK`、`IKHelper` 组织求解和可视化。示例还展示了可约束、可可视化的链式结构。
  - README 同时标注 **work in progress / request for feedback**，并说明会有 breaking changes、仍存在轴向对齐与约束等开放问题。
- **可借鉴到本项目的点**：把“关节链数据结构、目标 effector、约束、辅助显示”分层的 Three.js 集成思路；也提供了一个重要反例——常见的 Three.js IK 小库走 FABRIK/关节约束路线，并不等同于本项目要求的“几何雅可比 + 阻尼最小二乘”数值 IK。
- **本项目采用情况：仅概念参考，未安装 `three-ik`、未导入、未复制代码或 README 图片/Logo（其 Logo 由 Caitlyn Crites 创作，不在本项目使用范围内）。** 本项目 6R 的 DLS IK 需要基于自实现的几何雅可比、位姿误差、关节限位与确定性停止条件，不采用 FABRIK 求解器；不将其列为项目依赖。

## 7. IKPy

- **仓库**：<https://github.com/Phylliade/ikpy>
- **许可证**：[Apache-2.0](https://github.com/Phylliade/ikpy/blob/master/LICENSE)。实际读取到 Apache License Version 2.0 全文附录；GitHub API 元数据为 `Apache-2.0`，README 的引用信息也写 `license = {Apache-2.0}`。
- **已核实可借鉴点**：
  - README 说明 IKPy 可对位置、姿态或二者同时求解；运动链可来自 DH、URDF、MJCF、BVH 或自定义表示；纯 Python，默认以 `scipy.optimize.least_squares` 做数值优化，也可选其他 optimizer。当目标无精确解时返回“最近配置”，需自行检查残差。
  - 关节边界来自链节 limits；`initial_position` 可指定初始构型，也可给整数/字典触发多起点（带 `seed`）；`inverse_kinematics_trajectory_frame` 支持沿插值轨迹逐帧热启动，并提醒每步检查 `target_error` 残差；README 指出单次求解可能跳到离种子最近的其他解支，`joint_motion_weight` 可把本步解拉向前一步以改善轨迹连续性。
  - README 提醒优化器是局部的、可能落入不佳的局部极小值，并给出多起点方案；这说明一次数值优化失败不应直接当成几何不可达。
- **可借鉴到本项目的点**：IK 测试矩阵可按“位置 / 姿态 / 位置+姿态”“常规 / 限位附近 / 近奇异 / 明显超界”组织；多起点要有固定 seed 和可追踪记录；连续直线轨迹应采用上一采样解热启动并逐点检查残差；应单独记录不可达与数值未收敛，不要用强行迭代直到“看起来到达”掩盖残差。
- **本项目采用情况：仅概念参考，未安装 `ikpy` 或其 SciPy/JAX 依赖，未导入、未复制代码。** 它属于 Python 生态，不与本项目的 TypeScript 核心共用运行时代码；仅把其文档中的测试组织、残差与热启动注意事项作为设计检查项。

---

## 经典论文（2 条，仅定义与理论背景）

### A. Wampler (1986)：阻尼最小二乘逆运动学

- **书目信息**：Charles W. Wampler, “Manipulator Inverse Kinematic Solutions Based on Vector Formulations and Damped Least-Squares Methods”, *IEEE Transactions on Systems, Man, and Cybernetics*, Vol. 16, No. 1, pp. 93–101, January 1986.
- **DOI**：[10.1109/TSMC.1986.289285](https://doi.org/10.1109/TSMC.1986.289285)
- **已核实**：
  - `web_fetch` 访问 DOI 落地页返回 HTTP 200，显示上述题名、卷期、页码和摘要。
  - `web_fetch` 访问 [Crossref 元数据](https://api.crossref.org/works/10.1109/TSMC.1986.289285) 返回 HTTP 200；题名、作者、期刊、16(1)、93–101 一致。
  - 摘要说明：将精确逆问题重构为 damped least-squares 问题，在解的误差与解的大小之间取得平衡，从而在奇异构型附近仍给出可用结果。
- **在本项目中的用途：仅理论引用。** 用来说明 DLS 的动机和目标函数中阻尼项的来源，支撑自主实现的阻尼策略与近奇异测试设计；未复制论文正文、公式排版或图表，不声称使用了论文作者提供的代码。
- **避错记录**：检索时曾出现候选 DOI `10.1109/TSMC.1986.289278`；经 [Crossref 核实](https://api.crossref.org/works/10.1109/TSMC.1986.289278) 该 DOI 对应另一篇无关的检索系统论文（Maron 等，pp. 21–28），**不是 Wampler**，因此本目录不采用它。
- **许可**：未核实到开放许可证；按受版权保护的学术出版物处理，只引用书目信息和摘要。

### B. Nakamura & Hanafusa (1986)：奇异性鲁棒逆解（SR-inverse）

- **书目信息**：Yoshihiko Nakamura and Hideo Hanafusa, “Inverse Kinematic Solutions With Singularity Robustness for Robot Manipulator Control”, *Journal of Dynamic Systems, Measurement, and Control*, Vol. 108, No. 3, pp. 163–171, September 1986.
- **DOI**：[10.1115/1.3143764](https://doi.org/10.1115/1.3143764)
- **已核实与访问限制**：
  - [Crossref 元数据](https://api.crossref.org/works/10.1115/1.3143764) HTTP 200：题名、作者、期刊、108(3)、163–171 一致，含摘要。
  - `web_search` 同时返回了 ASME 官方的 [文章页面](https://asmedigitalcollection.asme.org/dynamicsystems/article-abstract/108/3/163/425826/Inverse-Kinematic-Solutions-With-Singularity)，题名、作者、期刊与页码一致。
  - 本次 `web_fetch` 直接抓取 `https://doi.org/10.1115/1.3143764` 未成功（工具返回 HTTP 404），因此**不声称已直接读取出版社落地页全文**；书目存在性及元数据以 Crossref API 为准。
  - 摘要说明其提出 “singularity robust inverse (SR-inverse)”，作为雅可比伪逆的替代方案，在奇异点或其邻域内给出接近期望笛卡尔轨迹的关节运动。
- **在本项目中的用途：仅理论引用。** 用来说明奇异附近单纯伪逆失效，以及以修正逆/正则化替代单纯伪逆、在近奇异时以近似轨迹换取可行关节运动的思路；作为“近奇异目标应记录条件、阻尼大小与残差，而不是归因于几何不可达”的概念依据。未复制算法实现、正文或图表。
- **许可**：未核实到开放许可证；仅引用书目信息和公开摘要，不转载全文或图表。

---

## 最后核对

- 7 个开源仓库中，只有 `threejs` 是运行时直接依赖；其余 6 个没有出现在项目依赖清单中，也没有进入构建产物。
- 论文条目只有元数据和摘要被阅读，未获取或转载全文；Nakamura & Hanafusa 的出版社落地页访问限制已明示。
- 回到 [README.md](README.md) 查看资料使用声明与 `sources.json` 字段约定；依赖与资产边界见 [asset-and-license-notes.md](asset-and-license-notes.md)。
