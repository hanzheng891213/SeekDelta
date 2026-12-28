import { describe, expect, it } from 'vitest'
import { createInitialWorkcellState, getCellForState, yawQuaternion } from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad, type Pose, type Quat, type Vec3 } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import {
  MOTION_PLAN_FORMAT,
  type MotionPlan,
  type MotionPlanCommand,
  type MotionPlanMoveJCommand,
  type MotionPlanMoveLCommand,
  type TeachPoint,
} from '../src/domain/motionPlan'
import {
  applyPlanEdit,
  copyPlanAsNew,
  createPlanEditorState,
  deriveNewPlanId,
  validatePlanDraft,
  type PlanEdit,
} from '../src/domain/motionPlanEditor'
import {
  addPlanEntry,
  createPlanLibrary,
  findPlanEntry,
  planFingerprint,
  setBaselinePlan,
  setWorkingPlan,
  type PlanLibraryState,
  type PlanTaskBinding,
} from '../src/domain/planLibrary'
import {
  ensureWaypointIds,
  insertTeachPointsAsMoveJWaypoints,
  teachPointFromJog,
} from '../src/domain/teachPoints'
import type { CompiledSequence } from '../src/domain/motion'
import { compileMotionPlan } from '../src/simulation/motionPlanCompiler'
import { planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import { buildTaskBinding, reviewPlanAgainstScenario, type ReviewPlanOutput } from '../src/simulation/planReview'
import type { SimulationScenario } from '../src/simulation/simulate'
import { solveIK } from '../src/simulation/kinematics'

/**
 * V2.0-7 业务验收案例 7（同场景对照）的 Node 级真实证据。
 *
 * 固定 AXIS_6R、默认 WORKCELL（P-01 正放于料箱）、同一显式初态 / 目标 / 采样配置；
 * RRT 种子为 planner 固定种子 0x5eed6a1b（无外部随机源），同输入重算得到同一方案。
 *
 * - A：默认正放完整方案，由真实 `planWorkcellMotionPlan` 生成 → `reviewPlanAgainstScenario` 通过。
 * - B：由 A 另建（新方案 ID、source=manual、方案库 parentId=A.id），只做三处静态手改：
 *   1) 抓取位置：step-02（以及随后的竖直抬升起点 step-04）targetPose 的 X +15 mm；
 *   2) 抬升高度：step-04 targetPose 的 Y −80 mm（抓取点之上 0.13975 m → 0.05975 m），
 *      并把 step-05 的首个显式路点同步为修改后 step-04 的真实编译末态关节（只做 IK/编译，不找路）；
 *   3) 显式途经点：在 step-06 的起点 / 终点之间插入示教点 tp-case7-via-01（关节角手写常量）。
 *   三处修改都只写方案数据；B 的复核只走 review → simulate → compileMotionPlan + validateCompiledSequence，
 *   不调用 planner，不重新找路。
 * - 单参数对照 E1/E2/E2b/E3：分别只做上述一处修改，用来实测每处修改各自的影响（不预设归因）。
 * - M：独立保留的手动已知碰撞完整方案，由 A 另建并仅手改 step-10 回程 `targetJoints` 为“下压”姿态
 *   的 IK 解、去掉该指令显式路点。全程不由 planner 重新找路。
 * - Mplace：独立保留的手动已知放置碰撞完整方案，由 A 另建并仅静态下移 step-07 放置下降
 *   targetPose.Y 60 mm；全程不由 planner 重新找路，碰撞出现在 place 阶段（carry / afterRelease）。
 *
 * 范围声明：本文件只提供 Node（真实 planner / simulate / review）级证据，不是浏览器 / UI 证据。
 * 抓取位置只改方案目标，不改工件实际位姿；验证器按方案携带的固定夹持变换判定夹持物，
 * 不校验“夹爪是否真的夹住工件”，相关局限见测试断言与运行记录。
 */

const GRASP_SHIFT_X_M = 0.015
const LIFT_DELTA_M = -0.08
const LIFT_DELTA_NEAR_ZERO_M = -0.14
const VIA_TEACH_POINT_ID = 'tp-case7-via-01'
/** 手工示教的下探途经点（度）——明显低于 step-05 / step-06 两端姿态，用来构造显式绕行。 */
const VIA_JOINTS_DEG = [0, 0, -45, 0, -55, 0.04] as const
const VIA_JOINTS = VIA_JOINTS_DEG.map((value) => degToRad(value))
const MANUAL_COLLISION_PLAN_ID = 'case7-manual-known-collision'
const MANUAL_PLACE_COLLISION_PLAN_ID = 'case7-manual-place-collision'
const COMPARISON_PLAN_ID = 'pick-place-dynamic-v2'

// 本次实测值（2026-12-25，AXIS_6R / WORKCELL 默认正放 / 默认采样 0.02 s）——用于断言真实结果未被改写。
const A_PLAN_ID = 'pick-place-dynamic'
const A_FINGERPRINT = '57d64007f9bbce1d'
const A_CANDIDATE_ID = 'candidate:auto-planner:a65347ba75cfe81e'
const A_SAMPLES = 431
const A_DURATION = 8.354319847783056
const B_FINGERPRINT = '1ca076e6bd35968d'
const B_CANDIDATE_ID = 'candidate:manual:710b32f5ac0780bd'
const B_SAMPLES = 421
const B_DURATION = 8.140262821099627
const B_VIOLATIONS = 21
const B_BEFOREGRIP_VIOLATIONS = 7
const B_CARRY_VIOLATIONS = 14
const B_BEFOREGRIP_SAMPLES = [149, 150, 151, 152, 153, 154, 155]
const B_EVENTS = 10
const M_FINGERPRINT = '77c4324c15c29c96'
const M_CANDIDATE_ID = 'candidate:manual:aa1636f4ae9cf572'
const M_SAMPLES = 489
const M_DURATION = 9.509449929005243
const M_PLACE_FINGERPRINT = '6a179df92acbfbb5'
const M_PLACE_SAMPLES = 469
/** 三个单参数对照的实测指纹 / 候选 ID（由本文件的名称、描述与编辑值确定；用于防漂移）。 */
const E1_FINGERPRINT = 'f81bce7fb92ac120'
const E1_CANDIDATE_ID = 'candidate:manual:c51fca41a9dbe4bd'
const E1_SAMPLES = 432
const E1_DURATION = 8.367778674726216
const E2_FINGERPRINT = '023423c3a54ac4d1'
const E2_CANDIDATE_ID = 'candidate:manual:be31b64c7f70ecb8'
const E2_SAMPLES = 410
const E2_DURATION = 7.9308818456107435
const E2B_FINGERPRINT = '6f26354fefc33c29'
const E2B_CANDIDATE_ID = 'candidate:manual:4ba8fa3cd2f4d26b'
const E2B_SAMPLES = 410
const E2B_DURATION = 7.9308818456107435
const E3_FINGERPRINT = '86acae56f8156c11'
const E3_CANDIDATE_ID = 'candidate:manual:a13328057670a062'
const E3_SAMPLES = 442
const E3_DURATION = 8.558877860121003
/** 降抬升高度后 step-04 的真实编译末态关节（度），同时写入 step-05 首路点。 */
const B_LIFT_ANCHOR_DEG = [39.198301, 22.084058, -74.834251, 0.000132, -37.240245, -0.832064]

interface FixedSetup {
  cell: ReturnType<typeof getCellForState>
  target: { position: Vec3; quaternion: Quat }
  scenario: SimulationScenario
  request: PlanRequest
  binding: PlanTaskBinding
}

function buildFixedSetup(): FixedSetup {
  const state = createInitialWorkcellState(WORKCELL)
  const cell = getCellForState(WORKCELL, state)
  const rest = getWorkpieceRestPose(cell).placed
  const target = {
    position: [...rest] as Vec3,
    quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as Quat,
  }
  const scenario: SimulationScenario = {
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId!,
    target,
  }
  const home = AXIS_6R.homeJointsDeg.map(degToRad)
  const request: PlanRequest = {
    robot: AXIS_6R,
    cell,
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    activeWorkpieceId: state.activeWorkpieceId!,
    target,
    startJoints: home,
    homeJoints: home,
  }
  return { cell, target, scenario, request, binding: buildTaskBinding(AXIS_6R, scenario) }
}

function review(plan: MotionPlan, setup: FixedSetup): ReviewPlanOutput {
  return reviewPlanAgainstScenario({ plan, robot: AXIS_6R, scenario: setup.scenario, binding: setup.binding })
}

function commandById(plan: MotionPlan, id: string): MotionPlanCommand {
  const found = plan.commands.find((command) => command.id === id)
  if (!found) throw new Error(`方案 ${plan.id} 缺少指令 ${id}`)
  return found
}

function moveJ(plan: MotionPlan, id: string): MotionPlanMoveJCommand {
  const command = commandById(plan, id)
  if (command.kind !== 'MoveJ') throw new Error(`指令 ${id} 不是 MoveJ`)
  return command
}

function moveL(plan: MotionPlan, id: string): MotionPlanMoveLCommand {
  const command = commandById(plan, id)
  if (command.kind !== 'MoveL') throw new Error(`指令 ${id} 不是 MoveL`)
  return command
}

function clonePlan<T extends MotionPlan>(plan: T): T {
  return JSON.parse(JSON.stringify(plan)) as T
}

interface VariantSpec {
  id: string
  name: string
  description: string
  grasp: boolean
  liftDeltaM: number | null
  via: boolean
}

interface VariantBuild {
  plan: MotionPlan
  /** 修改后 step-04 经真实编译器求得的末态关节（同时写入 step-05 首个路点）；未改抬升时为 null。 */
  liftAnchorJoints: number[] | null
  viaTeachPoint: TeachPoint | null
}

/**
 * 由基线方案另建一个版本并（按 spec）静态手改。全部编辑经 `motionPlanEditor` 的撤销式编辑 API；
 * 显式途经点经 `teachPointFromJog` + `insertTeachPointsAsMoveJWaypoints` 转换。
 * 不调用 planner；唯一计算是“修改后抬升终点的真实编译（连续 IK）”以便同步 step-05 首路点。
 */
function buildVariant(source: MotionPlan, spec: VariantSpec, setup: FixedSetup): VariantBuild {
  const sourceSnapshot = JSON.stringify(source)
  const ensured = ensureWaypointIds(source)
  if (JSON.stringify(source) !== sourceSnapshot) throw new Error('ensureWaypointIds 不应改写基线方案')
  const draft = copyPlanAsNew(ensured, {
    id: spec.id,
    name: spec.name,
    description: spec.description,
    source: 'manual',
  })
  let state = createPlanEditorState(draft, AXIS_6R.dof)
  const apply = (edit: PlanEdit): void => {
    const outcome = applyPlanEdit(state, edit)
    if (outcome.error) throw new Error(`V2.0-7 案例 7 编辑失败：${outcome.error}`)
    state = outcome.state
  }

  if (spec.grasp) {
    // 抓取位置：step-02 的抓取目标 X +15 mm；step-04（夹持垂直抬升）的同 X 起点随之平移，保持竖直抬升。
    const graspPose = moveL(state.plan, 'step-02').targetPose
    apply({
      type: 'update-command',
      id: 'step-02',
      patch: {
        targetPose: {
          position: [graspPose.position[0] + GRASP_SHIFT_X_M, graspPose.position[1], graspPose.position[2]] as Vec3,
          quaternion: [...graspPose.quaternion] as Quat,
        },
      },
    })
    const liftPose = moveL(state.plan, 'step-04').targetPose
    apply({
      type: 'update-command',
      id: 'step-04',
      patch: {
        targetPose: {
          position: [liftPose.position[0] + GRASP_SHIFT_X_M, liftPose.position[1], liftPose.position[2]] as Vec3,
          quaternion: [...liftPose.quaternion] as Quat,
        },
      },
    })
  }

  let liftAnchorJoints: number[] | null = null
  if (spec.liftDeltaM !== null) {
    const liftPose = moveL(state.plan, 'step-04').targetPose
    apply({
      type: 'update-command',
      id: 'step-04',
      patch: {
        targetPose: {
          position: [liftPose.position[0], liftPose.position[1] + spec.liftDeltaM, liftPose.position[2]] as Vec3,
          quaternion: [...liftPose.quaternion] as Quat,
        },
      },
    })
    // 真实编译器从 grasp 末态连续 IK 解出新的抬升终点；只取真实解同步下一段 MoveJ 的首路点，不搜索路径。
    const interim = compileMotionPlan(state.plan, { robot: AXIS_6R, cell: setup.cell })
    if (!interim.ok) throw new Error(`抬升高度修改后 interim 编译失败（${interim.failure.stage ?? '?'}）`)
    const liftedStep = interim.sequence.steps.find((step) => step.spec.id === 'step-04')
    if (!liftedStep) throw new Error('interim 编译结果缺少 step-04')
    liftAnchorJoints = [...liftedStep.endJoint]
    const step05 = moveJ(state.plan, 'step-05')
    if (!step05.waypoints || step05.waypoints.length !== 2) throw new Error('step-05 应恰有 2 个显式路点（抬升位 → 转运位）')
    const waypoints = step05.waypoints.map((point) => [...point])
    waypoints[0] = [...liftedStep.endJoint]
    apply({ type: 'update-command', id: 'step-05', patch: { waypoints } })
  }

  let viaTeachPoint: TeachPoint | null = null
  if (spec.via) {
    const point = teachPointFromJog({
      id: VIA_TEACH_POINT_ID,
      name: '显式下探途经点（人工手改）',
      joints: [...VIA_JOINTS],
      phase: 'transport',
      rawInput: {
        case: 'V2.0-7-7',
        change: 'explicit-via',
        origin: 'manual-hand-edited',
        jointsDeg: VIA_JOINTS_DEG.join(','),
      },
    })
    apply({ type: 'teach-add', point })
    // 显式把示教点转换为 step-06 的关节路点（插在终点之前，waypoints / waypointIds 同步增长）。
    const converted = insertTeachPointsAsMoveJWaypoints(state.plan, 'step-06', [VIA_TEACH_POINT_ID])
    if (converted.error) throw new Error(`显式示教点转换失败：${converted.error}`)
    apply({ type: 'replace-plan', plan: converted.plan, reason: `示教点 ${VIA_TEACH_POINT_ID} → step-06 关节路点` })
    viaTeachPoint = state.plan.teachPoints?.find((item) => item.id === VIA_TEACH_POINT_ID) ?? null
  }

  const issues = validatePlanDraft(state.plan, { dof: AXIS_6R.dof })
  if (issues.length > 0) throw new Error(`对照版本结构校验失败：${issues[0]?.path} ${issues[0]?.message}`)
  return { plan: state.plan, liftAnchorJoints, viaTeachPoint }
}

interface ManualCollisionBuild {
  plan: MotionPlan
  buriedPose: Pose
  ikJoints: number[]
}

/**
 * 手动已知碰撞方案：由 A 另建（新方案 ID、source=manual），仅静态手改 step-10 回程：
 * 用 solveIK 求“压向放置点一侧（X −50 mm、Y −60 mm）”姿态的关节解作为 step-10.targetJoints，
 * 并去掉该指令显式路点。手改结果整体编译后由 simulate 验证（不调用 planner，不重新找路）。
 */
function buildManualCollisionPlan(
  source: MotionPlan,
  baselineSequence: CompiledSequence,
  setup: FixedSetup,
): ManualCollisionBuild {
  const placeApproachStep = baselineSequence.steps.find((step) => step.spec.id === 'step-09')
  if (!placeApproachStep) throw new Error('基线轨迹缺少 step-09')
  const buriedPose: Pose = {
    position: [
      setup.target.position[0] - 0.05,
      setup.target.position[1] - 0.06,
      setup.target.position[2],
    ] as Vec3,
    quaternion: [...setup.target.quaternion] as Quat,
  }
  const ik = solveIK(AXIS_6R, buriedPose, {
    seeds: [placeApproachStep.endJoint],
    maxIterations: 180,
    positionTolerance: 5e-4,
    orientationTolerance: 2e-3,
  })
  if (ik.status !== 'solved' || !ik.joints) throw new Error('手动下压姿态未得到 IK 解')
  const plan = copyPlanAsNew(source, {
    id: MANUAL_COLLISION_PLAN_ID,
    name: '手动已知碰撞方案 M（手改 step-10 回程下压）',
    description: '由基线 A 另建；仅静态手改 step-10 的 targetJoints 为下压姿态 IK 解并去掉该指令显式路点；不调用规划器。',
    source: 'manual',
  })
  const last = moveJ(plan, 'step-10')
  last.targetJoints = [...ik.joints]
  delete last.waypoints
  delete last.waypointIds
  return { plan, buriedPose, ikJoints: [...ik.joints] }
}

interface ManualPlaceCollisionBuild {
  plan: MotionPlan
  loweredPlacePose: Pose
}

/**
 * 手动已知放置碰撞方案：由 A 另建（新方案 ID、source=manual），仅静态把 step-07
 * 放置下降的 targetPose.Y 下移 60 mm（其余 9 条指令逐位不变），不调用 planner。
 * 真实复核应得到完整候选、validation failed，且违反发生在 place 阶段（carry / afterRelease）。
 */
function buildManualPlaceCollisionPlan(source: MotionPlan): ManualPlaceCollisionBuild {
  const plan = copyPlanAsNew(source, {
    id: MANUAL_PLACE_COLLISION_PLAN_ID,
    name: '手动已知放置碰撞方案 Mplace（仅静态下移 step-07 60 mm）',
    description:
      '由基线 A 另建；仅静态把 step-07（垂直下降放料）targetPose.Y 下移 60 mm；不调用规划器、不重新找路。',
    source: 'manual',
  })
  const descent = moveL(plan, 'step-07')
  const original = descent.targetPose
  const loweredPlacePose: Pose = {
    position: [original.position[0], original.position[1] - 0.06, original.position[2]] as Vec3,
    quaternion: [...original.quaternion] as Quat,
  }
  descent.targetPose = loweredPlacePose
  return { plan, loweredPlacePose }
}

function buildPlanLibrary(
  setup: FixedSetup,
  planA: MotionPlan,
  planB: MotionPlan,
  planM: MotionPlan,
): PlanLibraryState {
  let library = createPlanLibrary()
  library = addPlanEntry(library, {
    id: planA.id,
    plan: planA,
    parentId: null,
    origin: 'auto-planner',
    note: 'V2.0-7 案例 7 基线 A（默认正放，真实 planner 生成）',
    taskBinding: setup.binding,
    createdSeq: 1,
    passed: true,
    passedSeq: 1,
  })
  library = addPlanEntry(library, {
    id: planB.id,
    plan: planB,
    parentId: planA.id,
    origin: 'manual',
    note: '同场景对照 B：由 A 另建，手改抓取位置 / 抬升高度 / step-06 显式途经点 tp-case7-via-01',
    taskBinding: setup.binding,
    createdSeq: 2,
    passed: false,
    passedSeq: null,
  })
  library = addPlanEntry(library, {
    id: planM.id,
    plan: planM,
    parentId: planA.id,
    origin: 'manual',
    note: '手动已知碰撞方案 M：由 A 另建，仅静态手改 step-10 回程 targetJoints 并去掉路点',
    taskBinding: setup.binding,
    createdSeq: 3,
    passed: false,
    passedSeq: null,
  })
  library = setBaselinePlan(library, planA.id)
  library = setWorkingPlan(library, planB.id)
  return library
}

interface ComparisonContext {
  setup: FixedSetup
  planA: MotionPlan
  planAReplanned: MotionPlan
  planASnapshot: string
  reviewA: ReviewPlanOutput
  reviewAReloaded: ReviewPlanOutput
  buildB: VariantBuild
  planBRebuilt: VariantBuild
  reviewB: ReviewPlanOutput
  reviewBReloaded: ReviewPlanOutput
  buildM: ManualCollisionBuild
  planM: MotionPlan
  reviewM: ReviewPlanOutput
  reviewMReloaded: ReviewPlanOutput
  buildMPlace: ManualPlaceCollisionBuild
  planMPlace: MotionPlan
  reviewMPlace: ReviewPlanOutput
  reviewMPlaceReloaded: ReviewPlanOutput
  edit1: { build: VariantBuild; review: ReviewPlanOutput }
  edit2: { build: VariantBuild; review: ReviewPlanOutput }
  edit2NearZero: { build: VariantBuild; review: ReviewPlanOutput }
  edit3: { build: VariantBuild; review: ReviewPlanOutput }
  library: PlanLibraryState
}

let cachedContext: ComparisonContext | null = null

function getContext(): ComparisonContext {
  if (cachedContext) return cachedContext
  const setup = buildFixedSetup()

  // 同一输入、同一固定种子：真实 planner 连续运行两次。
  const plannedA = planWorkcellMotionPlan(setup.request)
  const plannedAReplanned = planWorkcellMotionPlan(setup.request)
  if (!plannedA.ok) throw new Error(`基线规划失败：${plannedA.error.code} ${plannedA.error.detail}`)
  if (!plannedAReplanned.ok) throw new Error(`基线重算失败：${plannedAReplanned.error.code}`)
  const planA = plannedA.plan
  const planAReplanned = plannedAReplanned.plan
  const planASnapshot = JSON.stringify(planA)

  const reviewA = review(planA, setup)
  const reviewAReloaded = review(clonePlan(planA), setup)
  const sequenceA = reviewA.evaluation.candidate.sequence
  if (!sequenceA) throw new Error('基线复核未得到完整候选序列')

  const comparisonId = deriveNewPlanId([planA.id], planA.id)
  const specB: VariantSpec = {
    id: comparisonId,
    name: '同场景对照 B（抓取位置 +15 mm / 抬升高度 0.06 m / step-06 显式下探途经点）',
    description:
      'V2.0-7 案例 7：由基线 A 另建并静态手改三处（step-02/step-04 抓取位置 X +15 mm；step-04 抬升高度 0.13975→0.05975 m 且 step-05 首路点同步；step-06 插入示教点 tp-case7-via-01）。',
    grasp: true,
    liftDeltaM: LIFT_DELTA_M,
    via: true,
  }
  const buildB = buildVariant(planA, specB, setup)
  // 同输入重算：从 JSON 往返后的 A 再构建一次 B，指纹 / 内容必须一致。
  const planBRebuilt = buildVariant(clonePlan(planA), specB, setup)
  const reviewB = review(buildB.plan, setup)
  const reviewBReloaded = review(clonePlan(buildB.plan), setup)

  const buildM = buildManualCollisionPlan(planA, sequenceA, setup)
  const reviewM = review(buildM.plan, setup)
  const reviewMReloaded = review(clonePlan(buildM.plan), setup)
  const buildMPlace = buildManualPlaceCollisionPlan(planA)
  const reviewMPlace = review(buildMPlace.plan, setup)
  const reviewMPlaceReloaded = review(clonePlan(buildMPlace.plan), setup)

  const edit1: VariantSpec = {
    id: 'case7-edit1-grasp-only',
    name: '单参数对照 E1（仅抓取位置 +15 mm）',
    description: '仅把 step-02（抓取）与 step-04（抬升起点）的 targetPose.X +0.015 m；抬升高度与途经点保持基线。',
    grasp: true,
    liftDeltaM: null,
    via: false,
  }
  const edit2: VariantSpec = {
    id: 'case7-edit2-lift-only',
    name: '单参数对照 E2（仅抬升高度 −80 mm）',
    description: '仅把 step-04 的 targetPose.Y −0.08 m 并把 step-05 首路点同步为新抬升末态；抓取位置与途经点保持基线。',
    grasp: false,
    liftDeltaM: LIFT_DELTA_M,
    via: false,
  }
  const edit2NearZero: VariantSpec = {
    id: 'case7-edit2b-lift-near-zero',
    name: '单参数对照 E2b（仅抬升高度 −140 mm，接近 0 m）',
    description: '仅把 step-04 的 targetPose.Y −0.14 m（抓取点之上约 0 m）并把 step-05 首路点同步为新抬升末态。',
    grasp: false,
    liftDeltaM: LIFT_DELTA_NEAR_ZERO_M,
    via: false,
  }
  const edit3: VariantSpec = {
    id: 'case7-edit3-via-only',
    name: '单参数对照 E3（仅 step-06 显式下探途经点）',
    description: '仅在 step-06 插入示教点 tp-case7-via-01；抓取位置与抬升高度保持基线。',
    grasp: false,
    liftDeltaM: null,
    via: true,
  }
  const buildEdit1 = buildVariant(planA, edit1, setup)
  const buildEdit2 = buildVariant(planA, edit2, setup)
  const buildEdit2NearZero = buildVariant(planA, edit2NearZero, setup)
  const buildEdit3 = buildVariant(planA, edit3, setup)

  const library = buildPlanLibrary(setup, planA, buildB.plan, buildM.plan)

  cachedContext = {
    setup,
    planA,
    planAReplanned,
    planASnapshot,
    reviewA,
    reviewAReloaded,
    buildB,
    planBRebuilt,
    reviewB,
    reviewBReloaded,
    buildM,
    planM: buildM.plan,
    reviewM,
    reviewMReloaded,
    buildMPlace,
    planMPlace: buildMPlace.plan,
    reviewMPlace,
    reviewMPlaceReloaded,
    edit1: { build: buildEdit1, review: review(buildEdit1.plan, setup) },
    edit2: { build: buildEdit2, review: review(buildEdit2.plan, setup) },
    edit2NearZero: { build: buildEdit2NearZero, review: review(buildEdit2NearZero.plan, setup) },
    edit3: { build: buildEdit3, review: review(buildEdit3.plan, setup) },
    library,
  }
  return cachedContext
}

function collisionSummary(plan: MotionPlan, output: ReviewPlanOutput): Record<string, unknown> {
  const violations = output.evaluation.validation.violations
  const breakdown: Record<string, number> = {}
  for (const violation of violations) {
    const key = `${violation.validationPhase}|${violation.stepId}|${violation.source}×${violation.targetId}`
    breakdown[key] = (breakdown[key] ?? 0) + 1
  }
  return {
    planId: plan.id,
    fingerprint: planFingerprint(plan),
    generation: output.evaluation.candidate.generation,
    validation: output.evaluation.validation.status,
    permit: output.evaluation.permit.normalExecution,
    candidateId: output.evaluation.candidate.id,
    samples: output.evaluation.candidate.sequence?.samples.length ?? null,
    duration: output.evaluation.candidate.sequence?.duration ?? null,
    violations: violations.length,
    events: output.evaluation.validation.events.length,
    breakdown,
  }
}

describe('V2.0-7 案例 7：同场景对照（AXIS_6R / 默认正放 / 固定初态与目标）', () => {
  it('基线 A：同输入两次规划指纹一致；JSON 往返后指纹 / 候选 / 样本 / 事件 / 结论一致，整体通过 permit=true', () => {
    const ctx = getContext()
    const { setup, planA, planAReplanned, reviewA, reviewAReloaded } = ctx
    expect(planA.format).toBe(MOTION_PLAN_FORMAT)
    expect(planA.id).toBe(A_PLAN_ID)
    expect(planA.source).toBe('auto-planner')
    expect(planA.robotId).toBe(AXIS_6R.id)
    expect(planA.sampleInterval).toBe(0.02)
    expect(planA.initialJoints).toEqual(AXIS_6R.homeJointsDeg.map((value) => degToRad(value)))
    expect(planA.homeJoints).toEqual(AXIS_6R.homeJointsDeg.map((value) => degToRad(value)))
    expect(planA.workpieceId).toBe('P-01')
    expect(planA.commands.map((command) => command.id)).toEqual([
      'step-01', 'step-02', 'step-03', 'step-04', 'step-05',
      'step-06', 'step-07', 'step-08', 'step-09', 'step-10',
    ])
    expect(planA.commands.map((command) => `${command.kind}:${command.phase}`)).toEqual([
      'MoveJ:approach', 'MoveL:approach', 'Gripper:grasp', 'MoveL:grasp', 'MoveJ:transport',
      'MoveJ:transport', 'MoveL:place', 'Gripper:place', 'MoveL:place', 'MoveJ:return',
    ])
    // 固定场景 / 配置：工件位于料箱底、目标为默认放置位（世界系）。
    expect(setup.target.position).toEqual(getWorkpieceRestPose(setup.cell).placed)
    expect(setup.target.position[1]).toBeCloseTo(0.86 + 0.052 / 2, 12)
    expect(setup.request.activeWorkpieceId).toBe('P-01')

    // 同输入重算：JSON 逐位一致 + 指纹一致。
    expect(JSON.stringify(planAReplanned)).toBe(JSON.stringify(planA))
    expect(planFingerprint(planAReplanned)).toBe(planFingerprint(planA))
    expect(planFingerprint(planA)).toBe(A_FINGERPRINT)

    // JSON 往返：身份 / 指纹不变，重载后复核。
    const reloaded = clonePlan(planA)
    expect(JSON.stringify(reloaded)).toBe(JSON.stringify(planA))
    expect(planFingerprint(reloaded)).toBe(A_FINGERPRINT)
    expect(reloaded.id).toBe(A_PLAN_ID)

    // 基线 A/S0：真实复核完整通过、无违规、无事件、正常许可。
    expect(reviewA.evaluation.candidate.generation).toBe('complete')
    expect(reviewA.evaluation.validation.status).toBe('passed')
    expect(reviewA.evaluation.permit.normalExecution).toBe(true)
    expect(reviewA.evaluation.validation.violations).toEqual([])
    expect(reviewA.evaluation.validation.events).toEqual([])
    expect(reviewA.evaluation.issues).toEqual([])
    expect(reviewA.mismatch.match).toBe(true)
    const sequenceA = reviewA.evaluation.candidate.sequence
    expect(sequenceA).not.toBeNull()
    expect(sequenceA?.samples.length).toBe(A_SAMPLES)
    expect(sequenceA?.duration).toBeCloseTo(A_DURATION, 9)
    expect(reviewA.evaluation.candidate.id).toBe(A_CANDIDATE_ID)
    expect(reviewA.evaluation.candidate.source).toBe('auto-planner')

    // JSON 往返重载后的复核：候选 / 样本 / 事件 / 违规 / 许可与重载前一致。
    expect(reviewAReloaded.evaluation.candidate.generation).toBe('complete')
    expect(reviewAReloaded.evaluation.validation.status).toBe('passed')
    expect(reviewAReloaded.evaluation.permit.normalExecution).toBe(true)
    expect(reviewAReloaded.evaluation.candidate.id).toBe(A_CANDIDATE_ID)
    expect(JSON.stringify(reviewAReloaded.evaluation.candidate.sequence?.samples)).toBe(
      JSON.stringify(sequenceA?.samples),
    )
    expect(reviewAReloaded.evaluation.validation.violations).toEqual(reviewA.evaluation.validation.violations)
    expect(reviewAReloaded.evaluation.validation.events).toEqual(reviewA.evaluation.validation.events)
    expect(reviewAReloaded.evaluation.validation.status).toBe(reviewA.evaluation.validation.status)
    expect(reviewAReloaded.evaluation.permit).toEqual(reviewA.evaluation.permit)
    console.info('[V2.0-7 案例 7] 基线 A：', JSON.stringify(collisionSummary(planA, reviewA)))
  }, 300000)

  it('由 A 另建对照 B 并实际修改三处：原值/新值/稳定 ID、方案 ID 与父版本关系、显式途经点与示教点均落实', () => {
    const ctx = getContext()
    const { planA, buildB, planBRebuilt, library, planASnapshot } = ctx
    const planB = buildB.plan

    // 基线 A 未被编辑改写（原方案对象 / JSON 逐位不变）。
    expect(JSON.stringify(planA)).toBe(planASnapshot)
    expect(planFingerprint(planA)).toBe(A_FINGERPRINT)

    // 版本方案 ID 不同、来源与父版本关系清楚（方案库记录 parentId / origin）。
    expect(planB.id).toBe(COMPARISON_PLAN_ID)
    expect(planB.id).toBe(deriveNewPlanId([planA.id], planA.id))
    expect(planB.id).not.toBe(planA.id)
    expect(planB.source).toBe('manual')
    expect(planB.initialJoints).toEqual(planA.initialJoints)
    expect(planB.homeJoints).toEqual(planA.homeJoints)
    expect(planB.sampleInterval).toBe(planA.sampleInterval)
    expect(planB.robotId).toBe(planA.robotId)
    expect(planB.sampleInterval).toBe(0.02)
    expect(planB.commands.map((command) => command.id)).toEqual(planA.commands.map((command) => command.id))
    expect(planB.format).toBe(MOTION_PLAN_FORMAT)
    expect(planB.workpieceId).toBe('P-01')
    expect(validatePlanDraft(planB, { dof: AXIS_6R.dof })).toEqual([])

    expect(findPlanEntry(library, planA.id)).not.toBeNull()
    expect(findPlanEntry(library, planB.id)).not.toBeNull()
    expect(findPlanEntry(library, planB.id)?.parentId).toBe(planA.id)
    expect(findPlanEntry(library, planB.id)?.origin).toBe('manual')
    expect(findPlanEntry(library, planA.id)?.parentId).toBeNull()
    expect(findPlanEntry(library, planA.id)?.origin).toBe('auto-planner')
    expect(library.baselineId).toBe(planA.id)
    expect(library.workingId).toBe(planB.id)

    // 同输入重算：由 JSON 往返后的 A 重建同一 B → 指纹 / 内容一致（所有编辑确定、无随机源）。
    expect(planFingerprint(planBRebuilt.plan)).toBe(planFingerprint(planB))
    expect(JSON.stringify(planBRebuilt.plan)).toBe(JSON.stringify(planB))
    expect(planBRebuilt.liftAnchorJoints).toEqual(buildB.liftAnchorJoints)
    expect(planFingerprint(planB)).not.toBe(A_FINGERPRINT)
    expect(planFingerprint(planB)).toBe(B_FINGERPRINT)

    // ---- 修改 1：抓取位置（稳定指令 ID step-02；随后的竖直抬升起点 step-04 同步 X 平移）----
    const graspBefore = moveL(planA, 'step-02')
    const graspAfter = moveL(planB, 'step-02')
    expect(graspBefore.kind).toBe('MoveL')
    expect(graspBefore.phase).toBe('approach')
    expect(graspAfter.id).toBe('step-02') // 参数修改保留原指令 ID
    expect(graspBefore.targetPose.position).toEqual([
      0.4996972916500364, -0.13973987640099822, -0.41974572498603074,
    ])
    expect(graspAfter.targetPose.position[0] - graspBefore.targetPose.position[0]).toBeCloseTo(GRASP_SHIFT_X_M, 12)
    expect(graspAfter.targetPose.position[1]).toBe(graspBefore.targetPose.position[1])
    expect(graspAfter.targetPose.position[2]).toBe(graspBefore.targetPose.position[2])
    expect(graspAfter.targetPose.quaternion).toEqual(graspBefore.targetPose.quaternion)
    // 抓取位置世界系原值 / 新值：X -80.30 mm → -65.30 mm（Y 820.26 mm、Z -339.75 mm 不变）。
    expect(graspBefore.targetPose.position[0] + WORKCELL.robotBase[0]).toBeCloseTo(-0.08030270834996361, 12)
    expect(graspAfter.targetPose.position[0] + WORKCELL.robotBase[0]).toBeCloseTo(-0.06530270834996361, 12)
    // 原 targetJoints 字段保留但已与 targetPose 不匹配 → 编译器不信任它，重新连续 IK 得到新末态关节。
    expect(graspAfter.targetJoints).toEqual(graspBefore.targetJoints)
    const liftBefore = moveL(planA, 'step-04')
    const liftAfter = moveL(planB, 'step-04')
    expect(liftAfter.id).toBe('step-04')
    expect(liftAfter.targetPose.position[0] - liftBefore.targetPose.position[0]).toBeCloseTo(GRASP_SHIFT_X_M, 12)
    expect(liftAfter.targetPose.position[2]).toBe(liftBefore.targetPose.position[2])

    // ---- 修改 2：抬升高度（稳定指令 ID step-04；step-05 首个显式路点同步为新抬升末态）----
    expect(liftBefore.targetPose.position[1]).toBeCloseTo(0.000009826482703090278, 15)
    expect(liftAfter.targetPose.position[1] - liftBefore.targetPose.position[1]).toBeCloseTo(LIFT_DELTA_M, 12)
    // 抓取点之上的真实抬升高度：0.13975 m → 0.05975 m（世界系 / 基座系差值相同）。
    expect(liftBefore.targetPose.position[1] - graspBefore.targetPose.position[1]).toBeCloseTo(0.13975, 5)
    expect(liftAfter.targetPose.position[1] - graspAfter.targetPose.position[1]).toBeCloseTo(0.05975, 5)
    expect(liftAfter.targetPose.position[1] + WORKCELL.robotBase[1]).toBeCloseTo(0.880009826482703, 12)
    expect(liftBefore.targetPose.position[1] + WORKCELL.robotBase[1]).toBeCloseTo(0.9600098264827031, 12)
    // step-04 的旧 targetJoints 不匹配新位姿；真实编译器给出新的抬升末态关节，并被写入 step-05 首路点。
    expect(liftAfter.targetJoints).toEqual(liftBefore.targetJoints)
    const step05Before = moveJ(planA, 'step-05')
    const step05After = moveJ(planB, 'step-05')
    expect(step05After.id).toBe('step-05')
    expect(buildB.liftAnchorJoints).not.toBeNull()
    expect(step05After.waypoints?.[0]).toEqual(buildB.liftAnchorJoints)
    expect(step05After.waypoints?.[0]).not.toEqual(step05Before.waypoints?.[0])
    expect(step05After.waypoints?.[1]).toEqual(step05Before.waypoints?.[1])
    expect(step05After.targetJoints).toEqual(step05Before.targetJoints)
    expect(step05After.waypointIds).toEqual(['step-05-wp-01', 'step-05-wp-02'])
    expect(buildB.liftAnchorJoints?.map((value) => Number(((value * 180) / Math.PI).toFixed(6)))).toEqual(B_LIFT_ANCHOR_DEG)
    // step-05 首路点（关节）确实对应降低后的抬升末态：与旧值相比有可核对的变化。
    expect(step05After.waypoints?.[0]).not.toEqual(step05Before.waypoints?.[0])

    // ---- 修改 3：显式途经点（稳定示教点 ID tp-case7-via-01；稳定指令 ID step-06）----
    const step06Before = moveJ(planA, 'step-06')
    const step06After = moveJ(planB, 'step-06')
    expect(step06Before.waypoints).toHaveLength(2) // 原值：仅起点 / 终点，没有中途显式途经点
    expect(step06Before.waypointIds).toBeUndefined()
    expect(planA.teachPoints).toBeUndefined()
    expect(step06After.id).toBe('step-06')
    expect(step06After.phase).toBe('transport')
    expect(step06After.waypoints).toHaveLength(3) // 新值：起点 → 显式下探途经点 → 终点
    expect(step06After.waypointIds).toEqual(['step-06-wp-01', VIA_TEACH_POINT_ID, 'step-06-wp-02'])
    expect(step06After.waypoints?.[1]).toEqual(VIA_JOINTS)
    expect(step06After.waypoints?.[0]).toEqual(step06Before.waypoints?.[0])
    expect(step06After.waypoints?.[2]).toEqual(step06Before.waypoints?.[1])
    expect(step06After.targetJoints).toEqual(step06Before.targetJoints)
    const viaPoint = planB.teachPoints?.find((point) => point.id === VIA_TEACH_POINT_ID)
    expect(viaPoint).toBeDefined()
    expect(buildB.viaTeachPoint).toEqual(viaPoint)
    expect(viaPoint?.source).toBe('jog')
    expect(viaPoint?.frame).toBe('joint')
    expect(viaPoint?.motion).toBe('MoveJ')
    expect(viaPoint?.phase).toBe('transport')
    expect(viaPoint?.commandId).toBe('step-06')
    expect(viaPoint?.joints).toEqual(VIA_JOINTS)
    expect(viaPoint?.rawInput.origin).toBe('manual-hand-edited')
    expect(viaPoint?.rawInput.jointsDeg).toBe('0,0,-45,0,-55,0.04')
    expect(viaPoint?.visible).toBe(true)

    // 未修改的指令逐位不变（含夹爪、放置、回程）；仅新增稳定 waypointIds 的 MoveJ 数值不变。
    for (const id of ['step-03', 'step-07', 'step-08', 'step-09']) {
      expect(commandById(planB, id)).toEqual(commandById(planA, id))
    }
    for (const id of ['step-01', 'step-05', 'step-06', 'step-10']) {
      const before = moveJ(planA, id)
      const after = moveJ(planB, id)
      expect(after.targetJoints).toEqual(before.targetJoints)
      expect(after.id).toBe(id)
    }
    expect(moveJ(planB, 'step-01').waypoints).toEqual(moveJ(planA, 'step-01').waypoints)
    expect(moveJ(planB, 'step-10').waypoints).toEqual(moveJ(planA, 'step-10').waypoints)
    // 显式途经点转换同时给所有已有 MoveJ 路点补稳定 ID（数值 / 顺序不变，仅身份元数据新增）。
    expect(moveJ(planB, 'step-01').waypointIds).toEqual(['step-01-wp-01', 'step-01-wp-02'])
    expect(moveJ(planB, 'step-10').waypointIds).toEqual(['step-10-wp-01', 'step-10-wp-02'])
    console.info('[V2.0-7 案例 7] B 修改记录：', JSON.stringify({
      idA: planA.id,
      idB: planB.id,
      parentId: findPlanEntry(library, planB.id)?.parentId,
      grasp: { commandIds: ['step-02', 'step-04'], before: graspBefore.targetPose.position, after: graspAfter.targetPose.position },
      lift: {
        commandId: 'step-04',
        anchorCommandId: 'step-05',
        beforeY: liftBefore.targetPose.position[1],
        afterY: liftAfter.targetPose.position[1],
        beforeHeight: liftBefore.targetPose.position[1] - graspBefore.targetPose.position[1],
        afterHeight: liftAfter.targetPose.position[1] - graspAfter.targetPose.position[1],
        anchorBeforeDeg: step05Before.waypoints?.[0],
        anchorAfterDeg: step05After.waypoints?.[0],
      },
      via: {
        teachPointId: viaPoint?.id,
        commandId: 'step-06',
        waypointIds: step06After.waypointIds,
        beforeWaypoints: step06Before.waypoints?.length,
        afterWaypoints: step06After.waypoints?.length,
        viaJointsDeg: VIA_JOINTS_DEG,
      },
      fingerprintA: planFingerprint(planA),
      fingerprintB: planFingerprint(planB),
    }))
  }, 300000)

  it('对照 B 与 A 同输入复核：完整候选但碰撞验证失败、permit=false；JSON 往返 / 重算后候选、样本、违规、事件逐位一致', () => {
    const ctx = getContext()
    const { planA, buildB, planBRebuilt, reviewA, reviewB, reviewBReloaded } = ctx
    const planB = buildB.plan
    const evaluation = reviewB.evaluation
    const sequence = evaluation.candidate.sequence
    expect(sequence).not.toBeNull()
    if (!sequence) return

    expect(planA.id).not.toBe(planB.id)
    expect(reviewA.evaluation.validation.status).toBe('passed')
    expect(reviewA.evaluation.permit.normalExecution).toBe(true)
    expect(evaluation.candidate.generation).toBe('complete')
    expect(evaluation.validation.status).toBe('failed')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.issues).toEqual([])
    expect(reviewB.mismatch.match).toBe(true) // 同一场景 / 目标 / 活动工件 / 布局 / 机器人
    expect(reviewB.currentBinding).toEqual(reviewA.currentBinding) // 两版复核使用同一取放绑定
    expect(evaluation.candidate.source).toBe('manual')
    expect(planFingerprint(planB)).toBe(B_FINGERPRINT)
    // 真实经过统一结果契约：该候选来自显式 MotionPlan 的整体编译 + 验证，不是 planner 重新找路得到的候选。
    expect(evaluation.candidate.provenance.origin).toContain(`结构化 MotionPlan ${planB.id}`)
    expect(evaluation.candidate.provenance.notes.join(' ')).toContain(`planId=${planB.id}`)
    expect(evaluation.candidate.provenance.notes.join(' ')).toContain('commands=10')
    expect(evaluation.candidate.id).toBe(B_CANDIDATE_ID)
    expect(sequence.samples.length).toBe(B_SAMPLES)
    expect(sequence.duration).toBeCloseTo(B_DURATION, 9)

    const violations = evaluation.validation.violations
    expect(violations.length).toBe(B_VIOLATIONS)
    expect(violations.every((violation) => violation.code === 'collision')).toBe(true)
    const beforeGrip = violations.filter((violation) => violation.validationPhase === 'beforeGrip')
    const carry = violations.filter((violation) => violation.validationPhase === 'carry')
    expect(beforeGrip).toHaveLength(B_BEFOREGRIP_VIOLATIONS)
    expect(carry).toHaveLength(B_CARRY_VIOLATIONS)
    // 抓取位置偏离 → 接近 / 闭合阶段夹爪撞到仍在原位的工件 P-01（step-03，样本级）。
    expect(beforeGrip.every((violation) =>
      violation.stepId === 'step-03' &&
      violation.source === 'gripper' &&
      violation.targetId === 'P-01' &&
      violation.targetKind === 'asset' &&
      violation.substep === null &&
      violation.phase === 'grasp',
    )).toBe(true)
    expect(beforeGrip.map((violation) => violation.sampleIndex)).toEqual(B_BEFOREGRIP_SAMPLES)
    // 显式下探途经点 → 搬运阶段夹持物 / 夹爪撞到台面或传送带（step-06，样本级）。
    expect(carry.every((violation) =>
      violation.stepId === 'step-06' &&
      violation.validationPhase === 'carry' &&
      violation.phase === 'transport' &&
      (violation.targetId === 'table' || violation.targetId === 'conveyor') &&
      (violation.source === 'P-01' || violation.source === 'gripper'),
    )).toBe(true)
    const carryPairs = carry.reduce<Record<string, number>>((counts, violation) => {
      const key = `${violation.source}×${violation.targetId}`
      counts[key] = (counts[key] ?? 0) + 1
      return counts
    }, {})
    expect(carryPairs).toEqual({
      'P-01×table': 6,
      'gripper×table': 2,
      'P-01×conveyor': 2,
      'gripper×conveyor': 4,
    })
    // 四层结果：完整候选 + 验证 failed + 无正常许可 + 完整候选诊断回放资格；无伪造许可。
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(evaluation.permit.reason.length).toBeGreaterThan(0)
    // 违规事件可定位到指令 / 样本区间。
    const events = evaluation.validation.events
    expect(events.length).toBe(B_EVENTS)
    expect(events.every((event) => event.kind === 'collision')).toBe(true)
    const step03Event = events.find((event) => event.stepId === 'step-03')
    const step06Event = events.find((event) => event.stepId === 'step-06')
    expect(step03Event).toBeDefined()
    expect(step06Event).toBeDefined()
    expect(step03Event?.validationPhases).toContain('beforeGrip')
    expect(step06Event?.validationPhases).toContain('carry')
    expect(step03Event?.fromSampleIndex).not.toBeNull()
    expect(step06Event?.fromSampleIndex).not.toBeNull()
    expect(events.filter((event) => event.stepId === 'step-03')).toHaveLength(1)
    expect(events.filter((event) => event.stepId === 'step-06')).toHaveLength(9)
    expect(events.reduce((total, event) => total + event.violationCount, 0)).toBe(B_VIOLATIONS)
    expect(step03Event?.fromSampleIndex).toBe(149)
    expect(step03Event?.toSampleIndex).toBe(155)
    expect(step06Event?.fromSampleIndex).toBe(226)
    expect(evaluation.validation.checks?.assetIds).toEqual(expect.arrayContaining(['P-01', 'O-01']))

    // JSON 往返：指纹 / 版本 ID / 三处修改值 / 示教点与 waypointIds 全部保留。
    const reloaded = clonePlan(planB)
    expect(planFingerprint(reloaded)).toBe(planFingerprint(planB))
    expect(JSON.stringify(reloaded)).toBe(JSON.stringify(planB))
    expect(reloaded.id).toBe(COMPARISON_PLAN_ID)
    expect(moveL(reloaded, 'step-02').targetPose.position[0] - moveL(planA, 'step-02').targetPose.position[0]).toBeCloseTo(GRASP_SHIFT_X_M, 12)
    expect(moveL(reloaded, 'step-04').targetPose.position[1] - moveL(planA, 'step-04').targetPose.position[1]).toBeCloseTo(LIFT_DELTA_M, 12)
    expect(moveJ(reloaded, 'step-06').waypointIds).toEqual(['step-06-wp-01', VIA_TEACH_POINT_ID, 'step-06-wp-02'])
    expect(reloaded.teachPoints?.find((point) => point.id === VIA_TEACH_POINT_ID)?.joints).toEqual(VIA_JOINTS)

    // 重载后复核：候选 ID、完整样本、违规与事件与重载前逐位一致；结论仍为 failed / permit=false。
    const again = reviewBReloaded.evaluation
    expect(again.candidate.generation).toBe('complete')
    expect(again.validation.status).toBe('failed')
    expect(again.permit.normalExecution).toBe(false)
    expect(again.candidate.id).toBe(evaluation.candidate.id)
    expect(JSON.stringify(again.candidate.sequence?.samples)).toBe(JSON.stringify(sequence.samples))
    expect(again.validation.violations).toEqual(violations)
    expect(again.validation.events).toEqual(events)
    expect(again.permit).toEqual(evaluation.permit)
    // 同输入重算（从 A 的 JSON 往返重建 B）得到同一内容 / 指纹。
    expect(planFingerprint(planBRebuilt.plan)).toBe(planFingerprint(planB))
    expect(JSON.stringify(planBRebuilt.plan)).toBe(JSON.stringify(planB))
    console.info('[V2.0-7 案例 7] B 复核：', JSON.stringify({
      ...collisionSummary(planB, reviewB),
      beforeGripSamples: beforeGrip.map((violation) => violation.sampleIndex),
      eventSteps: events.map((event) => `${event.kind}:${event.stepId}:${event.fromSampleIndex}-${event.toSampleIndex}`),
      reloadedSameSamples: JSON.stringify(again.candidate.sequence?.samples) === JSON.stringify(sequence.samples),
    }))
  }, 300000)

  it('单参数归因实测：抓取位置偏移 → 7 条 beforeGrip 碰撞；显式下探途经点 → 14 条 carry 碰撞；抬升高度（−80 mm / 近 0 m）单独仍通过', () => {
    const ctx = getContext()
    const { planA, edit1, edit2, edit2NearZero, edit3, reviewB } = ctx

    // E1：仅抓取位置 +15 mm（step-02 抓取目标、step-04 抬升起点 X 同步）→ 完整但 beforeGrip 碰撞失败。
    const e1 = edit1.review.evaluation
    expect(planFingerprint(edit1.build.plan)).toBe(E1_FINGERPRINT)
    expect(e1.candidate.id).toBe(E1_CANDIDATE_ID)
    expect(e1.candidate.generation).toBe('complete')
    expect(e1.validation.status).toBe('failed')
    expect(e1.permit.normalExecution).toBe(false)
    expect(e1.candidate.sequence?.samples.length).toBe(E1_SAMPLES)
    expect(e1.candidate.sequence?.duration).toBeCloseTo(E1_DURATION, 9)
    expect(e1.validation.events).toHaveLength(1)
    expect(e1.validation.violations).toHaveLength(7)
    expect(e1.validation.violations.every((violation) =>
      violation.code === 'collision' &&
      violation.validationPhase === 'beforeGrip' &&
      violation.stepId === 'step-03' &&
      violation.source === 'gripper' &&
      violation.targetId === 'P-01',
    )).toBe(true)
    expect(e1.validation.violations.map((violation) => violation.sampleIndex)).toEqual([149, 150, 151, 152, 153, 154, 155])
    expect(moveL(edit1.build.plan, 'step-04').targetPose.position[1]).toBe(moveL(planA, 'step-04').targetPose.position[1])

    // E2：仅抬升高度 −80 mm（并同步 step-05 首路点）→ 仍 passed / permit=true（该参数未改变整体结论）。
    const e2 = edit2.review.evaluation
    expect(planFingerprint(edit2.build.plan)).toBe(E2_FINGERPRINT)
    expect(e2.candidate.id).toBe(E2_CANDIDATE_ID)
    expect(e2.candidate.generation).toBe('complete')
    expect(e2.validation.status).toBe('passed')
    expect(e2.permit.normalExecution).toBe(true)
    expect(e2.validation.violations).toEqual([])
    expect(e2.validation.events).toEqual([])
    expect(e2.candidate.sequence?.samples.length).toBe(E2_SAMPLES)
    expect(e2.candidate.sequence?.duration).toBeCloseTo(E2_DURATION, 9)
    expect(moveL(edit2.build.plan, 'step-04').targetPose.position[1] - moveL(planA, 'step-04').targetPose.position[1]).toBeCloseTo(LIFT_DELTA_M, 12)
    expect(edit2.build.liftAnchorJoints).not.toBeNull()
    expect(moveJ(edit2.build.plan, 'step-05').waypoints?.[0]).toEqual(edit2.build.liftAnchorJoints)

    // E2b：抬升高度继续降到抓取点之上约 0 m（−140 mm，同步首路点）→ 仍 passed / permit=true。
    const e2b = edit2NearZero.review.evaluation
    expect(planFingerprint(edit2NearZero.build.plan)).toBe(E2B_FINGERPRINT)
    expect(e2b.candidate.id).toBe(E2B_CANDIDATE_ID)
    expect(e2b.candidate.generation).toBe('complete')
    expect(e2b.validation.status).toBe('passed')
    expect(e2b.permit.normalExecution).toBe(true)
    expect(e2b.validation.violations).toEqual([])
    expect(e2b.validation.events).toEqual([])
    expect(e2b.candidate.sequence?.samples.length).toBe(E2B_SAMPLES)
    expect(e2b.candidate.sequence?.duration).toBeCloseTo(E2B_DURATION, 9)
    expect(moveL(edit2NearZero.build.plan, 'step-04').targetPose.position[1] - moveL(planA, 'step-04').targetPose.position[1]).toBeCloseTo(LIFT_DELTA_NEAR_ZERO_M, 12)
    expect(edit2NearZero.build.liftAnchorJoints).not.toBeNull()
    // 抬升目标几乎与抓取点等高（抓取点之上约 0 m）仍通过：该场景下此参数不改变整体结论。
    expect(moveL(edit2NearZero.build.plan, 'step-04').targetPose.position[1] - moveL(planA, 'step-02').targetPose.position[1]).toBeCloseTo(0.000009826482703090278 - 0.14 + 0.13973987640099822, 9)

    // E3：仅 step-06 插入显式下探途经点 tp-case7-via-01 → 完整但 carry 阶段撞台面失败（非抓取位置引起）。
    const e3 = edit3.review.evaluation
    expect(planFingerprint(edit3.build.plan)).toBe(E3_FINGERPRINT)
    expect(e3.candidate.id).toBe(E3_CANDIDATE_ID)
    expect(e3.candidate.generation).toBe('complete')
    expect(e3.validation.status).toBe('failed')
    expect(e3.permit.normalExecution).toBe(false)
    expect(e3.candidate.sequence?.samples.length).toBe(E3_SAMPLES)
    expect(e3.candidate.sequence?.duration).toBeCloseTo(E3_DURATION, 9)
    expect(e3.validation.violations).toHaveLength(14)
    expect(e3.validation.events).toHaveLength(9)
    expect(e3.validation.violations.every((violation) =>
      violation.code === 'collision' &&
      violation.validationPhase === 'carry' &&
      violation.stepId === 'step-06' &&
      violation.phase === 'transport',
    )).toBe(true)
    expect(e3.validation.violations.some((violation) => violation.source === 'P-01' && violation.targetId === 'table')).toBe(true)
    expect(e3.validation.violations.some((violation) => violation.source === 'gripper' && violation.targetId === 'table')).toBe(true)
    expect(e3.validation.violations.some((violation) => violation.source === 'P-01' && violation.targetId === 'conveyor')).toBe(true)
    expect(e3.validation.violations.some((violation) => violation.source === 'gripper' && violation.targetId === 'conveyor')).toBe(true)
    expect(moveL(edit3.build.plan, 'step-02').targetPose.position).toEqual(moveL(planA, 'step-02').targetPose.position)
    expect(moveL(edit3.build.plan, 'step-04').targetPose.position).toEqual(moveL(planA, 'step-04').targetPose.position)

    // 组合 B 的 21 条违规 = 抓取位置带来的 7 条 beforeGrip + 显式途经点带来的 14 条 carry。
    const b = reviewB.evaluation
    expect(b.validation.violations.length).toBe(7 + 14)
    expect(b.validation.violations.filter((violation) => violation.validationPhase === 'beforeGrip')).toHaveLength(7)
    expect(b.validation.violations.filter((violation) => violation.validationPhase === 'carry')).toHaveLength(14)
    // B 的 beforeGrip 命中与 E1 完全一致（同一抓取位置偏移）；B 的 carry 命中与 E3 同类（多出抬升/抓取偏移带来的样本位次差异）。
    const e1Keys = edit1.review.evaluation.validation.violations.map((violation) =>
      `${violation.validationPhase}|${violation.stepId}|${violation.source}×${violation.targetId}|${violation.targetKind}|${violation.sampleIndex}`)
    const bPhaseKeys = b.validation.violations
      .filter((violation) => violation.validationPhase === 'beforeGrip')
      .map((violation) => `${violation.validationPhase}|${violation.stepId}|${violation.source}×${violation.targetId}|${violation.targetKind}|${violation.sampleIndex}`)
    expect(bPhaseKeys).toEqual(e1Keys)
    const e3Pairs = edit3.review.evaluation.validation.violations.reduce<Record<string, number>>((counts, violation) => {
      const key = `${violation.source}×${violation.targetId}`
      counts[key] = (counts[key] ?? 0) + 1
      return counts
    }, {})
    const bCarryPairs = b.validation.violations
      .filter((violation) => violation.validationPhase === 'carry')
      .reduce<Record<string, number>>((counts, violation) => {
        const key = `${violation.source}×${violation.targetId}`
        counts[key] = (counts[key] ?? 0) + 1
        return counts
      }, {})
    expect(bCarryPairs).toEqual(e3Pairs)
    // 归因边界：抬升高度三档（0.14→0.06、0.14→约 0）单独都不改变整体结论；
    // 不能把 B 的失败归因于抬升高度。B 的失败分别与抓取位置偏移、显式下探途经点一致（见 E1 / E3）。
    expect(e2.permit.normalExecution).toBe(true)
    expect(e2b.permit.normalExecution).toBe(true)
    expect(e1.permit.normalExecution).toBe(false)
    expect(e3.permit.normalExecution).toBe(false)
    console.info('[V2.0-7 案例 7] 单参数影响：', JSON.stringify({
      E1: collisionSummary(edit1.build.plan, edit1.review),
      E2: collisionSummary(edit2.build.plan, edit2.review),
      E2b: { ...collisionSummary(edit2NearZero.build.plan, edit2NearZero.review), liftDeltaM: LIFT_DELTA_NEAR_ZERO_M },
      E3: collisionSummary(edit3.build.plan, edit3.review),
    }))
  }, 300000)

  it('手动已知碰撞方案 M：仅静态手改 step-10 回程下压（不找路）→ 完整候选 + 52 条 final 自碰撞、permit=false，重载可重复且 A 仍通过', () => {
    const ctx = getContext()
    const { planA, planM, buildM, reviewM, reviewMReloaded, reviewA, library, planASnapshot } = ctx
    expect(planM.id).toBe(MANUAL_COLLISION_PLAN_ID)
    expect(planM.id).not.toBe(planA.id)
    expect(planM.id).not.toBe(COMPARISON_PLAN_ID)
    expect(planM.source).toBe('manual')
    expect(planM.initialJoints).toEqual(planA.initialJoints)
    expect(planM.sampleInterval).toBe(planA.sampleInterval)
    expect(planM.robotId).toBe(planA.robotId)
    expect(findPlanEntry(library, planM.id)?.parentId).toBe(planA.id)
    expect(findPlanEntry(library, planM.id)?.origin).toBe('manual')
    expect(validatePlanDraft(planM, { dof: AXIS_6R.dof })).toEqual([])
    expect(planFingerprint(planM)).toBe(M_FINGERPRINT)

    // 仅 step-10 被静态手改：targetJoints = 下压姿态 IK 解（−50 mm X / −60 mm Y），去掉显式路点；其余 9 条指令逐位同 A。
    const before10 = moveJ(planA, 'step-10')
    const after10 = moveJ(planM, 'step-10')
    expect(before10.waypoints).toHaveLength(2)
    expect(after10.id).toBe('step-10')
    expect(after10.waypoints).toBeUndefined()
    expect(after10.waypointIds).toBeUndefined()
    expect(after10.targetJoints).toEqual(buildM.ikJoints)
    expect(after10.targetJoints).not.toEqual(before10.targetJoints)
    expect(buildM.buriedPose.position).toEqual([
      ctx.setup.target.position[0] - 0.05,
      ctx.setup.target.position[1] - 0.06,
      ctx.setup.target.position[2],
    ])
    for (const id of ['step-01', 'step-02', 'step-03', 'step-04', 'step-05', 'step-06', 'step-07', 'step-08', 'step-09']) {
      expect(commandById(planM, id)).toEqual(commandById(planA, id))
    }
    // A 方案未被改写、仍独立通过。
    expect(JSON.stringify(planA)).toBe(planASnapshot)
    expect(planFingerprint(planA)).toBe(A_FINGERPRINT)
    expect(reviewA.evaluation.validation.status).toBe('passed')
    expect(reviewA.evaluation.permit.normalExecution).toBe(true)

    // 真实 review（compileMotionPlan + validateCompiledSequence，不经过 planner 找路）：完整候选但验证失败。
    const evaluation = reviewM.evaluation
    const sequence = evaluation.candidate.sequence
    expect(sequence).not.toBeNull()
    if (!sequence) return
    expect(evaluation.candidate.generation).toBe('complete')
    expect(evaluation.validation.status).toBe('failed')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.issues).toEqual([])
    expect(evaluation.candidate.source).toBe('manual')
    expect(evaluation.candidate.provenance.origin).toContain(`结构化 MotionPlan ${MANUAL_COLLISION_PLAN_ID}`)
    expect(evaluation.candidate.provenance.notes.join(' ')).toContain(`planId=${MANUAL_COLLISION_PLAN_ID}`)
    expect(evaluation.candidate.id).toBe(M_CANDIDATE_ID)
    expect(sequence.samples.length).toBe(M_SAMPLES)
    expect(sequence.duration).toBeCloseTo(M_DURATION, 9)
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(evaluation.permit.reason.length).toBeGreaterThan(0)

    const violations = evaluation.validation.violations
    expect(violations.length).toBe(52)
    expect(violations.every((violation) => violation.code === 'collision')).toBe(true)
    expect(violations.every((violation) => violation.validationPhase === 'final')).toBe(true)
    expect(violations.every((violation) => violation.stepId === 'step-10')).toBe(true)
    expect(violations.every((violation) => violation.phase === 'return')).toBe(true)
    expect(violations.every((violation) => violation.diagnostic.includes('wristRoll×wristLink'))).toBe(true)
    expect(violations.every((violation) => violation.source === 'wristRoll' && violation.targetId === 'wristLink')).toBe(true)
    expect(violations.every((violation) => violation.targetKind === 'self')).toBe(true)
    expect(violations[0].sampleIndex).toBe(437)
    expect(violations[0].time).toBeCloseTo(8.494852753340503, 9)
    const events = evaluation.validation.events
    expect(events).toHaveLength(1)
    expect(events.every((event) => event.kind === 'collision' && event.stepId === 'step-10')).toBe(true)
    expect(events.some((event) => event.validationPhases.includes('final'))).toBe(true)
    expect(events[0].fromSampleIndex).toBe(437)
    expect(events[0].toSampleIndex).toBe(488)
    expect(events[0].violationCount).toBe(52)

    // 重载 M 后重跑：指纹 / 候选 ID / 完整样本 / 52 条违规 / 事件 / 结论逐位一致，碰撞可重复。
    const reloaded = clonePlan(planM)
    expect(planFingerprint(reloaded)).toBe(planFingerprint(planM))
    expect(JSON.stringify(reloaded)).toBe(JSON.stringify(planM))
    const again = reviewMReloaded.evaluation
    expect(again.candidate.generation).toBe('complete')
    expect(again.validation.status).toBe('failed')
    expect(again.permit.normalExecution).toBe(false)
    expect(again.candidate.id).toBe(evaluation.candidate.id)
    expect(JSON.stringify(again.candidate.sequence?.samples)).toBe(JSON.stringify(sequence.samples))
    expect(again.validation.violations).toEqual(violations)
    expect(again.validation.events).toEqual(events)
    expect(again.permit).toEqual(evaluation.permit)
    expect(again.validation.violations.length).toBe(52)
    console.info('[V2.0-7 案例 7] 手动已知碰撞 M：', JSON.stringify({
      ...collisionSummary(planM, reviewM),
      firstViolation: `${violations[0].validationPhase}:${violations[0].stepId}:sample ${violations[0].sampleIndex}@${violations[0].time.toFixed(3)}s ${violations[0].diagnostic}`,
      reloadedSameSamples: JSON.stringify(again.candidate.sequence?.samples) === JSON.stringify(sequence.samples),
      buriedPose: buildM.buriedPose.position,
    }))
  }, 300000)

  it('手动已知放置碰撞 Mplace：仅静态下移 step-07 放置下降 60 mm（不找路）→ 完整候选 + place 阶段碰撞（carry/afterRelease）、permit=false，重载可重复且 A 仍通过', () => {
    const ctx = getContext()
    const { planA, planMPlace, buildMPlace, reviewMPlace, reviewMPlaceReloaded, reviewA, planASnapshot } = ctx
    expect(planMPlace.id).toBe(MANUAL_PLACE_COLLISION_PLAN_ID)
    expect(planMPlace.id).not.toBe(planA.id)
    expect(planMPlace.id).not.toBe(COMPARISON_PLAN_ID)
    expect(planMPlace.source).toBe('manual')
    expect(planMPlace.initialJoints).toEqual(planA.initialJoints)
    expect(planMPlace.sampleInterval).toBe(planA.sampleInterval)
    expect(planMPlace.robotId).toBe(planA.robotId)
    expect(validatePlanDraft(planMPlace, { dof: AXIS_6R.dof })).toEqual([])
    expect(planFingerprint(planMPlace)).toBe(M_PLACE_FINGERPRINT)

    // 仅 step-07 的 targetPose.Y 下移 60 mm；其余 9 条指令逐位同 A。
    const before07 = moveL(planA, 'step-07')
    const after07 = moveL(planMPlace, 'step-07')
    expect(after07.id).toBe('step-07')
    expect(after07.phase).toBe('place')
    expect(after07.targetPose.position[0]).toBe(before07.targetPose.position[0])
    expect(after07.targetPose.position[1]).toBeCloseTo(before07.targetPose.position[1] - 0.06, 12)
    expect(after07.targetPose.position[2]).toBe(before07.targetPose.position[2])
    expect(after07.targetPose.quaternion).toEqual(before07.targetPose.quaternion)
    expect(buildMPlace.loweredPlacePose.position[1]).toBeCloseTo(before07.targetPose.position[1] - 0.06, 12)
    for (const id of ['step-01', 'step-02', 'step-03', 'step-04', 'step-05', 'step-06', 'step-08', 'step-09', 'step-10']) {
      expect(commandById(planMPlace, id)).toEqual(commandById(planA, id))
    }
    // A 方案未被改写、仍独立通过。
    expect(JSON.stringify(planA)).toBe(planASnapshot)
    expect(planFingerprint(planA)).toBe(A_FINGERPRINT)
    expect(reviewA.evaluation.validation.status).toBe('passed')
    expect(reviewA.evaluation.permit.normalExecution).toBe(true)

    // 真实 review（compile + validate，不经过 planner）：完整候选但放置阶段验证失败。
    const evaluation = reviewMPlace.evaluation
    const sequence = evaluation.candidate.sequence
    expect(sequence).not.toBeNull()
    if (!sequence) return
    expect(evaluation.candidate.generation).toBe('complete')
    expect(evaluation.candidate.source).toBe('manual')
    expect(evaluation.validation.status).toBe('failed')
    expect(evaluation.permit.normalExecution).toBe(false)
    expect(evaluation.replay.eligibility).toBe('full-candidate')
    expect(evaluation.issues).toEqual([])
    expect(evaluation.candidate.provenance.origin).toContain(`结构化 MotionPlan ${MANUAL_PLACE_COLLISION_PLAN_ID}`)
    expect(sequence.samples).toHaveLength(M_PLACE_SAMPLES)

    const violations = evaluation.validation.violations
    expect(violations).toHaveLength(97)
    expect(violations.every((violation) => violation.code === 'collision')).toBe(true)
    expect(violations.every((violation) => violation.phase === 'place')).toBe(true)
    expect(violations.every((violation) => ['step-07', 'step-08', 'step-09'].includes(violation.stepId ?? ''))).toBe(true)
    expect(violations.every((violation) => violation.validationPhase === 'carry' || violation.validationPhase === 'afterRelease')).toBe(true)
    const breakdown: Record<string, number> = {}
    for (const violation of violations) {
      const key = `${violation.validationPhase}|${violation.stepId}|${violation.source}×${violation.targetId}`
      breakdown[key] = (breakdown[key] ?? 0) + 1
    }
    expect(breakdown).toEqual({
      'carry|step-07|P-01×conveyor': 19,
      'carry|step-07|gripper×conveyor': 12,
      'afterRelease|step-08|gripper×conveyor': 21,
      'afterRelease|step-08|gripper×P-01': 21,
      'afterRelease|step-09|gripper×conveyor': 12,
      'afterRelease|step-09|gripper×P-01': 12,
    })
    // 放置阶段碰撞事件：从 step-07 真实下降接触开始，并延续到释放 / 撤离；全部是 collision 且位于 place。
    const events = evaluation.validation.events
    expect(events.length).toBeGreaterThan(0)
    expect(events.some((event) => event.kind === 'collision' && event.stepId === 'step-07' && event.validationPhases.includes('carry'))).toBe(true)
    expect(events.every((event) => event.kind === 'collision' && event.phases.every((phase) => phase === 'place'))).toBe(true)
    expect(events.some((event) => event.validationPhases.includes('afterRelease'))).toBe(true)

    // 重载后仍完整复现同一放置碰撞（样本 / 违规 / 事件 / 许可逐位一致）。
    expect(planFingerprint(clonePlan(planMPlace))).toBe(M_PLACE_FINGERPRINT)
    const again = reviewMPlaceReloaded.evaluation
    expect(again.candidate.generation).toBe('complete')
    expect(again.validation.status).toBe('failed')
    expect(again.permit.normalExecution).toBe(false)
    expect(JSON.stringify(again.candidate.sequence?.samples)).toBe(JSON.stringify(sequence.samples))
    expect(again.validation.violations).toEqual(violations)
    expect(again.validation.events).toEqual(events)
    expect(again.permit).toEqual(evaluation.permit)
    console.info('[V2.0-7 案例 7] 手动已知放置碰撞 Mplace：', JSON.stringify({
      ...collisionSummary(planMPlace, reviewMPlace),
      firstViolation: `${violations[0].validationPhase}:${violations[0].stepId}:sample ${violations[0].sampleIndex}@${violations[0].time.toFixed(3)}s ${violations[0].diagnostic}`,
      reloadedSameSamples: JSON.stringify(again.candidate.sequence?.samples) === JSON.stringify(sequence.samples),
    }))
  }, 300000)
})
