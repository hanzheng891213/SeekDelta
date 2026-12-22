/**
 * V0.1-4 固定算例：测试与 scripts/v01-collision.ts 共享。
 *
 * 这里只声明**固定输入**与**当前实测后固化的期望值**；实际判定一律由测试/脚本调用
 * 生产碰撞入口或 collisionAudit 实时计算，不读取任何预存结果文件。
 */
import { degToRad, type Quat, type Vec3 } from '../../../src/domain/math'
import { AXIS_3R, AXIS_6R, type RobotDefinition } from '../../../src/domain/robot'
import {
  makeOBB,
  type ArmVolume,
  type OBB,
  type StaticCollider,
} from '../../../src/simulation/collision'

export type FixtureRobotId = 'axis-3r' | 'axis-6r'

export function fixtureRobot(robotId: FixtureRobotId): RobotDefinition {
  return robotId === 'axis-3r' ? AXIS_3R : AXIS_6R
}

/* -------------------------------------------------------------------------- */
/* 1. 接触边界：生产 obbOverlaps 的 0.8 mm 穿透阈值（不是“接触即碰”）            */
/* -------------------------------------------------------------------------- */

export interface ContactBoundaryCase {
  id: string
  /** 沿分离轴的带符号几何重叠：负=间隙，0=恰好接触，正=穿透（mm）。 */
  signedOverlapMillimeters: number
  label: string
  boxA: OBB
  boxB: OBB
  expectedCollision: boolean
}

const CONTACT_BOX_SIZE: Vec3 = [0.1, 0.1, 0.1]
const CONTACT_OVERLAPS_MM = [-1, 0, 0.5, 0.7, 0.9, 1.0] as const
const CONTACT_LABELS: Record<number, string> = {
  [-1]: '间隙 1 mm → 不碰',
  [0]: '恰好接触 → 不碰',
  [0.5]: '穿透 0.5 mm → 不碰（在 0.8 mm 容差内）',
  [0.7]: '穿透 0.7 mm → 不碰（在 0.8 mm 容差内）',
  [0.9]: '穿透 0.9 mm → 碰',
  [1.0]: '穿透 1.0 mm → 碰',
}
/** 这组固定样例中，0.9 mm 及以上穿透才命中。 */
const CONTACT_EXPECTED: Record<number, boolean> = {
  [-1]: false,
  [0]: false,
  [0.5]: false,
  [0.7]: false,
  [0.9]: true,
  [1.0]: true,
}

/**
 * A、B 均为半边长 0.05 m 的立方体，四元数为单位四元数 [0,0,0,1]（即 AABB 作为单位旋转 OBB）。
 * B 仅沿 +X 平移：center.x = 0.1 - signedOverlapMm / 1000。
 * 两盒中心距 0.1 m 时恰好接触；中心距 0.101 m 时留 1 mm 间隙。
 */
export const AABB_CONTACT_BOUNDARY: readonly ContactBoundaryCase[] = CONTACT_OVERLAPS_MM.map((overlapMm) => ({
  id: `aabb-${overlapMm >= 0 ? 'overlap' : 'gap'}-${Math.abs(overlapMm)}mm`,
  signedOverlapMillimeters: overlapMm,
  label: CONTACT_LABELS[overlapMm],
  boxA: makeOBB([0, 0, 0], CONTACT_BOX_SIZE),
  boxB: makeOBB([0.1 - overlapMm / 1000, 0, 0], CONTACT_BOX_SIZE),
  expectedCollision: CONTACT_EXPECTED[overlapMm],
}))

/** 绕世界 Y 轴旋转 45° 的四元数 [0, sin(π/8), 0, cos(π/8)]。 */
export const ROTATED_OBB_YAW_DEG = 45
export const ROTATED_OBB_QUATERNION: Quat = [0, Math.sin(Math.PI / 8), 0, Math.cos(Math.PI / 8)]
/** B 的局部半长：x=0.06（沿原长轴）、z=0.02；旋转后在 X 上的支撑半径为 (0.06+0.02)/√2。 */
export const ROTATED_OBB_SUPPORT_X_METERS = 0.05 + (0.06 + 0.02) * Math.SQRT1_2

/**
 * A 仍为边长 0.1 m 的轴对齐盒；B 为 0.12 × 0.04 × 0.04 m 的盒，绕 Y 轴转 45°。
 * B 中心沿 +X 放置：center.x = supportSumX - signedOverlapMm / 1000。
 * supportSumX = 0.05 + (0.06 + 0.02)/√2 是 A、B 在 X 上的支撑半径之和（恰好接触的位置）。
 * 旋转后 X 仍是分离轴，因此可直接用该轴上的重叠/间隙作为固定边界输入。
 */
export const ROTATED_OBB_CONTACT_BOUNDARY: readonly ContactBoundaryCase[] = CONTACT_OVERLAPS_MM.map((overlapMm) => ({
  id: `rotated-y45-${overlapMm >= 0 ? 'overlap' : 'gap'}-${Math.abs(overlapMm)}mm`,
  signedOverlapMillimeters: overlapMm,
  label: `${CONTACT_LABELS[overlapMm]}（绕 Y 轴 45° OBB）`,
  boxA: makeOBB([0, 0, 0], CONTACT_BOX_SIZE),
  boxB: makeOBB(
    [ROTATED_OBB_SUPPORT_X_METERS - overlapMm / 1000, 0, 0],
    [0.12, 0.04, 0.04],
    ROTATED_OBB_QUATERNION,
  ),
  expectedCollision: CONTACT_EXPECTED[overlapMm],
}))

/* -------------------------------------------------------------------------- */
/* 2. GJK 凸体入口探针：重现既有断言——接触不误报、1 mm 真实穿透必须命中           */
/* -------------------------------------------------------------------------- */

/** 边长 0.1 m 的凸六面体探针（与 tests/collision.test.ts 既有断言同构，不是机械臂连杆）。 */
export const GJK_PROBE_VOLUME: ArmVolume = {
  id: 'probe',
  type: 'convex',
  center: [0, 0, 0],
  radius: Math.hypot(0.05, 0.05, 0.05),
  vertices: [-1, 1].flatMap((x) =>
    [-1, 1].flatMap((y) => [-1, 1].map((z) => [x * 0.05, y * 0.05, z * 0.05] as Vec3)),
  ),
}

export const GJK_PROBE_BOX_A: OBB = makeOBB([0, 0, 0], [0.1, 0.1, 0.1])

/** 探针 OBB 沿 +X 的穿透量（mm）：0=恰好接触，0.5/0.7/0.9/1.0=穿透。 */
export const GJK_PROBE_OVERLAPS_MM = [0, 0.5, 0.7, 0.9, 1.0] as const

export function gjkProbeBox(overlapMillimeters: number): OBB {
  return makeOBB([0.1 - overlapMillimeters / 1000, 0, 0], [0.1, 0.1, 0.1])
}

/* -------------------------------------------------------------------------- */
/* 3. 非相邻连杆对 / 相邻肘部边界（真实 armSelfHits / inspectArmCollisions）       */
/* -------------------------------------------------------------------------- */

export interface SelfCollisionCase {
  id: string
  robotId: FixtureRobotId
  jointsDeg: readonly number[]
  expectedPairs: readonly string[]
  expectation: 'collision' | 'no-collision'
  adjacency: string
  note: string
}

/**
 * 全部关节角均为度，回放时转 rad；只在 J3（index 2）上取值。
 * 其余关节为 0，aperture=0，assets=[]，staticColliders=[]（只检查自碰撞）。
 * 期望值来自当前生产入口实测；3R 的 upperArm×wrist 与 forearm×gripper 是非相邻对，
 * 6R 的 upperArm×forearm 是相邻肘部（关节鼓包平面裁剪）对照。
 */
export const SELF_COLLISION_CASES: readonly SelfCollisionCase[] = [
  {
    id: '3r-j3-pos-6-safe',
    robotId: 'axis-3r',
    jointsDeg: [0, 0, 6],
    expectedPairs: [],
    expectation: 'no-collision',
    adjacency: 'no hit',
    note: '3R J3=+6°：安全，无任何自碰撞对。',
  },
  {
    id: '3r-j3-pos-7-hit',
    robotId: 'axis-3r',
    jointsDeg: [0, 0, 7],
    expectedPairs: ['forearm×gripper'],
    expectation: 'collision',
    adjacency: 'non-adjacent (forearm ↔ gripper; not a shared-joint link pair)',
    note: '3R J3=+7°：命中 forearm×gripper（真实结果仅此一对，targetKind=self）。',
  },
  {
    id: '3r-j3-neg-119-safe',
    robotId: 'axis-3r',
    jointsDeg: [0, 0, -119],
    expectedPairs: [],
    expectation: 'no-collision',
    adjacency: 'no hit',
    note: '3R J3=-119°：安全。',
  },
  {
    id: '3r-j3-neg-120-hit',
    robotId: 'axis-3r',
    jointsDeg: [0, 0, -120],
    expectedPairs: ['upperArm×wrist'],
    expectation: 'collision',
    adjacency: 'non-adjacent (upperArm ↔ passive-leveling wrist; spans forearm)',
    note: '3R J3=-120°：命中 upperArm×wrist——跨多个连杆的非相邻控制样例。',
  },
  {
    id: '6r-j3-105-safe',
    robotId: 'axis-6r',
    jointsDeg: [0, 0, 105, 0, 0, 0],
    expectedPairs: [],
    expectation: 'no-collision',
    adjacency: 'no hit',
    note: '6R J3=105°：安全。',
  },
  {
    id: '6r-j3-106-hit',
    robotId: 'axis-6r',
    jointsDeg: [0, 0, 106, 0, 0, 0],
    expectedPairs: ['upperArm×forearm'],
    expectation: 'collision',
    adjacency: 'adjacent elbow pair (shared J3, hinge-housing plane clip)',
    note: '6R J3=106°：命中相邻肘部 upperArm×forearm（6R 对照；真实结果仅此一对）。',
  },
]

export interface SelfThresholdCase {
  id: string
  robotId: FixtureRobotId
  jointIndex: number
  jointLabel: string
  /** 低侧（含）关节角（deg）；direction=increasing 时为安全端点，decreasing 时为命中端点。 */
  loDeg: number
  /** 高侧（含）关节角（deg）；direction=increasing 时为命中端点，decreasing 时为安全端点。 */
  hiDeg: number
  direction: 'increasing' | 'decreasing'
  expectedPairsAtHit: readonly string[]
  /** 当前实现上以真实 inspectArmCollisions 命中谓词二分 60 次的翻转中点（deg）。 */
  expectedFirstHitDeg: number
}

/**
 * 用真实入口二分得到的当前精确翻转点（非整数网格）。60 次二分后双精度端点已收敛到
 * ~1e-14°，测试用 8 位小数比较；固定断言用于锁定当前实现的实际边界而非凑整。
 */
export const SELF_THRESHOLD_CASES: readonly SelfThresholdCase[] = [
  {
    id: '6r-elbow-positive',
    robotId: 'axis-6r',
    jointIndex: 2,
    jointLabel: 'J3',
    loDeg: 105,
    hiDeg: 106,
    direction: 'increasing',
    expectedPairsAtHit: ['upperArm×forearm'],
    expectedFirstHitDeg: 105.03000684096045,
  },
  {
    id: '3r-elbow-positive',
    robotId: 'axis-3r',
    jointIndex: 2,
    jointLabel: 'J3',
    loDeg: 6,
    hiDeg: 7,
    direction: 'increasing',
    expectedPairsAtHit: ['forearm×gripper'],
    expectedFirstHitDeg: 6.7591018660765165,
  },
  {
    id: '3r-elbow-negative',
    robotId: 'axis-3r',
    jointIndex: 2,
    jointLabel: 'J3',
    loDeg: -120,
    hiDeg: -119,
    direction: 'decreasing',
    expectedPairsAtHit: ['upperArm×wrist'],
    expectedFirstHitDeg: -119.69149946333573,
  },
]

/* -------------------------------------------------------------------------- */
/* 4. 短碰撞区间 fixture：真实 6R J1 扫掠 + 30 mm 静态立方体障碍 OBB              */
/* -------------------------------------------------------------------------- */

export const SHORT_INTERVAL_FIXTURE_ID = 'v01-6r-j1-sweep-30mm-obstacle'

/**
 * 构造方法（脚本搜索后固化，非解析近似）：
 * - 机械臂：AXIS-6R，其余关节固定在安全 home [6,-20,40,0,-45,0]°，aperture=0（闭合夹爪）；
 * - 关节扫掠：J1 从 -172° 线性变化到 +148°（整段 340°，时长 2.0 s；J2..J6 不变）；
 * - 静态小障碍：边长 0.03 m 的立方体 OBB（id=v01-short-interval-obstacle，kind='bin'，
 *   单位四元数），中心取 J1=0° 时 TCP 的世界坐标（FK 实测
 *   [0.42819106369892956, 1.2359975562514003, 0.08]）并四舍五入到 1e-6 m 后固化：
 *   [0.428191, 1.235998, 0.08]；
 * - 检查时 staticColliders 仅传该障碍物（不引入默认台面/传送带/料箱），assets=[]；
 * - 因此真实命中的对象对只有 gripper×v01-short-interval-obstacle:environment。
 *
 * 真实命中区间（密集参考 + 真实入口二分）约 1.056886–1.093114 s（36.23 ms，占 2.0 s 的 1.81%）。
 */
export const SHORT_INTERVAL_FIXTURE = {
  id: SHORT_INTERVAL_FIXTURE_ID,
  robotId: 'axis-6r' as const,
  homeJointsDeg: [6, -20, 40, 0, -45, 0] as const,
  startJointsDeg: [-172, -20, 40, 0, -45, 0] as const,
  endJointsDeg: [148, -20, 40, 0, -45, 0] as const,
  durationSeconds: 2.0,
  aperture: 0,
  obstacle: {
    id: 'v01-short-interval-obstacle',
    kind: 'bin' as const,
    center: [0.428191, 1.235998, 0.08] as Vec3,
    size: [0.03, 0.03, 0.03] as Vec3,
    quaternion: [0, 0, 0, 1] as Quat,
  },
  expectedPair: {
    source: 'gripper',
    targetId: 'v01-short-interval-obstacle',
    targetKind: 'environment' as const,
  },
  /** 多步长对照的 6 档（含 0.1 这一必然全漏的粗档）；全部可整除 2.0 s。 */
  samplingTimeStepsSeconds: [0.1, 0.05, 0.02, 0.01, 0.005, 0.002] as const,
  /** 脚本用密集参考采样步长：4001 样本。 */
  referenceTimeStepSeconds: 0.0005,
  /** 测试用的较小参考：2001 样本，真实事件落点与 0.0005 参考相同。 */
  testReferenceTimeStepSeconds: 0.001,
  /** 真实入口 60 次二分得到的连续命中边界（秒）；只用于核对，不当作事件外推。 */
  refinedBoundaries: {
    firstHitTimeSeconds: 1.056885694616026,
    lastHitTimeSeconds: 1.0931143053839745,
  },
} as const

export interface ExpectedSamplingOutcome {
  timeStepSeconds: number
  sampleCount: number
  eventCount: number
  hitSamples: number
  firstSampleIndex: number | null
  lastSampleIndex: number | null
  firstTime: number | null
  lastTime: number | null
}

/**
 * 实测固化的各步长结果（在 `sweepJointSegment` 下真实计算；测试/脚本会与实际结果逐项核对）。
 * dt=0.1 与 0.05 的样本均落在真实命中区间之外，整段漏检；其余为命中样本的内缩区间。
 */
export const SHORT_INTERVAL_SAMPLING_EXPECTATIONS: readonly ExpectedSamplingOutcome[] = [
  { timeStepSeconds: 0.1, sampleCount: 21, eventCount: 0, hitSamples: 0, firstSampleIndex: null, lastSampleIndex: null, firstTime: null, lastTime: null },
  { timeStepSeconds: 0.05, sampleCount: 41, eventCount: 0, hitSamples: 0, firstSampleIndex: null, lastSampleIndex: null, firstTime: null, lastTime: null },
  { timeStepSeconds: 0.02, sampleCount: 101, eventCount: 1, hitSamples: 2, firstSampleIndex: 53, lastSampleIndex: 54, firstTime: 1.06, lastTime: 1.08 },
  { timeStepSeconds: 0.01, sampleCount: 201, eventCount: 1, hitSamples: 4, firstSampleIndex: 106, lastSampleIndex: 109, firstTime: 1.06, lastTime: 1.09 },
  { timeStepSeconds: 0.005, sampleCount: 401, eventCount: 1, hitSamples: 7, firstSampleIndex: 212, lastSampleIndex: 218, firstTime: 1.06, lastTime: 1.09 },
  { timeStepSeconds: 0.002, sampleCount: 1001, eventCount: 1, hitSamples: 18, firstSampleIndex: 529, lastSampleIndex: 546, firstTime: 1.058, lastTime: 1.092 },
]

export const SHORT_INTERVAL_REFERENCE_EXPECTATION: ExpectedSamplingOutcome = {
  timeStepSeconds: 0.0005,
  sampleCount: 4001,
  eventCount: 1,
  hitSamples: 73,
  firstSampleIndex: 2114,
  lastSampleIndex: 2186,
  firstTime: 1.057,
  lastTime: 1.093,
}

export const SHORT_INTERVAL_TEST_REFERENCE_EXPECTATION: ExpectedSamplingOutcome = {
  timeStepSeconds: 0.001,
  sampleCount: 2001,
  eventCount: 1,
  hitSamples: 37,
  firstSampleIndex: 1057,
  lastSampleIndex: 1093,
  firstTime: 1.057,
  lastTime: 1.093,
}

export function shortIntervalCollider(): StaticCollider {
  return {
    id: SHORT_INTERVAL_FIXTURE.obstacle.id,
    kind: SHORT_INTERVAL_FIXTURE.obstacle.kind,
    ...makeOBB([...SHORT_INTERVAL_FIXTURE.obstacle.center] as Vec3, [...SHORT_INTERVAL_FIXTURE.obstacle.size] as Vec3),
  }
}

/** 将固定度数关节角转成 rad；夹具里所有度数都显式存放，运行时不重新搜索/调参。 */
export function shortIntervalStartJoints(): number[] {
  return SHORT_INTERVAL_FIXTURE.startJointsDeg.map(degToRad)
}

export function shortIntervalEndJoints(): number[] {
  return SHORT_INTERVAL_FIXTURE.endJointsDeg.map(degToRad)
}

/* -------------------------------------------------------------------------- */
/* 5. 事件拆分 fixture：真实 6R J6 滚转穿过 20 mm 静态障碍，两次命中中间有自由样本  */
/* -------------------------------------------------------------------------- */

/**
 * 构造方法：
 * - AXIS-6R home 构型 [6,-20,40,0,-45,0]°，aperture=0.6；
 * - 固定 J1..J5，仅 J6（index 5）从 -130° 线性转到 +130°（2.0 s，整段 260°）；
 * - 20 mm 立方体静态障碍 OBB（id=v01-split-obstacle，kind='bin'），中心取 home 时
 *   TCP 世界坐标 + 0.062 m × TCP 工具局部 +Y 轴（FK/obbAxes 实测
 *   [0.4487268806735984, 1.2921886390476727, -0.028123552090443347]）并四舍五入到 1e-6 m：
 *   [0.448727, 1.292189, -0.028124]；
 * - staticColliders 仅传该障碍物，assets=[]；
 * - 真实扫掠在 dt=0.05 s 时，同一对象对（gripper×v01-split-obstacle:environment）
 *   被中间自由样本拆成两个事件：样本 1..11（t=0.05..0.55 s）与 28..39（t=1.40..1.95 s），
 *   样本 12..27（t=0.60..1.35 s）为自由间隔。
 */
export const SPLIT_EVENT_FIXTURE = {
  id: 'v01-6r-j6-roll-split-events',
  robotId: 'axis-6r' as const,
  baseJointsDeg: [6, -20, 40, 0, -45, 0] as const,
  jointIndex: 5,
  jointLabel: 'J6',
  fromDeg: -130,
  toDeg: 130,
  durationSeconds: 2.0,
  aperture: 0.6,
  timeStepSeconds: 0.05,
  sampleCount: 41,
  obstacle: {
    id: 'v01-split-obstacle',
    kind: 'bin' as const,
    center: [0.448727, 1.292189, -0.028124] as Vec3,
    size: [0.02, 0.02, 0.02] as Vec3,
    quaternion: [0, 0, 0, 1] as Quat,
  },
  expectedPair: {
    source: 'gripper',
    targetId: 'v01-split-obstacle',
    targetKind: 'environment' as const,
  },
  expectedEvents: [
    { firstSampleIndex: 1, lastSampleIndex: 11, firstTime: 0.05, lastTime: 0.55, hitSamples: 11, beforeSampleIndex: 0, afterSampleIndex: 12 },
    { firstSampleIndex: 28, lastSampleIndex: 39, firstTime: 1.4, lastTime: 1.95, hitSamples: 12, beforeSampleIndex: 27, afterSampleIndex: 40 },
  ],
} as const

export function splitEventCollider(): StaticCollider {
  return {
    id: SPLIT_EVENT_FIXTURE.obstacle.id,
    kind: SPLIT_EVENT_FIXTURE.obstacle.kind,
    ...makeOBB([...SPLIT_EVENT_FIXTURE.obstacle.center] as Vec3, [...SPLIT_EVENT_FIXTURE.obstacle.size] as Vec3),
  }
}

export function splitEventFromToJointsDeg(): { from: number[]; to: number[] } {
  const from: number[] = [...SPLIT_EVENT_FIXTURE.baseJointsDeg]
  const to: number[] = [...SPLIT_EVENT_FIXTURE.baseJointsDeg]
  from[SPLIT_EVENT_FIXTURE.jointIndex] = SPLIT_EVENT_FIXTURE.fromDeg
  to[SPLIT_EVENT_FIXTURE.jointIndex] = SPLIT_EVENT_FIXTURE.toDeg
  return { from, to }
}
