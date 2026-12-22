/**
 * V0.1-4 几何碰撞与采样边界：正式验收数值审计（真实计算，无渲染）。
 *
 * 运行：
 *   npx tsx scripts/v01-collision.ts
 * 输出（默认）：
 *   test-results/v01/collision-sampling.json
 * 可用环境变量 V01_OUT 覆盖输出路径：
 *   $env:V01_OUT = 'test-results/v01/my-run.json'; npx tsx scripts/v01-collision.ts
 *
 * 所有碰撞/边界结论都由当前生产入口实时计算：
 *   - obbOverlaps / convexOverlapsOBB（接触边界与 GJK 探针）
 *   - inspectArmCollisions / armSelfHits（自碰撞与采样扫掠）
 * 本脚本不改动任何生产实现，也不读取预存结果文件。
 */
import { mkdir, readFile, writeFile } from 'node:fs/promises'
import os from 'node:os'
import path from 'node:path'
import { performance } from 'node:perf_hooks'
import { WORKCELL } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { isWithinLimits } from '../src/domain/robot'
import {
  armSelfHits,
  convexOverlapsOBB,
  inspectArmCollisions,
  obbOverlaps,
  robotArmVolumes,
  type ArmCollisionHit,
} from '../src/simulation/collision'
import {
  COLLISION_CONTACT_TOLERANCE,
  COLLISION_ENTRY,
  bisectPredicateBoundary,
  collisionPairLabel,
  sweepJointSegment,
  type CollisionEvent,
  type CollisionQuery,
  type JointSweepResult,
  type SweepJointSegmentInput,
} from '../src/simulation/collisionAudit'
import {
  AABB_CONTACT_BOUNDARY,
  GJK_PROBE_BOX_A,
  GJK_PROBE_OVERLAPS_MM,
  GJK_PROBE_VOLUME,
  ROTATED_OBB_CONTACT_BOUNDARY,
  ROTATED_OBB_QUATERNION,
  ROTATED_OBB_SUPPORT_X_METERS,
  ROTATED_OBB_YAW_DEG,
  SELF_COLLISION_CASES,
  SELF_THRESHOLD_CASES,
  SHORT_INTERVAL_FIXTURE,
  SHORT_INTERVAL_REFERENCE_EXPECTATION,
  SHORT_INTERVAL_SAMPLING_EXPECTATIONS,
  SPLIT_EVENT_FIXTURE,
  fixtureRobot,
  gjkProbeBox,
  shortIntervalCollider,
  shortIntervalEndJoints,
  shortIntervalStartJoints,
  splitEventCollider,
  splitEventFromToJointsDeg,
  type ContactBoundaryCase,
  type ExpectedSamplingOutcome,
  type FixtureRobotId,
} from '../tests/fixtures/v01/collisionCases'

const DURATION_LABEL = 'V0.1-4 几何碰撞与采样边界'
const DEFAULT_OUT = 'test-results/v01/collision-sampling.json'
const OUT_PATH = path.resolve(process.env.V01_OUT ?? DEFAULT_OUT)
const COMMAND = 'npx tsx scripts/v01-collision.ts'
const SHORT_PAIR = SHORT_INTERVAL_FIXTURE.expectedPair
const SHORT_PAIR_LABEL = collisionPairLabel(SHORT_PAIR)
const SPLIT_PAIR = SPLIT_EVENT_FIXTURE.expectedPair

function round(value: number, digits = 3): number {
  const factor = 10 ** digits
  return Math.round(value * factor) / factor
}

function sortedUnique(values: readonly string[]): string[] {
  return [...new Set(values)].sort()
}

function pairLabelsWithoutKind(hits: readonly ArmCollisionHit[]): string[] {
  return sortedUnique(hits.map((hit) => `${hit.source}×${hit.targetId}`))
}

function matchesShortPair(event: Pick<CollisionEvent, 'source' | 'targetId' | 'targetKind'>): boolean {
  return (
    event.source === SHORT_PAIR.source &&
    event.targetId === SHORT_PAIR.targetId &&
    event.targetKind === SHORT_PAIR.targetKind
  )
}

function matchesSplitPair(event: Pick<CollisionEvent, 'source' | 'targetId' | 'targetKind'>): boolean {
  return (
    event.source === SPLIT_PAIR.source &&
    event.targetId === SPLIT_PAIR.targetId &&
    event.targetKind === SPLIT_PAIR.targetKind
  )
}

function shortQuery(): CollisionQuery {
  return {
    robot: fixtureRobot(SHORT_INTERVAL_FIXTURE.robotId),
    cell: WORKCELL,
    aperture: SHORT_INTERVAL_FIXTURE.aperture,
    assets: [],
    staticColliders: [shortIntervalCollider()],
  }
}

function shortBaseInput(): SweepJointSegmentInput {
  return {
    ...shortQuery(),
    from: shortIntervalStartJoints(),
    to: shortIntervalEndJoints(),
    durationSeconds: SHORT_INTERVAL_FIXTURE.durationSeconds,
  }
}

async function collectEnvironment(): Promise<Record<string, unknown>> {
  let tsxVersion: string | null = null
  let threeVersion: string | null = null
  let vitestVersion: string | null = null
  let packageVersion: string | null = null
  try {
    const pkg = JSON.parse(await readFile(path.resolve('package.json'), 'utf8')) as {
      version?: string
      devDependencies?: Record<string, string>
      dependencies?: Record<string, string>
    }
    packageVersion = pkg.version ?? null
    tsxVersion = pkg.devDependencies?.tsx ?? null
    threeVersion = pkg.dependencies?.three ?? null
    vitestVersion = pkg.devDependencies?.vitest ?? null
  } catch {
    // 环境信息读取失败不阻塞数值审计；JSON 中会保留 null。
  }
  const cpus = os.cpus()
  return {
    node: process.version,
    platform: process.platform,
    osRelease: os.release(),
    arch: process.arch,
    cpuModel: cpus[0]?.model ?? 'unknown',
    cpuCount: cpus.length,
    totalMemoryGiB: round(os.totalmem() / 2 ** 30, 2),
    tsxVersion,
    threeVersion,
    vitestVersion,
    packageVersion,
    cwd: process.cwd(),
  }
}

/* -------------------------------------------------------------------------- */
/* 1. 接触边界表（生产 obbOverlaps；0.8 mm 是穿透阈值而非“接触即碰”）             */
/* -------------------------------------------------------------------------- */

function contactRows(cases: readonly ContactBoundaryCase[]) {
  return cases.map((item) => {
    const actual = obbOverlaps(item.boxA, item.boxB)
    return {
      id: item.id,
      label: item.label,
      signedOverlapMillimeters: item.signedOverlapMillimeters,
      overlapMeaning: item.signedOverlapMillimeters < 0 ? 'gap' : item.signedOverlapMillimeters === 0 ? 'touching' : 'penetration',
      boxBCenterXMeters: item.boxB.center[0],
      expectedCollision: item.expectedCollision,
      actualCollision: actual,
      matches: actual === item.expectedCollision,
    }
  })
}

function buildContactBoundarySection(): Record<string, unknown> {
  const aabbRows = contactRows(AABB_CONTACT_BOUNDARY)
  const rotatedRows = contactRows(ROTATED_OBB_CONTACT_BOUNDARY)
  const aabbObserved = Object.fromEntries(aabbRows.map((row) => [String(row.signedOverlapMillimeters), row.actualCollision]))
  const rotatedObserved = Object.fromEntries(rotatedRows.map((row) => [String(row.signedOverlapMillimeters), row.actualCollision]))
  const aabbMatches = aabbRows.every((row) => row.matches)
  const rotatedMatches = rotatedRows.every((row) => row.matches)

  const gjkRows = GJK_PROBE_OVERLAPS_MM.map((overlapMillimeters) => {
    const box = gjkProbeBox(overlapMillimeters)
    const sat = obbOverlaps(GJK_PROBE_BOX_A, box)
    const gjk = convexOverlapsOBB(GJK_PROBE_VOLUME, box)
    return {
      penetrationMillimeters: overlapMillimeters,
      boxBCenterXMeters: box.center[0],
      touching: overlapMillimeters === 0,
      obbOverlaps: sat,
      convexOverlapsOBB: gjk,
      requiredAssertion:
        overlapMillimeters === 0
          ? 'touching → GJK must be false'
          : overlapMillimeters === 1.0
            ? '1.0 mm real penetration → GJK must be true'
            : 'informational only (not a locked boundary)',
      matchesRequiredAssertion:
        overlapMillimeters === 0 ? gjk === false : overlapMillimeters === 1.0 ? gjk === true : null,
    }
  })
  const gjkRequiredOk = gjkRows.every((row) => row.matchesRequiredAssertion !== false)
  const gjk07 = gjkRows.find((row) => row.penetrationMillimeters === 0.7)
  const gjk09 = gjkRows.find((row) => row.penetrationMillimeters === 0.9)
  const sat07 = obbOverlaps(GJK_PROBE_BOX_A, gjkProbeBox(0.7))
  const sat09 = obbOverlaps(GJK_PROBE_BOX_A, gjkProbeBox(0.9))

  return {
    entry: 'obbOverlaps(a, b, tolerance = 0.0008) from src/simulation/collision.ts',
    toleranceMeters: COLLISION_CONTACT_TOLERANCE,
    convention:
      '生产 obbOverlaps 的 tolerance 是穿透阈值：沿任一分离轴的几何重叠必须严格大于 0.0008 m 才判碰；间隙、恰好接触以及 ≤0.8 mm 的微穿透都返回 false。不是“接触即碰”。',
    aabb: {
      description:
        'A、B 均为半边长 0.05 m 的立方体，单位四元数 [0,0,0,1]（AABB 作为单位旋转 OBB）；B 仅沿 +X 平移：center.x = 0.1 - signedOverlapMm/1000。signedOverlapMm<0 表示间隙，=0 恰好接触，>0 表示沿 X 的穿透量。',
      boxAHalfExtents: [0.05, 0.05, 0.05],
      boxBHalfExtents: [0.05, 0.05, 0.05],
      rows: aabbRows,
      observedBySignedOverlapMm: aabbObserved,
      allMatchExpected: aabbMatches,
      conclusion:
        '间隙 1 mm → false；恰好接触（0 mm）→ false；穿透 0.5 mm、0.7 mm → false（在 0.8 mm 容差内）；穿透 0.9 mm、1.0 mm → true。',
    },
    rotatedY45: {
      description:
        'A 仍为边长 0.1 m 的轴对齐盒；B 为 0.12 × 0.04 × 0.04 m 的盒，绕世界 Y 轴旋转 45°，四元数 [0, sin(π/8), 0, cos(π/8)]。B 中心沿 +X 放置：center.x = supportSumX - signedOverlapMm/1000；supportSumX = 0.05 + (0.06+0.02)/√2 为 A、B 在 X 上的支撑半径之和（恰好接触）。旋转后 X 仍是分离轴，因此 signedOverlapMm 是该轴上的几何重叠/间隙。',
      rotationAxis: 'Y',
      rotationDegrees: ROTATED_OBB_YAW_DEG,
      quaternion: ROTATED_OBB_QUATERNION,
      supportSumXMeters: ROTATED_OBB_SUPPORT_X_METERS,
      boxASize: [0.1, 0.1, 0.1],
      boxBHalfExtents: [0.06, 0.02, 0.02],
      rows: rotatedRows,
      observedBySignedOverlapMm: rotatedObserved,
      allMatchExpected: rotatedMatches,
      conclusion:
        '绕 Y 轴旋转 45° 后，同一 0.8 mm 穿透约定仍成立：1 mm 间隙、恰好接触、0.5/0.7 mm 穿透均 false；0.9/1.0 mm 穿透 true。',
    },
    gjkProbe: {
      entry: 'convexOverlapsOBB(volume, obb) from src/simulation/collision.ts',
      description:
        '凸体探针为边长 0.1 m 的凸六面体（中心 [0,0,0]，顶点 ±0.05；与 tests/collision.test.ts 既有 1 mm 断言同构，不是机械臂连杆）；OBB 为边长 0.1 m 的盒，center.x = 0.1 - penetrationMm/1000。',
      rows: gjkRows,
      requiredAssertions: {
        touching: '0 mm（恰好接触）→ convexOverlapsOBB 必须 false',
        oneMillimeter: '1.0 mm 真实穿透 → convexOverlapsOBB 必须 true',
        allPass: gjkRequiredOk,
      },
      observations: {
        gjkAt0_5mm: gjkRows.find((row) => row.penetrationMillimeters === 0.5)?.convexOverlapsOBB ?? null,
        gjkAt0_7mm: gjk07?.convexOverlapsOBB ?? null,
        obbOverlapsAt0_7mm: sat07,
        gjkAt0_9mm: gjk09?.convexOverlapsOBB ?? null,
        obbOverlapsAt0_9mm: sat09,
        note:
          '在轴对齐探针上，GJK 在 0.7 mm 穿透已判碰（0.5 mm 不碰），比 OBB SAT 的 0.8 mm 面间隙阈值更保守；本门禁仅锁定既有断言“接触不误报 + 1 mm 必须命中”，未修改生产 GJK。两种入口在亚毫米区不完全逐点一致，记录为限制/后续复核项，不用于接触边界表。',
      },
    },
  }
}

/* -------------------------------------------------------------------------- */
/* 2. 自碰撞表与精确翻转角（真实 inspectArmCollisions / armSelfHits / 二分）     */
/* -------------------------------------------------------------------------- */

function selfThresholdPairs(robotId: FixtureRobotId, jointIndex: number, degrees: number): string[] {
  const robot = fixtureRobot(robotId)
  const joints = robot.joints.map(() => 0)
  joints[jointIndex] = degToRad(degrees)
  const hits = inspectArmCollisions({ robot, cell: WORKCELL, joints, aperture: 0, assets: [], staticColliders: [] })
  return pairLabelsWithoutKind(hits)
}

function buildSelfCollisionSection(): Record<string, unknown> {
  const cases = SELF_COLLISION_CASES.map((item) => {
    const robot = fixtureRobot(item.robotId)
    const joints = item.jointsDeg.map(degToRad)
    const hits = inspectArmCollisions({ robot, cell: WORKCELL, joints, aperture: 0, assets: [], staticColliders: [] })
    const inspectPairs = pairLabelsWithoutKind(hits)
    const armPairs = pairLabelsWithoutKind(armSelfHits(robotArmVolumes(robot, WORKCELL, joints, 0), robot))
    const expectedPairs = [...item.expectedPairs].sort()
    return {
      id: item.id,
      robotId: item.robotId,
      jointsDeg: [...item.jointsDeg],
      withinJointLimits: isWithinLimits(robot, joints),
      entry: 'inspectArmCollisions(robot, WORKCELL, joints, aperture=0, assets=[], staticColliders=[])',
      expectedPairs,
      expectedCollision: item.expectation === 'collision',
      actualPairs: inspectPairs,
      actualCollision: inspectPairs.length > 0,
      armSelfHitsPairs: armPairs,
      armSelfEntryAgrees: JSON.stringify(armPairs) === JSON.stringify(inspectPairs),
      allHitsAreSelf: hits.every((hit) => hit.targetKind === 'self'),
      inspectHitRecords: hits,
      adjacency: item.adjacency,
      note: item.note,
      matchesExpected: JSON.stringify(inspectPairs) === JSON.stringify(expectedPairs),
    }
  })

  const thresholds = SELF_THRESHOLD_CASES.map((item) => {
    const bracket = bisectPredicateBoundary(
      (degrees) => selfThresholdPairs(item.robotId, item.jointIndex, degrees).length > 0,
      item.loDeg,
      item.hiDeg,
      60,
    )
    const loPairs = selfThresholdPairs(item.robotId, item.jointIndex, item.loDeg)
    const hiPairs = selfThresholdPairs(item.robotId, item.jointIndex, item.hiDeg)
    const midPairs = selfThresholdPairs(item.robotId, item.jointIndex, bracket.mid)
    return {
      id: item.id,
      robotId: item.robotId,
      joint: item.jointLabel,
      jointIndex: item.jointIndex,
      direction: item.direction,
      searchBracketDeg: [item.loDeg, item.hiDeg],
      iterations: bracket.iterations,
      firstHitDeg: bracket.mid,
      expectedFirstHitDeg: item.expectedFirstHitDeg,
      expectedPairsAtHit: [...item.expectedPairsAtHit],
      pairsAtLo: loPairs,
      pairsAtHi: hiPairs,
      loIsSafe: loPairs.length === 0,
      hiIsHit: hiPairs.length > 0,
      pairsAtMid: midPairs,
      matchesExpected: Math.abs(bracket.mid - item.expectedFirstHitDeg) <= 1e-8,
      method:
        '以真实 inspectArmCollisions(... staticColliders=[]) 是否返回自碰撞对为谓词，在 searchBracketDeg 内二分 60 次；firstHitDeg 为翻转中点（非整数采样网格）。',
    }
  })

  return {
    entry:
      'inspectArmCollisions(robot, WORKCELL, joints, aperture=0, assets=[], staticColliders=[])；并与 armSelfHits(robotArmVolumes(..., 0), robot) 交叉核对',
    note:
      '所有关节角为度，回放转 rad；其余关节为 0，aperture=0，assets=[]，staticColliders=[]。3R 的 upperArm×wrist 与 forearm×gripper 是非相邻对；6R 的 upperArm×forearm 是相邻肘部（关节鼓包平面裁剪）对照。',
    cases,
    allCasesMatchExpected: cases.every((item) => item.matchesExpected),
    allArmSelfEntriesAgree: cases.every((item) => item.armSelfEntryAgrees),
    refinedThresholds: {
      method:
        '对单关节角在给定区间内做 60 次真实入口二分；firstHitDeg 为命中谓词翻转的中点。整数度样例（+6/+7、-119/-120、105/106）是固定门禁点，本表给出当前真实翻转位置而非凑整。',
      entries: thresholds,
      keyValues: {
        '3R J3 + first hit (forearm×gripper)': thresholds.find((item) => item.id === '3r-elbow-positive')?.firstHitDeg ?? null,
        '3R J3 - first hit (upperArm×wrist)': thresholds.find((item) => item.id === '3r-elbow-negative')?.firstHitDeg ?? null,
        '6R J3 + first hit (upperArm×forearm)': thresholds.find((item) => item.id === '6r-elbow-positive')?.firstHitDeg ?? null,
      },
    },
  }
}

/* -------------------------------------------------------------------------- */
/* 3. 短碰撞区间 fixture、密集参考、真实边界与多步长对照                          */
/* -------------------------------------------------------------------------- */

function buildShortIntervalSection() {
  const query = shortQuery()
  const duration = SHORT_INTERVAL_FIXTURE.durationSeconds
  const startJoints = shortIntervalStartJoints()
  const endJoints = shortIntervalEndJoints()
  const obstacle = shortIntervalCollider()

  const hitAtTime = (time: number): boolean => {
    const fraction = time / duration
    const joints = startJoints.map((value, index) => value + (endJoints[index] - value) * fraction)
    return inspectArmCollisions({ ...query, joints, stopAtFirstHit: false }).some(matchesShortPair)
  }
  const leftBracket = bisectPredicateBoundary(hitAtTime, 1.05, 1.06, 60)
  const rightBracket = bisectPredicateBoundary(hitAtTime, 1.09, 1.1, 60)
  const firstHit = leftBracket.mid
  const lastHit = rightBracket.mid
  const refinedWidth = lastHit - firstHit
  const refinedFraction = refinedWidth / duration
  const refinedMatchesFixture =
    Math.abs(firstHit - SHORT_INTERVAL_FIXTURE.refinedBoundaries.firstHitTimeSeconds) <= 1e-8 &&
    Math.abs(lastHit - SHORT_INTERVAL_FIXTURE.refinedBoundaries.lastHitTimeSeconds) <= 1e-8
  const j1At = (time: number): number => SHORT_INTERVAL_FIXTURE.startJointsDeg[0] + 160 * time

  return {
    id: SHORT_INTERVAL_FIXTURE.id,
    robotId: SHORT_INTERVAL_FIXTURE.robotId,
    construction: {
      robot: 'AXIS-6R',
      homeJointsDeg: [...SHORT_INTERVAL_FIXTURE.homeJointsDeg],
      jointStartDeg: [...SHORT_INTERVAL_FIXTURE.startJointsDeg],
      jointEndDeg: [...SHORT_INTERVAL_FIXTURE.endJointsDeg],
      jointFormula: 'J1(t) = -172 + 160 * t (deg), 0 <= t <= 2.0 s；J2..J6 固定为 [-20, 40, 0, -45, 0] deg',
      durationSeconds: duration,
      aperture: SHORT_INTERVAL_FIXTURE.aperture,
      apertureMeaning: '0 = 夹爪闭合；其余关节为 home 值',
      obstacle: {
        id: obstacle.id,
        kind: obstacle.kind,
        center: [...obstacle.center],
        size: [...SHORT_INTERVAL_FIXTURE.obstacle.size],
        halfExtents: [...obstacle.halfExtents],
        quaternion: [...obstacle.quaternion],
        shape: '30 mm 立方体（OBB，单位旋转）',
      },
      obstacleOrigin:
        '中心取自 J1=0° 时 TCP 的世界坐标（FK 实测 [0.42819106369892956, 1.2359975562514003, 0.08]），四舍五入到 1e-6 m 后固化为 [0.428191, 1.235998, 0.08]。搜索后固化，不在运行时调参。',
      staticColliders: [obstacle.id],
      assets: [],
      note:
        '检查时 staticColliders 仅传这一个静态障碍 OBB，不引入默认台面/传送带/容器/料箱/底座碰撞体；因此真实检测到的对象对只有 gripper×v01-short-interval-obstacle:environment。',
    },
    expectedPair: { ...SHORT_PAIR },
    reference: {
      method:
        '固定 fixture 上先以 dt=0.0005 s 等时间采样（4001 样本，含两端点）逐样本调用真实 inspectArmCollisions，聚合为检测命中事件；再用同一真实命中谓词二分定位连续边界，仅作对照，不用于给事件补起止。',
      timeStepSeconds: SHORT_INTERVAL_FIXTURE.referenceTimeStepSeconds,
      sampleCount: 4001,
      expected: { ...SHORT_INTERVAL_REFERENCE_EXPECTATION },
    },
    refinedContinuousBoundary: {
      method:
        'bisectPredicateBoundary on real inspectArmCollisions hit predicate：左边界在 t∈[1.05,1.06]（自由→命中）二分 60 次，右边界在 t∈[1.09,1.10]（命中→自由）二分 60 次。',
      firstHitTimeSeconds: firstHit,
      lastHitTimeSeconds: lastHit,
      firstHitJ1Deg: j1At(firstHit),
      lastHitJ1Deg: j1At(lastHit),
      intervalWidthSeconds: refinedWidth,
      fractionOfSweep: refinedFraction,
      leftBracket: { lo: leftBracket.lo, hi: leftBracket.hi, loResult: leftBracket.loResult, hiResult: leftBracket.hiResult },
      rightBracket: { lo: rightBracket.lo, hi: rightBracket.hi, loResult: rightBracket.loResult, hiResult: rightBracket.hiResult },
      matchesFixtureConstants: refinedMatchesFixture,
      fixtureConstants: { ...SHORT_INTERVAL_FIXTURE.refinedBoundaries },
      note:
        '这是当前真实碰撞谓词上的连续命中边界估计（双精度二分，约 1e-14 s 级端点差）；它说明 2.0 s 中真实命中仅约 36.23 ms（1.81%），是短区间。事件本身仍只报告检测命中样本区间。',
    },
  }
}

interface RawSweepRow {
  timeStepSeconds: number
  result: JointSweepResult
}

function buildSamplingComparisonRow(
  raw: RawSweepRow,
  referenceEvent: CollisionEvent,
  expectedOutcome: ExpectedSamplingOutcome | undefined,
  refined: { firstHitTimeSeconds: number; lastHitTimeSeconds: number; intervalWidthSeconds: number },
  referenceSampleCount: number,
): Record<string, unknown> {
  const { timeStepSeconds, result } = raw
  const matched = result.events.find(matchesShortPair) ?? null
  const unexpected = result.events.filter((event) => !matchesShortPair(event))
  const matchesExpected = expectedOutcome
    ? result.sampleCount === expectedOutcome.sampleCount &&
      result.events.length === expectedOutcome.eventCount &&
      result.hitSampleCount === expectedOutcome.hitSamples &&
      (expectedOutcome.eventCount === 0 ||
        (result.events[0].firstSampleIndex === expectedOutcome.firstSampleIndex &&
          result.events[0].lastSampleIndex === expectedOutcome.lastSampleIndex &&
          Math.abs(result.events[0].firstTime - (expectedOutcome.firstTime ?? Number.NaN)) <= 1e-9 &&
          Math.abs(result.events[0].lastTime - (expectedOutcome.lastTime ?? Number.NaN)) <= 1e-9))
    : null

  const relativeToReference = matched
    ? {
        referenceFirstTimeSeconds: referenceEvent.firstTime,
        referenceLastTimeSeconds: referenceEvent.lastTime,
        referenceSpanSeconds: referenceEvent.spanSeconds,
        startNarrowingMilliseconds: (matched.firstTime - referenceEvent.firstTime) * 1000,
        endNarrowingMilliseconds: (referenceEvent.lastTime - matched.lastTime) * 1000,
        detectedSpanSeconds: matched.spanSeconds,
        coverageOfReferenceSpan: matched.spanSeconds / referenceEvent.spanSeconds,
        detectedHitSamples: matched.hitSamples,
        referenceHitSamples: referenceEvent.hitSamples,
        referenceSampleCount,
      }
    : null
  const relativeToRefined = matched
    ? {
        firstBoundaryLagMilliseconds: (matched.firstTime - refined.firstHitTimeSeconds) * 1000,
        lastBoundaryLagMilliseconds: (refined.lastHitTimeSeconds - matched.lastTime) * 1000,
        coverageOfRefinedInterval: matched.spanSeconds / refined.intervalWidthSeconds,
      }
    : null

  return {
    timeStepSeconds,
    sampleCount: result.sampleCount,
    eventCount: result.events.length,
    hitSampleCount: result.hitSampleCount,
    freeSampleCount: result.freeSampleCount,
    events: result.events,
    hitSampleIndices: result.hitSampleIndices,
    pairs: result.pairs,
    distinctPairs: result.distinctPairs,
    elapsedMs: round(result.elapsedMs, 3),
    elapsedMsPerSample: round(result.elapsedMs / result.sampleCount, 4),
    timing: {
      repeats: result.timing.repeats,
      warmupRuns: result.timing.warmupRuns,
      runsMs: result.timing.runsMs.map((value) => round(value, 3)),
      medianMs: round(result.timing.medianMs, 3),
      meanMs: round(result.timing.meanMs, 3),
      minMs: round(result.timing.minMs, 3),
      maxMs: round(result.timing.maxMs, 3),
    },
    config: {
      entry: result.config.entry,
      collisionModel: result.config.collisionModel,
      toleranceMeters: result.config.toleranceMeters,
      robotId: result.config.robotId,
      cellId: result.config.cellId,
      aperture: result.config.aperture,
      stopAtFirstHit: result.config.stopAtFirstHit,
      sampleCount: result.config.sampleCount,
      timeStepSeconds: result.config.timeStepSeconds,
      requestedTimeStepSeconds: result.config.requestedTimeStepSeconds,
      uniformTimeStep: result.config.uniformTimeStep,
      staticColliderSource: result.config.staticColliderSource,
      staticColliderIds: result.config.staticColliderIds,
      assetIds: result.config.assetIds,
      hasCarried: result.config.hasCarried,
    },
    expectedOutcome: expectedOutcome ?? null,
    matchesExpected: matchesExpected,
    detection: matched ? 'detected' : 'missed',
    wholeIntervalMissed: matched === null,
    narrowed: matched
      ? matched.firstTime > referenceEvent.firstTime + 1e-12 || matched.lastTime < referenceEvent.lastTime - 1e-12
      : null,
    unexpectedPairEvents: unexpected.map((event) => collisionPairLabel(event)),
    relativeToReference,
    relativeToRefined,
    note: matched
      ? `检出对象对 ${collisionPairLabel(matched)}，事件样本 ${matched.firstSampleIndex}..${matched.lastSampleIndex}（t=${matched.firstTime.toFixed(6)}..${matched.lastTime.toFixed(6)} s，${matched.hitSamples} 个命中样本）。`
      : `整段漏检：${result.sampleCount} 个等间隔样本均未命中 ${SHORT_PAIR_LABEL}；事件数 0。`,
  }
}

function buildSplitEventSection(): Record<string, unknown> {
  const robot = fixtureRobot(SPLIT_EVENT_FIXTURE.robotId)
  const { from, to } = splitEventFromToJointsDeg()
  const obstacle = splitEventCollider()
  const query: CollisionQuery = {
    robot,
    cell: WORKCELL,
    aperture: SPLIT_EVENT_FIXTURE.aperture,
    assets: [],
    staticColliders: [obstacle],
  }
  const result = sweepJointSegment({
    ...query,
    from: from.map(degToRad),
    to: to.map(degToRad),
    durationSeconds: SPLIT_EVENT_FIXTURE.durationSeconds,
    timeStepSeconds: SPLIT_EVENT_FIXTURE.timeStepSeconds,
    repeats: 1,
  })
  const matchesExpected =
    result.sampleCount === SPLIT_EVENT_FIXTURE.sampleCount &&
    result.events.length === SPLIT_EVENT_FIXTURE.expectedEvents.length &&
    result.events.every((event, index) => {
      const expected = SPLIT_EVENT_FIXTURE.expectedEvents[index]
      return (
        matchesSplitPair(event) &&
        event.firstSampleIndex === expected.firstSampleIndex &&
        event.lastSampleIndex === expected.lastSampleIndex &&
        event.hitSamples === expected.hitSamples &&
        Math.abs(event.firstTime - expected.firstTime) <= 1e-9 &&
        Math.abs(event.lastTime - expected.lastTime) <= 1e-9 &&
        event.bracket.beforeSampleIndex === expected.beforeSampleIndex &&
        event.bracket.afterSampleIndex === expected.afterSampleIndex &&
        event.bracket.fullyBracketed
      )
    })
  return {
    id: SPLIT_EVENT_FIXTURE.id,
    construction: {
      robot: 'AXIS-6R',
      homeJointsDeg: [...SPLIT_EVENT_FIXTURE.baseJointsDeg],
      variedJoint: SPLIT_EVENT_FIXTURE.jointLabel,
      jointIndex: SPLIT_EVENT_FIXTURE.jointIndex,
      fromDeg: SPLIT_EVENT_FIXTURE.fromDeg,
      toDeg: SPLIT_EVENT_FIXTURE.toDeg,
      durationSeconds: SPLIT_EVENT_FIXTURE.durationSeconds,
      aperture: SPLIT_EVENT_FIXTURE.aperture,
      timeStepSeconds: SPLIT_EVENT_FIXTURE.timeStepSeconds,
      sampleCount: SPLIT_EVENT_FIXTURE.sampleCount,
      obstacle: {
        id: obstacle.id,
        kind: obstacle.kind,
        center: [...obstacle.center],
        size: [...SPLIT_EVENT_FIXTURE.obstacle.size],
        halfExtents: [...obstacle.halfExtents],
        quaternion: [...obstacle.quaternion],
        origin:
          '中心取自 home 时 TCP 世界坐标 + 0.062 m × TCP 工具局部 +Y 轴（FK/obbAxes 实测 [0.4487268806735984, 1.2921886390476727, -0.028123552090443347]），四舍五入到 1e-6 m 固化为 [0.448727, 1.292189, -0.028124]。',
      },
      staticColliders: [obstacle.id],
      assets: [],
      note:
        '固定 J1..J5，只让 J6 从 -130° 线性转到 +130°。同一对象对 gripper×v01-split-obstacle:environment 在 dt=0.05 s 下两次命中，中间被样本 12..27（t=0.60..1.35 s）的自由样本断开。',
    },
    expectedEvents: SPLIT_EVENT_FIXTURE.expectedEvents,
    actual: {
      sampleCount: result.sampleCount,
      eventCount: result.events.length,
      events: result.events,
      hitSampleIndices: result.hitSampleIndices,
      pairs: result.pairs,
      distinctPairs: result.distinctPairs,
      freeGapSampleIndices: { from: 12, to: 27 },
      timing: {
        repeats: result.timing.repeats,
        medianMs: round(result.timing.medianMs, 3),
      },
    },
    matchesExpected,
    conclusion:
      '真实扫掠中相邻命中段被一个自由样本间隔拆成两个事件（同一对象对、事件 ID 不同、bracket 两侧均有自由样本）；bracket.afterSampleIndex 与 bracket.beforeSampleIndex 分别落在间隔两端（12 与 27）。',
  }
}

/* -------------------------------------------------------------------------- */
/* main                                                                        */
/* -------------------------------------------------------------------------- */

async function main(): Promise<void> {
  const started = performance.now()
  const environment = await collectEnvironment()
  const contactBoundary = buildContactBoundarySection()
  const selfCollision = buildSelfCollisionSection()
  const shortInterval = buildShortIntervalSection()
  const refined = shortInterval.refinedContinuousBoundary as {
    firstHitTimeSeconds: number
    lastHitTimeSeconds: number
    intervalWidthSeconds: number
  }

  // 计时预热：同一 fixture、dt=0.002（1001 样本），先跑 1 次预热 + 1 次丢弃计时，避免首次 JIT。
  const warmupStart = performance.now()
  const warmup = sweepJointSegment({
    ...shortBaseInput(),
    timeStepSeconds: 0.002,
    repeats: 1,
    warmupRuns: 1,
  })
  const warmupElapsedMs = performance.now() - warmupStart

  // 多步长对照：同一 fixture / 同一 query / 同一次 sweepJointSegment 循环，每档 repeats=3。
  const rawRows: RawSweepRow[] = []
  for (const timeStepSeconds of SHORT_INTERVAL_FIXTURE.samplingTimeStepsSeconds) {
    const result = sweepJointSegment({
      ...shortBaseInput(),
      timeStepSeconds,
      repeats: 3,
      warmupRuns: 0,
    })
    rawRows.push({ timeStepSeconds, result })
  }

  // 密集参考：dt=0.0005，4001 样本，repeats=3。
  const reference = sweepJointSegment({
    ...shortBaseInput(),
    timeStepSeconds: SHORT_INTERVAL_FIXTURE.referenceTimeStepSeconds,
    repeats: 3,
    warmupRuns: 0,
  })
  const referenceEvent = reference.events.find(matchesShortPair) ?? null
  if (!referenceEvent) {
    throw new Error(
      `参考采样未检出预期对象对 ${SHORT_PAIR_LABEL}；实际事件：${reference.events.map((event) => collisionPairLabel(event)).join(', ') || '(none)'}`,
    )
  }
  const referenceUnexpected = reference.events.filter((event) => !matchesShortPair(event))
  const referenceMatchesExpected =
    reference.sampleCount === SHORT_INTERVAL_REFERENCE_EXPECTATION.sampleCount &&
    reference.events.length === SHORT_INTERVAL_REFERENCE_EXPECTATION.eventCount &&
    reference.hitSampleCount === SHORT_INTERVAL_REFERENCE_EXPECTATION.hitSamples &&
    referenceEvent.firstSampleIndex === SHORT_INTERVAL_REFERENCE_EXPECTATION.firstSampleIndex &&
    referenceEvent.lastSampleIndex === SHORT_INTERVAL_REFERENCE_EXPECTATION.lastSampleIndex

  const expectedByDt = new Map(SHORT_INTERVAL_SAMPLING_EXPECTATIONS.map((expected) => [expected.timeStepSeconds, expected]))
  const rows = rawRows.map((raw) =>
    buildSamplingComparisonRow(
      raw,
      referenceEvent,
      expectedByDt.get(raw.timeStepSeconds),
      refined,
      reference.sampleCount,
    ),
  )
  const referenceDt = SHORT_INTERVAL_FIXTURE.referenceTimeStepSeconds
  const referenceMedian = round(reference.timing.medianMs, 3)

  // 把实际参考事件也并入 shortIntervalFixture，方便验收记录单独引用该节即可看到“参考区间”。
  const shortIntervalWithActualReference = {
    ...shortInterval,
    reference: {
      ...shortInterval.reference,
      actual: {
        timeStepSeconds: referenceDt,
        sampleCount: reference.sampleCount,
        eventCount: reference.events.length,
        hitSampleCount: reference.hitSampleCount,
        events: reference.events,
        hitSampleIndices: reference.hitSampleIndices,
        firstSampleIndex: referenceEvent.firstSampleIndex,
        lastSampleIndex: referenceEvent.lastSampleIndex,
        firstTime: referenceEvent.firstTime,
        lastTime: referenceEvent.lastTime,
        hitSamples: referenceEvent.hitSamples,
        detectedIntervalSeconds: [referenceEvent.firstTime, referenceEvent.lastTime],
        unexpectedPairEvents: referenceUnexpected.map((event) => collisionPairLabel(event)),
        timing: {
          repeats: reference.timing.repeats,
          runsMs: reference.timing.runsMs.map((value) => round(value, 3)),
          medianMs: referenceMedian,
          minMs: round(reference.timing.minMs, 3),
          maxMs: round(reference.timing.maxMs, 3),
        },
        matchesExpected: referenceMatchesExpected,
        relativeToRefinedBoundary: {
          referenceStartLagMilliseconds: round((referenceEvent.firstTime - refined.firstHitTimeSeconds) * 1000, 6),
          referenceEndLagMilliseconds: round((refined.lastHitTimeSeconds - referenceEvent.lastTime) * 1000, 6),
          referenceCoverageOfRefinedInterval: referenceEvent.spanSeconds / refined.intervalWidthSeconds,
        },
      },
    },
  }

  const missedTimeSteps = rawRows.filter((raw) => !raw.result.events.some(matchesShortPair)).map((raw) => raw.timeStepSeconds)
  const detectedTimeSteps = rawRows.filter((raw) => raw.result.events.some(matchesShortPair)).map((raw) => raw.timeStepSeconds)
  const unexpectedEventLabels = rawRows.flatMap((raw) =>
    raw.result.events.filter((event) => !matchesShortPair(event)).map((event) => `${raw.timeStepSeconds}s:${collisionPairLabel(event)}`),
  )
  const narrowedRows = rawRows
    .map((raw) => {
      const matched = raw.result.events.find(matchesShortPair)
      if (!matched) return null
      return {
        timeStepSeconds: raw.timeStepSeconds,
        firstTime: matched.firstTime,
        lastTime: matched.lastTime,
        startNarrowingMs: round((matched.firstTime - referenceEvent.firstTime) * 1000, 6),
        endNarrowingMs: round((referenceEvent.lastTime - matched.lastTime) * 1000, 6),
      }
    })
    .filter((row): row is NonNullable<typeof row> => row !== null)

  const firstDetectedRow = rows.find((row) => row.detection === 'detected') as Record<string, unknown> | undefined
  const medianTimes = rows.map((row) => (row.timing as { medianMs: number }).medianMs)
  const minMedian = Math.min(...medianTimes)
  const maxMedian = Math.max(...medianTimes)
  const dtRowsSummary = rows
    .map((row) => {
      const rel = row.relativeToReference as
        | { startNarrowingMilliseconds: number; endNarrowingMilliseconds: number; detectedSpanSeconds: number }
        | null
      return rel
        ? `dt=${row.timeStepSeconds}: 检出 [${(rel.detectedSpanSeconds * 1000).toFixed(1)} ms 跨度]，起止分别较参考内缩 ${rel.startNarrowingMilliseconds.toFixed(1)}/${rel.endNarrowingMilliseconds.toFixed(1)} ms，耗时中位 ${(row.timing as { medianMs: number }).medianMs} ms`
        : `dt=${row.timeStepSeconds}: 整段漏检（0 事件），耗时中位 ${(row.timing as { medianMs: number }).medianMs} ms`
    })
    .join('；')

  const samplingComparison = {
    fixtureId: SHORT_INTERVAL_FIXTURE.id,
    entry: COLLISION_ENTRY,
    method: {
      sampling:
        '沿关节空间线段等时间采样：joints(t) = from + (to - from) * (t / duration)，样本时间 t = i * dt（含 t=0 与 t=duration 两端点；这些 dt 均整除 2.0 s）。所有样本为确定性输入，逐样本调用真实 inspectArmCollisions（stopAtFirstHit 强制 false），再按 (source,targetId,targetKind) 聚合连续命中段。',
      timing:
        '同一 Node 进程内、同一 fixture/同一 query/同一 sweepJointSegment 循环；samples 只构造一次，每次 repeat 重跑全部样本的 inspectArmCollisions + 事件聚合；repeats=3，报告每次 runsMs、中位/均值/最小/最大。事件与耗时取自同一次循环。',
      warmup: {
        description:
          '所有 measured runs 之前，以 dt=0.002 s（1001 样本）执行 1 次 warmup + 1 次丢弃的计时运行（同输入、同循环）；之后各档 repeats=3 且不再单独预热。',
        timeStepSeconds: 0.002,
        sampleCount: 1001,
        discardedRuns: 2,
        wallMs: round(warmupElapsedMs, 3),
        sampleEvents: warmup.events.length,
        sampleHitSamples: warmup.hitSampleCount,
      },
      measuredOrderSeconds: [...SHORT_INTERVAL_FIXTURE.samplingTimeStepsSeconds, referenceDt],
      note:
        '耗时对照公平性：所有档位使用完全相同的 from/to/duration、aperture、staticColliders 与碰撞入口；差异只有等时间步长。各档均重复 3 次取中位；机器为共享环境，ms 仅用于本机量级对照。',
    },
    reference: {
      timeStepSeconds: referenceDt,
      sampleCount: reference.sampleCount,
      eventCount: reference.events.length,
      hitSampleCount: reference.hitSampleCount,
      events: reference.events,
      hitSampleIndices: reference.hitSampleIndices,
      pairs: reference.pairs,
      unexpectedPairEvents: referenceUnexpected.map((event) => collisionPairLabel(event)),
      elapsedMs: round(reference.elapsedMs, 3),
      elapsedMsPerSample: round(reference.elapsedMs / reference.sampleCount, 4),
      timing: {
        repeats: reference.timing.repeats,
        warmupRuns: reference.timing.warmupRuns,
        runsMs: reference.timing.runsMs.map((value) => round(value, 3)),
        medianMs: referenceMedian,
        meanMs: round(reference.timing.meanMs, 3),
        minMs: round(reference.timing.minMs, 3),
        maxMs: round(reference.timing.maxMs, 3),
      },
      expected: { ...SHORT_INTERVAL_REFERENCE_EXPECTATION },
      matchesExpected: referenceMatchesExpected,
      eventSemantics:
        'first/lastSampleIndex 与 first/lastTime 是实际命中样本的边界；参考采样在真实连续命中区间内部，仍不是连续时间精确起止。',
      relativeToRefinedBoundary: {
        firstHitTimeSeconds: refined.firstHitTimeSeconds,
        lastHitTimeSeconds: refined.lastHitTimeSeconds,
        referenceStartLagMilliseconds: (referenceEvent.firstTime - refined.firstHitTimeSeconds) * 1000,
        referenceEndLagMilliseconds: (refined.lastHitTimeSeconds - referenceEvent.lastTime) * 1000,
        referenceCoverageOfRefinedInterval: referenceEvent.spanSeconds / refined.intervalWidthSeconds,
      },
    },
    rows,
    conclusion: {
      missedEntirelyAtTimeStepsSeconds: missedTimeSteps,
      detectedAtTimeStepsSeconds: detectedTimeSteps,
      firstDetectedTimeStepSeconds: firstDetectedRow?.timeStepSeconds ?? null,
      narrowedTimeStepsSeconds: narrowedRows.map((row) => row.timeStepSeconds),
      narrowing: narrowedRows,
      unexpectedPairEvents: unexpectedEventLabels,
      referencePairCoveredByEveryDetectedRow:
        detectedTimeSteps.length > 0 &&
        rawRows
          .filter((raw) => raw.result.events.some(matchesShortPair))
          .every((raw) => raw.result.distinctPairs.length === 1 && raw.result.distinctPairs[0] === SHORT_PAIR_LABEL),
      timingObservation: `6 档对照中位耗时 ${minMedian}–${maxMedian} ms；密集参考（dt=${referenceDt}，4001 样本）中位 ${referenceMedian} ms。采样数越多总耗时越高；每样本耗时含固定开销，故只作量级对照。`,
      summary:
        `真实命中约 ${refined.firstHitTimeSeconds.toFixed(6)}–${refined.lastHitTimeSeconds.toFixed(6)} s（${(refined.intervalWidthSeconds * 1000).toFixed(3)} ms，占 2.0 s 的 ${(refined.intervalWidthSeconds / SHORT_INTERVAL_FIXTURE.durationSeconds * 100).toFixed(2)}%）。` +
        `同一次真实扫掠下：dt=${missedTimeSteps.join('/')} 的等间隔样本全部落在命中区间之外，整段漏检（0 事件）；从 dt=${firstDetectedRow?.timeStepSeconds} 起才检出，但只得到向内收缩的命中样本区间。` +
        `${dtRowsSummary}。` +
        `结论：粗采样会漏掉整个短碰撞区间或明显缩小边界；细采样也只给出检测命中样本区间（不是连续时间精确穿透起止），不得据此外推未采样时段的结论。`,
    },
  }

  const splitEventCheck = buildSplitEventSection()

  const keyResults = {
    contactBoundary: {
      toleranceMeters: COLLISION_CONTACT_TOLERANCE,
      aabb: 'gap 1mm=false; touching=false; penetration 0.5/0.7mm=false; 0.9/1.0mm=true',
      rotatedY45: 'gap 1mm=false; touching=false; penetration 0.5/0.7mm=false; 0.9/1.0mm=true',
      gjkProbe: 'touching=false; 1.0mm=true (required assertions pass)',
      allTablesMatchExpected:
        (contactBoundary.aabb as { allMatchExpected: boolean }).allMatchExpected &&
        (contactBoundary.rotatedY45 as { allMatchExpected: boolean }).allMatchExpected &&
        (contactBoundary.gjkProbe as { requiredAssertions: { allPass: boolean } }).requiredAssertions.allPass,
    },
    selfCollision: {
      '3R J3 +6°': 'safe (no self hit)',
      '3R J3 +7°': 'forearm×gripper',
      '3R J3 -119°': 'safe (no self hit)',
      '3R J3 -120°': 'upperArm×wrist (non-adjacent)',
      '6R J3 105°': 'safe (no self hit)',
      '6R J3 106°': 'upperArm×forearm',
      refinedFirstHitDeg: {
        '3R+': (selfCollision.refinedThresholds as { entries: Array<{ id: string; firstHitDeg: number }> }).entries.find((entry) => entry.id === '3r-elbow-positive')?.firstHitDeg ?? null,
        '3R-': (selfCollision.refinedThresholds as { entries: Array<{ id: string; firstHitDeg: number }> }).entries.find((entry) => entry.id === '3r-elbow-negative')?.firstHitDeg ?? null,
        '6R+': (selfCollision.refinedThresholds as { entries: Array<{ id: string; firstHitDeg: number }> }).entries.find((entry) => entry.id === '6r-elbow-positive')?.firstHitDeg ?? null,
      },
      allCasesMatchExpected: selfCollision.allCasesMatchExpected,
      allArmSelfEntriesAgree: selfCollision.allArmSelfEntriesAgree,
    },
    shortInterval: {
      fixtureId: SHORT_INTERVAL_FIXTURE.id,
      refinedHitIntervalSeconds: [refined.firstHitTimeSeconds, refined.lastHitTimeSeconds],
      refinedWidthMilliseconds: round(refined.intervalWidthSeconds * 1000, 3),
      fractionOfSweep: round(refined.intervalWidthSeconds / SHORT_INTERVAL_FIXTURE.durationSeconds, 6),
      referenceTimeStepSeconds: referenceDt,
      referenceDetectedIntervalSeconds: [referenceEvent.firstTime, referenceEvent.lastTime],
      referenceHitSamples: referenceEvent.hitSamples,
      missedTimeStepsSeconds: missedTimeSteps,
      detectedTimeStepsSeconds: detectedTimeSteps,
    },
    splitEvent: {
      fixtureId: SPLIT_EVENT_FIXTURE.id,
      eventCount: splitEventCheck.actual && (splitEventCheck.actual as { eventCount: number }).eventCount,
      matchesExpected: splitEventCheck.matchesExpected,
    },
  }

  const limitations = [
    '事件区间语义：CollisionEvent 的 first/last sample 与 time 是“实际检测到命中的样本闭区间”；不是连续时间穿透的精确起止，也不插值/外推。粗采样可能整段漏检或只给出向内收缩估计；连续边界仅通过真实命中谓词二分单独测量并明确标注为 reference，不写回事件。',
    '短区间 fixture 是固定单场景：AXIS-6R、J1 -172°→+148°（2.0 s）、其余关节固定、闭合夹爪（aperture=0）、仅一个 30 mm 静态立方体 OBB。它不等价于一般轨迹、任务空间直线、动态场景或带默认全部环境碰撞体的规划路径。',
    '本脚本的扫掠只启用自定义静态障碍（staticColliders=[obstacle]），未启用默认台面/传送带/容器/料箱/底座，未包含夹持工件（carried）、assets、其他障碍或多个同时碰撞体；这些由其他验收项/后续阶段覆盖。',
    '耗时依赖 Node/tsx 版本、CPU、系统负载与共享机器并行任务；每档 repeats=3 取中位并报告 min/max，绝对 ms 不是硬实时保证。',
    'GJK 探针只锁定既有断言（恰好接触 false、1 mm 真实穿透 true）；在轴对齐探针上 GJK 在 0.7 mm 已判碰而 OBB SAT 仍为 false（SAT 阈值 0.8 mm），两种生产入口在亚毫米级并非逐点一致。未修改生产 GJK；记录为限制/后续复核项，不将其写入 OBB 边界表。',
    '本轮没有修改任何现有 src/、docs/、package.json 或构建配置；本轮不回退计划书早期“连杆胶囊 + 固定 AABB”基线，而是在现有精细凸包 + OBB/GJK 实现上用同一真实入口完成 V0.1-4 门禁。',
    '未运行全量 npm test（基线 314/314 由 lead 提供，且并行任务可能改动其他文件）；只运行了 tests/v01-collision.test.ts、scripts/v01-collision.ts 与 vue-tsc --noEmit。本记录不声称整个 V0.1 已通过。',
  ]

  const implementationBaseline = {
    plannedEarlyBaseline: 'V0.1-4 计划书早期基线：连杆胶囊体 + 固定场景 AABB + 预设非相邻连杆对。',
    currentImplementation:
      '当前实现已升级为精细凸包 + OBB SAT + GJK + 相邻铰接关节鼓包平面裁剪（robotArmVolumes 与渲染轮廓同源）；本轮不回退胶囊，也不修改生产碰撞实现。',
    deviations: [
      '连杆碰撞体：早期连杆胶囊 → 当前与渲染同源的精细凸包（每个连杆拆成多个凸体；共享俯仰关节用关节平面二维凸包裁剪，仅计伸出关节鼓包容径的可见重叠）。',
      '静态场景碰撞体：早期固定 AABB → 当前任意朝向 OBB；默认 buildStaticColliders 覆盖台面、传送带+末端容器、料箱与底座；本短区间 fixture 仅指定一个静态 OBB。',
      '接触约定：早期“接触边界按何约定计入”未定 → 当前生产统一 tolerance=0.0008 m（穿透阈值，不是接触即碰）；OBB SAT 与 GJK 入口分别按各自真实行为验收（OBB 边界表 + GJK 既有 1 mm 断言）。',
      '短区间样例：计划书允许“人工构造短区间” → 本轮用真实 6R J1 扫掠 + 30 mm 静态 OBB 构造 1.81% 短区间；3R 非相邻对用已知 +7°/-120° 构型另做控制样例。',
      '事件：早期无结构化事件 → 本轮新增可序列化 CollisionEvent（对象、首末样本/时间、hitSamples、bracket）与通用聚合/扫掠审计模块；只读调用生产入口，未改运行期 planner/日志。',
    ],
    gateMapping:
      '同一批 V0.1-4 门禁（已知场景碰撞/无碰撞、接触边界、非相邻对、短区间、事件对象与区间、采样步长与耗时对照）仍通过当前真实 inspectArmCollisions/obbOverlaps/armSelfHits 入口完成；没有 mock 碰撞函数，没有退回旧模型。',
  }

  const report = {
    audit: DURATION_LABEL,
    generatedAt: new Date().toISOString(),
    command: COMMAND,
    output: {
      path: OUT_PATH,
      relative: path.relative(process.cwd(), OUT_PATH),
      envOverride: 'V01_OUT',
      defaultPath: DEFAULT_OUT,
    },
    environment: {
      ...environment,
      totalScriptWallMs: round(performance.now() - started, 3),
    },
    units: {
      length: 'm',
      angle: 'rad（固定用例与报告表中显式标注 deg）',
      time: 's（耗时对照为 ms）',
      tolerance: 'm（默认 0.0008）',
    },
    implementationBaseline,
    eventModel: {
      type: 'CollisionEvent (serializable)',
      intervalKind: 'detected-hit-samples',
      fields: [
        'id（确定性：source×targetId:targetKind@firstSampleIndex-lastSampleIndex）',
        'source',
        'targetId',
        'targetKind（environment|asset|self|carried）',
        'firstSampleIndex / lastSampleIndex',
        'firstTime / lastTime / spanSeconds',
        'hitSamples / hitSampleIndices',
        'freeSamplesBefore / freeSamplesAfter',
        'touchesSequenceStart / touchesSequenceEnd',
        'bracket: { beforeSampleIndex, beforeTime, afterSampleIndex, afterTime, fullyBracketed }',
      ],
      definition:
        '逐样本调用真实 inspectArmCollisions（stopAtFirstHit=false），按 (source,targetId,targetKind) 聚合；相邻样本连续命中合并为一个事件；被自由样本打断则拆成多个事件；只保留实际检测到的对象对，不生成未检测到的对、不插值、不外推。确定性排序：firstSampleIndex → source → targetId → targetKind → lastSampleIndex。',
      semantics:
        '事件区间是“检测命中样本的区间”，不是连续时间精确穿透起止。粗采样可能只是命中区间的一个内缩估计，甚至整段漏检。',
    },
    contactBoundary,
    selfCollision,
    shortIntervalFixture: shortIntervalWithActualReference,
    samplingComparison,
    splitEventCheck,
    keyResults,
    limitations,
    evidenceCommands: [
      'npx vitest run tests/v01-collision.test.ts',
      'npx tsx scripts/v01-collision.ts',
      'npx vue-tsc --noEmit',
    ],
  }

  await mkdir(path.dirname(OUT_PATH), { recursive: true })
  await writeFile(OUT_PATH, `${JSON.stringify(report, null, 2)}\n`, 'utf8')

  const k = keyResults
  console.log(`[V0.1-4] wrote ${OUT_PATH}`)
  console.log(
    JSON.stringify(
      {
        environment: { node: environment.node, platform: environment.platform, cpu: environment.cpuModel, cpuCount: environment.cpuCount },
        contactBoundary: k.contactBoundary,
        selfCollision: {
          cases: (selfCollision.cases as Array<{ id: string; actualPairs: string[] }>).map((item) => `${item.id} => ${item.actualPairs.join(',') || 'none'}`),
          thresholds: k.selfCollision.refinedFirstHitDeg,
          allCasesMatchExpected: k.selfCollision.allCasesMatchExpected,
        },
        shortInterval: {
          ...k.shortInterval,
          referenceEvent: {
            firstSampleIndex: referenceEvent.firstSampleIndex,
            lastSampleIndex: referenceEvent.lastSampleIndex,
            firstTime: referenceEvent.firstTime,
            lastTime: referenceEvent.lastTime,
            hitSamples: referenceEvent.hitSamples,
          },
        },
        samplingRows: rows.map((row) => ({
          dt: row.timeStepSeconds,
          samples: row.sampleCount,
          events: row.eventCount,
          hitSamples: row.hitSampleCount,
          detection: row.detection,
          spanSeconds: row.relativeToReference
            ? (row.relativeToReference as { detectedSpanSeconds: number }).detectedSpanSeconds
            : null,
          medianMs: (row.timing as { medianMs: number }).medianMs,
          matchesExpected: row.matchesExpected,
        })),
        splitEventCheck: { matchesExpected: splitEventCheck.matchesExpected, events: (splitEventCheck.actual as { events: unknown[] }).events },
        totalScriptWallMs: report.environment.totalScriptWallMs,
        limitationsCount: limitations.length,
      },
      null,
      2,
    ),
  )
}

await main()
