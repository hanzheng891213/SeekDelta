import { describe, expect, it } from 'vitest'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, type Vec3 } from '../src/domain/math'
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
  aggregateCollisionEvents,
  bisectPredicateBoundary,
  buildJointSweepSamples,
  collisionPairLabel,
  detectCollisionEvents,
  sweepJointSegment,
  type CollisionEvent,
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
  SHORT_INTERVAL_SAMPLING_EXPECTATIONS,
  SHORT_INTERVAL_TEST_REFERENCE_EXPECTATION,
  SPLIT_EVENT_FIXTURE,
  fixtureRobot,
  gjkProbeBox,
  shortIntervalCollider,
  shortIntervalEndJoints,
  shortIntervalStartJoints,
  splitEventCollider,
  splitEventFromToJointsDeg,
  type ExpectedSamplingOutcome,
} from './fixtures/v01/collisionCases'

function hitPairLabels(hits: readonly ArmCollisionHit[]): string[] {
  return [...new Set(hits.map((hit) => `${hit.source}×${hit.targetId}`))].sort()
}

function hitFullPairLabels(hits: readonly ArmCollisionHit[]): string[] {
  return [...new Set(hits.map((hit) => collisionPairLabel(hit)))].sort()
}

function shortIntervalQuery(): SweepJointSegmentInput {
  return {
    robot: fixtureRobot(SHORT_INTERVAL_FIXTURE.robotId),
    cell: WORKCELL,
    aperture: SHORT_INTERVAL_FIXTURE.aperture,
    assets: [],
    staticColliders: [shortIntervalCollider()],
    from: shortIntervalStartJoints(),
    to: shortIntervalEndJoints(),
    durationSeconds: SHORT_INTERVAL_FIXTURE.durationSeconds,
  }
}

function runShortSweep(timeStepSeconds: number, repeats = 1): JointSweepResult {
  return sweepJointSegment({
    ...shortIntervalQuery(),
    timeStepSeconds,
    repeats,
  })
}

function expectSamplingOutcome(result: JointSweepResult, expected: ExpectedSamplingOutcome): CollisionEvent | null {
  const expectedLabel = collisionPairLabel(SHORT_INTERVAL_FIXTURE.expectedPair)
  expect(result.sampleCount, `sampleCount @ dt=${expected.timeStepSeconds}`).toBe(expected.sampleCount)
  expect(result.samples, `samples.length @ dt=${expected.timeStepSeconds}`).toHaveLength(expected.sampleCount)
  expect(result.events.length, `eventCount @ dt=${expected.timeStepSeconds}`).toBe(expected.eventCount)
  expect(result.hitSampleCount, `hitSampleCount @ dt=${expected.timeStepSeconds}`).toBe(expected.hitSamples)
  expect(result.freeSampleCount).toBe(expected.sampleCount - expected.hitSamples)
  expect(result.distinctPairs).toEqual(expected.eventCount > 0 ? [expectedLabel] : [])

  // 样本始终确定且含两端点（关节角为 rad）。
  expect(result.samples[0].index).toBe(0)
  expect(result.samples[0].time).toBe(0)
  expect(result.samples[0].joints).toEqual(shortIntervalStartJoints())
  expect(result.samples[result.samples.length - 1].index).toBe(expected.sampleCount - 1)
  expect(result.samples[result.samples.length - 1].time).toBe(SHORT_INTERVAL_FIXTURE.durationSeconds)
  expect(result.samples[result.samples.length - 1].joints).toEqual(shortIntervalEndJoints())
  expect(result.samples.every((sample, index) => sample.index === index)).toBe(true)

  if (expected.eventCount === 0) {
    expect(result.events).toEqual([])
    expect(result.hitSampleIndices).toEqual([])
    return null
  }

  expect(result.events).toHaveLength(1)
  const event = result.events[0]
  expect(event.source).toBe(SHORT_INTERVAL_FIXTURE.expectedPair.source)
  expect(event.targetId).toBe(SHORT_INTERVAL_FIXTURE.expectedPair.targetId)
  expect(event.targetKind).toBe(SHORT_INTERVAL_FIXTURE.expectedPair.targetKind)
  expect(event.intervalKind).toBe('detected-hit-samples')
  expect(event.firstSampleIndex).toBe(expected.firstSampleIndex)
  expect(event.lastSampleIndex).toBe(expected.lastSampleIndex)
  expect(event.hitSamples).toBe(expected.hitSamples)
  expect(event.firstTime).toBeCloseTo(expected.firstTime!, 12)
  expect(event.lastTime).toBeCloseTo(expected.lastTime!, 12)
  expect(event.spanSeconds).toBeCloseTo(event.lastTime - event.firstTime, 12)
  expect(event.id).toBe(`${event.source}×${event.targetId}:${event.targetKind}@${event.firstSampleIndex}-${event.lastSampleIndex}`)
  for (const point of [event.firstSampleIndex, event.lastSampleIndex]) {
    expect(event.hitSampleIndices).toContain(point)
  }
  expect(event.hitSampleIndices).toHaveLength(event.hitSamples)
  expect(event.hitSampleIndices[0]).toBe(event.firstSampleIndex)
  expect(event.hitSampleIndices[event.hitSampleIndices.length - 1]).toBe(event.lastSampleIndex)
  for (let index = 1; index < event.hitSampleIndices.length; index += 1) {
    expect(event.hitSampleIndices[index]).toBe(event.hitSampleIndices[index - 1] + 1)
  }

  // bracket 必须来自真实相邻自由样本。
  expect(event.freeSamplesBefore).toBe(event.firstSampleIndex)
  expect(event.freeSamplesAfter).toBe(expected.sampleCount - 1 - event.lastSampleIndex)
  expect(event.touchesSequenceStart).toBe(event.firstSampleIndex === 0)
  expect(event.touchesSequenceEnd).toBe(event.lastSampleIndex === expected.sampleCount - 1)
  expect(event.bracket.beforeSampleIndex).toBe(event.firstSampleIndex > 0 ? event.firstSampleIndex - 1 : null)
  expect(event.bracket.afterSampleIndex).toBe(event.lastSampleIndex < expected.sampleCount - 1 ? event.lastSampleIndex + 1 : null)
  expect(event.bracket.beforeTime).toBe(
    event.bracket.beforeSampleIndex === null ? null : result.samples[event.bracket.beforeSampleIndex].time,
  )
  expect(event.bracket.afterTime).toBe(
    event.bracket.afterSampleIndex === null ? null : result.samples[event.bracket.afterSampleIndex].time,
  )
  expect(event.bracket.fullyBracketed).toBe(
    event.bracket.beforeSampleIndex !== null && event.bracket.afterSampleIndex !== null,
  )
  return event
}

describe('V0.1-4 接触边界：生产 OBB SAT 与 GJK 入口', () => {
  it('AABB 作为单位旋转 OBB：1 mm 间隙、恰好接触、0.5/0.7 mm 穿透不碰；0.9/1.0 mm 穿透碰', () => {
    expect(COLLISION_CONTACT_TOLERANCE).toBe(0.0008)
    const observed: Record<string, boolean> = {}
    for (const item of AABB_CONTACT_BOUNDARY) {
      expect(item.boxA.quaternion).toEqual([0, 0, 0, 1])
      expect(item.boxB.quaternion).toEqual([0, 0, 0, 1])
      const actual = obbOverlaps(item.boxA, item.boxB)
      expect(actual, `${item.id}: ${item.label}`).toBe(item.expectedCollision)
      // 显式传生产默认容差应与默认参数逐项一致。
      expect(obbOverlaps(item.boxA, item.boxB, COLLISION_CONTACT_TOLERANCE), item.id).toBe(actual)
      observed[String(item.signedOverlapMillimeters)] = actual
    }
    // 固定边界表（负=间隙，正=沿 X 的穿透 mm）：0.8 mm 是穿透阈值，不是“接触即碰”。
    expect(observed).toEqual({
      '-1': false,
      '0': false,
      '0.5': false,
      '0.7': false,
      '0.9': true,
      '1': true,
    })
  })

  it('绕 Y 轴 45° 旋转的 OBB：同一 0.8 mm 穿透约定在非轴对齐分离轴上成立', () => {
    expect(ROTATED_OBB_YAW_DEG).toBe(45)
    expect(ROTATED_OBB_QUATERNION[1]).toBeCloseTo(Math.sin(Math.PI / 8), 15)
    const observed: Record<string, boolean> = {}
    for (const item of ROTATED_OBB_CONTACT_BOUNDARY) {
      expect(item.boxB.center[0]).toBeCloseTo(
        ROTATED_OBB_SUPPORT_X_METERS - item.signedOverlapMillimeters / 1000,
        12,
      )
      const actual = obbOverlaps(item.boxA, item.boxB)
      expect(actual, `${item.id}: ${item.label}`).toBe(item.expectedCollision)
      observed[String(item.signedOverlapMillimeters)] = actual
    }
    expect(observed).toEqual({
      '-1': false,
      '0': false,
      '0.5': false,
      '0.7': false,
      '0.9': true,
      '1': true,
    })
  })

  it('GJK 凸体入口重现既有断言：接触不误报，1 mm 真实穿透必须命中', () => {
    expect(GJK_PROBE_OVERLAPS_MM).toContain(0)
    expect(GJK_PROBE_OVERLAPS_MM).toContain(1.0)
    const touching = gjkProbeBox(0)
    const overlapOneMillimeter = gjkProbeBox(1.0)
    expect(obbOverlaps(GJK_PROBE_BOX_A, touching)).toBe(false)
    expect(convexOverlapsOBB(GJK_PROBE_VOLUME, touching)).toBe(false)
    expect(obbOverlaps(GJK_PROBE_BOX_A, overlapOneMillimeter)).toBe(true)
    expect(convexOverlapsOBB(GJK_PROBE_VOLUME, overlapOneMillimeter)).toBe(true)
    // 只锁定既有门禁断言（接触不碰 / 1 mm 必中）；GJK 在 0.7 mm 的观察值见脚本 JSON 的说明，
    // 不把亚毫米差异写成 OBB SAT 的边界表，也不修改生产 GJK。
    const probe = GJK_PROBE_VOLUME.vertices
    expect(probe).toHaveLength(8)
    expect(new Set(probe.map((vertex: Vec3) => vertex[0])).size).toBe(2)
  })
})

describe('V0.1-4 非相邻连杆对与折叠边界（真实 armSelfHits / inspectArmCollisions）', () => {
  const runInspectSelf = (robotId: 'axis-3r' | 'axis-6r', jointsDeg: readonly number[]): ArmCollisionHit[] => {
    const robot = fixtureRobot(robotId)
    const joints = jointsDeg.map(degToRad)
    expect(isWithinLimits(robot, joints), `${robotId} ${jointsDeg.join(',')}`).toBe(true)
    return inspectArmCollisions({
      robot,
      cell: WORKCELL,
      joints,
      aperture: 0,
      assets: [],
      staticColliders: [],
    })
  }

  it('3R：J3=+6° 安全、+7° 命中 forearm×gripper；J3=-119° 安全、-120° 命中 upperArm×wrist；6R：105° 安全、106° 命中', () => {
    for (const item of SELF_COLLISION_CASES) {
      const robot = fixtureRobot(item.robotId)
      const joints = item.jointsDeg.map(degToRad)
      const hits = runInspectSelf(item.robotId, item.jointsDeg)
      expect(hits.every((hit) => hit.targetKind === 'self'), item.id).toBe(true)
      const inspectPairs = hitPairLabels(hits)
      expect(inspectPairs, `${item.id}: ${item.note}`).toEqual([...item.expectedPairs].sort())
      // 交叉核对独立自碰撞入口与统一入口的结果一致。
      const selfPairs = hitPairLabels(armSelfHits(robotArmVolumes(robot, WORKCELL, joints, 0), robot))
      expect(selfPairs, `${item.id}: armSelfHits 对照`).toEqual(inspectPairs)
    }
    // 固定结论（不经由循环隐式推断）：非相邻对与 6R 相邻肘部对照。
    expect(hitPairLabels(runInspectSelf('axis-3r', [0, 0, 7]))).toEqual(['forearm×gripper'])
    expect(hitPairLabels(runInspectSelf('axis-3r', [0, 0, -120]))).toEqual(['upperArm×wrist'])
    expect(hitPairLabels(runInspectSelf('axis-6r', [0, 0, 106, 0, 0, 0]))).toEqual(['upperArm×forearm'])
  })

  it('真实入口二分锁定当前翻转角：3R +6.7591° / -119.6915°、6R +105.0300°', () => {
    for (const item of SELF_THRESHOLD_CASES) {
      const robot = fixtureRobot(item.robotId)
      const hitPairsAt = (degrees: number): string[] => {
        const joints = robot.joints.map(() => 0)
        joints[item.jointIndex] = degToRad(degrees)
        return hitPairLabels(
          inspectArmCollisions({ robot, cell: WORKCELL, joints, aperture: 0, assets: [], staticColliders: [] }),
        )
      }
      const bisection = bisectPredicateBoundary(
        (degrees) => hitPairsAt(degrees).length > 0,
        item.loDeg,
        item.hiDeg,
        60,
      )
      expect(bisection.mid, item.id).toBeCloseTo(item.expectedFirstHitDeg, 8)
      expect(bisection.loResult, item.id).not.toBe(bisection.hiResult)
      expect(bisection.lo).toBeLessThan(bisection.hi)
      if (item.direction === 'increasing') {
        expect(bisection.loResult).toBe(false)
        expect(bisection.hiResult).toBe(true)
        expect(hitPairsAt(item.loDeg)).toEqual([])
        expect(hitPairsAt(item.hiDeg)).toEqual([...item.expectedPairsAtHit].sort())
      } else {
        expect(bisection.loResult).toBe(true)
        expect(bisection.hiResult).toBe(false)
        expect(hitPairsAt(item.loDeg)).toEqual([...item.expectedPairsAtHit].sort())
        expect(hitPairsAt(item.hiDeg)).toEqual([])
      }
    }
  })
})

describe('V0.1-4 短区间、事件字段与采样步长敏感性', () => {
  it(
    '真实 6R J1 扫掠：密集参考捕获 1.057–1.093 s；dt=0.05 整段漏检；dt=0.02/0.01 检出但区间内缩',
    () => {
      const expectedLabel = collisionPairLabel(SHORT_INTERVAL_FIXTURE.expectedPair)

      // 测试用较小参考：dt=0.001，2001 个真实样本。
      const reference = runShortSweep(SHORT_INTERVAL_FIXTURE.testReferenceTimeStepSeconds)
      const referenceEvent = expectSamplingOutcome(reference, SHORT_INTERVAL_TEST_REFERENCE_EXPECTATION)
      if (!referenceEvent) throw new Error('参考采样未检出预期事件')
      expect(reference.config.entry).toBe('inspectArmCollisions')
      expect(reference.config.robotId).toBe('axis-6r')
      expect(reference.config.aperture).toBe(0)
      expect(reference.config.stopAtFirstHit).toBe(false)
      expect(reference.config.toleranceMeters).toBe(0.0008)
      expect(reference.config.uniformTimeStep).toBe(true)
      expect(reference.config.requestedTimeStepSeconds).toBe(0.001)
      expect(reference.config.timeStepSeconds).toBeCloseTo(0.001, 15)
      expect(reference.config.staticColliderSource).toBe('explicit')
      expect(reference.config.staticColliderIds).toEqual([SHORT_INTERVAL_FIXTURE.obstacle.id])
      expect(reference.config.collisionModel).toContain('convex hull')
      expect(reference.config.collisionModel).toContain('GJK')
      expect(reference.config.collisionModel).toContain('OBB')
      expect(reference.config.assetIds).toEqual([])
      expect(reference.config.hasCarried).toBe(false)
      expect(reference.config.to).toEqual(shortIntervalEndJoints())
      expect(referenceEvent.bracket).toEqual({
        beforeSampleIndex: 1056,
        beforeTime: reference.samples[1056].time,
        afterSampleIndex: 1094,
        afterTime: reference.samples[1094].time,
        fullyBracketed: true,
      })
      expect(referenceEvent.bracket.beforeTime).toBeCloseTo(1.056, 12)
      expect(referenceEvent.bracket.afterTime).toBeCloseTo(1.094, 12)
      expect(referenceEvent.spanSeconds).toBeCloseTo(0.036, 12)

      // 事件首末命中/紧邻自由样本必须与真实 inspectArmCollisions 的逐样本结果一致。
      const query = shortIntervalQuery()
      const hitsAtSample = (index: number): ArmCollisionHit[] =>
        inspectArmCollisions({ ...query, joints: reference.samples[index].joints, stopAtFirstHit: false })
      expect(hitsAtSample(1056)).toEqual([])
      expect(hitFullPairLabels(hitsAtSample(1057))).toEqual([expectedLabel])
      expect(hitFullPairLabels(hitsAtSample(1093))).toEqual([expectedLabel])
      expect(hitsAtSample(1094)).toEqual([])

      // 用真实命中谓词二分定位连续边界，核对参考事件是向内收缩的命中样本区间。
      const hitAtTime = (time: number): boolean => {
        const from = shortIntervalStartJoints()
        const to = shortIntervalEndJoints()
        const fraction = time / SHORT_INTERVAL_FIXTURE.durationSeconds
        const joints = from.map((value, jointIndex) => value + (to[jointIndex] - value) * fraction)
        return inspectArmCollisions({ ...query, joints }).length > 0
      }
      const left = bisectPredicateBoundary(hitAtTime, 1.05, 1.06, 60)
      const right = bisectPredicateBoundary(hitAtTime, 1.09, 1.1, 60)
      expect(left.loResult).toBe(false)
      expect(left.hiResult).toBe(true)
      expect(right.loResult).toBe(true)
      expect(right.hiResult).toBe(false)
      expect(left.mid).toBeCloseTo(SHORT_INTERVAL_FIXTURE.refinedBoundaries.firstHitTimeSeconds, 9)
      expect(right.mid).toBeCloseTo(SHORT_INTERVAL_FIXTURE.refinedBoundaries.lastHitTimeSeconds, 9)
      expect(left.mid).toBeLessThanOrEqual(referenceEvent.firstTime)
      expect(right.mid).toBeGreaterThanOrEqual(referenceEvent.lastTime)

      // 粗采样 dt=0.05：41 个样本（含两端点）在 1.05 s 与 1.10 s 两个边界样本上都自由，
      // 整段真实命中区间被跨过——事件数 0，而不是“窄一点的事件”。
      const coarse = runShortSweep(0.05)
      expectSamplingOutcome(coarse, SHORT_INTERVAL_SAMPLING_EXPECTATIONS[1])
      expect(coarse.samples[21].time).toBeCloseTo(1.05, 12)
      expect(coarse.samples[22].time).toBeCloseTo(1.1, 12)
      expect(inspectArmCollisions({ ...query, joints: coarse.samples[21].joints })).toEqual([])
      expect(inspectArmCollisions({ ...query, joints: coarse.samples[22].joints })).toEqual([])
      // 参考能检出、该档整段漏检。
      expect(coarse.events).toEqual([])
      expect(coarse.hitSampleIndices).toEqual([])

      // dt=0.02：101 样本，检出 [1.06, 1.08]；相对参考 [1.057,1.093] 两端内缩。
      const medium = runShortSweep(0.02)
      const mediumEvent = expectSamplingOutcome(medium, SHORT_INTERVAL_SAMPLING_EXPECTATIONS[2])
      if (!mediumEvent) throw new Error('dt=0.02 应检出事件')
      expect(mediumEvent.firstTime - referenceEvent.firstTime).toBeCloseTo(0.003, 9)
      expect(referenceEvent.lastTime - mediumEvent.lastTime).toBeCloseTo(0.013, 9)
      expect(mediumEvent.spanSeconds).toBeCloseTo(0.02, 12)

      // dt=0.01：201 样本，检出 [1.06, 1.09]；相对参考两端各内缩 3 ms。
      const fine = runShortSweep(0.01)
      const fineEvent = expectSamplingOutcome(fine, SHORT_INTERVAL_SAMPLING_EXPECTATIONS[3])
      if (!fineEvent) throw new Error('dt=0.01 应检出事件')
      expect(fineEvent.firstTime - referenceEvent.firstTime).toBeCloseTo(0.003, 9)
      expect(referenceEvent.lastTime - fineEvent.lastTime).toBeCloseTo(0.003, 9)
      expect(fineEvent.spanSeconds).toBeCloseTo(0.03, 12)

      // 更细的 dt=0.005 / 0.002 在脚本中做完整对照；这里锁定 0.002 的关键落点。
      const finer = runShortSweep(0.002)
      const finerEvent = expectSamplingOutcome(finer, SHORT_INTERVAL_SAMPLING_EXPECTATIONS[5])
      if (!finerEvent) throw new Error('dt=0.002 应检出事件')
      expect(finerEvent.firstTime - referenceEvent.firstTime).toBeCloseTo(0.001, 9)
      expect(referenceEvent.lastTime - finerEvent.lastTime).toBeCloseTo(0.001, 9)
      expect(finerEvent.hitSampleIndices).toHaveLength(18)
      expect(referenceEvent.hitSamples).toBe(37)
      expect(referenceEvent.hitSamples).toBeGreaterThan(finerEvent.hitSamples)
    },
    30_000,
  )

  it('真实 6R J6 滚转扫掠：同一对象对的相邻命中段被自由样本拆成两个事件，bracket 完整', () => {
    const robot = fixtureRobot(SPLIT_EVENT_FIXTURE.robotId)
    const { from, to } = splitEventFromToJointsDeg()
    const query: SweepJointSegmentInput = {
      robot,
      cell: WORKCELL,
      aperture: SPLIT_EVENT_FIXTURE.aperture,
      assets: [],
      staticColliders: [splitEventCollider()],
      from: from.map(degToRad),
      to: to.map(degToRad),
      durationSeconds: SPLIT_EVENT_FIXTURE.durationSeconds,
      timeStepSeconds: SPLIT_EVENT_FIXTURE.timeStepSeconds,
    }
    const expectedLabel = collisionPairLabel(SPLIT_EVENT_FIXTURE.expectedPair)
    const result = sweepJointSegment(query)
    expect(result.config.requestedTimeStepSeconds).toBe(0.05)
    expect(result.config.uniformTimeStep).toBe(true)
    expect(result.sampleCount).toBe(41)
    expect(result.events).toHaveLength(2)
    expect(result.distinctPairs).toEqual([expectedLabel])
    expect(result.pairs).toEqual([
      {
        source: SPLIT_EVENT_FIXTURE.expectedPair.source,
        targetId: SPLIT_EVENT_FIXTURE.expectedPair.targetId,
        targetKind: SPLIT_EVENT_FIXTURE.expectedPair.targetKind,
        hitSamples: 23,
        eventCount: 2,
      },
    ])
    // 两个事件被样本 12..27（t=0.60..1.35 s）的自由间隔隔开。
    expect(result.hitSampleIndices).toEqual([
      1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11,
      28, 29, 30, 31, 32, 33, 34, 35, 36, 37, 38, 39,
    ])

    result.events.forEach((event, index) => {
      const expected = SPLIT_EVENT_FIXTURE.expectedEvents[index]
      expect(event.source).toBe(SPLIT_EVENT_FIXTURE.expectedPair.source)
      expect(event.targetId).toBe(SPLIT_EVENT_FIXTURE.expectedPair.targetId)
      expect(event.targetKind).toBe(SPLIT_EVENT_FIXTURE.expectedPair.targetKind)
      expect(collisionPairLabel(event)).toBe(expectedLabel)
      expect(event.firstSampleIndex).toBe(expected.firstSampleIndex)
      expect(event.lastSampleIndex).toBe(expected.lastSampleIndex)
      expect(event.hitSamples).toBe(expected.hitSamples)
      expect(event.firstTime).toBeCloseTo(expected.firstTime, 12)
      expect(event.lastTime).toBeCloseTo(expected.lastTime, 12)
      expect(event.spanSeconds).toBeCloseTo(expected.lastTime - expected.firstTime, 12)
      expect(event.hitSampleIndices[0]).toBe(expected.firstSampleIndex)
      expect(event.hitSampleIndices[event.hitSampleIndices.length - 1]).toBe(expected.lastSampleIndex)
      expect(event.bracket).toEqual({
        beforeSampleIndex: expected.beforeSampleIndex,
        beforeTime: result.samples[expected.beforeSampleIndex].time,
        afterSampleIndex: expected.afterSampleIndex,
        afterTime: result.samples[expected.afterSampleIndex].time,
        fullyBracketed: true,
      })
      expect(event.freeSamplesBefore).toBe(expected.firstSampleIndex)
      expect(event.freeSamplesAfter).toBe(40 - expected.lastSampleIndex)
      expect(event.touchesSequenceStart).toBe(false)
      expect(event.touchesSequenceEnd).toBe(false)
      expect(event.intervalKind).toBe('detected-hit-samples')
    })
    const [first, second] = result.events
    expect(first.id).not.toBe(second.id)
    expect(first.id).toBe(`${expectedLabel}@1-11`)
    expect(second.id).toBe(`${expectedLabel}@28-39`)
    expect(first.bracket.afterSampleIndex).toBe(12)
    expect(first.bracket.afterTime).toBeCloseTo(0.6, 12)
    expect(second.bracket.beforeSampleIndex).toBe(27)
    expect(second.bracket.beforeTime).toBeCloseTo(1.35, 12)

    // 真实入口核对：两段命中、中间自由，以及两端自由。
    const hitAtSample = (index: number): ArmCollisionHit[] =>
      inspectArmCollisions({ ...query, joints: result.samples[index].joints, stopAtFirstHit: false })
    for (const index of [0, 12, 20, 27, 40]) expect(hitAtSample(index), `样本 ${index} 应为自由`).toEqual([])
    for (const index of [1, 11, 28, 39]) {
      expect(hitFullPairLabels(hitAtSample(index)), `样本 ${index} 应命中`).toEqual([expectedLabel])
    }
  })

  it('aggregateCollisionEvents 用真实命中结果验证：自由样本拆分事件、重复命中样本去重、确定性排序与 bracket', () => {
    const query: SweepJointSegmentInput = shortIntervalQuery()
    const jointsAtJ1 = (degrees: number): number[] => {
      const joints = SHORT_INTERVAL_FIXTURE.homeJointsDeg.map(degToRad)
      joints[0] = degToRad(degrees)
      return joints
    }
    const hitAtZero = inspectArmCollisions({ ...query, joints: jointsAtJ1(0), stopAtFirstHit: false })
    const hitAtMinusTwo = inspectArmCollisions({ ...query, joints: jointsAtJ1(-2), stopAtFirstHit: false })
    const freeAtSix = inspectArmCollisions({ ...query, joints: jointsAtJ1(6), stopAtFirstHit: false })
    const expectedLabel = collisionPairLabel(SHORT_INTERVAL_FIXTURE.expectedPair)
    expect(hitFullPairLabels(hitAtZero)).toEqual([expectedLabel])
    expect(hitFullPairLabels(hitAtMinusTwo)).toEqual([expectedLabel])
    expect(freeAtSix).toEqual([])
    expect(hitAtZero.length).toBeGreaterThan(0)

    // 样本 0 故意放入重复命中记录：聚合应按对象对去重，hitSamples 只数样本。
    const hitsPerSample: ArmCollisionHit[][] = [
      [...hitAtZero, ...hitAtZero],
      hitAtZero,
      freeAtSix,
      hitAtMinusTwo,
      hitAtMinusTwo,
      hitAtMinusTwo,
      freeAtSix,
      freeAtSix,
      hitAtZero,
    ]
    const times = [0, 1, 2, 3, 4, 5, 6, 7, 8]
    const result = aggregateCollisionEvents(hitsPerSample, times)
    expect(result.semantics).toBe('observed-hit-samples-only')
    expect(result.sampleCount).toBe(9)
    expect(result.hitSampleCount).toBe(6)
    expect(result.freeSampleCount).toBe(3)
    expect(result.hitSampleIndices).toEqual([0, 1, 3, 4, 5, 8])
    expect(result.distinctPairs).toEqual([expectedLabel])
    expect(result.pairs).toEqual([
      {
        source: SHORT_INTERVAL_FIXTURE.expectedPair.source,
        targetId: SHORT_INTERVAL_FIXTURE.expectedPair.targetId,
        targetKind: SHORT_INTERVAL_FIXTURE.expectedPair.targetKind,
        hitSamples: 6,
        eventCount: 3,
      },
    ])
    expect(result.events).toHaveLength(3)
    const [first, second, third] = result.events

    // 事件 1：样本 0..1 命中，样本 2 自由；贴序列起点 → 不被前侧夹住。
    expect(first.firstSampleIndex).toBe(0)
    expect(first.lastSampleIndex).toBe(1)
    expect(first.firstTime).toBe(0)
    expect(first.lastTime).toBe(1)
    expect(first.spanSeconds).toBe(1)
    expect(first.hitSamples).toBe(2)
    expect(first.hitSampleIndices).toEqual([0, 1])
    expect(first.freeSamplesBefore).toBe(0)
    expect(first.freeSamplesAfter).toBe(7)
    expect(first.touchesSequenceStart).toBe(true)
    expect(first.touchesSequenceEnd).toBe(false)
    expect(first.bracket).toEqual({
      beforeSampleIndex: null,
      beforeTime: null,
      afterSampleIndex: 2,
      afterTime: 2,
      fullyBracketed: false,
    })

    // 事件 2：样本 3..5 命中，样本 2 与 6 都是紧邻自由样本 → 完全夹住。
    expect(second.firstSampleIndex).toBe(3)
    expect(second.lastSampleIndex).toBe(5)
    expect(second.firstTime).toBe(3)
    expect(second.lastTime).toBe(5)
    expect(second.spanSeconds).toBe(2)
    expect(second.hitSamples).toBe(3)
    expect(second.hitSampleIndices).toEqual([3, 4, 5])
    expect(second.freeSamplesBefore).toBe(3)
    expect(second.freeSamplesAfter).toBe(3)
    expect(second.touchesSequenceStart).toBe(false)
    expect(second.touchesSequenceEnd).toBe(false)
    expect(second.bracket).toEqual({
      beforeSampleIndex: 2,
      beforeTime: 2,
      afterSampleIndex: 6,
      afterTime: 6,
      fullyBracketed: true,
    })

    // 事件 3：样本 8 单点命中，样本 7 自由、之后无样本 → 不被后侧夹住。
    expect(third.firstSampleIndex).toBe(8)
    expect(third.lastSampleIndex).toBe(8)
    expect(third.firstTime).toBe(8)
    expect(third.lastTime).toBe(8)
    expect(third.spanSeconds).toBe(0)
    expect(third.hitSamples).toBe(1)
    expect(third.hitSampleIndices).toEqual([8])
    expect(third.freeSamplesBefore).toBe(8)
    expect(third.freeSamplesAfter).toBe(0)
    expect(third.touchesSequenceStart).toBe(false)
    expect(third.touchesSequenceEnd).toBe(true)
    expect(third.bracket).toEqual({
      beforeSampleIndex: 7,
      beforeTime: 7,
      afterSampleIndex: null,
      afterTime: null,
      fullyBracketed: false,
    })

    // 同一对象对的三个事件 ID 唯一且确定性；事件按首样本下标排序。
    expect(new Set(result.events.map((event) => event.id)).size).toBe(3)
    expect(result.events.map((event) => event.firstSampleIndex)).toEqual([0, 3, 8])
    expect(first.id).toBe(`${expectedLabel}@0-1`)
    expect(second.id).toBe(`${expectedLabel}@3-5`)
    expect(third.id).toBe(`${expectedLabel}@8-8`)

    // 纯函数：同一输入重复调用结果完全一致。
    expect(aggregateCollisionEvents(hitsPerSample, times)).toEqual(result)
  })

  it('detectCollisionEvents 直接接受无 time 的等间隔样本：按 timeStepSeconds 推导时间并逐样本调用真实入口', () => {
    const base = shortIntervalQuery()
    const built = buildJointSweepSamples({
      from: base.from,
      to: base.to,
      durationSeconds: base.durationSeconds,
      timeStepSeconds: 0.02,
    })
    expect(built.sampleCount).toBe(101)
    expect(built.uniformTimeStep).toBe(true)
    expect(built.samples[0].joints).toEqual(shortIntervalStartJoints())
    expect(built.samples[built.samples.length - 1].joints).toEqual(shortIntervalEndJoints())
    // 去掉 time，验证 detectCollisionEvents 的等间隔推导分支（time = index * timeStepSeconds）。
    const samplesWithoutTime = built.samples.map((sample) => ({ joints: sample.joints }))
    const detection = detectCollisionEvents({
      samples: samplesWithoutTime,
      query: {
        robot: base.robot,
        cell: base.cell,
        aperture: base.aperture,
        assets: base.assets,
        staticColliders: base.staticColliders,
      },
      timeStepSeconds: 0.02,
    })
    expect(detection.sampleCount).toBe(101)
    expect(detection.times).toHaveLength(101)
    expect(detection.times[0]).toBe(0)
    expect(detection.times[53]).toBeCloseTo(1.06, 12)
    expect(detection.times[100]).toBeCloseTo(2.0, 12)
    expect(detection.elapsedMs).toBeGreaterThan(0)
    expect(detection.events).toHaveLength(1)
    const event = detection.events[0]
    expect(event.source).toBe(SHORT_INTERVAL_FIXTURE.expectedPair.source)
    expect(event.targetId).toBe(SHORT_INTERVAL_FIXTURE.expectedPair.targetId)
    expect(event.targetKind).toBe(SHORT_INTERVAL_FIXTURE.expectedPair.targetKind)
    expect(event.firstSampleIndex).toBe(53)
    expect(event.lastSampleIndex).toBe(54)
    expect(event.firstTime).toBeCloseTo(1.06, 12)
    expect(event.lastTime).toBeCloseTo(1.08, 12)
    expect(event.hitSamples).toBe(2)
    expect(detection.hitSampleIndices).toEqual([53, 54])
    expect(event.bracket).toEqual({
      beforeSampleIndex: 52,
      beforeTime: detection.times[52],
      afterSampleIndex: 55,
      afterTime: detection.times[55],
      fullyBracketed: true,
    })
    expect(event.bracket.beforeTime).toBeCloseTo(1.04, 12)
    expect(event.bracket.afterTime).toBeCloseTo(1.1, 12)
    // 与 sweepJointSegment 的带 time 样本结果一致（同 dt、同 query、同真实入口）。
    const viaSweep = runShortSweep(0.02)
    expect(detection.events).toEqual(viaSweep.events)
    expect(detection.hitSampleIndices).toEqual(viaSweep.hitSampleIndices)
  })

  it('重复运行结果一致：事件、样本、ID 与配置不含计时噪声，计时字段单独统计', () => {
    const first = runShortSweep(0.02)
    const second = runShortSweep(0.02, 3)
    expect(second.events).toEqual(first.events)
    expect(second.samples).toEqual(first.samples)
    expect(second.hitSampleIndices).toEqual(first.hitSampleIndices)
    expect(second.pairs).toEqual(first.pairs)
    expect(second.distinctPairs).toEqual(first.distinctPairs)
    expect(second.config).toEqual(first.config)
    expect(second.events.map((event) => event.id)).toEqual(first.events.map((event) => event.id))

    expect(second.timing.repeats).toBe(3)
    expect(second.timing.warmupRuns).toBe(0)
    expect(second.timing.runsMs).toHaveLength(3)
    expect(second.timing.runsMs.every((value) => value > 0 && Number.isFinite(value))).toBe(true)
    const sorted = [...second.timing.runsMs].sort((a, b) => a - b)
    expect(second.timing.minMs).toBe(sorted[0])
    expect(second.timing.maxMs).toBe(sorted[2])
    expect(second.timing.medianMs).toBe(sorted[1])
    expect(second.timing.meanMs).toBeCloseTo((sorted[0] + sorted[1] + sorted[2]) / 3, 12)
    expect(second.elapsedMs).toBe(second.timing.medianMs)
    // 首次单次运行与重复运行的事件完全相同（只计时字段不同）。
    expect(second.events[0].firstSampleIndex).toBe(53)
    expect(first.elapsedMs).toBe(first.timing.runsMs[0])
  })
})
