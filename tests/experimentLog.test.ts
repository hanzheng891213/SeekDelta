import { reactive } from 'vue'
import { describe, expect, it, vi } from 'vitest'
import {
  assetDefinition,
  createInitialWorkcellState,
  getTargetWorldPose,
} from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import {
  MAX_OPERATION_LOGS,
  MAX_SOLVE_RUNS,
  OPERATION_MERGE_WINDOW_MS,
  PICK_AND_PLACE_WAYPOINTS,
  SOLVER_SEARCH_BUDGET,
  appendOperationEntry,
  appendSolveRun,
  createExperimentSnapshot,
  createOperationEntry,
  createSimulationEvent,
  createSolveRun,
  derivePlaybackStepEvents,
  formatRunId,
  serializeExperiment,
  serializeFailureCase,
  type ExperimentSnapshot,
  type OperationEntry,
  type SolveRun,
} from '../src/domain/experimentLog'
import { degToRad } from '../src/domain/math'
import type {
  CompiledSequence,
  CompiledStep,
  MotionStepKind,
  MotionStepSpec,
} from '../src/domain/motion'
import { AXIS_6R, HOME_JOINTS_DEG } from '../src/domain/robot'
import { defaultTargetFields } from '../src/simulation/preset'
import { useWorkcell } from '../src/composables/useWorkcell'

function makeSnapshot(): ExperimentSnapshot {
  const state = createInitialWorkcellState(WORKCELL)
  const fields = defaultTargetFields(WORKCELL)
  const pose = getTargetWorldPose([fields.x, fields.y, fields.z], fields.yawDeg, WORKCELL)
  return createExperimentSnapshot({
    capturedAt: '2026-12-22T00:00:00.000Z',
    robot: { id: AXIS_6R.id, name: AXIS_6R.name, modelVersion: AXIS_6R.model },
    initialJoints: HOME_JOINTS_DEG.map(degToRad),
    workpieces: state.workpieces,
    obstacles: state.obstacles,
    target: { position: pose.position, quaternion: pose.quaternion, baseFields: { ...fields } },
    task: { activeWorkpieceId: state.activeWorkpieceId },
    layout: {
      workbenchWidth: state.workbenchWidth,
      conveyorOffset: [state.conveyorOffset[0], state.conveyorOffset[1]],
      conveyorYawDeg: state.conveyorYawDeg,
      binOffset: [state.binOffset[0], state.binOffset[1]],
    },
    visibility: { robot: true, 'P-01': true, 'O-01': true, target: false },
  })
}

function makeStep(
  index: number,
  kind: MotionStepKind,
  startTime: number,
  endTime: number,
  extra: Partial<MotionStepSpec> = {},
): CompiledStep {
  return {
    spec: {
      id: `step-${String(index + 1).padStart(2, '0')}`,
      label: `step ${index + 1}`,
      kind,
      duration: endTime - startTime,
      phase: 'approach',
      ...extra,
    },
    index,
    startTime,
    endTime,
    startJoint: [],
    endJoint: [],
  }
}

function makeSequence(): CompiledSequence {
  return {
    id: 'test-pick-place',
    name: 'test pick place',
    description: 'test',
    homeJoints: [],
    steps: [
      makeStep(0, 'MoveJ', 0, 1),
      makeStep(1, 'MoveL', 1, 2),
      makeStep(2, 'Gripper', 2, 2.4, { targetAperture: 0.25, endWorkpieceState: 'gripped', phase: 'grasp' }),
      makeStep(3, 'MoveL', 2.4, 3, { phase: 'grasp' }),
      makeStep(4, 'MoveJ', 3, 3.5, { phase: 'transport' }),
      makeStep(5, 'MoveJ', 3.5, 3.9, { phase: 'transport' }),
      makeStep(6, 'MoveL', 3.9, 4.4, { phase: 'place' }),
      makeStep(7, 'Gripper', 4.4, 4.8, { targetAperture: 1, endWorkpieceState: 'placed', phase: 'place' }),
      makeStep(8, 'MoveL', 4.8, 5.2, { phase: 'place' }),
      makeStep(9, 'MoveJ', 5.2, 6, { phase: 'return' }),
    ],
    samples: [],
    duration: 6,
    sampleInterval: 0.02,
    workpieceId: 'P-01',
    diagnostics: {
      moveLMaxPositionError: 0,
      moveLMaxOrientationError: 0,
      warnings: [],
      validated: true,
    },
  }
}

function makeSuccessRun(): SolveRun {
  return createSolveRun({
    runId: 'RUN-0007',
    createdAt: '2026-12-22T00:00:00.000Z',
    trigger: 'manual',
    status: 'success',
    failure: null,
    snapshot: makeSnapshot(),
    performance: {
      computeMs: 12.5,
      stepCount: 10,
      sampleCount: 80,
      validationSamples: 80,
      validationSubsteps: 79,
      searchIterations: null,
    },
    sequence: makeSequence(),
  })
}

function makeFailureRun(): SolveRun {
  return createSolveRun({
    runId: 'RUN-0008',
    createdAt: '2026-12-22T00:00:01.000Z',
    trigger: 'manual',
    status: 'failure',
    failure: {
      code: 'pick-unreachable',
      stage: '取件夹持位',
      detail: '取件夹持位: IK 残差超过阈值',
      objectId: 'P-01',
    },
    snapshot: makeSnapshot(),
    performance: {
      computeMs: 3.25,
      stepCount: 0,
      sampleCount: 0,
      validationSamples: 0,
      validationSubsteps: 0,
      searchIterations: null,
    },
    sequence: null,
  })
}

const isoAt = (ms: number): string => new Date(Date.UTC(2026, 11, 22, 0, 0, 0, ms)).toISOString()

describe('ExperimentSnapshot：真实状态、显式配置与深拷贝', () => {
  it('按契约生成快照，源状态后续修改不影响历史快照', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const fields = defaultTargetFields(WORKCELL)
    const pose = getTargetWorldPose([fields.x, fields.y, fields.z], fields.yawDeg, WORKCELL)
    const joints = HOME_JOINTS_DEG.map(degToRad)
    const visibility = { robot: true, 'P-01': true, 'O-01': false, target: true }
    const statePosition = [...state.workpieces[0].position] as [number, number, number]
    const originalFields = { ...fields }
    const originalJoints = [...joints]
    const originalVisibility = { ...visibility }

    const snapshot = createExperimentSnapshot({
      capturedAt: '2026-12-22T00:00:00.000Z',
      robot: { id: AXIS_6R.id, name: AXIS_6R.name, modelVersion: AXIS_6R.model },
      initialJoints: joints,
      workpieces: state.workpieces,
      obstacles: state.obstacles,
      target: { position: pose.position, quaternion: pose.quaternion, baseFields: { ...fields } },
      task: { activeWorkpieceId: state.activeWorkpieceId },
      layout: {
        workbenchWidth: state.workbenchWidth,
        conveyorOffset: [state.conveyorOffset[0], state.conveyorOffset[1]],
        conveyorYawDeg: state.conveyorYawDeg,
        binOffset: [state.binOffset[0], state.binOffset[1]],
      },
      visibility,
    })
    const frozen = JSON.parse(JSON.stringify(snapshot)) as ExperimentSnapshot

    // 源对象之后被拖动 / 旋转 / 改显隐 / 换目标，历史快照保持不变。
    state.workpieces[0].position[0] += 0.5
    state.workpieces[0].quaternion[0] += 0.25
    state.obstacles[0].position[1] += 0.5
    pose.position[2] += 0.5
    pose.quaternion[1] += 0.25
    fields.x += 0.5
    joints[0] += 0.5
    visibility['P-01'] = false
    expect(snapshot).toEqual(frozen)

    expect(frozen.formatVersion).toBe('seekdelta.experiment/v1')
    expect(frozen.captureStage).toBe('post-settle')
    expect(frozen.robot.id).toBe(AXIS_6R.id)
    expect(frozen.robot.modelVersion).toBe(AXIS_6R.model)
    expect(frozen.robot.initialJoints).toEqual(originalJoints)
    expect(frozen.workpieces[0].dimensions).toEqual([...assetDefinition('cube').dims])
    expect(frozen.workpieces[0].position).toEqual(statePosition)
    expect(frozen.target.baseFields).toEqual(originalFields)
    expect(frozen.task.motionRequirement).toBe('pick-and-place')
    expect(frozen.task.activeWorkpieceId).toBe('P-01')
    expect(frozen.task.waypoints).toEqual([...PICK_AND_PLACE_WAYPOINTS])
    expect(frozen.layout.workbenchWidth).toBe(WORKCELL.workbench.topSize[2])
    expect(frozen.solver.algorithm).toBe('DLS-IK + RRT-Connect')
    expect(frozen.solver.version).toBe('0.1.0')
    expect(frozen.solver.randomSeed).toBe(0x5eed6a1b)
    expect(frozen.solver.searchBudget).toEqual({ ...SOLVER_SEARCH_BUDGET })
    expect(frozen.solver.sampleInterval).toBe(0.02)
    expect(frozen.solver.errorThresholds).toEqual({ positionM: 5e-4, orientationRad: 2e-3 })
    expect(frozen.validation).toEqual({
      collisionModel: 'OBB/GJK, phase-aware, samples + midpoints',
      sampleInterval: 0.02,
      midpointChecks: true,
    })
    expect(frozen.visibility).toEqual(originalVisibility)
  })

  it('修改快照中的数组 / 配置也不会反向污染常量或下一次快照', () => {
    const snapshot = makeSnapshot()
    snapshot.workpieces[0].position[0] = -999
    snapshot.solver.searchBudget.ikMaxIterations = -1
    snapshot.validation.midpointChecks = false
    snapshot.target.baseFields.x = -999
    expect(SOLVER_SEARCH_BUDGET.ikMaxIterations).toBe(180)
    expect(makeSnapshot().solver.searchBudget.ikMaxIterations).toBe(180)
    expect(makeSnapshot().validation.midpointChecks).toBe(true)
    expect(makeSnapshot().target.baseFields.x).not.toBe(-999)
    expect(createInitialWorkcellState(WORKCELL).workpieces[0].position[0]).not.toBe(-999)
  })
})

describe('实验 / 失败样例序列化', () => {
  it('serializeExperiment 输出完整格式化 JSON，可处理 Vue 响应式 Proxy', () => {
    const run = makeSuccessRun()
    const text = serializeExperiment(run)
    expect(text).toContain('\n  "runId": "RUN-0007"')
    const parsed = JSON.parse(text) as SolveRun
    expect(parsed).toEqual(JSON.parse(JSON.stringify(run)))
    expect(parsed.snapshot.formatVersion).toBe('seekdelta.experiment/v1')
    expect(parsed.performance.searchIterations).toBeNull()
    expect(parsed.sequence?.steps).toHaveLength(10)
    expect(parsed.sequence?.samples).toEqual([])
    expect(parsed.failure).toBeNull()
    // App 传入的条目可能被 Vue 包成响应式 Proxy；序列化不能因 structuredClone 抛错。
    expect(JSON.parse(serializeExperiment(reactive(run) as SolveRun)).runId).toBe('RUN-0007')
  })

  it('serializeFailureCase 仅接受失败记录，并保留输入与 expected failure code/stage', () => {
    const failureRun = makeFailureRun()
    const fixture = JSON.parse(serializeFailureCase(reactive(failureRun) as SolveRun)) as {
      fixtureType: string
      formatVersion: string
      runId: string
      trigger: string
      input: ExperimentSnapshot
      expectedFailure: { code: string; stage: string | null; detail: string; objectId: string | null }
      observed: { status: string; performance: SolveRun['performance'] }
    }
    expect(fixture.fixtureType).toBe('seekdelta.algorithm-case')
    expect(fixture.formatVersion).toBe('seekdelta.failure-case/v1')
    expect(fixture.runId).toBe('RUN-0008')
    expect(fixture.trigger).toBe('manual')
    expect(fixture.input).toEqual(JSON.parse(JSON.stringify(failureRun.snapshot)))
    expect(fixture.expectedFailure).toEqual({
      code: 'pick-unreachable',
      stage: '取件夹持位',
      detail: '取件夹持位: IK 残差超过阈值',
      objectId: 'P-01',
    })
    expect(fixture.observed.status).toBe('failure')
    expect(fixture.observed.performance.searchIterations).toBeNull()

    expect(() => serializeFailureCase(makeSuccessRun())).toThrow(/仅适用于失败求解记录/)
  })

  it('失败记录缺 stage 时 expectedFailure.stage 为 null，不编造阶段', () => {
    const run = createSolveRun({
      ...makeFailureRun(),
      failure: { code: 'no-workpiece', detail: '当前工作台上没有可抓取的活动工件' },
    })
    const fixture = JSON.parse(serializeFailureCase(run)) as {
      expectedFailure: { code: string; stage: string | null }
    }
    expect(fixture.expectedFailure.code).toBe('no-workpiece')
    expect(fixture.expectedFailure.stage).toBeNull()
  })
})

describe('Run ID、上下限与深拷贝', () => {
  it('runId 会话内单调、补零且超过四位不回卷', () => {
    expect(formatRunId(1)).toBe('RUN-0001')
    expect(formatRunId(42)).toBe('RUN-0042')
    expect(formatRunId(9999)).toBe('RUN-9999')
    expect(formatRunId(10000)).toBe('RUN-10000')
  })

  it('求解记录新记录在前，最多保留 50 条；操作最多 200 条', () => {
    expect(MAX_SOLVE_RUNS).toBe(50)
    let runs: SolveRun[] = []
    for (let serial = 1; serial <= 55; serial += 1) {
      const run = createSolveRun({
        runId: formatRunId(serial),
        trigger: 'manual',
        status: 'failure',
        failure: { code: 'no-workpiece', detail: 'empty' },
        snapshot: makeSnapshot(),
        performance: {
          computeMs: 0,
          stepCount: 0,
          sampleCount: 0,
          validationSamples: 0,
          validationSubsteps: 0,
          searchIterations: null,
        },
        sequence: null,
      })
      runs = appendSolveRun(runs, run)
      expect(runs[0].runId).toBe(formatRunId(serial))
    }
    expect(runs).toHaveLength(50)
    expect(runs[0].runId).toBe('RUN-0055')
    expect(runs.at(-1)?.runId).toBe('RUN-0006')

    expect(MAX_OPERATION_LOGS).toBe(200)
    let entries: OperationEntry[] = []
    for (let index = 0; index < 205; index += 1) {
      entries = appendOperationEntry(
        entries,
        createOperationEntry({
          kind: 'object.visibility',
          objectId: `obj-${index}`,
          details: { visible: true },
        }),
      )
    }
    expect(entries).toHaveLength(200)
    expect(entries[0].objectId).toBe('obj-204')
    expect(entries.at(-1)?.objectId).toBe('obj-5')
  })

  it('记录创建与数组追加都会深拷贝，调用方后续改动不会回写历史', () => {
    const run = makeSuccessRun()
    const snapshotPosition = [...run.snapshot.workpieces[0].position]
    let runs: SolveRun[] = []
    runs = appendSolveRun(runs, run)
    const stored = runs[0]

    run.snapshot.workpieces[0].position[0] = 123
    run.performance.computeMs = 999
    run.sequence!.steps[0].endTime = 999
    expect(stored.snapshot.workpieces[0].position).toEqual(snapshotPosition)
    expect(stored.performance.computeMs).toBe(12.5)
    expect(stored.sequence?.steps[0].endTime).toBe(1)

    const entry = createOperationEntry({ kind: 'layout.width', objectId: 'workbench', details: { to: 2.4 } })
    const appended = appendOperationEntry([], entry)
    entry.details.to = -1
    expect(appended[0].details.to).toBe(2.4)
  })
})

describe('操作日志合并', () => {
  it('默认合并窗口在 300–500 ms 内，同字段连续输入保留最初 from 与最新 to', () => {
    expect(OPERATION_MERGE_WINDOW_MS).toBeGreaterThanOrEqual(300)
    expect(OPERATION_MERGE_WINDOW_MS).toBeLessThanOrEqual(500)

    const first = createOperationEntry({
      kind: 'target.update',
      objectId: 'target',
      details: { field: 'x', from: 0.1, to: 0.2 },
      timestamp: isoAt(0),
    })
    const second = createOperationEntry({
      kind: 'target.update',
      objectId: 'target',
      details: { field: 'x', from: 0.2, to: 0.3 },
      timestamp: isoAt(300),
    })
    const merged = appendOperationEntry(appendOperationEntry([], first), second)
    expect(merged).toHaveLength(1)
    expect(merged[0].id).toBe(first.id)
    expect(merged[0].timestamp).toBe(isoAt(300))
    expect(merged[0].details).toMatchObject({ field: 'x', from: 0.1, to: 0.3 })

    const beyond = createOperationEntry({
      kind: 'target.update',
      objectId: 'target',
      details: { field: 'x', from: 0.3, to: 0.4 },
      timestamp: isoAt(300 + OPERATION_MERGE_WINDOW_MS + 1),
    })
    expect(appendOperationEntry(merged, beyond)).toHaveLength(2)
  })

  it('边界 400 ms 内合并，不同字段 / 关节 / 类型 / 轴不合并', () => {
    const sameAtLimit = createOperationEntry({
      kind: 'target.update',
      objectId: 'target',
      details: { field: 'x', from: 0.1, to: 0.2 },
      timestamp: isoAt(0),
    })
    const otherAtLimit = createOperationEntry({
      kind: 'target.update',
      objectId: 'target',
      details: { field: 'x', from: 0.2, to: 0.3 },
      timestamp: isoAt(400),
    })
    expect(appendOperationEntry([sameAtLimit], otherAtLimit)).toHaveLength(1)

    const yField = createOperationEntry({
      kind: 'target.update',
      objectId: 'target',
      details: { field: 'y', from: 0.1, to: 0.2 },
      timestamp: isoAt(100),
    })
    expect(appendOperationEntry([sameAtLimit], yField)).toHaveLength(2)

    const jointOne = createOperationEntry({
      kind: 'robot.joint',
      objectId: 'J1',
      details: { joint: 'J1', fromDeg: 0, toDeg: 1, limited: false },
      timestamp: isoAt(0),
    })
    const jointTwo = createOperationEntry({
      kind: 'robot.joint',
      objectId: 'J2',
      details: { joint: 'J2', fromDeg: 0, toDeg: 1, limited: false },
      timestamp: isoAt(100),
    })
    expect(appendOperationEntry([jointOne], jointTwo)).toHaveLength(2)
    const visibilityOne = createOperationEntry({
      kind: 'object.visibility',
      objectId: 'robot',
      details: { visible: true },
      timestamp: isoAt(0),
    })
    const visibilityTwo = createOperationEntry({
      kind: 'object.visibility',
      objectId: 'robot',
      details: { visible: false },
      timestamp: isoAt(100),
    })
    expect(appendOperationEntry([visibilityOne], visibilityTwo)).toHaveLength(2)
  })

  it('关节连续点动保留最初 fromDeg、OR limited；资产旋转累加 deltaDeg', () => {
    const jointOne = createOperationEntry({
      kind: 'robot.joint',
      objectId: 'J1',
      details: { joint: 'J1', robot: 'axis-6r', fromDeg: 0, toDeg: 1, limited: false },
      timestamp: isoAt(0),
    })
    const jointTwo = createOperationEntry({
      kind: 'robot.joint',
      objectId: 'J1',
      details: { joint: 'J1', robot: 'axis-6r', fromDeg: 1, toDeg: 2, limited: true },
      timestamp: isoAt(200),
    })
    const mergedJoint = appendOperationEntry(appendOperationEntry([], jointOne), jointTwo)
    expect(mergedJoint[0].details).toMatchObject({ fromDeg: 0, toDeg: 2, limited: true })

    const rotOne = createOperationEntry({
      kind: 'asset.rotate',
      objectId: 'P-01',
      details: { axis: 'yaw', deltaDeg: 15, kind: 'cube' },
      timestamp: isoAt(0),
    })
    const rotTwo = createOperationEntry({
      kind: 'asset.rotate',
      objectId: 'P-01',
      details: { axis: 'yaw', deltaDeg: 15, kind: 'cube' },
      timestamp: isoAt(120),
    })
    const mergedRot = appendOperationEntry(appendOperationEntry([], rotOne), rotTwo)
    expect(mergedRot).toHaveLength(1)
    expect(mergedRot[0].details.deltaDeg).toBe(30)
  })
})

describe('真实播放步骤事件（纯函数）', () => {
  it('按跨越的 step 边界依次产生取件 / 夹爪 / 附着 / 释放，回退或原地不产生事件', () => {
    const sequence = makeSequence()
    expect(derivePlaybackStepEvents(sequence, 0, 1.5)).toEqual([])

    const pick = derivePlaybackStepEvents(sequence, 1.5, 2)
    expect(pick).toEqual([
      { time: 2, kind: 'pick.reached', stepId: 'step-02', objectId: 'P-01' },
    ])
    const grip = derivePlaybackStepEvents(sequence, 2, 2.4)
    expect(grip.map((event) => event.kind)).toEqual(['gripper.closed', 'workpiece.attached'])
    expect(grip.every((event) => event.time === 2.4 && event.stepId === 'step-03')).toBe(true)
    const release = derivePlaybackStepEvents(sequence, 3.9, 4.8)
    expect(release).toEqual([
      { time: 4.8, kind: 'workpiece.released', stepId: 'step-08', objectId: 'P-01' },
    ])

    const all = derivePlaybackStepEvents(sequence, 0, 6)
    expect(all.map((event) => event.kind)).toEqual([
      'pick.reached',
      'gripper.closed',
      'workpiece.attached',
      'workpiece.released',
    ])
    expect(all.some((event) => event.kind.startsWith('collision.'))).toBe(false)
    // 时间轴回退 / seek 到同一时刻不会伪造“已经播过”的事件。
    expect(derivePlaybackStepEvents(sequence, 3, 2)).toEqual([])
    expect(derivePlaybackStepEvents(sequence, 2.4, 2.4)).toEqual([])
  })

  it('createSimulationEvent 生成唯一 id 且时间是轨迹秒', () => {
    const a = createSimulationEvent({ time: 1.25, kind: 'task.start' })
    const b = createSimulationEvent({ time: 2.5, kind: 'workpiece.attached', stepId: 'step-03', objectId: 'P-01' })
    expect(a).toEqual({ id: expect.any(String), time: 1.25, kind: 'task.start' })
    expect(b).toEqual({
      id: expect.any(String),
      time: 2.5,
      kind: 'workpiece.attached',
      stepId: 'step-03',
      objectId: 'P-01',
    })
    expect(a.id).not.toBe(b.id)
  })
})

async function waitUntil(predicate: () => boolean, timeoutMs = 60000): Promise<void> {
  const startedAt = Date.now()
  while (!predicate()) {
    if (Date.now() - startedAt > timeoutMs) throw new Error('等待求解记录超时')
    await new Promise((resolve) => setTimeout(resolve, 10))
  }
}

describe('useWorkcell 真实会话日志接线', () => {
  it(
    '初始 / 手动 / 失败 / 重置均留痕，播放与 seek 的仿真事件只来自真实 tick',
    async () => {
      const workcell = useWorkcell()

      // V1.0：初始加载不自动求解；自动开关默认关闭，必须先显式点击“任务求解”。
      expect(workcell.operationLogs.value.map((entry) => entry.kind)).toEqual(['system.init'])
      expect(workcell.solveRuns.value).toHaveLength(0)
      expect(workcell.planState.value).toBe('stale')
      expect(workcell.evaluation.value).toBeNull()
      expect(workcell.autoSolveEnabled.value).toBe(false)

      workcell.solvePlan()
      await waitUntil(() => workcell.solveRuns.value.length === 1)
      // 显式手动任务求解：真实四层评估 + 实测耗时；searchIterations 未汇总必须为 null。
      const initialRun = workcell.solveRuns.value[0]
      expect(initialRun.runId).toBe('RUN-0001')
      expect(initialRun.trigger).toBe('manual')
      expect(initialRun.status).toBe('success')
      expect(initialRun.failure).toBeNull()
      expect(initialRun.sequence).not.toBeNull()
      expect(initialRun.evaluation?.candidate.generation).toBe('complete')
      expect(initialRun.evaluation?.validation.status).toBe('passed')
      expect(initialRun.evaluation?.permit.normalExecution).toBe(true)
      expect(initialRun.evaluation?.replay.eligibility).toBe('full-candidate')
      expect(initialRun.motionPlan?.format).toBe('seekdelta.motion-plan/1')
      expect(initialRun.motionPlan?.commands.length).toBe(10)
      expect(initialRun.simulationEvents).toEqual([])
      expect(initialRun.performance.searchIterations).toBeNull()
      expect(initialRun.performance.computeMs).toBeGreaterThan(0)
      expect(initialRun.performance.stepCount).toBe(10)
      expect(initialRun.performance.sampleCount).toBeGreaterThan(0)
      expect(initialRun.performance.validationSamples).toBe(initialRun.performance.sampleCount)
      expect(initialRun.performance.validationSubsteps).toBeGreaterThanOrEqual(initialRun.performance.validationSamples - 1)
      expect(initialRun.snapshot.robot.id).toBe(workcell.robot.value.id)
      expect(initialRun.snapshot.robot.initialJoints).toHaveLength(workcell.robot.value.joints.length)
      expect(initialRun.snapshot.workpieces[0].id).toBe(workcell.state.workpieces[0].id)
      expect(initialRun.snapshot.layout.workbenchWidth).toBe(workcell.state.workbenchWidth)
      expect(initialRun.snapshot.solver.randomSeed).toBe(0x5eed6a1b)
      expect(initialRun.snapshot.validation.midpointChecks).toBe(true)
      expect(initialRun.snapshot.visibility['P-01']).toBe(true)

      // 快照与后续实时状态隔离（随后恢复，避免干扰播放输入）。
      const snapshotPosition = [...initialRun.snapshot.workpieces[0].position]
      workcell.state.workpieces[0].position[0] += 0.01
      expect(initialRun.snapshot.workpieces[0].position).toEqual(snapshotPosition)
      workcell.state.workpieces[0].position[0] -= 0.01

      // 用可控的 requestAnimationFrame 驱动真实播放 tick（seed 帧时间，dt 上限 0.35 s）。
      const frames: FrameRequestCallback[] = []
      vi.stubGlobal('requestAnimationFrame', (callback: FrameRequestCallback) => {
        frames.push(callback)
        return frames.length
      })
      vi.stubGlobal('cancelAnimationFrame', () => {})
      try {
        const latestInitialRun = (): SolveRun => workcell.solveRuns.value[0]
        workcell.play()
        expect(workcell.isPlaying.value).toBe(true)
        expect(workcell.operationLogs.value[0].kind).toBe('task.play')
        expect(latestInitialRun().simulationEvents.map((event) => event.kind)).toEqual(['task.start'])

        const pickBoundary = workcell.sequence.value.steps[1].endTime
        let clock = performance.now()
        let guard = 0
        while (workcell.isPlaying.value && workcell.time.value < pickBoundary - 1e-6 && guard < 100) {
          const frame = frames.shift()
          expect(frame, '播放循环应当安排下一帧').toBeTypeOf('function')
          clock += 350
          frame?.(clock)
          guard += 1
        }
        expect(workcell.time.value).toBeGreaterThanOrEqual(pickBoundary - 1e-9)
        const afterPick = latestInitialRun().simulationEvents.map((event) => event.kind)
        expect(afterPick).toContain('pick.reached')
        expect(afterPick).not.toContain('gripper.closed')

        // 显式暂停才写 task.pause；seek 只定位，不追加任何仿真事件。
        workcell.pause()
        expect(workcell.operationLogs.value[0].kind).toBe('task.pause')
        expect(latestInitialRun().simulationEvents.at(-1)?.kind).toBe('task.pause')
        const eventCountAfterPause = latestInitialRun().simulationEvents.length
        workcell.seek(0)
        expect(workcell.time.value).toBe(0)
        expect(latestInitialRun().simulationEvents).toHaveLength(eventCountAfterPause)

        // 从 0 完整重播到结束：步骤事件只在新 tick 跨越边界时产生，结束记录 task.end。
        frames.length = 0
        workcell.play()
        clock = performance.now()
        guard = 0
        while (workcell.isPlaying.value && guard < 200) {
          const frame = frames.shift()
          expect(frame, '播放循环应当持续到轨迹结束').toBeTypeOf('function')
          clock += 350
          frame?.(clock)
          guard += 1
        }
        expect(workcell.isPlaying.value).toBe(false)
        const fullEvents = latestInitialRun().simulationEvents
        expect(fullEvents.map((event) => event.kind)).toEqual(
          expect.arrayContaining([
            'task.start',
            'pick.reached',
            'gripper.closed',
            'workpiece.attached',
            'workpiece.released',
            'task.end',
          ]),
        )
        expect(fullEvents.at(-1)?.kind).toBe('task.end')
        expect(fullEvents.every((event) => event.time >= 0 && event.time <= workcell.sequence.value.duration + 1e-9)).toBe(true)
        expect(fullEvents.some((event) => event.kind.startsWith('collision.'))).toBe(false)
        expect(workcell.operationLogs.value.filter((entry) => entry.kind === 'task.play')).toHaveLength(2)
      } finally {
        vi.unstubAllGlobals()
      }

      // 手动成功求解：触发者 manual，新记录在前，snapshot 独立于实时状态。
      workcell.solvePlan()
      expect(workcell.operationLogs.value[0].kind).toBe('task.solve')
      expect(workcell.operationLogs.value[0].objectId).toBe(workcell.robot.value.id)
      await waitUntil(() => workcell.solveRuns.value.length === 2)
      const manualRun = workcell.solveRuns.value[0]
      expect(manualRun.runId).toBe('RUN-0002')
      expect(manualRun.trigger).toBe('manual')
      expect(manualRun.status).toBe('success')
      expect(manualRun.sequence).not.toBeNull()
      expect(manualRun.simulationEvents).toEqual([])
      expect(manualRun.performance.searchIterations).toBeNull()
      expect(manualRun.performance.computeMs).toBeGreaterThan(0)
      // 显式初始任务求解 + 这次手动任务求解 = 2 条 task.solve 操作记录。
      expect(workcell.operationLogs.value.filter((entry) => entry.kind === 'task.solve')).toHaveLength(2)

      const manualSnapshotPosition = [...manualRun.snapshot.workpieces[0].position]
      workcell.state.workpieces[0].position[1] += 0.01
      expect(manualRun.snapshot.workpieces[0].position).toEqual(manualSnapshotPosition)
      workcell.state.workpieces[0].position[1] -= 0.01

      // 手动失败求解：失败也保留 code / detail / objectId，不生成可播放 sequence。
      workcell.target.y += 0.35
      workcell.solvePlan()
      expect(workcell.operationLogs.value[0].kind).toBe('task.solve')
      await waitUntil(() => workcell.solveRuns.value.length === 3)
      const failureRun = workcell.solveRuns.value[0]
      expect(failureRun.runId).toBe('RUN-0003')
      expect(failureRun.trigger).toBe('manual')
      expect(failureRun.status).toBe('failure')
      expect(failureRun.failure?.code).toBe('target-unsupported')
      expect(failureRun.failure?.detail.length).toBeGreaterThan(0)
      expect(failureRun.failure?.objectId).toBe(workcell.state.activeWorkpieceId)
      expect(failureRun.sequence).toBeNull()
      expect(failureRun.simulationEvents).toEqual([])
      expect(failureRun.performance.searchIterations).toBeNull()
      expect(failureRun.performance.stepCount).toBe(0)
      expect(workcell.planState.value).toBe('error')
      expect(workcell.sequence.value.samples).toHaveLength(0)

      const operationCountBeforeRejectedPlay = workcell.operationLogs.value.length
      workcell.play()
      expect(workcell.isPlaying.value).toBe(false)
      expect(workcell.operationLogs.value).toHaveLength(operationCountBeforeRejectedPlay)
      expect(failureRun.simulationEvents).toEqual([])

      // resetSequence 恢复上次求解输入并重解：本次为 reset 触发（快照本身目标失支撑，故仍失败）。
      workcell.resetSequence()
      expect(workcell.operationLogs.value[0].kind).toBe('task.reset')
      expect(workcell.operationLogs.value[0].details).toMatchObject({ trigger: 'reset' })
      await waitUntil(() => workcell.solveRuns.value.length === 4)
      const resetRun = workcell.solveRuns.value[0]
      expect(resetRun.runId).toBe('RUN-0004')
      expect(resetRun.trigger).toBe('reset')
      expect(resetRun.status).toBe('failure')
      expect(resetRun.failure?.code).toBe('target-unsupported')
    },
    120000,
  )
})
