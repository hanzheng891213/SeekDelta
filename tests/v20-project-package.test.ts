import { describe, expect, it } from 'vitest'
import {
  createAssetInstance,
  createInitialWorkcellState,
  yawQuaternion,
  type WorkcellState,
} from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, type Quat, type Vec3 } from '../src/domain/math'
import {
  MOTION_PLAN_FORMAT,
  type MotionPlan,
  type MotionPlanGripperCommand,
  type MotionPlanMoveJCommand,
  type MotionPlanMoveLCommand,
} from '../src/domain/motionPlan'
import { planFingerprint, type PlanLibraryState, type PlanTaskBinding } from '../src/domain/planLibrary'
import { AXIS_6R } from '../src/domain/robot'
import {
  appendFallHistory,
  createWorkpieceRuntimeState,
  snapshotForHistory,
  type WorkpieceRuntimeState,
} from '../src/domain/workpieceRuntime'
import {
  PROJECT_PACKAGE_FORMAT,
  ProjectPackageValidationError,
  createDefaultProjectConfig,
  createProjectPackage,
  createProjectRunRecord,
  distinctRunIds,
  importProjectPackage,
  packagePlanIds,
  packageRunIds,
  parseProjectPackage,
  projectPackageFingerprint,
  projectIndexFromPlanLibrary,
  projectRunFingerprint,
  runsForPlan,
  serializeProjectPackage,
  validateProjectPackage,
  validateProjectPackageObject,
  type ProjectPackage,
  type ProjectPackageIssue,
  type ProjectRunRecord,
} from '../src/domain/projectPackage'

/**
 * V2.0-6 项目包领域层测试：全部使用小型 fixture 构建器，不调用真实规划器 / 仿真。
 * 指令索引：0 MoveJ / 1 Gripper（抓取）/ 2 MoveL / 3 Gripper（释放）。
 */
const CMD = { moveJ: 0, grip: 1, moveL: 2, release: 3 } as const
const JOINTS_A = [0, -0.2, 0.4, 0, -0.5, 0]
const JOINTS_B = [0.2, -0.1, 0.3, 0, -0.4, 0.1]
const JOINTS_MID = [0.1, -0.15, 0.35, 0, -0.45, 0.05]
const QUAT_IDENTITY: Quat = [0, 0, 0, 1]

function makeRuntimeStateForP01(): WorkpieceRuntimeState {
  const runtime = createWorkpieceRuntimeState()
  runtime.motion = 'resting'
  runtime.posture = 'upright'
  runtime.stableSeconds = 0.4
  runtime.support = {
    kind: 'table',
    objectId: 'table',
    normal: [0, 1, 0],
    topY: 0.7,
    contactAreaM2: 0.0027,
    contactFace: 'top(+Y)',
  }
  runtime.assessment = { status: 'graspable', reason: '可抓取', evaluatedAtRevision: 2 }
  runtime.lastLinearSpeed = 0
  runtime.lastAngularSpeed = 0
  appendFallHistory(
    runtime,
    {
      kind: 'landed',
      time: 1.25,
      objectId: 'P-01',
      before: null,
      after: snapshotForHistory({
        motion: 'resting',
        support: runtime.support,
        posture: 'upright',
        position: [0.1, 0.72, 0.2],
        quaternion: QUAT_IDENTITY,
      }),
      reason: '落地后静止',
    },
    () => 'FALL-0001',
  )
  return runtime
}

function makeState(): WorkcellState {
  const state = createInitialWorkcellState(WORKCELL)
  state.workpieces = [
    ...state.workpieces,
    createAssetInstance('slab', 2, [0.12, 0.77, 0.16], yawQuaternion(degToRad(20))),
  ]
  state.obstacles = [
    ...state.obstacles,
    createAssetInstance('tower', 2, [-0.32, 0.78, -0.18], yawQuaternion(0)),
  ]
  state.assetStates = {
    'P-01': makeRuntimeStateForP01(),
    'P-02': createWorkpieceRuntimeState(),
  }
  return state
}

function makePlan(id: string, overrides: Partial<MotionPlan> = {}): MotionPlan {
  return {
    format: MOTION_PLAN_FORMAT,
    id,
    name: `方案 ${id}`,
    description: '小型结构 fixture（不调用真实规划器）',
    source: 'manual',
    robotId: AXIS_6R.id,
    initialJoints: [...JOINTS_A],
    homeJoints: [...JOINTS_A],
    sampleInterval: 0.02,
    commands: [
      {
        id: `${id}-cmd-j`,
        kind: 'MoveJ',
        label: '接近',
        phase: 'approach',
        duration: 1.2,
        targetJoints: [...JOINTS_B],
        waypoints: [[...JOINTS_A], [...JOINTS_MID], [...JOINTS_B]],
        waypointIds: ['tp-001', `${id}-wp-02`, 'teach-legacy-7'],
      },
      {
        id: `${id}-cmd-grip`,
        kind: 'Gripper',
        label: '闭合夹爪',
        phase: 'grasp',
        duration: 0.4,
        targetAperture: 0.28,
        endWorkpieceState: 'gripped',
      },
      {
        id: `${id}-cmd-l`,
        kind: 'MoveL',
        label: '放置直线',
        phase: 'place',
        duration: 1.5,
        targetPose: { position: [0.42, 0.36, 0.12], quaternion: [...QUAT_IDENTITY] as Quat },
        targetJoints: [...JOINTS_B],
        sourceTeachPointId: 'tp-002',
      },
      {
        id: `${id}-cmd-release`,
        kind: 'Gripper',
        label: '张开夹爪',
        phase: 'place',
        duration: 0.4,
        targetAperture: 1,
        endWorkpieceState: 'placed',
      },
    ],
    workpieceId: 'P-01',
    pickToolQuaternion: [...QUAT_IDENTITY] as Quat,
    pickObjectQuaternion: [...QUAT_IDENTITY] as Quat,
    teachPoints: [
      {
        id: 'tp-001',
        name: '关节示教 1',
        source: 'jog',
        phase: 'approach',
        frame: 'joint',
        commandId: `${id}-cmd-j`,
        motion: 'MoveJ',
        joints: [...JOINTS_B],
        pose: null,
        solutionJoints: null,
        rawInput: { jointDegrees: '0,0,0,0,0,0', note: 'jog' },
        visible: true,
      },
      {
        id: 'tp-002',
        name: '位姿示教 1',
        source: 'pose',
        phase: 'place',
        frame: 'base',
        commandId: `${id}-cmd-l`,
        motion: 'MoveL',
        joints: null,
        pose: { position: [0.42, 0.36, 0.12], quaternion: [...QUAT_IDENTITY] as Quat },
        solutionJoints: [...JOINTS_B],
        rawInput: { eulerDeg: '0,0,0', sourceStatus: 'solved' },
        visible: true,
      },
      {
        id: 'tp-003',
        name: '暂停帧示教',
        source: 'pause-frame',
        phase: 'transport',
        frame: 'joint',
        commandId: `${id}-cmd-j`,
        motion: 'MoveJ',
        joints: [...JOINTS_MID],
        pose: { position: [0.3, 0.3, 0.1], quaternion: [...QUAT_IDENTITY] as Quat },
        solutionJoints: [...JOINTS_MID],
        rawInput: { sampleIndex: 30, time: 0.6 },
        visible: false,
      },
      {
        // 旧版 / 非 tp-### 形式的稳定 ID：只要非空且不重复即接受，不以新命名规则拒绝历史数据。
        id: 'teach-legacy-7',
        name: '旧版副本点',
        source: 'copy',
        phase: 'transport',
        frame: 'joint',
        commandId: null,
        motion: 'MoveJ',
        joints: [...JOINTS_A],
        pose: null,
        solutionJoints: null,
        rawInput: { copiedFrom: 'tp-001', legacyId: 'teach-legacy-7' },
        visible: false,
      },
    ],
    ...overrides,
  }
}

function makeBinding(): PlanTaskBinding {
  return {
    robotId: AXIS_6R.id,
    activeWorkpieceId: 'P-01',
    targetPosition: [0.42, 0.36, 0.12] as Vec3,
    targetQuaternion: [...QUAT_IDENTITY] as Quat,
    workbenchWidth: WORKCELL.workbench.topSize[2],
    robotBase: [...WORKCELL.robotBase] as Vec3,
  }
}

function makeRuns(planB: MotionPlan): ProjectRunRecord[] {
  return [
    // 同一方案 plan-b 的第一次运行：完整生成 + 验证通过 + 历史上允许正常执行。
    createProjectRunRecord({
      runId: 'RUN-0001',
      planId: planB.id,
      planFingerprint: planFingerprint(planB),
      sceneFingerprint: 'scene-fixture-1',
      createdAt: '2026-12-24T12:00:01.000Z',
      trigger: 'initial',
      executionMode: 'normal',
      seed: 0x5eed6a1b,
      budget: { ikMaxIterations: 180, rrtApproachMaxIterations: 1500 },
      samples: { count: 151, duration: 3.0, sampleInterval: 0.02, trajectoryFingerprint: 'traj-fixture-0001' },
      events: [
        { id: 'evt-0001', time: 0, kind: 'task.start', objectId: null, stepId: null },
        { id: 'evt-0002', time: 1.2, kind: 'workpiece.attached', objectId: 'P-01', stepId: `${planB.id}-cmd-grip` },
      ],
      result: {
        status: 'success',
        generation: 'complete',
        validation: 'passed',
        normalExecution: true,
        replay: 'full-candidate',
        failureCategory: null,
        failureCode: null,
        failureStage: null,
        failureDetail: null,
      },
    }),
    // 同一方案 plan-b 的第二次运行：可表达但碰撞，历史不许正常执行；runId / fingerprint 与第一次不同。
    createProjectRunRecord({
      runId: 'RUN-0002',
      planId: planB.id,
      planFingerprint: planFingerprint(planB),
      sceneFingerprint: 'scene-fixture-1',
      createdAt: '2026-12-24T12:01:01.000Z',
      trigger: 'auto',
      executionMode: 'normal',
      seed: 0x5eed6a1b,
      budget: { ikMaxIterations: 180, rrtApproachMaxIterations: 1500 },
      samples: { count: 151, duration: 3.0, sampleInterval: 0.02, trajectoryFingerprint: 'traj-fixture-0002' },
      events: [
        { id: 'evt-0101', time: 0, kind: 'task.start', objectId: null, stepId: null },
        { id: 'evt-0102', time: 2.2, kind: 'collision.detected', objectId: 'O-02', stepId: `${planB.id}-cmd-l` },
      ],
      failureIntervals: [
        {
          code: 'collision',
          detail: 'TCP 与 O-02 相交（fixture，不调用真实碰撞检测）',
          stage: 'candidate-validation',
          stepId: `${planB.id}-cmd-l`,
          fromTime: 2.0,
          toTime: 2.4,
          fromSample: 100,
          toSample: 120,
        },
      ],
      result: {
        status: 'failure',
        generation: 'complete',
        validation: 'failed',
        normalExecution: false,
        replay: 'full-candidate',
        failureCategory: 'candidate-validation-failed',
        failureCode: 'validation-failed',
        failureStage: 'candidate-validation',
        failureDetail: '碰撞（fixture）',
      },
    }),
    // 无完整方案也可记录：仅任务输入、固定预算耗尽与失败原因；planId / planFingerprint 均为 null。
    createProjectRunRecord({
      runId: 'RUN-0003',
      planId: null,
      planFingerprint: null,
      sceneFingerprint: 'scene-fixture-1',
      createdAt: '2026-12-24T12:02:01.000Z',
      trigger: 'auto',
      executionMode: 'normal',
      seed: 0x5eed6a1b,
      budget: { ikMaxIterations: 180, rrtApproachMaxIterations: 1500 },
      samples: null,
      events: [],
      failureIntervals: [
        {
          code: 'search-budget-exhausted',
          detail: '固定搜索预算耗尽，未生成完整方案',
          stage: 'path-search',
          stepId: null,
          fromTime: null,
          toTime: null,
          fromSample: null,
          toSample: null,
        },
      ],
      result: {
        status: 'failure',
        generation: 'none',
        validation: 'not-validated',
        normalExecution: false,
        replay: 'none',
        failureCategory: 'search-budget-exhausted',
        failureCode: 'search-budget-exhausted',
        failureStage: 'path-search',
        failureDetail: '固定预算内未找到可行路径（fixture）',
      },
    }),
  ]
}

function makeIndex(): ProjectPackage['index'] {
  return {
    baselineId: 'plan-a',
    workingId: 'plan-b',
    reviewId: 'plan-b',
    entries: [
      {
        id: 'plan-a',
        parentId: null,
        origin: 'auto-planner',
        note: '基准候选',
        taskBinding: makeBinding(),
        createdSeq: 1,
        passed: true,
        passedSeq: 3,
      },
      {
        id: 'plan-b',
        parentId: 'plan-a',
        origin: 'manual',
        note: '人工编辑副本',
        taskBinding: makeBinding(),
        createdSeq: 2,
        passed: false,
        passedSeq: null,
      },
    ],
  }
}

function makePackage(): ProjectPackage {
  const plans = [makePlan('plan-a'), makePlan('plan-b')]
  return createProjectPackage({
    exportedAt: '2026-12-24T12:05:00.000Z',
    softwareVersion: '2.0.0',
    index: makeIndex(),
    scene: {
      robotId: AXIS_6R.id,
      state: makeState(),
      target: { x: 0.36, y: 0.18, z: 0.12, yawDeg: 15 },
    },
    plans,
    runRecords: makeRuns(plans[1]),
    config: createDefaultProjectConfig(),
  })
}

function issueSummary(issues: ProjectPackageIssue[]): string {
  return issues.map((issue) => `${issue.path} [${issue.code}]`).join(' | ')
}

/** 对包做一次变异，断言校验失败、path / code 命中、且校验过程没有改写输入对象。 */
function expectInvalid(
  mutate: (pkg: ProjectPackage) => void,
  path: string,
  code?: string,
): ProjectPackageIssue[] {
  const pkg = makePackage()
  mutate(pkg)
  const before = JSON.stringify(pkg)
  const result = validateProjectPackage(pkg)
  expect(result.ok).toBe(false)
  if (result.ok) throw new Error('fixture 应当无效')
  expect(result.package).toBeNull()
  expect(result.issues.length).toBeGreaterThan(0)
  const matched = result.issues.filter((issue) => issue.path === path)
  expect(matched.length, `期望定位到 ${path}；实际 issues：${issueSummary(result.issues)}`).toBeGreaterThan(0)
  if (code) {
    expect(matched.some((issue) => issue.code === code), `路径 ${path} 上应有 code=${code}；实际：${JSON.stringify(matched)}`).toBe(true)
  }
  expect(JSON.stringify(pkg)).toBe(before)
  return result.issues
}

function expectRawInvalid(raw: unknown, path: string, code?: string): void {
  const before = JSON.stringify(raw)
  const result = validateProjectPackage(raw)
  expect(result.ok).toBe(false)
  if (result.ok) throw new Error('raw fixture 应当无效')
  expect(result.package).toBeNull()
  const matched = result.issues.filter((issue) => issue.path === path)
  expect(matched.length, `期望定位到 ${path}；实际 issues：${issueSummary(result.issues)}`).toBeGreaterThan(0)
  if (code) expect(matched.some((issue) => issue.code === code), `路径 ${path} 上应有 code=${code}；实际：${JSON.stringify(matched)}`).toBe(true)
  expect(JSON.stringify(raw)).toBe(before)
}

describe('V2.0-6 项目包：有效包往返与纯函数隔离', () => {
  it('create → serialize / stringify → import 深等于原包，稳定 ID、teachPoints、waypoints 原样保留，指纹一致', () => {
    const pkg = makePackage()
    expect(pkg.format).toBe(PROJECT_PACKAGE_FORMAT)
    expect(pkg.plans.map((plan) => plan.id)).toEqual(['plan-a', 'plan-b'])
    expect(pkg.runRecords).toHaveLength(3)
    expect(validateProjectPackage(pkg).ok).toBe(true)

    // 直接 JSON.stringify 与 serializeProjectPackage 两种文本都必须能导入且深等于原包。
    for (const text of [JSON.stringify(pkg), serializeProjectPackage(pkg)]) {
      const imported = importProjectPackage(text)
      expect(imported.ok).toBe(true)
      if (!imported.ok) throw new Error(issueSummary(imported.issues))
      expect(imported.package).toStrictEqual(pkg)
      expect(JSON.stringify(imported.package)).toBe(JSON.stringify(pkg))
      expect(projectPackageFingerprint(imported.package)).toBe(projectPackageFingerprint(pkg))
    }

    const parsed = parseProjectPackage(serializeProjectPackage(pkg))
    expect(parsed.ok).toBe(true)
    if (!parsed.ok) return
    const planA = parsed.package.plans[0]
    expect(planA.initialJoints).toEqual(JOINTS_A)
    expect(planA.commands.map((command) => command.id)).toEqual([
      'plan-a-cmd-j',
      'plan-a-cmd-grip',
      'plan-a-cmd-l',
      'plan-a-cmd-release',
    ])
    const moveJ = planA.commands[CMD.moveJ] as MotionPlanMoveJCommand
    expect(moveJ.targetJoints).toEqual(JOINTS_B)
    expect(moveJ.waypoints).toEqual([JOINTS_A, JOINTS_MID, JOINTS_B])
    expect(moveJ.waypointIds).toEqual(['tp-001', 'plan-a-wp-02', 'teach-legacy-7'])
    expect(planA.teachPoints?.map((point) => point.id)).toEqual(['tp-001', 'tp-002', 'tp-003', 'teach-legacy-7'])
    const posePoint = planA.teachPoints?.[1]
    expect(posePoint).toMatchObject({ source: 'pose', frame: 'base', motion: 'MoveL', commandId: 'plan-a-cmd-l' })
    expect(posePoint?.rawInput).toEqual({ eulerDeg: '0,0,0', sourceStatus: 'solved' })
    const moveL = planA.commands[CMD.moveL] as MotionPlanMoveLCommand
    expect(moveL.sourceTeachPointId).toBe('tp-002')
    expect(moveL.targetPose).toEqual({ position: [0.42, 0.36, 0.12], quaternion: QUAT_IDENTITY })
    expect(planA.pickToolQuaternion).toEqual(QUAT_IDENTITY)
    expect(planA.workpieceId).toBe('P-01')
    // 场景快照（含 runtime 历史）与配置 / 规则版本原样往返。
    expect(parsed.package.scene.state.activeWorkpieceId).toBe('P-01')
    expect(parsed.package.scene.state.assetStates?.['P-01']?.history).toHaveLength(1)
    expect(parsed.package.scene.state.assetStates?.['P-01']?.history[0]?.kind).toBe('landed')
    expect(parsed.package.scene.state.assetStates?.['P-01']?.support.kind).toBe('table')
    expect(parsed.package.scene.target).toEqual({ x: 0.36, y: 0.18, z: 0.12, yawDeg: 15 })
    expect(parsed.package.config.contactRules).toEqual(createDefaultProjectConfig().contactRules)
    expect(parsed.package.config.graspSearchVersion).toBe('seekdelta.grasp-search/1')
  })

  it('fingerprint 稳定：与键顺序、重复 parse / serialize 无关；run / plan 指纹可独立重算', () => {
    const pkg = makePackage()
    const fingerprint = projectPackageFingerprint(pkg)

    const reordered = {
      config: pkg.config,
      runRecords: pkg.runRecords,
      plans: pkg.plans,
      scene: pkg.scene,
      index: pkg.index,
      softwareVersion: pkg.softwareVersion,
      exportedAt: pkg.exportedAt,
      format: pkg.format,
    } as ProjectPackage
    expect(projectPackageFingerprint(reordered)).toBe(fingerprint)

    const firstImport = importProjectPackage(serializeProjectPackage(pkg))
    expect(firstImport.ok).toBe(true)
    if (!firstImport.ok) return
    const secondImport = importProjectPackage(serializeProjectPackage(firstImport.package))
    expect(secondImport.ok).toBe(true)
    if (!secondImport.ok) return
    expect(projectPackageFingerprint(secondImport.package)).toBe(fingerprint)

    for (const run of pkg.runRecords) {
      expect(run.fingerprint).toBe(projectRunFingerprint(run))
      // fingerprint 字段本身不参与哈希：传入被篡改的 fingerprint 仍得到内容指纹。
      expect(projectRunFingerprint({ ...run, fingerprint: 'run-tampered' })).toBe(run.fingerprint)
    }
    expect(projectRunFingerprint(pkg.runRecords[1])).not.toBe(projectRunFingerprint(pkg.runRecords[0]))
    expect(planFingerprint(pkg.plans[1])).toBe(planFingerprint(makePlan('plan-b')))

    const changed = structuredClone(pkg)
    changed.exportedAt = '2026-12-25T00:00:00.000Z'
    expect(projectPackageFingerprint(changed)).not.toBe(fingerprint)
    const changedRun = structuredClone(pkg)
    changedRun.runRecords[0].events[0].time = 0.01
    expect(projectPackageFingerprint(changedRun)).not.toBe(fingerprint)
  })

  it('createProjectPackage 深拷贝输入：不修改输入；返回值与输入不共享引用', () => {
    const input = {
      exportedAt: '2026-12-24T12:05:00.000Z',
      softwareVersion: '2.0.0',
      index: makeIndex(),
      scene: {
        robotId: AXIS_6R.id,
        state: makeState(),
        target: { x: 0.36, y: 0.18, z: 0.12, yawDeg: 15 },
      },
      plans: [makePlan('plan-a'), makePlan('plan-b')],
      runRecords: makeRuns(makePlan('plan-b')),
      config: createDefaultProjectConfig(),
    }
    const before = JSON.stringify(input)
    const pkg = createProjectPackage(input)
    expect(JSON.stringify(input)).toBe(before)

    pkg.plans[0].commands[0].label = '被修改的标签'
    pkg.plans[0].initialJoints[0] = 123
    pkg.plans[0].teachPoints![0].rawInput.note = '被修改的原始输入'
    pkg.scene.state.workpieces[0].position[0] = 999
    pkg.scene.state.assetStates!['P-01'].history.push(...pkg.scene.state.assetStates!['P-01'].history)
    pkg.runRecords[0].events.push({ id: 'evt-x', time: 9, kind: 'task.end', objectId: null, stepId: null })
    pkg.index.entries[0].note = '被修改的备注'
    pkg.config.solver.searchBudget.ikMaxIterations = 1

    expect(JSON.stringify(input)).toBe(before)
    expect(input.plans[0].commands[0].label).toBe('接近')
    expect(input.plans[0].teachPoints![0].rawInput.note).toBe('jog')
    expect(input.scene.state.workpieces[0].position[0]).not.toBe(999)
    expect(input.runRecords[0].events).toHaveLength(2)
    expect(input.config.solver.searchBudget.ikMaxIterations).toBe(180)
  })

  it('validateProjectPackage 成功时返回规范化深拷贝：输入不被修改，修改返回值不回写输入', () => {
    const input = makePackage()
    const before = JSON.stringify(input)
    const result = validateProjectPackage(input)
    expect(result.ok).toBe(true)
    expect(result.issues).toEqual([])
    if (!result.ok) return
    expect(result.package).not.toBe(input)
    expect(JSON.stringify(input)).toBe(before)
    result.package.plans[0].name = '被修改'
    result.package.scene.state.workpieces[0].id = 'P-99'
    result.package.index.entries[0].parentId = 'plan-b'
    expect(JSON.stringify(input)).toBe(before)
  })

  it('projectIndexFromPlanLibrary 只提取纯索引（不含 plan 本体），任务绑定深拷贝；别名校验结果一致', () => {
    const pkg = makePackage()
    const library: PlanLibraryState = {
      baselineId: 'plan-a',
      workingId: 'plan-b',
      reviewId: 'plan-b',
      entries: pkg.plans.map((plan, index) => ({
        id: plan.id,
        plan,
        parentId: index === 0 ? null : 'plan-a',
        origin: index === 0 ? 'auto-planner' : 'manual',
        note: index === 0 ? '基准候选' : '人工编辑副本',
        taskBinding: makeBinding(),
        createdSeq: index + 1,
        passed: index === 0,
        passedSeq: index === 0 ? 3 : null,
      })),
    }
    const index = projectIndexFromPlanLibrary(library)
    expect(Object.prototype.hasOwnProperty.call(index.entries[0], 'plan')).toBe(false)
    expect(index).toEqual(pkg.index)
    index.entries[0].taskBinding!.targetPosition[0] = 999
    index.entries[0].note = '被修改'
    expect(library.entries[0].taskBinding!.targetPosition[0]).not.toBe(999)
    expect(library.entries[0].note).toBe('基准候选')
    expect(validateProjectPackageObject({ ...pkg, index: projectIndexFromPlanLibrary(library) }).ok).toBe(true)
  })
})

describe('V2.0-6 项目包：非法样例逐类定位', () => {
  it('格式版本不支持、缺字段、类型错误', () => {
    expectInvalid(
      (pkg) => {
        ;(pkg as { format: string }).format = 'seekdelta.project/2'
      },
      '$.format',
      'format.unsupported',
    )
    const raw = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    delete raw.format
    expectRawInvalid(raw, '$.format', 'field.missing')

    const rawNoPlans = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    delete rawNoPlans.plans
    expectRawInvalid(rawNoPlans, '$.plans', 'field.missing')

    const rawBadType = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    rawBadType.plans[0].commands[0].targetJoints = 'not-an-array'
    expectRawInvalid(rawBadType, '$.plans[0].commands[0].targetJoints', 'field.type')

    const rawMissingTarget = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    delete rawMissingTarget.scene.target.x
    expectRawInvalid(rawMissingTarget, '$.scene.target.x', 'field.missing')

    for (const rawValue of [null, [], 'text', 42]) {
      const result = validateProjectPackage(rawValue)
      expect(result.ok).toBe(false)
      expect(result.package).toBeNull()
      expect(result.issues.some((issue) => issue.path === '$' && issue.code === 'package.not-object')).toBe(true)
    }
  })

  it('索引引用缺失：baselineId / workingId / reviewId / parentId', () => {
    for (const key of ['baselineId', 'workingId', 'reviewId'] as const) {
      expectInvalid(
        (pkg) => {
          pkg.index[key] = 'plan-ghost'
        },
        `$.index.${key}`,
        'reference.missing',
      )
    }
    expectInvalid((pkg) => {
      pkg.index.entries[1].parentId = 'plan-ghost'
    }, '$.index.entries[1].parentId', 'reference.missing')
  })

  it('索引与方案一一对应；parentId 不能成环', () => {
    expectInvalid(
      (pkg) => {
        pkg.index.entries.push({ ...pkg.index.entries[1], id: 'plan-ghost' })
      },
      '$.index.entries[2].id',
      'reference.missing',
    )
    expectInvalid(
      (pkg) => {
        pkg.index.entries = pkg.index.entries.slice(0, 1)
      },
      '$.plans[1].id',
      'reference.missing',
    )
    expectInvalid(
      (pkg) => {
        pkg.index.entries[0].parentId = 'plan-b'
      },
      '$.index.entries[0].parentId',
      'index.parent.cycle',
    )
    expectInvalid((pkg) => {
      pkg.index.entries[0].parentId = 'plan-a'
    }, '$.index.entries[0].parentId', 'index.parent.cycle')
  })

  it('重复方案 ID / 重复索引条目 ID', () => {
    expectInvalid((pkg) => {
      pkg.plans[1].id = pkg.plans[0].id
    }, '$.plans[1].id', 'duplicate.plan-id')
    expectInvalid((pkg) => {
      pkg.index.entries[1].id = pkg.index.entries[0].id
    }, '$.index.entries[1].id', 'duplicate.entry-id')
  })

  it('重复指令 ID / 重复示教点 ID（按方案作用域）', () => {
    expectInvalid((pkg) => {
      pkg.plans[0].commands[CMD.moveL].id = pkg.plans[0].commands[CMD.moveJ].id
    }, '$.plans[0].commands[2].id', 'duplicate.command-id')
    expectInvalid((pkg) => {
      pkg.plans[0].teachPoints![1].id = pkg.plans[0].teachPoints![0].id
    }, '$.plans[0].teachPoints[1].id', 'duplicate.teach-point-id')
    // 不同方案中的同名指令 / 示教点 ID 是各自作用域的稳定身份，不视为重复。
    const pkg = makePackage()
    expect(pkg.plans[0].teachPoints?.[0]?.id).toBe('tp-001')
    expect(pkg.plans[1].teachPoints?.[0]?.id).toBe('tp-001')
    expect(validateProjectPackage(pkg).ok).toBe(true)
  })

  it('重复资产 ID：工件列表内与跨工件 / 障碍物列表均拒绝', () => {
    expectInvalid((pkg) => {
      pkg.scene.state.workpieces[1].id = pkg.scene.state.workpieces[0].id
    }, '$.scene.state.workpieces[1].id', 'duplicate.asset-id')
    expectInvalid((pkg) => {
      pkg.scene.state.obstacles[0].id = pkg.scene.state.workpieces[0].id
    }, '$.scene.state.obstacles[0].id', 'duplicate.asset-id')
    expectInvalid((pkg) => {
      pkg.scene.state.obstacles[1].id = pkg.scene.state.obstacles[0].id
    }, '$.scene.state.obstacles[1].id', 'duplicate.asset-id')
  })

  it('未知指令类型 / 非法阶段 / 非法 duration', () => {
    expectInvalid(
      (pkg) => {
        ;(pkg.plans[0].commands[CMD.moveJ] as unknown as Record<string, unknown>).kind = 'MoveC'
      },
      '$.plans[0].commands[0].kind',
      'command.kind.unsupported',
    )
    expectInvalid(
      (pkg) => {
        ;(pkg.plans[0].commands[CMD.moveJ] as unknown as Record<string, unknown>).phase = 'dance'
      },
      '$.plans[0].commands[0].phase',
      'enum.invalid',
    )
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).duration = 0
    }, '$.plans[0].commands[0].duration', 'number.out-of-range')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).duration = -1
    }, '$.plans[0].commands[0].duration', 'number.out-of-range')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).duration = Number.POSITIVE_INFINITY
    }, '$.plans[0].commands[0].duration', 'number.not-finite')
  })

  it('MoveJ：targetJoints / waypoints 维度、waypointIds 对齐与非法元素', () => {
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).targetJoints = [0, 0, 0]
    }, '$.plans[0].commands[0].targetJoints', 'vector.dimension')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).targetJoints = [0, 0, 0, 0, 0, 0, 0]
    }, '$.plans[0].commands[0].targetJoints', 'vector.dimension')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).waypoints![1] = [0, 0, 0, 0, 0]
    }, '$.plans[0].commands[0].waypoints[1]', 'vector.dimension')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).waypoints![0] = [0, 0, 0, 0, 0, Number.NaN]
    }, '$.plans[0].commands[0].waypoints[0][5]', 'number.not-finite')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).waypointIds = ['tp-001', 'plan-a-wp-02']
    }, '$.plans[0].commands[0].waypointIds', 'vector.dimension')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).waypointIds = ['tp-001', 'plan-a-wp-02', 'dup-wp']
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).waypoints!.push([...JOINTS_B])
    }, '$.plans[0].commands[0].waypointIds', 'vector.dimension')
  })

  it('MoveL：position 3 维 / quaternion 4 维非零 / targetJoints 维度', () => {
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveL] as MotionPlanMoveLCommand).targetPose.position = [0.1, 0.2] as unknown as Vec3
    }, '$.plans[0].commands[2].targetPose.position', 'vector.dimension')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveL] as MotionPlanMoveLCommand).targetPose.quaternion = [0, 0, 1] as unknown as Quat
    }, '$.plans[0].commands[2].targetPose.quaternion', 'vector.dimension')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveL] as MotionPlanMoveLCommand).targetPose.quaternion = [0, 0, 0, 0]
    }, '$.plans[0].commands[2].targetPose.quaternion', 'vector.quaternion-zero')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveL] as MotionPlanMoveLCommand).targetPose.position = [0.1, Number.NaN, 0.2]
    }, '$.plans[0].commands[2].targetPose.position[1]', 'number.not-finite')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveL] as MotionPlanMoveLCommand).targetJoints = [0, 0]
    }, '$.plans[0].commands[2].targetJoints', 'vector.dimension')
  })

  it('Gripper：targetAperture ∈ [0,1]、endWorkpieceState 合法', () => {
    for (const aperture of [1.2, -0.01, Number.NaN, Number.POSITIVE_INFINITY]) {
      expectInvalid((pkg) => {
        ;(pkg.plans[0].commands[CMD.grip] as MotionPlanGripperCommand).targetAperture = aperture
      }, '$.plans[0].commands[1].targetAperture', Number.isFinite(aperture) ? 'number.out-of-range' : 'number.not-finite')
    }
    // 边界 0 / 1 合法。
    const boundary = makePackage()
    ;(boundary.plans[0].commands[CMD.grip] as MotionPlanGripperCommand).targetAperture = 0
    ;(boundary.plans[0].commands[CMD.release] as MotionPlanGripperCommand).targetAperture = 1
    expect(validateProjectPackage(boundary).ok).toBe(true)
    expectInvalid(
      (pkg) => {
        ;(pkg.plans[0].commands[CMD.grip] as unknown as Record<string, unknown>).endWorkpieceState = 'held'
      },
      '$.plans[0].commands[1].endWorkpieceState',
      'enum.invalid',
    )
  })

  it('sampleInterval 非正 / 非有限；关节与位置中的非有限数逐下标定位', () => {
    for (const interval of [0, -0.02, 0.00001]) {
      expectInvalid((pkg) => {
        pkg.plans[0].sampleInterval = interval
      }, '$.plans[0].sampleInterval', 'number.out-of-range')
    }
    for (const interval of [Number.NaN, Number.POSITIVE_INFINITY]) {
      expectInvalid((pkg) => {
        pkg.plans[0].sampleInterval = interval
      }, '$.plans[0].sampleInterval', 'number.not-finite')
    }
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).targetJoints[2] = Number.POSITIVE_INFINITY
    }, '$.plans[0].commands[0].targetJoints[2]', 'number.not-finite')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand).targetJoints[1] = Number.NEGATIVE_INFINITY
    }, '$.plans[0].commands[0].targetJoints[1]', 'number.not-finite')
    expectInvalid((pkg) => {
      pkg.scene.target.yawDeg = Number.NaN
    }, '$.scene.target.yawDeg', 'number.not-finite')
  })

  it('teachPoints：source / frame / motion 非法与跨字段一致性', () => {
    expectInvalid(
      (pkg) => {
        ;(pkg.plans[0].teachPoints![0] as unknown as Record<string, unknown>).source = 'teleport'
      },
      '$.plans[0].teachPoints[0].source',
      'teach-point.source.invalid',
    )
    expectInvalid(
      (pkg) => {
        ;(pkg.plans[0].teachPoints![0] as unknown as Record<string, unknown>).frame = 'world'
      },
      '$.plans[0].teachPoints[0].frame',
      'teach-point.frame.invalid',
    )
    expectInvalid(
      (pkg) => {
        ;(pkg.plans[0].teachPoints![0] as unknown as Record<string, unknown>).motion = 'MoveC'
      },
      '$.plans[0].teachPoints[0].motion',
      'teach-point.motion.invalid',
    )
    // source=pose 必须 base + MoveL + pose；copy 也不得出现 frame=joint 却没有 joints。
    expectInvalid((pkg) => {
      pkg.plans[0].teachPoints![1].frame = 'joint'
      pkg.plans[0].teachPoints![1].joints = null
    }, '$.plans[0].teachPoints[1].frame', 'teach-point.consistent')
    expectInvalid((pkg) => {
      pkg.plans[0].teachPoints![3].joints = null
    }, '$.plans[0].teachPoints[3].joints', 'teach-point.consistent')
    // rawInput 只允许标量；嵌套对象拒绝在具体键定位。
    expectInvalid((pkg) => {
      ;(pkg.plans[0].teachPoints![0].rawInput as Record<string, unknown>).nested = { a: 1 }
    }, '$.plans[0].teachPoints[0].rawInput.nested', 'field.type')
  })

  it('teachPoints 引用：commandId / sourceTeachPointId 缺失', () => {
    expectInvalid((pkg) => {
      pkg.plans[0].teachPoints![0].commandId = 'cmd-ghost'
    }, '$.plans[0].teachPoints[0].commandId', 'reference.missing')
    expectInvalid((pkg) => {
      ;(pkg.plans[0].commands[CMD.moveL] as MotionPlanMoveLCommand).sourceTeachPointId = 'tp-ghost'
    }, '$.plans[0].commands[2].sourceTeachPointId', 'reference.missing')
    // 旧版非 tp-### 的稳定 ID 也可作为普通引用：绑定到已有指令即合法。
    const legacyBound = makePackage()
    legacyBound.plans[0].teachPoints![3].commandId = 'plan-a-cmd-j'
    expect(validateProjectPackage(legacyBound).ok).toBe(true)
  })

  it('场景快照：活动工件 / 机器人 / 资产字段 / 范围 / runtime 数值有限性', () => {
    expectInvalid((pkg) => {
      pkg.scene.state.activeWorkpieceId = 'P-99'
    }, '$.scene.state.activeWorkpieceId', 'reference.missing')
    expectInvalid((pkg) => {
      pkg.scene.robotId = 'axis-9r'
    }, '$.scene.robotId', 'reference.missing')
    expectInvalid((pkg) => {
      pkg.plans[0].robotId = 'axis-9r'
    }, '$.plans[0].robotId', 'reference.missing')
    expectInvalid((pkg) => {
      pkg.scene.state.workpieces[0].quaternion = [0, 0, 0, 0]
    }, '$.scene.state.workpieces[0].quaternion', 'vector.quaternion-zero')
    expectInvalid(
      (pkg) => {
        ;(pkg.scene.state.workpieces[0] as unknown as Record<string, unknown>).kind = 'spaceship'
      },
      '$.scene.state.workpieces[0].kind',
      'enum.invalid',
    )
    expectInvalid((pkg) => {
      pkg.scene.state.obstacles[0].category = 'workpiece'
    }, '$.scene.state.obstacles[0].category', 'field.invalid')
    expectInvalid((pkg) => {
      pkg.scene.state.workbenchWidth = 99
    }, '$.scene.state.workbenchWidth', 'number.out-of-range')
    expectInvalid((pkg) => {
      pkg.scene.state.assetStates!['P-01'].stableSeconds = Number.POSITIVE_INFINITY
    }, '$.scene.state.assetStates["P-01"].stableSeconds', 'number.not-finite')
    expectInvalid((pkg) => {
      pkg.scene.state.assetStates!['P-01'].history[0].time = -1
    }, '$.scene.state.assetStates["P-01"].history[0].time', 'number.out-of-range')
    const raw = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    delete raw.scene.state.assetStates
    expectRawInvalid(raw, '$.scene.state.assetStates', 'field.missing')
  })

  it('运行记录：planId 引用、重复 runId / 事件 ID、运行指纹与四层结果一致性', () => {
    expectInvalid((pkg) => {
      pkg.runRecords[2].planId = 'plan-ghost'
    }, '$.runRecords[2].planId', 'reference.missing')
    expectInvalid((pkg) => {
      pkg.runRecords[1].runId = pkg.runRecords[0].runId
    }, '$.runRecords[1].runId', 'duplicate.run-id')
    expectInvalid((pkg) => {
      pkg.runRecords[0].events.push({ ...pkg.runRecords[0].events[0] })
    }, '$.runRecords[0].events[2].id', 'duplicate.event-id')
    // 改内容不更新 fingerprint：运行内容指纹必须自洽。
    expectInvalid((pkg) => {
      pkg.runRecords[0].events[0].time = 0.5
    }, '$.runRecords[0].fingerprint', 'run.fingerprint.mismatch')
    // 历史许可不得与验证失败矛盾。
    expectInvalid((pkg) => {
      pkg.runRecords[0].result.validation = 'failed'
    }, '$.runRecords[0].result.normalExecution', 'run.result.inconsistent')
    // 无方案运行不得夹带方案指纹（更不能把运行指纹当方案 ID / 方案指纹）。
    expectInvalid((pkg) => {
      pkg.runRecords[2].planFingerprint = pkg.runRecords[2].fingerprint
    }, '$.runRecords[2].planFingerprint', 'field.invalid')
    expectInvalid((pkg) => {
      pkg.runRecords[0].samples!.sampleInterval = 0
    }, '$.runRecords[0].samples.sampleInterval', 'number.out-of-range')
    expectInvalid((pkg) => {
      pkg.runRecords[1].failureIntervals[0].toSample = 50
    }, '$.runRecords[1].failureIntervals[0].toSample', 'number.out-of-range')
    expectInvalid((pkg) => {
      pkg.runRecords[1].failureIntervals[0].toTime = 1.5
    }, '$.runRecords[1].failureIntervals[0].toTime', 'number.out-of-range')
  })

  it('运行记录为非法字段类型 / 缺字段时定位到具体路径', () => {
    const raw = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    delete raw.runRecords[0].result
    expectRawInvalid(raw, '$.runRecords[0].result', 'field.missing')
    const raw2 = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    raw2.runRecords[1].samples.count = 1.5
    expectRawInvalid(raw2, '$.runRecords[1].samples.count', 'number.not-integer')
    const raw3 = JSON.parse(JSON.stringify(makePackage())) as Record<string, any>
    raw3.runRecords[0].fingerprint = 'run-0000000000000000'
    expectRawInvalid(raw3, '$.runRecords[0].fingerprint', 'run.fingerprint.mismatch')
  })
})

describe('V2.0-6 项目包：物理失败可保存、方案身份 ≠ 运行身份', () => {
  it('合法但物理失败的方案不被结构校验拒绝：关节超限 / 碰撞位姿仍可保存、序列化与导入', () => {
    const pkg = makePackage()
    // 关节远超限位：结构上仍是有限 6 维数组（物理结论由 simulate 给出，不在项目包校验里拒绝）。
    const moveJ = pkg.plans[0].commands[CMD.moveJ] as MotionPlanMoveJCommand
    moveJ.targetJoints = [99, -99, 99, 99, -99, 99]
    moveJ.waypoints = [
      [99, -99, 99, 99, -99, 99],
      [99, -99, 99, 99, -99, 98],
      [99, -99, 99, 99, -99, 97],
    ]
    // 目标位姿落在障碍物内部（fixture 中 O-02 附近），可表达但预期碰撞。
    const moveL = pkg.plans[0].commands[CMD.moveL] as MotionPlanMoveLCommand
    moveL.targetPose = { position: [-0.32, 0.78, -0.18], quaternion: [0, 0, 0, 1] }
    pkg.index.entries[0].passed = false
    pkg.index.entries[0].passedSeq = null

    for (const result of [validateProjectPackage(pkg), importProjectPackage(serializeProjectPackage(pkg))]) {
      expect(result.ok).toBe(true)
      if (!result.ok) throw new Error(issueSummary(result.issues))
      const plan = result.package.plans[0]
      expect((plan.commands[CMD.moveJ] as MotionPlanMoveJCommand).targetJoints).toEqual([99, -99, 99, 99, -99, 99])
      expect((plan.commands[CMD.moveL] as MotionPlanMoveLCommand).targetPose.position).toEqual([-0.32, 0.78, -0.18])
      expect(result.package.index.entries[0].passed).toBe(false)
    }
    // 失败运行记录（普通执行不允许）同样是合法项目包的一部分。
    expect(pkg.runRecords[1].result.normalExecution).toBe(false)
    expect(pkg.runRecords[1].result.validation).toBe('failed')
  })

  it('同一方案多次运行：runId 不同、planId 相同；运行指纹 ≠ 方案指纹 ≠ 方案 ID；往返后稳定', () => {
    const pkg = makePackage()
    const planB = pkg.plans[1]
    const planBFingerprint = planFingerprint(planB)
    expect(packagePlanIds(pkg)).toEqual(['plan-a', 'plan-b'])
    expect(packageRunIds(pkg)).toEqual(['RUN-0001', 'RUN-0002', 'RUN-0003'])
    expect(distinctRunIds(pkg)).toEqual(['RUN-0001', 'RUN-0002', 'RUN-0003'])

    const runs = runsForPlan(pkg, 'plan-b')
    expect(runs).toHaveLength(2)
    expect(runs.map((run) => run.runId)).toEqual(['RUN-0001', 'RUN-0002'])
    expect(runs.every((run) => run.planId === 'plan-b')).toBe(true)
    expect(runs.every((run) => run.planFingerprint === planBFingerprint)).toBe(true)
    expect(new Set(runs.map((run) => run.fingerprint)).size).toBe(2)

    for (const run of runs) {
      expect(run.fingerprint).toMatch(/^run-[0-9a-f]{16}$/)
      expect(run.fingerprint).not.toBe(run.runId)
      expect(run.fingerprint).not.toBe(run.planId)
      expect(run.fingerprint).not.toBe(run.planFingerprint)
      expect(packagePlanIds(pkg)).not.toContain(run.fingerprint)
      expect(packageRunIds(pkg)).not.toContain(run.fingerprint)
    }
    // 无完整方案的运行：planId / planFingerprint 为 null，但仍有自己的运行身份与指纹。
    const planless = pkg.runRecords[2]
    expect(planless.planId).toBeNull()
    expect(planless.planFingerprint).toBeNull()
    expect(planless.fingerprint).toMatch(/^run-[0-9a-f]{16}$/)
    expect(distinctRunIds(pkg)).toHaveLength(pkg.runRecords.length)

    const imported = importProjectPackage(serializeProjectPackage(pkg))
    expect(imported.ok).toBe(true)
    if (!imported.ok) return
    expect(imported.package.runRecords.map((run) => run.runId)).toEqual(['RUN-0001', 'RUN-0002', 'RUN-0003'])
    expect(imported.package.runRecords.map((run) => run.planId)).toEqual(['plan-b', 'plan-b', null])
    expect(imported.package.runRecords.map((run) => run.fingerprint)).toEqual(pkg.runRecords.map((run) => run.fingerprint))
    expect(imported.package.runRecords.map((run) => run.planFingerprint)).toEqual([
      planBFingerprint,
      planBFingerprint,
      null,
    ])
    expect(projectPackageFingerprint(imported.package)).toBe(projectPackageFingerprint(pkg))
  })

  it('新增同方案运行记录：只改变运行集合与包指纹；方案身份、方案指纹与既有运行指纹保持不变', () => {
    const pkg = makePackage()
    const planBFingerprint = planFingerprint(pkg.plans[1])
    const beforePackageFingerprint = projectPackageFingerprint(pkg)
    const beforeRunFingerprints = pkg.runRecords.map((run) => run.fingerprint)

    const extended = structuredClone(pkg)
    extended.runRecords.push(
      createProjectRunRecord({
        runId: 'RUN-0004',
        planId: 'plan-b',
        planFingerprint: planBFingerprint,
        sceneFingerprint: 'scene-fixture-1',
        createdAt: '2026-12-24T12:06:00.000Z',
        trigger: 'revalidate',
        executionMode: 'diagnostic',
        samples: null,
        result: {
          ...pkg.runRecords[1].result,
          failureDetail: '同一方案在诊断副本中的第二次失败（fixture）',
        },
      }),
    )

    const result = validateProjectPackage(extended)
    expect(result.ok).toBe(true)
    if (!result.ok) throw new Error(issueSummary(result.issues))
    expect(result.package.runRecords).toHaveLength(4)
    expect(packagePlanIds(result.package)).toEqual(['plan-a', 'plan-b'])
    expect(packageRunIds(result.package)).toEqual(['RUN-0001', 'RUN-0002', 'RUN-0003', 'RUN-0004'])
    expect(distinctRunIds(result.package)).toHaveLength(4)
    expect(runsForPlan(result.package, 'plan-b')).toHaveLength(3)
    expect(planFingerprint(result.package.plans[1])).toBe(planBFingerprint)
    expect(result.package.runRecords.slice(0, 3).map((run) => run.fingerprint)).toEqual(beforeRunFingerprints)
    expect(projectPackageFingerprint(result.package)).not.toBe(beforePackageFingerprint)

    // 同一方案指纹可再次稳定重算；运行内容不同则运行指纹不同。
    const added = result.package.runRecords[3]
    expect(added.fingerprint).toBe(projectRunFingerprint(added))
    expect(added.fingerprint).not.toBe(result.package.runRecords[1].fingerprint)
    expect(added.planId).toBe('plan-b')
    expect(added.planFingerprint).toBe(planBFingerprint)
  })
})

describe('V2.0-6 项目包：构造 / 序列化 / 导入失败的边界', () => {
  it('createProjectPackage / serializeProjectPackage 对非法内容抛 ProjectPackageValidationError 且不返回半成品', () => {
    const base = makePackage()
    const badPlans = structuredClone(base.plans)
    badPlans[0].sampleInterval = 0
    let thrown: unknown
    try {
      createProjectPackage({
        index: base.index,
        scene: base.scene,
        plans: badPlans,
        runRecords: base.runRecords,
        config: base.config,
      })
    } catch (error) {
      thrown = error
    }
    expect(thrown).toBeInstanceOf(ProjectPackageValidationError)
    expect((thrown as ProjectPackageValidationError).issues.some((issue) => issue.path === '$.plans[0].sampleInterval')).toBe(true)

    const bad = makePackage()
    ;(bad as { format: string }).format = 'seekdelta.project/9'
    thrown = undefined
    try {
      serializeProjectPackage(bad)
    } catch (error) {
      thrown = error
    }
    expect(thrown).toBeInstanceOf(ProjectPackageValidationError)
    expect((thrown as ProjectPackageValidationError).issues[0]?.path).toBe('$.format')
  })

  it('importProjectPackage / parseProjectPackage：JSON 语法错误、非对象与结构错误都不返回 package', () => {
    const syntax = importProjectPackage('{ not valid json')
    expect(syntax.ok).toBe(false)
    expect(syntax.package).toBeNull()
    expect(syntax.issues).toHaveLength(1)
    expect(syntax.issues[0]).toMatchObject({ path: '$', code: 'json.syntax' })

    const notObject = importProjectPackage('[]')
    expect(notObject.ok).toBe(false)
    expect(notObject.package).toBeNull()
    expect(notObject.issues.some((issue) => issue.path === '$' && issue.code === 'package.not-object')).toBe(true)

    const bad = makePackage()
    bad.index.workingId = 'plan-ghost'
    const text = JSON.stringify(bad)
    const result = importProjectPackage(text)
    expect(result.ok).toBe(false)
    expect(result.package).toBeNull()
    expect(result.issues.some((issue) => issue.path === '$.index.workingId' && issue.code === 'reference.missing')).toBe(true)
    expect(result.issues.some((issue) => issue.path === '$.runRecords[0].fingerprint')).toBe(false)
    expect(text).toBe(JSON.stringify(bad))

    // 成功导入才返回可用包；且导入后的包再次校验仍通过（规范化幂等）。
    const ok = parseProjectPackage(serializeProjectPackage(makePackage()))
    expect(ok.ok).toBe(true)
    if (ok.ok) {
      expect(validateProjectPackage(ok.package).ok).toBe(true)
      expect(projectPackageFingerprint(ok.package)).toBe(projectPackageFingerprint(ok.package))
    }
  })

  it('校验失败不会返回半成品：issues 全部给出、package 为 null，且不污染原对象', () => {
    const pkg = makePackage()
    // 同时制造多种错误，确认收集到多条 issues 而不是遇错即停。
    ;(pkg as { format: string }).format = 'seekdelta.project/0'
    pkg.plans[1].sampleInterval = -1
    pkg.scene.state.workpieces[0].id = ''
    pkg.runRecords[0].events[0].time = -1
    const before = JSON.stringify(pkg)
    const result = validateProjectPackage(pkg)
    expect(result.ok).toBe(false)
    expect(result.package).toBeNull()
    const paths = result.issues.map((issue) => issue.path)
    expect(paths).toContain('$.format')
    expect(paths).toContain('$.plans[1].sampleInterval')
    expect(paths).toContain('$.scene.state.workpieces[0].id')
    expect(paths).toContain('$.runRecords[0].events[0].time')
    expect(result.issues.length).toBeGreaterThanOrEqual(4)
    expect(JSON.stringify(pkg)).toBe(before)
    for (const issue of result.issues) {
      expect(issue.path.startsWith('$')).toBe(true)
      expect(issue.code.length).toBeGreaterThan(0)
      expect(issue.message.length).toBeGreaterThan(0)
    }
  })
})
