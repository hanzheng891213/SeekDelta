import { describe, expect, it } from 'vitest'
import { AXIS_6R } from '../src/domain/robot'
import { MOTION_PLAN_FORMAT, type MotionPlan } from '../src/domain/motionPlan'
import {
  addTeachPoint,
  assignTeachPointCommand,
  nextTeachPointId,
  removeTeachPoint,
  renameTeachPoint,
  reorderTeachPoint,
  teachPointFromCopy,
  teachPointFromJog,
  teachPointFromPauseFrame,
  teachPointFromPose,
  toggleTeachPointVisibility,
  ensureWaypointIds,
  insertTeachPointsAsMoveJWaypoints,
  convertTeachPointToMoveL,
} from '../src/domain/teachPoints'
import { useWorkcell } from '../src/composables/useWorkcell'
import { forwardKinematics } from '../src/simulation/kinematics'
import { emptySequence } from '../src/simulation/planner'
import { WORKCELL } from '../src/domain/cell'

const joints = [0, -0.2, 0.4, 0, -0.5, 0]

function fixture(): MotionPlan {
  return {
    format: MOTION_PLAN_FORMAT,
    id: 'plan-teach-a',
    name: '示教测试方案',
    description: '',
    source: 'manual',
    robotId: AXIS_6R.id,
    initialJoints: [...joints],
    homeJoints: [...joints],
    sampleInterval: 0.02,
    commands: [
      { id: 'cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: [...joints] },
    ],
  }
}

describe('V2.0-4 示教点：四种来源与稳定原始输入', () => {
  it('关节点动 / 位姿候选 / 暂停帧 / 副本 四种来源各建一点，字段语义正确', () => {
    const plan = fixture()
    const id1 = nextTeachPointId(plan)
    expect(id1).toBe('tp-001')
    const jog = teachPointFromJog({ id: id1, joints: joints.map((v) => v + 0.01), rawInput: { jointDegrees: '0.57,-10.9,23.4,0,-28.6,0.57' } })
    expect(jog).toMatchObject({ source: 'jog', frame: 'joint', motion: 'MoveJ', visible: true, commandId: null })
    expect(jog.joints?.[1]).toBeCloseTo(-0.19, 12)
    expect(jog.pose).toBeNull()
    expect(jog.rawInput.jointDegrees).toBe('0.57,-10.9,23.4,0,-28.6,0.57')

    const p1 = addTeachPoint(plan, jog)
    expect(p1.error).toBeNull()
    const afterJog = p1.plan

    const poseTarget = { position: [0.42, 0.36, 0.12] as [number, number, number], quaternion: [0, 0, 0, 1] as [number, number, number, number] }
    const pose = teachPointFromPose({
      id: nextTeachPointId(afterJog),
      pose: poseTarget,
      solutionJoints: joints,
      rawInput: { eulerDeg: '0,0,0', sourceStatus: 'solved' },
    })
    expect(pose).toMatchObject({ source: 'pose', frame: 'base', motion: 'MoveL', joints: null })
    expect(pose.pose).toEqual(poseTarget)
    expect(pose.solutionJoints).toEqual(joints)
    const p2 = addTeachPoint(afterJog, pose)
    expect(p2.error).toBeNull()

    const pause = teachPointFromPauseFrame({
      id: nextTeachPointId(p2.plan),
      joints: joints.map((v) => v + 0.05),
      pose: poseTarget,
      rawInput: { sampleIndex: 42, time: 1.234, commandId: 'cmd-preset-7' },
    })
    expect(pause).toMatchObject({ source: 'pause-frame', frame: 'joint', motion: 'MoveJ' })
    expect(pause.joints?.[0]).toBeCloseTo(0.05, 12)
    expect(pause.rawInput.sampleIndex).toBe(42)
    expect(pause.rawInput.time).toBe(1.234)
    expect(pause.rawInput.commandId).toBe('cmd-preset-7')
    const p3 = addTeachPoint(p2.plan, pause)
    expect(p3.error).toBeNull()

    const copied = teachPointFromCopy(p3.plan, 'tp-001')
    expect(copied.error).toBeNull()
    expect(copied.point?.id).toBe('tp-004')
    expect(copied.point).toMatchObject({ source: 'copy', frame: 'joint', motion: 'MoveJ' })
    expect(copied.point?.rawInput.copiedFrom).toBe('tp-001')
    expect(copied.point?.joints).toEqual(jog.joints)
    // 原点的原始输入不被副本改写。
    const original = p3.plan.teachPoints?.find((point) => point.id === 'tp-001')
    expect(original?.rawInput.copiedFrom).toBeUndefined()
    const p4 = addTeachPoint(p3.plan, copied.point as NonNullable<typeof copied.point>)
    expect(p4.error).toBeNull()
    expect(p4.plan.teachPoints?.map((point) => point.source)).toEqual(['jog', 'pose', 'pause-frame', 'copy'])
    expect(new Set(p4.plan.teachPoints?.map((point) => point.id)).size).toBe(4)
  })

  it('列表重排 / 显隐 / 改名 / 指派指令 / 删除：只改列表元数据，ID 与原始输入不变，不修改原 plan 对象', () => {
    let plan = fixture()
    const jog = teachPointFromJog({ id: 'tp-001', joints, rawInput: { jointDegrees: 'raw-a' } })
    const pose = teachPointFromPose({ id: 'tp-002', pose: { position: [0.4, 0.3, 0], quaternion: [0, 0, 0, 1] }, solutionJoints: joints })
    plan = addTeachPoint(plan, jog).plan
    plan = addTeachPoint(plan, pose).plan
    const before = JSON.stringify(plan.teachPoints)

    const moved = reorderTeachPoint(plan, 'tp-002', 'up').plan
    expect(moved.teachPoints?.map((point) => point.id)).toEqual(['tp-002', 'tp-001'])
    expect(moved.teachPoints?.[0].rawInput).toEqual({})
    expect(plan.teachPoints?.map((point) => point.id)).toEqual(['tp-001', 'tp-002'])
    expect(JSON.stringify(plan.teachPoints)).toBe(before)

    const hidden = toggleTeachPointVisibility(moved, 'tp-001').plan
    expect(hidden.teachPoints?.find((point) => point.id === 'tp-001')?.visible).toBe(false)
    const renamed = renameTeachPoint(hidden, 'tp-001', '  抓取前  ').plan
    expect(renamed.teachPoints?.find((point) => point.id === 'tp-001')?.name).toBe('抓取前')
    expect(renameTeachPoint(renamed, 'tp-001', '   ').error).not.toBeNull()

    const assigned = assignTeachPointCommand(renamed, 'tp-001', 'cmd-1').plan
    expect(assigned.teachPoints?.find((point) => point.id === 'tp-001')?.commandId).toBe('cmd-1')
    expect(assignTeachPointCommand(assigned, 'tp-001', 'no-such').error).not.toBeNull()

    const removed = removeTeachPoint(assigned, 'tp-001').plan
    expect(removed.teachPoints?.map((point) => point.id)).toEqual(['tp-002'])
    expect(removeTeachPoint(removed, 'tp-001').error).not.toBeNull()
  })

  it('重复 ID 被拒绝，不改变原计划；纯函数不写入任何执行许可 / 结果字段', () => {
    const plan = fixture()
    const jog = teachPointFromJog({ id: 'tp-001', joints })
    const first = addTeachPoint(plan, jog)
    const duplicate = addTeachPoint(first.plan, jog)
    expect(duplicate.error).not.toBeNull()
    expect(duplicate.plan).toBe(first.plan)
    // 示教点只存在于 plan.teachPoints，不影响 commands / initialJoints 等执行字段。
    expect(first.plan.commands).toEqual(plan.commands)
    expect(first.plan.initialJoints).toEqual(plan.initialJoints)
  })
})

describe('V2.0-4 示教点 → 指令：稳定路点身份与显式转换', () => {
  const j = (value: number) => [value, 0, 0, 0, 0, 0]

  it('ensureWaypointIds 为既有 MoveJ.waypoints 补齐并行稳定 ID；重复调用不再变化；不改原 plan', () => {
    const plan = fixture()
    plan.commands[0] = {
      id: 'cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: j(0.4),
      waypoints: [j(0.1), j(0.2), j(0.4)],
    }
    const original = JSON.stringify(plan)
    const ensured = ensureWaypointIds(plan)
    const command = ensured.commands[0] as { waypointIds?: string[] }
    expect(command.waypointIds).toHaveLength(3)
    expect(new Set(command.waypointIds).size).toBe(3)
    expect(command.waypointIds?.[0]).toBe('cmd-1-wp-01')
    expect(ensureWaypointIds(ensured)).toEqual(ensured)
    expect(JSON.stringify(plan)).toBe(original)
  })

  it('示教点显式转换为 MoveJ 路点：插入终点之前；waypoints 与 waypointIds 同步；点绑定指令；缺关节 / 维数不符被拒', () => {
    let plan = fixture()
    plan.commands[0] = {
      id: 'cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: j(0.4),
      waypoints: [j(0.1), j(0.4)],
    }
    const a = teachPointFromJog({ id: 'tp-001', joints: j(0.25) })
    const b = teachPointFromJog({ id: 'tp-002', joints: j(0.3) })
    plan = addTeachPoint(addTeachPoint(plan, a).plan, b).plan

    const result = insertTeachPointsAsMoveJWaypoints(plan, 'cmd-1', ['tp-001', 'tp-002'])
    expect(result.error).toBeNull()
    const command = result.plan.commands[0] as { waypoints?: number[][]; waypointIds?: string[] }
    expect(command.waypoints).toHaveLength(4)
    expect(command.waypointIds).toHaveLength(4)
    expect(command.waypoints?.[0][0]).toBe(0.1)
    expect(command.waypoints?.[1][0]).toBe(0.25)
    expect(command.waypoints?.[2][0]).toBe(0.3)
    expect(command.waypoints?.[3][0]).toBe(0.4)
    expect(command.waypointIds?.slice(1, 3)).toEqual(['tp-001', 'tp-002'])
    expect(command.waypointIds?.[3]).toBe('cmd-1-wp-02')
    const p1 = result.plan.teachPoints?.find((point) => point.id === 'tp-001')
    expect(p1?.commandId).toBe('cmd-1')
    expect(p1?.motion).toBe('MoveJ')

    // 重复插入同一示教点：幂等，不重复添加。
    const again = insertTeachPointsAsMoveJWaypoints(result.plan, 'cmd-1', ['tp-001'])
    expect(again.error).toBeNull()
    expect((again.plan.commands[0] as { waypoints?: number[][] }).waypoints).toHaveLength(4)

    const noJoints = teachPointFromPose({ id: 'tp-003', pose: { position: [0.4, 0.4, 0], quaternion: [0, 0, 0, 1] } })
    const withPose = addTeachPoint(result.plan, noJoints).plan
    expect(insertTeachPointsAsMoveJWaypoints(withPose, 'cmd-1', ['tp-003']).error).toContain('没有关节角')
    const wrongDims = addTeachPoint(result.plan, teachPointFromJog({ id: 'tp-004', joints: [0, 0] })).plan
    expect(insertTeachPointsAsMoveJWaypoints(wrongDims, 'cmd-1', ['tp-004']).error).toContain('不一致')
  })

  it('删除已绑定路点的示教点会同步移除对应 MoveJ 路点；带位姿点显式转为 MoveL 指令（保留来源）', () => {
    let plan = fixture()
    plan.commands[0] = {
      id: 'cmd-1', kind: 'MoveJ', phase: 'transport', duration: 1, targetJoints: j(0.4),
      waypoints: [j(0.1), j(0.4)],
    }
    plan = addTeachPoint(plan, teachPointFromJog({ id: 'tp-001', joints: j(0.25) })).plan
    const bound = insertTeachPointsAsMoveJWaypoints(plan, 'cmd-1', ['tp-001']).plan
    const afterRemove = removeTeachPoint(bound, 'tp-001').plan
    expect((afterRemove.commands[0] as { waypoints?: number[][] }).waypoints).toHaveLength(2)
    expect((afterRemove.commands[0] as { waypointIds?: string[] }).waypointIds).not.toContain('tp-001')

    const pose = teachPointFromPose({
      id: 'tp-002',
      pose: { position: [0.5, 0.4, 0.1], quaternion: [0, 0, 0, 1] },
      solutionJoints: j(0.2),
      commandId: 'cmd-1',
    })
    const withPose = addTeachPoint(plan, pose).plan
    const converted = convertTeachPointToMoveL(withPose, 'tp-002')
    expect(converted.error).toBeNull()
    const newId = converted.commandId as string
    expect(converted.plan.commands.map((command) => command.id)).toEqual([newId, 'cmd-1'])
    const moveL = converted.plan.commands[0] as { kind: string; targetPose?: { position: number[] }; sourceTeachPointId?: string }
    expect(moveL.kind).toBe('MoveL')
    expect(moveL.sourceTeachPointId).toBe('tp-002')
    expect(moveL.targetPose?.position).toEqual([0.5, 0.4, 0.1])
    const point = converted.plan.teachPoints?.find((item) => item.id === 'tp-002')
    expect(point?.commandId).toBe(newId)
    expect(point?.motion).toBe('MoveL')

    // 缺目标位姿的关节点不能暗改为 MoveL。
    expect(convertTeachPointToMoveL(plan, 'tp-001').error).toContain('没有目标位姿')
  })
})

function playableSequence(joints: number[]) {
  const base = emptySequence(joints)
  const tcp = forwardKinematics(AXIS_6R, joints).tcp
  return {
    ...base,
    steps: [
      {
        spec: { id: 'cmd-1', label: 'MoveJ · 示教样例', kind: 'MoveJ' as const, phase: 'transport' as const, duration: 1, targetJoints: [...joints] },
        index: 0,
        startTime: 0,
        endTime: 1,
        startJoint: [...joints],
        endJoint: [...joints],
      },
    ],
    samples: [0, 0.5, 1].map((t) => ({
      time: t,
      stepIndex: 0,
      progress: t,
      joints: [...joints],
      tcp,
      aperture: 1,
      workpiece: 'bin' as const,
      phase: 'transport' as const,
    })),
    duration: 1,
  }
}

describe('V2.0-4 示教点与编辑会话接线：四种来源、撤销与无许可', () => {
  it('关节点动 / 位姿候选 / 暂停帧 / 副本 各建一点；撤销重做恢复 ID 与原始值；不授予执行许可', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(fixture())
    workcell.beginPlanEdit()
    const planId = workcell.planEditor.value?.plan.id
    expect(planId).toBe('plan-teach-a-v2')

    const jogJoints = [...workcell.currentJoints.value]
    workcell.addTeachPointFromJog()
    expect(workcell.teachPointError.value).toBeNull()
    expect(workcell.teachPoints.value.map((p) => p.source)).toEqual(['jog'])
    expect(workcell.teachPoints.value[0].id).toBe('tp-001')
    expect(workcell.selectedTeachPointId.value).toBe('tp-001')
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.planState.value).toBe('stale')

    workcell.undoEditorEdit()
    expect(workcell.teachPoints.value).toHaveLength(0)
    workcell.redoEditorEdit()
    expect(workcell.teachPoints.value.map((p) => p.id)).toEqual(['tp-001'])
    expect(workcell.teachPoints.value[0].rawInput.jointDegrees).toBe(
      jogJoints.map((value) => ((value * 180) / Math.PI).toFixed(2)).join(', '),
    )

    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    expect(workcell.poseSolveResult.value?.status).toBe('solved')
    workcell.addTeachPointFromPoseCandidate()
    expect(workcell.teachPoints.value.map((p) => p.source)).toEqual(['jog', 'pose'])
    const posePoint = workcell.teachPoints.value[1]
    expect(posePoint.id).toBe('tp-002')
    expect(posePoint.frame).toBe('base')
    expect(posePoint.joints).toBeNull()
    expect(posePoint.pose?.position[0]).toBeCloseTo(workcell.poseTarget.x, 3)
    expect(posePoint.solutionJoints).toEqual(workcell.poseSolveResult.value?.joints)

    workcell.selectTeachPoint('tp-001')
    workcell.duplicateSelectedTeachPoint()
    expect(workcell.teachPoints.value.map((p) => p.id)).toEqual(['tp-001', 'tp-002', 'tp-003'])
    expect(workcell.teachPoints.value[2].source).toBe('copy')
    expect(workcell.teachPoints.value[2].rawInput.copiedFrom).toBe('tp-001')
    expect(workcell.teachPoints.value[2].joints).toEqual(workcell.teachPoints.value[0].joints)

    workcell.sequence.value = playableSequence([...joints])
    workcell.time.value = 0.5
    workcell.addTeachPointFromPausedFrame()
    expect(workcell.teachPointError.value).toBeNull()
    const pausePoint = workcell.teachPoints.value[3]
    expect(pausePoint.source).toBe('pause-frame')
    expect(pausePoint.id).toBe('tp-004')
    expect(pausePoint.rawInput.time).toBe(0.5)
    expect(pausePoint.rawInput.stepId).toBe('cmd-1')
    expect(pausePoint.commandId).toBe('cmd-1')
    expect(pausePoint.joints).toEqual(joints)

    // 记录点位不产生评估 / 许可：仍需重新复核；当前评估保持空。
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.planState.value).toBe('stale')
    // 原方案未被改动（仍无示教点）。
    expect(workcell.planLibrary.value.entries.find((e) => e.id === 'plan-teach-a')?.plan.teachPoints).toBeUndefined()
  })

  it('显式转换接线：示教点 → MoveJ 路点 / MoveL 指令；可撤销；缺位姿 / 无路点可绑时拒绝', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(fixture())
    workcell.beginPlanEdit()
    workcell.addTeachPointFromJog()
    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    workcell.addTeachPointFromPoseCandidate()
    expect(workcell.teachPoints.value.map((p) => p.id)).toEqual(['tp-001', 'tp-002'])

    workcell.selectTeachPoint('tp-001')
    workcell.bindSelectedTeachPointAsWaypoint()
    expect(workcell.teachPointError.value).toBeNull()
    const cmd1 = workcell.planEditor.value?.plan.commands.find((command) => command.id === 'cmd-1') as
      | { waypoints?: number[][]; waypointIds?: string[] }
      | undefined
    expect(cmd1?.waypointIds).toContain('tp-001')
    expect(cmd1?.waypoints?.length).toBe(cmd1?.waypointIds?.length)
    expect(workcell.teachPoints.value.find((p) => p.id === 'tp-001')?.commandId).toBe('cmd-1')
    expect(workcell.planState.value).toBe('stale')

    workcell.undoEditorEdit()
    const undone = workcell.planEditor.value?.plan.commands.find((command) => command.id === 'cmd-1') as
      | { waypointIds?: string[] }
      | undefined
    expect(undone?.waypointIds ?? []).not.toContain('tp-001')
    workcell.redoEditorEdit()
    expect(
      (workcell.planEditor.value?.plan.commands.find((command) => command.id === 'cmd-1') as { waypointIds?: string[] })
        .waypointIds,
    ).toContain('tp-001')

    workcell.selectTeachPoint('tp-002')
    workcell.convertSelectedTeachPointToMoveL()
    expect(workcell.teachPointError.value).toBeNull()
    const converted = workcell.planEditor.value?.plan.commands.find((command) => command.id === 'cmd-teach-1')
    expect(converted?.kind).toBe('MoveL')
    expect(workcell.teachPoints.value.find((p) => p.id === 'tp-002')?.commandId).toBe('cmd-teach-1')
    expect(workcell.teachPoints.value.find((p) => p.id === 'tp-002')?.motion).toBe('MoveL')

    // 关节点无目标位姿，不能暗改 MoveL。
    workcell.selectTeachPoint('tp-001')
    workcell.convertSelectedTeachPointToMoveL()
    expect(workcell.teachPointError.value).toContain('没有目标位姿')
  })

  it('三维示教点标记：世界坐标 = 基座 + FK TCP / pose；显隐与选中跟随面板状态', () => {
    const workcell = useWorkcell()
    workcell.registerExternalPlan(fixture())
    workcell.beginPlanEdit()
    const jogJoints = [...workcell.currentJoints.value]
    workcell.addTeachPointFromJog()
    const tcp = forwardKinematics(AXIS_6R, jogJoints).tcp.position
    let markers = workcell.teachPointMarkers.value
    expect(markers).toHaveLength(1)
    expect(markers[0].id).toBe('tp-001')
    expect(markers[0].selected).toBe(true)
    expect(markers[0].position[0]).toBeCloseTo(WORKCELL.robotBase[0] + tcp[0], 6)
    expect(markers[0].position[1]).toBeCloseTo(WORKCELL.robotBase[1] + tcp[1], 6)
    expect(markers[0].position[2]).toBeCloseTo(WORKCELL.robotBase[2] + tcp[2], 6)

    workcell.toggleTeachPointVisibilityById('tp-001')
    expect(workcell.teachPointMarkers.value).toHaveLength(0)
    workcell.toggleTeachPointVisibilityById('tp-001')
    expect(workcell.teachPointMarkers.value).toHaveLength(1)

    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    workcell.addTeachPointFromPoseCandidate()
    markers = workcell.teachPointMarkers.value
    expect(markers.map((marker) => marker.id)).toEqual(['tp-001', 'tp-002'])
    expect(markers.filter((marker) => marker.selected).map((marker) => marker.id)).toEqual(['tp-002'])
    expect(markers[1].position[0]).toBeCloseTo(WORKCELL.robotBase[0] + workcell.poseTarget.x, 6)
  })
})
