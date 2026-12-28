import { describe, expect, it } from 'vitest'
import { useWorkcell } from '../src/composables/useWorkcell'
import { WORKCELL } from '../src/domain/cell'

describe('V2.0-2C 位姿求解四判断与旧解失效', () => {
  it('当前末端回填求解：四判断为真；修改任一输入清空旧解有效标记', () => {
    const workcell = useWorkcell()
    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    const outcome = workcell.poseSolveResult.value
    expect(outcome?.status).toBe('solved')
    expect(outcome?.judgement).toMatchObject({
      targetReachable: true,
      targetPostureSafe: true,
      directMoveSafe: true,
      pathConnectable: true,
      goalCollision: null,
      directBlocker: null,
    })
    // 修改输入（与滑块同一个 update-field 事件）立即撤销旧解。
    workcell.setPoseTargetField('z', workcell.poseTarget.z + 0.02)
    expect(workcell.poseSolveResult.value).toBeNull()
    // 再求解可得新解（不会沿用旧 joints 来冒充有效）。
    workcell.solvePoseTarget()
    expect(workcell.poseSolveResult.value?.status).toBe('solved')
    expect(workcell.poseSolveResult.value?.judgement?.targetPostureSafe).toBe(true)
  })

  it('无解时不伪造关节值，四判断显示无解（不冒充姿态安全）', () => {
    const workcell = useWorkcell()
    workcell.setPoseTargetField('x', 9)
    workcell.solvePoseTarget()
    const outcome = workcell.poseSolveResult.value
    expect(outcome?.status).toBe('unreachable')
    expect(outcome?.joints).toBeNull()
    expect(outcome?.judgement?.targetReachable).toBe(false)
    expect(outcome?.judgement?.targetPostureSafe).toBe(false)
    expect(outcome?.judgement?.directMoveSafe).toBe(false)
    expect(outcome?.judgement?.pathConnectable).toBeNull()
  })

  it('位姿求解不改变任务评估与执行许可（不产生任务轨迹）', () => {
    const workcell = useWorkcell()
    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.solveRuns.value).toHaveLength(0)
    expect(workcell.sequence.value.samples).toHaveLength(0)
    expect(workcell.planState.value).toBe('stale')
  })
})

describe('V2.0-2C 三维姿态预览（目标坐标轴 + 半透明候选）', () => {
  it('未求解：黄目标随位姿输入实时移动、无候选；求解后候选 = FK TCP 世界坐标；可切换隐藏 / 显示，不改变评估与机器人本体', () => {
    const workcell = useWorkcell()
    const base = WORKCELL.robotBase
    workcell.syncPoseTargetToCurrent()
    let preview = workcell.posePreview.value
    expect(preview.target.position[0]).toBeCloseTo(base[0] + workcell.poseTarget.x, 9)
    expect(preview.target.position[1]).toBeCloseTo(base[1] + workcell.poseTarget.y, 9)
    expect(preview.target.position[2]).toBeCloseTo(base[2] + workcell.poseTarget.z, 9)
    expect(preview.candidate).toBeNull()

    workcell.setPoseTargetField('x', workcell.poseTarget.x + 0.02)
    preview = workcell.posePreview.value
    expect(preview.target.position[0]).toBeCloseTo(base[0] + workcell.poseTarget.x, 9)
    expect(workcell.poseSolveResult.value).toBeNull()

    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    expect(workcell.poseSolveResult.value?.status).toBe('solved')
    preview = workcell.posePreview.value
    expect(preview.candidate).not.toBeNull()
    expect(preview.candidate?.position[0]).toBeCloseTo(base[0] + workcell.currentTcp.value.position[0], 6)
    expect(preview.candidate?.position[1]).toBeCloseTo(base[1] + workcell.currentTcp.value.position[1], 6)
    // 预览不改变机器人本体关节 / 任务评估。
    const jointsBefore = [...workcell.currentJoints.value]
    workcell.togglePoseCandidate()
    expect(workcell.showPoseCandidate.value).toBe(false)
    expect(workcell.posePreview.value.candidate).toBeNull()
    expect(workcell.posePreview.value.target).not.toBeNull()
    expect(workcell.currentJoints.value).toEqual(jointsBefore)
    expect(workcell.evaluation.value).toBeNull()
    workcell.togglePoseCandidate()
    expect(workcell.posePreview.value.candidate).not.toBeNull()
  })
})
