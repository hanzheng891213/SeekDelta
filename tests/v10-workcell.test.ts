import { describe, expect, it } from 'vitest'
import { useWorkcell } from '../src/composables/useWorkcell'

describe('V1.0 工作台状态机（不触发任务规划）', () => {
  it('初始 stale / 无评估 / 自动求解关闭；工作空间开关返回固定种子 8192 点', () => {
    const workcell = useWorkcell()
    expect(workcell.planState.value).toBe('stale')
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.autoSolveEnabled.value).toBe(false)
    expect(workcell.solveRuns.value).toHaveLength(0)
    expect(workcell.playbackAllowed.value).toBe(false)

    workcell.toggleWorkspace()
    expect(workcell.workspaceVisible.value).toBe(true)
    expect(workcell.workspaceInfo.value).toMatchObject({
      sampleCount: 8192,
      seed: 0x5eed6a1b,
      seedHex: '0x5eed6a1b',
      distribution: 'joint-space-uniform',
    })
    expect(workcell.workspaceWorldPoints.value).toHaveLength(8192)
    const first = [...workcell.workspaceWorldPoints.value[0]]
    workcell.toggleWorkspace()
    expect(workcell.workspaceVisible.value).toBe(false)
    expect(workcell.workspaceWorldPoints.value).toHaveLength(0)
    workcell.toggleWorkspace()
    expect(workcell.workspaceWorldPoints.value[0]).toEqual(first)
  })

  it('位姿求解：当前位姿可达、远目标不可达保留关节、应用后进入手动并清空任务评估', () => {
    const workcell = useWorkcell()
    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    expect(workcell.poseSolveResult.value?.status).toBe('solved')
    expect(workcell.poseSolveResult.value?.positionErrorMm ?? 99).toBeLessThan(1e-6)
    expect(workcell.poseSolveResult.value?.joints?.length).toBe(workcell.robot.value.joints.length)
    // 位姿求解成功不等于任务求解：不产生任务评估与执行许可。
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.solveRuns.value).toHaveLength(0)

    const before = [...workcell.currentJoints.value]
    workcell.setPoseTargetField('x', 9)
    workcell.solvePoseTarget()
    expect(workcell.poseSolveResult.value?.status).toBe('unreachable')
    expect(workcell.currentJoints.value).toEqual(before)

    workcell.syncPoseTargetToCurrent()
    workcell.solvePoseTarget()
    expect(workcell.poseSolveResult.value?.status).toBe('solved')
    workcell.applyPoseSolve()
    expect(workcell.source.value).toBe('manual')
    expect(workcell.planState.value).toBe('stale')
    expect(workcell.evaluation.value).toBeNull()
    expect(workcell.playbackAllowed.value).toBe(false)
  })
})
