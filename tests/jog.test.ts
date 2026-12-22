import { describe, expect, it } from 'vitest'
import { allAssets, createAssetInstance, createInitialWorkcellState } from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { robotBaseTcp } from '../src/simulation/collision'
import { forwardKinematics } from '../src/simulation/kinematics'
import { createManualCollisionQuery, manualSweepBlocker } from '../src/simulation/motionJobs'

describe('manual joint sweep', () => {
  const robot = AXIS_6R
  const pose = (yaw: number) => [yaw, 30, 30, 0, -45, 0].map(degToRad)
  const position = robotBaseTcp(forwardKinematics(robot, pose(0)), WORKCELL.robotBase).position
  const hitAt = createManualCollisionQuery({
    robot,
    cell: WORKCELL,
    assets: [createAssetInstance('lowBarrier', 1, position)],
    activeWorkpieceId: null,
  })

  it('rejects a fast jump between two clear poses when the intervening path intersects an obstacle', () => {
    expect(hitAt(pose(-45))).toBe('')
    expect(hitAt(pose(45))).toBe('')
    expect(manualSweepBlocker(robot, pose(-45), pose(45), hitAt)).toContain('O-01')
  })

  it('allows the arm to leave an invalid starting pose without accepting another invalid endpoint', () => {
    expect(hitAt(pose(0))).toContain('O-01')
    expect(manualSweepBlocker(robot, pose(0), pose(45), hitAt)).toBe('')
    expect(manualSweepBlocker(robot, pose(45), pose(0), hitAt)).toContain('O-01')
  })

  it('preserves the calibrated 6R wrist boundary over the full sweep from home', () => {
    const state = createInitialWorkcellState(WORKCELL)
    const hitAt = createManualCollisionQuery({
      robot, cell: WORKCELL, assets: allAssets(state), activeWorkpieceId: state.activeWorkpieceId,
    })
    const home = robot.homeJointsDeg.map(degToRad)
    const allowed = [...home]
    allowed[4] = degToRad(108)
    const blocked = [...home]
    blocked[4] = degToRad(109)
    expect(manualSweepBlocker(robot, home, allowed, hitAt)).toBe('')
    expect(manualSweepBlocker(robot, allowed, blocked, hitAt)).toBe('wristRoll×gripper')
  })
})
