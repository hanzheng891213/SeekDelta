import { createInitialWorkcellState, getCellForState, yawQuaternion, assetDefinition } from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import { AXIS_6R } from '../src/domain/robot'
import { planWorkcellMotionPlan } from '../src/simulation/planner'
const cell = getCellForState(WORKCELL, createInitialWorkcellState(WORKCELL))
const rest = getWorkpieceRestPose(cell).placed
const side=[Math.SQRT1_2,0,0,Math.SQRT1_2] as [number,number,number,number]
for (const kind of ['slab','bar','mini'] as const) {
  const dims = assetDefinition(kind).dims
  const state = createInitialWorkcellState(WORKCELL)
  const active = state.workpieces[0]
  active.kind = kind
  active.position = [rest[0], cell.conveyor.beltTopY + 0.04, rest[2]]
  active.quaternion = side
  // 侧放后高度取决于旋转后的尺寸：绕 X 旋转 90° → 高度取原 z（第三维）；x 不变，z 方向取原 y。
  const height = dims[2]
  active.position = [rest[0], cell.conveyor.beltTopY + height/2, rest[2]]
  const target = { position: [...rest] as [number,number,number], quaternion: yawQuaternion(degToRad(cell.target.yawDeg)) as [number,number,number,number] }
  const r = planWorkcellMotionPlan({ robot: AXIS_6R, cell, workpieces: state.workpieces, obstacles: state.obstacles, activeWorkpieceId: 'P-01', target, startJoints: AXIS_6R.homeJointsDeg.map(degToRad), homeJoints: AXIS_6R.homeJointsDeg.map(degToRad), assetStates: { 'P-01': { motion: 'resting', outOfBounds: null } } })
  console.log(kind, 'dims', dims.join(','), r.ok ? 'OK' : r.error.code, r.ok ? '' : r.error.detail.slice(0,150))
}
