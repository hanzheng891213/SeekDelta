import { Quaternion, Vector3 } from 'three'
import { describe, expect, it } from 'vitest'
import {
  assetDefinition,
  createAssetInstance,
  getCellForWidth,
  yawQuaternion,
  type AssetInstance,
} from '../src/domain/assets'
import { WORKCELL } from '../src/domain/cell'
import { degToRad, radToDeg, type Quat } from '../src/domain/math'
import { uprightCosine, worldHalfHeight } from '../src/simulation/collision'
import {
  ROTATION_CLEARANCE,
  ROTATION_STEP_DEG,
  rotateAssetPose,
  worldAxisForRotation,
  type RotateAxis,
} from '../src/simulation/manipulation'
import { quatFromTuple, quatToTuple } from '../src/simulation/math'

const tableY = WORKCELL.tableTopY
const beltY = WORKCELL.conveyor.beltTopY
const cubeHalf = assetDefinition('cube').dims[1] / 2
const cube45Half = cubeHalf * (Math.cos(degToRad(45)) + Math.sin(degToRad(45)))

function bottomOf(asset: AssetInstance, pose: { position: [number, number, number]; quaternion: Quat }): number {
  return pose.position[1] - worldHalfHeight(assetDefinition(asset.kind).dims, pose.quaternion)
}

function yawDegOf(q: Quat): number {
  return radToDeg(2 * Math.atan2(q[1], q[3]))
}

function cubeAt(x: number, y: number, z: number, quaternion: Quat = [0, 0, 0, 1]): AssetInstance {
  return createAssetInstance('cube', 1, [x, y, z], quaternion)
}

describe('世界轴旋转辅助', () => {
  it('旋转轴映射：yaw=+Y、pitch=+X、roll=+Z；步长 15°、抬升间隙 0.012', () => {
    expect(worldAxisForRotation('yaw')).toEqual([0, 1, 0])
    expect(worldAxisForRotation('pitch')).toEqual([1, 0, 0])
    expect(worldAxisForRotation('roll')).toEqual([0, 0, 1])
    expect(ROTATION_STEP_DEG).toBe(15)
    expect(ROTATION_CLEARANCE).toBe(0.012)
    // 每次返回独立副本，调用方修改不会污染常量。
    const axis = worldAxisForRotation('yaw')
    axis[0] = 9
    expect(worldAxisForRotation('yaw')).toEqual([0, 1, 0])
  })

  it('偏航绕世界 Y 左乘旋转：保持位置与高度，仅偏航角增加', () => {
    const start = cubeAt(0.2, tableY + cubeHalf, 0.6, yawQuaternion(degToRad(40)))
    const pose = rotateAssetPose(start, WORKCELL, [start], 'yaw', 15)
    expect(pose.position).toEqual(start.position)
    expect(pose.position[1]).toBe(tableY + cubeHalf)
    expect(yawDegOf(pose.quaternion)).toBeCloseTo(55, 9)
    const expected = yawQuaternion(degToRad(55))
    for (let index = 0; index < 4; index += 1) {
      expect(pose.quaternion[index]).toBeCloseTo(expected[index], 10)
    }
    expect(uprightCosine(pose.quaternion)).toBeCloseTo(1, 10)
    // 反向偏航回到原朝向。
    const back = rotateAssetPose({ ...start, ...pose }, WORKCELL, [start], 'yaw', -15)
    expect(yawDegOf(back.quaternion)).toBeCloseTo(40, 9)
    expect(back.position).toEqual(start.position)
  })

  it('倾斜物体偏航时仍保持高度且不改变倾斜程度', () => {
    const tiltedQ = quatToTuple(
      new Quaternion().setFromAxisAngle(new Vector3(1, 0, 0), degToRad(30)).multiply(quatFromTuple(yawQuaternion(0.4))),
    )
    const start = cubeAt(0.2, 0.9, 0.6, tiltedQ)
    const pose = rotateAssetPose(start, WORKCELL, [start], 'yaw', 15)
    expect(pose.position).toEqual(start.position)
    expect(uprightCosine(pose.quaternion)).toBeCloseTo(uprightCosine(start.quaternion), 10)
    // 左乘世界 Y 旋转：q' = Ry(15°) · q。
    const expected = new Quaternion().setFromAxisAngle(new Vector3(0, 1, 0), degToRad(15)).multiply(quatFromTuple(start.quaternion))
    expect(Math.abs(quatFromTuple(pose.quaternion).dot(expected))).toBeCloseTo(1, 10)
  })

  it('俯仰/翻滚按支撑面抬升：立方体倾斜后底面保持在台面上方 0.012 m，不穿台面', () => {
    const start = cubeAt(0.2, tableY + cubeHalf, 0.6)
    const pitch = rotateAssetPose(start, WORKCELL, [start], 'pitch', 45)
    expect(pitch.position[0]).toBe(0.2)
    expect(pitch.position[2]).toBe(0.6)
    // 立方体绕 X 转 45°：世界半高 = 0.026*(cos45+sin45)。
    expect(pitch.position[1]).toBeCloseTo(tableY + cube45Half + ROTATION_CLEARANCE, 10)
    expect(pitch.position[1]).toBeGreaterThan(start.position[1])
    expect(bottomOf(start, pitch)).toBeCloseTo(tableY + ROTATION_CLEARANCE, 10)
    expect(bottomOf(start, pitch)).toBeGreaterThan(tableY)
    expect(uprightCosine(pitch.quaternion)).toBeCloseTo(Math.cos(degToRad(45)), 10)
    // 四元数由世界 X 轴左乘得到：q = Rx(45°)。
    const expectedQ = [Math.sin(degToRad(45) / 2), 0, 0, Math.cos(degToRad(45) / 2)]
    for (let index = 0; index < 4; index += 1) {
      expect(pitch.quaternion[index]).toBeCloseTo(expectedQ[index], 10)
    }

    // 翻滚 90°：立方体半高不变，同样抬升到台面 + 半高 + 0.012。
    const roll = rotateAssetPose(start, WORKCELL, [start], 'roll', 90)
    expect(roll.position[1]).toBeCloseTo(tableY + cubeHalf + ROTATION_CLEARANCE, 10)
    expect(bottomOf(start, roll)).toBeCloseTo(tableY + ROTATION_CLEARANCE, 10)
    expect(uprightCosine(roll.quaternion)).toBeCloseTo(0, 10)
  })

  it('非对称工件按旋转后半高变化抬升：条形块俯仰/翻滚支撑高度不同', () => {
    const bar = assetDefinition('bar')
    const start = createAssetInstance('bar', 1, [0.2, tableY + bar.dims[1] / 2, 0.6])
    // 绕 X 转 90°：世界 Y 由局部 Z（0.05）支撑 → 半高 0.025。
    const pitch = rotateAssetPose(start, WORKCELL, [start], 'pitch', 90)
    expect(pitch.position[1]).toBeCloseTo(tableY + bar.dims[2] / 2 + ROTATION_CLEARANCE, 10)
    expect(bottomOf(start, pitch)).toBeCloseTo(tableY + ROTATION_CLEARANCE, 10)
    // 绕 Z 转 90°：世界 Y 由局部 X（0.096）支撑 → 半高 0.048，抬升更高。
    const roll = rotateAssetPose(start, WORKCELL, [start], 'roll', 90)
    expect(roll.position[1]).toBeCloseTo(tableY + bar.dims[0] / 2 + ROTATION_CLEARANCE, 10)
    expect(bottomOf(start, roll)).toBeCloseTo(tableY + ROTATION_CLEARANCE, 10)
    expect(roll.position[1]).toBeGreaterThan(pitch.position[1])
    expect(worldHalfHeight(bar.dims, roll.quaternion)).toBeCloseTo(bar.dims[0] / 2, 10)
  })

  it('高窄物体倾倒时保持当前高度（不压进台面、也不额外顶高）；悬空或无支撑时保持高度', () => {
    const tower = assetDefinition('tower')
    // 高 0.34 m 的塔直立时中心 y=0.95；放倒后世界半高 0.05，高度应保持 0.95（交给物理沉降下落）。
    const standing = createAssetInstance('tower', 1, [0.5, tableY + tower.dims[1] / 2, -0.2])
    const laid = rotateAssetPose(standing, WORKCELL, [standing], 'pitch', 90)
    expect(laid.position[1]).toBe(standing.position[1])
    expect(bottomOf(standing, laid)).toBeGreaterThan(tableY + ROTATION_CLEARANCE)
    expect(worldHalfHeight(tower.dims, laid.quaternion)).toBeCloseTo(tower.dims[2] / 2, 10)

    // 悬在台面上方 1.2 m 的立方体：旋转后仍保持 1.2 m，不会被吸附到台面。
    const hovering = cubeAt(0.2, 1.2, 0.6)
    const hoverPose = rotateAssetPose(hovering, WORKCELL, [hovering], 'pitch', 45)
    expect(hoverPose.position[1]).toBe(1.2)
    expect(bottomOf(hovering, hoverPose)).toBeGreaterThan(tableY + ROTATION_CLEARANCE)

    // 台面之外无支撑：保持当前高度与 XZ，不抛错。
    const outside = cubeAt(3, 1.2, 3)
    const outsidePose = rotateAssetPose(outside, WORKCELL, [outside], 'roll', 45)
    expect(outsidePose.position).toEqual([3, 1.2, 3])
  })

  it('支撑面随派生 cell 与堆叠关系变化：带面、移动后的带面、下方物体顶面', () => {
    // 带面上的立方体按带面（0.86）而非台面（0.78）抬升。
    const onBelt = cubeAt(0.6, beltY + cubeHalf, WORKCELL.conveyor.centerZ)
    const beltPose = rotateAssetPose(onBelt, WORKCELL, [onBelt], 'pitch', 45)
    expect(beltPose.position[1]).toBeCloseTo(beltY + cube45Half + ROTATION_CLEARANCE, 10)
    expect(bottomOf(onBelt, beltPose)).toBeCloseTo(beltY + ROTATION_CLEARANCE, 10)

    // 叠在下层立方体上的上层立方体：支撑面是下方顶面 0.832，而不是台面。
    const lower = createAssetInstance('cube', 1, [0.2, tableY + cubeHalf, 0.6])
    const upper = createAssetInstance('cube', 2, [0.2, tableY + cubeHalf * 3, 0.6])
    expect(upper.position[1]).toBeCloseTo(0.858, 12)
    const stacked = rotateAssetPose(upper, WORKCELL, [lower, upper], 'pitch', 45)
    expect(stacked.position[1]).toBeCloseTo(0.832 + cube45Half + ROTATION_CLEARANCE, 10)
    expect(bottomOf(upper, stacked)).toBeCloseTo(0.832 + ROTATION_CLEARANCE, 10)

    // 上层立方体再叠一个物体时，位于旋转物体上方的顶面不会被误当作支撑。
    const top = createAssetInstance('cube', 3, [0.2, upper.position[1] + cubeHalf * 2, 0.6])
    expect(top.position[1]).toBeCloseTo(0.91, 12)
    const stackedWithTop = rotateAssetPose(upper, WORKCELL, [lower, upper, top], 'pitch', 45)
    expect(stackedWithTop.position[1]).toBeCloseTo(stacked.position[1], 10)

    // 传送带移到新位置后，带面上的物体按移动后的带面抬升；旧带面上的物体按台面。
    const moved = getCellForWidth(WORKCELL, 2.4, { conveyorOffset: [0, 0.25] })
    expect(moved.conveyor.centerZ).toBeCloseTo(WORKCELL.conveyor.centerZ + 0.25, 12)
    const movedBeltCube = cubeAt(0.6, beltY + cubeHalf, moved.conveyor.centerZ)
    const movedPose = rotateAssetPose(movedBeltCube, moved, [movedBeltCube], 'pitch', 45)
    expect(movedPose.position[1]).toBeCloseTo(beltY + cube45Half + ROTATION_CLEARANCE, 10)
    const oldBeltCube = cubeAt(0.6, tableY + cubeHalf, WORKCELL.conveyor.centerZ)
    const oldPose = rotateAssetPose(oldBeltCube, moved, [oldBeltCube], 'pitch', 45)
    expect(oldPose.position[1]).toBeCloseTo(tableY + cube45Half + ROTATION_CLEARANCE, 10)
  })

  it('支撑面随传送带朝向更新：yaw=90 带面承托俯仰抬升，旧带面点位回落到台面', () => {
    // 1.5 m 台面下 yaw=90 的合法落位：带面 x∈[0.53,0.87]、z∈[-0.54,0.78]。
    const rotated = getCellForWidth(WORKCELL, 1.5, { conveyorOffset: [0, -0.24], conveyorYawDeg: 90 })
    // (0.70, 0.65) 在旋转后的带面上（cube 从带面高度出发，抬升后底面为 beltTopY + 0.012）。
    const onRotatedBelt = cubeAt(0.7, beltY + cubeHalf, 0.65)
    const rotatedPose = rotateAssetPose(onRotatedBelt, rotated, [onRotatedBelt], 'pitch', 45)
    expect(rotatedPose.position[1]).toBeCloseTo(beltY + cube45Half + ROTATION_CLEARANCE, 10)
    expect(bottomOf(onRotatedBelt, rotatedPose)).toBeCloseTo(beltY + ROTATION_CLEARANCE, 10)
    // 默认传送带（z∈[0.19,0.53]）在该点之外，仅台面承托：从台面高度出发的立方体按台面抬升。
    const onTableAtSamePoint = cubeAt(0.7, tableY + cubeHalf, 0.65)
    const tablePose = rotateAssetPose(onTableAtSamePoint, WORKCELL, [onTableAtSamePoint], 'pitch', 45)
    expect(tablePose.position[1]).toBeCloseTo(tableY + cube45Half + ROTATION_CLEARANCE, 10)
    // 默认带面上的点 (1.20, 0.36)：默认场景按带面抬升；yaw=90 后不在带面 X 范围内，只按台面抬升。
    const oldTablePoint = cubeAt(1.2, tableY + cubeHalf, 0.36)
    const oldPointRotated = rotateAssetPose(oldTablePoint, rotated, [oldTablePoint], 'pitch', 45)
    expect(oldPointRotated.position[1]).toBeCloseTo(tableY + cube45Half + ROTATION_CLEARANCE, 10)
    const oldBeltPoint = cubeAt(1.2, beltY + cubeHalf, 0.36)
    const oldPointBase = rotateAssetPose(oldBeltPoint, WORKCELL, [oldBeltPoint], 'pitch', 45)
    expect(oldPointBase.position[1]).toBeCloseTo(beltY + cube45Half + ROTATION_CLEARANCE, 10)
    // 偏航旋转不改变位置与高度（即使位于旋转后的带面上）。
    const yawOnly = rotateAssetPose(onRotatedBelt, rotated, [onRotatedBelt], 'yaw', 90)
    expect(yawOnly.position).toEqual(onRotatedBelt.position)
  })

  it('旋转始终绕世界轴左乘：先偏航 90° 再俯仰 90° 时局部 X 轴指向世界 +Y', () => {
    const asset = createAssetInstance('tower', 1, [0.5, tableY + 0.17, -0.2], yawQuaternion(Math.PI / 2))
    const pitch = rotateAssetPose(asset, WORKCELL, [asset], 'pitch', 90)
    const localX = new Vector3(1, 0, 0).applyQuaternion(quatFromTuple(pitch.quaternion))
    // 若错误地按局部轴右乘，局部 X 会保持指向世界 -Z（偏航 90° 后）；世界轴左乘得到 +Y。
    expect(localX.x).toBeCloseTo(0, 8)
    expect(localX.y).toBeCloseTo(1, 8)
    expect(localX.z).toBeCloseTo(0, 8)

    // 先偏航 90° 再翻滚 90°：局部 Y 轴指向世界 -X。
    const roll = rotateAssetPose(asset, WORKCELL, [asset], 'roll', 90)
    const localY = new Vector3(0, 1, 0).applyQuaternion(quatFromTuple(roll.quaternion))
    expect(localY.x).toBeCloseTo(-1, 8)
    expect(localY.y).toBeCloseTo(0, 8)
    expect(localY.z).toBeCloseTo(0, 8)
  })

  it('连续旋转序列：四元数始终归一化，每次俯仰/翻滚后底面不低于台面 + 0.012', () => {
    const steps: Array<[RotateAxis, number]> = [
      ['yaw', 15],
      ['pitch', 15],
      ['pitch', 15],
      ['roll', 15],
      ['yaw', -30],
      ['pitch', 15],
      ['roll', -30],
      ['pitch', -15],
      ['roll', 15],
      ['yaw', 15],
      ['pitch', 30],
      ['roll', 45],
    ]
    let asset = cubeAt(0.2, tableY + cubeHalf, 0.6)
    let expected = new Quaternion()
    let lifted = false
    for (const [axis, delta] of steps) {
      const before = asset
      const next = rotateAssetPose(asset, WORKCELL, [asset], axis, delta)
      if (axis !== 'yaw') lifted = true
      const deltaQ = new Quaternion().setFromAxisAngle(new Vector3(...worldAxisForRotation(axis)), degToRad(delta))
      expected = deltaQ.multiply(expected)
      const actualQ = quatFromTuple(next.quaternion)
      expect(Math.abs(actualQ.dot(expected)), `${axis} ${delta}`).toBeCloseTo(1, 10)
      expect(Math.hypot(...next.quaternion), `${axis} ${delta}`).toBeCloseTo(1, 12)
      // XZ 不因旋转辅助而改变。
      expect(next.position[0]).toBeCloseTo(0.2, 12)
      expect(next.position[2]).toBeCloseTo(0.6, 12)
      // 不穿台面：首次俯仰/翻滚后底面至少抬到台面 + 0.012（允许已悬空更高）；偏航不降低高度。
      const floor = tableY + (lifted ? ROTATION_CLEARANCE : 0)
      expect(bottomOf(asset, next), `${axis} ${delta}`).toBeGreaterThanOrEqual(floor - 1e-9)
      if (axis === 'yaw') expect(next.position[1], `yaw ${delta}`).toBeCloseTo(before.position[1], 12)
      else expect(next.position[1], `${axis} ${delta}`).toBeGreaterThanOrEqual(before.position[1] - 1e-12)
      asset = { ...asset, position: next.position, quaternion: next.quaternion }
    }
  })
})
