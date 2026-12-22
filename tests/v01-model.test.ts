/**
 * V0.1-1 / V0.1-2 正式验收测试（Node / Vitest）：
 * 1) AXIS-6R 显式模型配置（6 主动关节、Y-Z-Z-X-Z-X、offset/限位/home/toolOffset、父子链、TCP）；
 * 2) 独立解析算例 + 独立四元数参考实现（不调用生产 FK 自比）核验 FK；
 * 3) 六轴独立：现场增量，上游不变、自身旋转、下游/TCP 随动（零位 J4/J6 只改姿态）；
 * 4) createRobotRig 的真实 Three.js 世界坐标读回与 FK 一致性（含基座平移映射）；
 * 5) v01 独立入口与 Vite 多页配置的静态契约。
 *
 * 说明：本文件只在 Node 中运行，不需要 WebGL；rig 的材质使用轻量 stub（参考 tests/robots.test.ts）。
 */
import { readFileSync, readdirSync } from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import { describe, expect, it } from 'vitest'
import { MeshStandardMaterial, Quaternion, Vector3 } from 'three'
import { AXIS_6R, type RobotDefinition } from '../src/domain/robot'
import { degToRad, radToDeg, type Quat, type Vec3 } from '../src/domain/math'
import { forwardKinematics } from '../src/simulation/kinematics'
import { createRobotRig } from '../src/rendering/robotRig'
import type { SceneMaterials } from '../src/rendering/sceneMaterials'

const ROOT = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..')
const ZERO_DEG = [0, 0, 0, 0, 0, 0] as const
const GENERAL_DEG = [32, -28, 48, 35, -52, 25] as const
const NEAR_SINGULAR_DEG = [24, -22, 38, 18, 3, -28] as const
const LIMIT_DEG = [35, -38, 58, 172, 156, 176] as const
const HOME_DEG = [6, -20, 40, 0, -45, 0] as const

// ---------------------------------------------------------------------------
// 独立四元数参考实现（不导入生产 FK、不需要 Three.js）
// 约定与模型注释一致：F_i = F_{i-1} · T(offset_i) · R(axis_i, q_i)，TCP = F_6 · T(toolOffset)。
// 四元数顺序 [x, y, z, w]；旋转向量使用 v' = v + 2w(q×v) + 2q×(q×v)。
// ---------------------------------------------------------------------------

function refMul(a: Quat, b: Quat): Quat {
  const [ax, ay, az, aw] = a
  const [bx, by, bz, bw] = b
  return [
    aw * bx + ax * bw + ay * bz - az * by,
    aw * by - ax * bz + ay * bw + az * bx,
    aw * bz + ax * by - ay * bx + az * bw,
    aw * bw - ax * bx - ay * by - az * bz,
  ]
}

function refConj(q: Quat): Quat {
  return [-q[0], -q[1], -q[2], q[3]]
}

function refAxisAngle(axis: Vec3, angle: number): Quat {
  const length = Math.hypot(axis[0], axis[1], axis[2])
  const s = Math.sin(angle / 2) / length
  return [axis[0] * s, axis[1] * s, axis[2] * s, Math.cos(angle / 2)]
}

function refRotate(q: Quat, v: Vec3): Vec3 {
  const [x, y, z, w] = q
  const [vx, vy, vz] = v
  // t = 2 · (q.xyz × v)
  const tx = 2 * (y * vz - z * vy)
  const ty = 2 * (z * vx - x * vz)
  const tz = 2 * (x * vy - y * vx)
  // v' = v + w·t + q.xyz × t
  return [
    vx + w * tx + (y * tz - z * ty),
    vy + w * ty + (z * tx - x * tz),
    vz + w * tz + (x * ty - y * tx),
  ]
}

function refNormalize(v: Vec3): Vec3 {
  const length = Math.hypot(v[0], v[1], v[2])
  return [v[0] / length, v[1] / length, v[2] / length]
}

function refNormalizeQuat(q: Quat): Quat {
  const length = Math.hypot(q[0], q[1], q[2], q[3])
  return [q[0] / length, q[1] / length, q[2] / length, q[3] / length]
}

interface ReferenceFk {
  joints: { position: Vec3; axis: Vec3; quaternion: Quat }[]
  postJointQuaternions: Quat[]
  tcp: { position: Vec3; quaternion: Quat }
}

/** 纯四元数逐节累乘的独立参考 FK（只读显式 RobotDefinition 配置）。 */
function referenceFk(robot: RobotDefinition, jointsRad: readonly number[]): ReferenceFk {
  if (jointsRad.length !== robot.joints.length) throw new Error('参考 FK：关节角数量不匹配')
  let position: Vec3 = [0, 0, 0]
  let orientation: Quat = [0, 0, 0, 1]
  const out: ReferenceFk = { joints: [], postJointQuaternions: [], tcp: { position: [0, 0, 0], quaternion: [0, 0, 0, 1] } }
  robot.joints.forEach((joint, index) => {
    const offset = refRotate(orientation, joint.offset)
    position = [position[0] + offset[0], position[1] + offset[1], position[2] + offset[2]]
    const axis = refNormalize(refRotate(orientation, joint.axis))
    out.joints.push({ position: [...position], axis, quaternion: [...orientation] })
    orientation = refNormalizeQuat(refMul(orientation, refAxisAngle(joint.axis, jointsRad[index])))
    out.postJointQuaternions.push([...orientation])
  })
  const tool = refRotate(orientation, robot.toolOffset)
  out.tcp = {
    position: [position[0] + tool[0], position[1] + tool[1], position[2] + tool[2]],
    quaternion: [...orientation],
  }
  return out
}

// ---------------------------------------------------------------------------
// 与生产实现无关的稳定比较工具
// ---------------------------------------------------------------------------

function vecDistance(a: Vec3, b: Vec3): number {
  return Math.hypot(a[0] - b[0], a[1] - b[1], a[2] - b[2])
}

/** 姿态差：相对四元数 + atan2；不用 acos(dot)，避免 1e-16 的差被放大成 1e-8。 */
function quatAngleStable(a: Quat, b: Quat): number {
  const la = Math.hypot(a[0], a[1], a[2], a[3]) || 1
  const lb = Math.hypot(b[0], b[1], b[2], b[3]) || 1
  const an: Quat = [a[0] / la, a[1] / la, a[2] / la, a[3] / la]
  const bn: Quat = [b[0] / lb, b[1] / lb, b[2] / lb, b[3] / lb]
  const d = refMul(an, refConj(bn))
  return 2 * Math.atan2(Math.hypot(d[0], d[1], d[2]), Math.abs(d[3]))
}

function vecAngleStable(a: Vec3, b: Vec3): number {
  const an = refNormalize(a)
  const bn = refNormalize(b)
  const cx = an[1] * bn[2] - an[2] * bn[1]
  const cy = an[2] * bn[0] - an[0] * bn[2]
  const cz = an[0] * bn[1] - an[1] * bn[0]
  return Math.atan2(Math.hypot(cx, cy, cz), an[0] * bn[0] + an[1] * bn[1] + an[2] * bn[2])
}

function expectVecClose(actual: readonly number[], expected: readonly number[], tolerance: number, label: string): void {
  expect(actual.length, `${label} 长度`).toBe(expected.length)
  actual.forEach((value, index) => {
    expect(Number.isFinite(value), `${label}[${index}] 应为有限数值，实际 ${value}`).toBe(true)
    expect(
      Math.abs(value - expected[index]),
      `${label}[${index}] 实际 ${value}，期望 ${expected[index]}（容差 ${tolerance}）`,
    ).toBeLessThanOrEqual(tolerance)
  })
}

function expectQuatClose(actual: Quat, expected: Quat, tolerance: number, label: string): void {
  expect(Number.isFinite(actual[3]), `${label} 四元数应有限`).toBe(true)
  expect(quatAngleStable(actual, expected), `${label} 姿态差应 ≤ ${tolerance} rad`).toBeLessThanOrEqual(tolerance)
}

function quatFromThree(q: Quaternion): Quat {
  return [q.x, q.y, q.z, q.w]
}

function tupleFromVector(v: Vector3): Vec3 {
  return [v.x, v.y, v.z]
}

/** 生产 FK 与独立四元数参考逐项对比（位置/姿态/轴/关节后姿态/TCP）。 */
function expectFkMatchesReference(jointsRad: readonly number[], tolerance = 1e-12, label = 'FK'): void {
  const fk = forwardKinematics(AXIS_6R, jointsRad)
  const ref = referenceFk(AXIS_6R, jointsRad)
  expect(fk.joints.length, `${label} 关节数`).toBe(6)
  fk.joints.forEach((joint, index) => {
    expectVecClose(joint.position, ref.joints[index].position, tolerance, `${label} joints[${index}].position`)
    expectQuatClose(joint.quaternion, ref.joints[index].quaternion, tolerance, `${label} joints[${index}].quaternion`)
    expectVecClose(joint.axis, ref.joints[index].axis, tolerance, `${label} joints[${index}].axis`)
    const postQuat = index < fk.joints.length - 1 ? fk.joints[index + 1].quaternion : fk.tcp.quaternion
    expectQuatClose(postQuat, ref.postJointQuaternions[index], tolerance, `${label} post[${index}]`)
  })
  expectVecClose(fk.tcp.position, ref.tcp.position, tolerance, `${label} tcp.position`)
  expectQuatClose(fk.tcp.quaternion, ref.tcp.quaternion, tolerance, `${label} tcp.quaternion`)
}

// ---------------------------------------------------------------------------
// 1. 显式模型配置
// ---------------------------------------------------------------------------

describe('AXIS-6R 显式模型配置（V0.1-1）', () => {
  const EXPECTED_AXES: Vec3[] = [
    [0, 1, 0],
    [0, 0, 1],
    [0, 0, 1],
    [1, 0, 0],
    [0, 0, 1],
    [1, 0, 0],
  ]
  const EXPECTED_OFFSETS: Vec3[] = [
    [0, 0, 0],
    [0, 0.34, 0],
    [0.41, 0, 0],
    [0.355, 0, 0],
    [0.115, 0, 0],
    [0.085, 0, 0],
  ]
  const EXPECTED_LIMITS_DEG: [number, number][] = [
    [-180, 180],
    [-180, 180],
    [-155, 155],
    [-180, 180],
    [-160, 160],
    [-180, 180],
  ]
  const EXPECTED_ZERO_POSITIONS: Vec3[] = [
    [0, 0, 0],
    [0, 0.34, 0],
    [0.41, 0.34, 0],
    [0.765, 0.34, 0],
    [0.88, 0.34, 0],
    [0.965, 0.34, 0],
  ]

  it('AXIS-6R 为 6 主动关节、轴序 Y-Z-Z-X-Z-X、无被动关节、full 姿态', () => {
    expect(AXIS_6R.id).toBe('axis-6r')
    expect(AXIS_6R.name).toBe('AXIS-6R')
    expect(AXIS_6R.model).toBe('AX-6R / 01')
    expect(AXIS_6R.dof).toBe(6)
    expect(AXIS_6R.family).toBe('6r')
    expect(AXIS_6R.orientationMode).toBe('full')
    expect(AXIS_6R.joints).toHaveLength(6)
    expect(AXIS_6R.passiveJoints ?? []).toHaveLength(0)
    expect(AXIS_6R.joints.map((joint) => joint.id)).toEqual(['J1', 'J2', 'J3', 'J4', 'J5', 'J6'])
    // 轴序 Y-Z-Z-X-Z-X 显式来自配置。
    expect(AXIS_6R.joints.map((joint) => joint.axis)).toEqual(EXPECTED_AXES)
    expect(AXIS_6R.joints.map((joint) => joint.id).join('-')).toBe('J1-J2-J3-J4-J5-J6')
  })

  it('offset / 限位 / home / toolOffset 关键值来自显式配置', () => {
    expect(AXIS_6R.joints.map((joint) => joint.offset)).toEqual(EXPECTED_OFFSETS)
    AXIS_6R.joints.forEach((joint, index) => {
      expect(radToDeg(joint.min), `J${index + 1}.min(deg)`).toBeCloseTo(EXPECTED_LIMITS_DEG[index][0], 9)
      expect(radToDeg(joint.max), `J${index + 1}.max(deg)`).toBeCloseTo(EXPECTED_LIMITS_DEG[index][1], 9)
    })
    expect(AXIS_6R.homeJointsDeg).toEqual([...HOME_DEG])
    AXIS_6R.homeJointsDeg.forEach((degrees, index) => {
      const joint = AXIS_6R.joints[index]
      expect(degrees, `home J${index + 1} 应在限位内`).toBeGreaterThanOrEqual(radToDeg(joint.min) - 1e-9)
      expect(degrees, `home J${index + 1} 应在限位内`).toBeLessThanOrEqual(radToDeg(joint.max) + 1e-9)
    })
    expect(AXIS_6R.toolOffset).toEqual([0.115, 0, 0])
    expect(AXIS_6R.gripper.closedHalfSpan).toBe(0.018)
    expect(AXIS_6R.gripper.openTravel).toBe(0.046)
    // 显式 reachRadius 由 J3 起的各段 offset 与 toolOffset 相加而来：0.41+0.355+0.115+0.085+0.115。
    expect(AXIS_6R.reachRadius).toBeCloseTo(0.41 + 0.355 + 0.115 + 0.085 + 0.115, 12)
    expect(AXIS_6R.reachRadius).toBeCloseTo(1.08, 12)
  })

  it('父子链与 TCP 显式来自配置：零位各关节中心按 offset 累加，TCP = 末关节 + toolOffset', () => {
    // 零位无旋转：关节中心 = 前序 offset 的逐段累加（m，基座系）。
    const chain: Vec3[] = []
    let x = 0
    let y = 0
    let z = 0
    for (const joint of AXIS_6R.joints) {
      x += joint.offset[0]
      y += joint.offset[1]
      z += joint.offset[2]
      chain.push([x, y, z])
    }
    chain.forEach((position, index) =>
      expectVecClose(position, EXPECTED_ZERO_POSITIONS[index], 1e-12, `零位 offset 累加 J${index + 1}`),
    )
    expect(chain.map((_, index) => AXIS_6R.joints[index].offset)).toEqual(EXPECTED_OFFSETS)
    // TCP 显式 = 末端关节原点 + toolOffset（零位无旋转）。
    const tcp: Vec3 = [
      chain[5][0] + AXIS_6R.toolOffset[0],
      chain[5][1] + AXIS_6R.toolOffset[1],
      chain[5][2] + AXIS_6R.toolOffset[2],
    ]
    expectVecClose(tcp, [1.08, 0.34, 0], 1e-12, '零位解析 TCP')
    // 生产 FK 与独立参考都读取同一份显式配置。
    const fk = forwardKinematics(AXIS_6R, [...ZERO_DEG].map(degToRad))
    fk.joints.forEach((joint, index) => expectVecClose(joint.position, chain[index], 1e-12, `零位 J${index + 1}`))
    expectVecClose(fk.tcp.position, tcp, 1e-12, '零位 FK TCP')
    expectFkMatchesReference([...ZERO_DEG].map(degToRad), 1e-12, '零位')
  })

  it('FK 读取的是传入的模型配置而非硬编码：改 offset/toolOffset 后零位 TCP 随之改变', () => {
    const custom: RobotDefinition = {
      ...AXIS_6R,
      joints: AXIS_6R.joints.map((joint, index) => {
        if (index === 1) return { ...joint, offset: [0, 0.5, 0] as Vec3 }
        if (index === 2) return { ...joint, offset: [0.5, 0, 0] as Vec3 }
        return joint
      }),
      toolOffset: [0.2, 0, 0],
    }
    const joints = [...ZERO_DEG].map(degToRad)
    const fk = forwardKinematics(custom, joints)
    const ref = referenceFk(custom, joints)
    const expectedChain: Vec3[] = [
      [0, 0, 0],
      [0, 0.5, 0],
      [0.5, 0.5, 0],
      [0.855, 0.5, 0],
      [0.97, 0.5, 0],
      [1.055, 0.5, 0],
    ]
    const expectedTcp: Vec3 = [1.255, 0.5, 0]
    fk.joints.forEach((joint, index) => {
      expectVecClose(joint.position, expectedChain[index], 1e-12, `自定义模型 J${index + 1}`)
      expectVecClose(joint.position, ref.joints[index].position, 1e-12, `自定义参考 J${index + 1}`)
    })
    expectVecClose(fk.tcp.position, expectedTcp, 1e-12, '自定义模型 TCP')
    expectVecClose(ref.tcp.position, expectedTcp, 1e-12, '自定义参考 TCP')
    // 原模型未被修改。
    expect(AXIS_6R.joints[2].offset).toEqual([0.41, 0, 0])
    expect(AXIS_6R.toolOffset).toEqual([0.115, 0, 0])
  })
})

// ---------------------------------------------------------------------------
// 2. 独立解析 / 四元数算例
// ---------------------------------------------------------------------------

describe('FK 独立解析算例与独立四元数参考（V0.1-2）', () => {
  it('零位解析：TCP = [1.08, 0.34, 0] m、单位姿态、六轴方向为 Y-Z-Z-X-Z-X', () => {
    const joints = [...ZERO_DEG].map(degToRad)
    const fk = forwardKinematics(AXIS_6R, joints)
    const expectedPositions: Vec3[] = [
      [0, 0, 0],
      [0, 0.34, 0],
      [0.41, 0.34, 0],
      [0.765, 0.34, 0],
      [0.88, 0.34, 0],
      [0.965, 0.34, 0],
    ]
    const expectedAxes: Vec3[] = [
      [0, 1, 0],
      [0, 0, 1],
      [0, 0, 1],
      [1, 0, 0],
      [0, 0, 1],
      [1, 0, 0],
    ]
    fk.joints.forEach((joint, index) => {
      expectVecClose(joint.position, expectedPositions[index], 1e-12, `零位解析 J${index + 1} 位置`)
      expectVecClose(joint.axis, expectedAxes[index], 1e-12, `零位解析 J${index + 1} 轴`)
      expectQuatClose(joint.quaternion, [0, 0, 0, 1], 1e-12, `零位解析 J${index + 1} 姿态`)
    })
    expectVecClose(fk.tcp.position, [1.08, 0.34, 0], 1e-12, '零位解析 TCP')
    expectQuatClose(fk.tcp.quaternion, [0, 0, 0, 1], 1e-12, '零位解析 TCP 姿态')
    // 单位：长度是米（TCP 距基座原点约 1.132 m），界面角度 90° 在边界换算为 π/2 rad。
    expect(Math.hypot(...fk.tcp.position)).toBeCloseTo(Math.hypot(1.08, 0.34), 12)
    expect(degToRad(90)).toBeCloseTo(Math.PI / 2, 15)
  })

  it('解析算例：仅 J1 = +90° 时，J3..TCP 绕 Y 轴转到 -Z，TCP = [0, 0.34, -1.08] m', () => {
    const joints = [90, 0, 0, 0, 0, 0].map(degToRad)
    const fk = forwardKinematics(AXIS_6R, joints)
    const c = Math.SQRT1_2
    const expectedPositions: Vec3[] = [
      [0, 0, 0],
      [0, 0.34, 0],
      [0, 0.34, -0.41],
      [0, 0.34, -0.765],
      [0, 0.34, -0.88],
      [0, 0.34, -0.965],
    ]
    const expectedAxes: Vec3[] = [
      [0, 1, 0],
      [1, 0, 0],
      [1, 0, 0],
      [0, 0, -1],
      [1, 0, 0],
      [0, 0, -1],
    ]
    fk.joints.forEach((joint, index) => {
      expectVecClose(joint.position, expectedPositions[index], 1e-12, `J1=90° J${index + 1} 位置`)
      expectVecClose(joint.axis, expectedAxes[index], 1e-12, `J1=90° J${index + 1} 轴`)
      expectQuatClose(
        joint.quaternion,
        index === 0 ? [0, 0, 0, 1] : [0, c, 0, c],
        1e-12,
        `J1=90° J${index + 1} 姿态`,
      )
    })
    expectVecClose(fk.tcp.position, [0, 0.34, -1.08], 1e-12, 'J1=90° TCP')
    expectQuatClose(fk.tcp.quaternion, [0, c, 0, c], 1e-12, 'J1=90° TCP 姿态')
    expectFkMatchesReference(joints, 1e-12, 'J1=90°')
  })

  it('解析算例：J1 = +90° 且 J2 = -90° 时，TCP = [0, -0.74, 0] m，姿态为 Ry(90°)·Rz(-90°)', () => {
    const joints = [90, -90, 0, 0, 0, 0].map(degToRad)
    const fk = forwardKinematics(AXIS_6R, joints)
    const c = Math.SQRT1_2
    const expectedPositions: Vec3[] = [
      [0, 0, 0],
      [0, 0.34, 0],
      [0, -0.07, 0],
      [0, -0.425, 0],
      [0, -0.54, 0],
      [0, -0.625, 0],
    ]
    const expectedAxes: Vec3[] = [
      [0, 1, 0],
      [1, 0, 0],
      [1, 0, 0],
      [0, -1, 0],
      [1, 0, 0],
      [0, -1, 0],
    ]
    const combo: Quat = [-0.5, 0.5, -0.5, 0.5]
    fk.joints.forEach((joint, index) => {
      expectVecClose(joint.position, expectedPositions[index], 1e-12, `J1=90°,J2=-90° J${index + 1} 位置`)
      expectVecClose(joint.axis, expectedAxes[index], 1e-12, `J1=90°,J2=-90° J${index + 1} 轴`)
      const expectedQuat: Quat = index === 0 ? [0, 0, 0, 1] : index === 1 ? [0, c, 0, c] : combo
      expectQuatClose(joint.quaternion, expectedQuat, 1e-12, `J1=90°,J2=-90° J${index + 1} 姿态`)
    })
    expectVecClose(fk.tcp.position, [0, -0.74, 0], 1e-12, 'J1=90°,J2=-90° TCP')
    expectQuatClose(fk.tcp.quaternion, combo, 1e-12, 'J1=90°,J2=-90° TCP 姿态')
    // 与独立参考（四元数乘法）一致。
    expectFkMatchesReference(joints, 1e-12, 'J1=90°,J2=-90°')
  })

  it('独立四元数参考：一般位形 / 混合位形 / 近奇异 / 限位附近均与生产 FK 一致（≤ 1e-12）', () => {
    for (const degrees of [GENERAL_DEG, [17, -41, 73, -28, 61, 154] as const, NEAR_SINGULAR_DEG, LIMIT_DEG]) {
      const joints = degrees.map(degToRad)
      expectFkMatchesReference(joints, 1e-12, `位形 ${degrees.join(',')}`)
    }
    // 生产 FK 是纯函数：同输入重复调用、输入数组不被改写。
    const input = [...GENERAL_DEG].map(degToRad)
    const snapshot = [...input]
    const first = forwardKinematics(AXIS_6R, input)
    const second = forwardKinematics(AXIS_6R, input)
    expect(input).toEqual(snapshot)
    expectVecClose(first.tcp.position, second.tcp.position, 0, '重复调用 TCP 位置逐位一致')
    expectQuatClose(first.tcp.quaternion, second.tcp.quaternion, 0, '重复调用 TCP 姿态逐位一致')
  })
})

// ---------------------------------------------------------------------------
// 3. 六轴独立
// ---------------------------------------------------------------------------

interface IndependenceSummary {
  joint: string
  selfPostRotation: number
  selfPositionDelta: number
  upstreamMaxPosition: number
  upstreamMaxOrientation: number
  downstreamPositionChanged: boolean
  downstreamOrientationChanged: boolean
  tcpPositionDelta: number
  tcpOrientationDelta: number
  effective: boolean
}

describe('六轴独立：只驱动自身及下游（V0.1-1）', () => {
  const baseDeg = [...GENERAL_DEG]
  const baseRad = baseDeg.map(degToRad)
  const delta = 0.2
  const baseRef = referenceFk(AXIS_6R, baseRad)

  it('一般位形下逐关节 +0.2 rad：自身旋转、上游不变、下游/TCP 随动，生产 FK 与独立参考一致', () => {
    // 该位形必须给每个关节留出 +0.2 rad 的限位余量。
    AXIS_6R.joints.forEach((joint, index) => {
      expect(baseRad[index] + delta, `J${index + 1} 应在限位内`).toBeLessThanOrEqual(joint.max + 1e-12)
    })

    const summaries: IndependenceSummary[] = AXIS_6R.joints.map((joint, index) => {
      const next = [...baseRad]
      next[index] += delta
      // 生产 FK 与独立四元数参考都要覆盖增量后的位形。
      expectFkMatchesReference(next, 1e-12, `J${index + 1} 增量后`)
      const fkAfter = forwardKinematics(AXIS_6R, next)
      const refAfter = referenceFk(AXIS_6R, next)

      // 自身旋转：关节“旋转后”姿态相对基线变化 = 增量（四元数参考与生产 FK 各自计算）。
      const selfPostRotation = quatAngleStable(baseRef.postJointQuaternions[index], refAfter.postJointQuaternions[index])
      expect(
        Math.abs(selfPostRotation - delta),
        `J${index + 1} 自身旋转应等于 +${delta} rad，实际 ${selfPostRotation}`,
      ).toBeLessThan(1e-9)
      const fkPostBefore = index < 5 ? baseRef.joints[index + 1].quaternion : baseRef.tcp.quaternion
      const fkPostAfter = index < 5 ? fkAfter.joints[index + 1].quaternion : fkAfter.tcp.quaternion
      expect(
        Math.abs(quatAngleStable(fkPostBefore, fkPostAfter) - delta),
        `J${index + 1} 生产 FK 自身旋转应等于 +${delta} rad`,
      ).toBeLessThan(1e-9)
      // 关节自身原点不因自身旋转而移动；旋转前的自身姿态也不变。
      const selfPositionDelta = vecDistance(baseRef.joints[index].position, refAfter.joints[index].position)
      expect(selfPositionDelta, `J${index + 1} 自身中心不应移动`).toBeLessThan(1e-12)
      expect(
        quatAngleStable(baseRef.joints[index].quaternion, refAfter.joints[index].quaternion),
        `J${index + 1} 旋转前姿态不应变化`,
      ).toBeLessThan(1e-12)

      // 上游：位置、旋转前/后姿态全部不变。
      let upstreamMaxPosition = 0
      let upstreamMaxOrientation = 0
      for (let j = 0; j < index; j += 1) {
        upstreamMaxPosition = Math.max(
          upstreamMaxPosition,
          vecDistance(baseRef.joints[j].position, refAfter.joints[j].position),
        )
        upstreamMaxOrientation = Math.max(
          upstreamMaxOrientation,
          quatAngleStable(baseRef.joints[j].quaternion, refAfter.joints[j].quaternion),
          quatAngleStable(baseRef.postJointQuaternions[j], refAfter.postJointQuaternions[j]),
        )
      }
      expect(upstreamMaxPosition, `J${index + 1} 的上游位置应不变`).toBeLessThan(1e-12)
      expect(upstreamMaxOrientation, `J${index + 1} 的上游姿态应不变`).toBeLessThan(1e-12)

      // 下游：位置或姿态至少一项改变。
      let downstreamPositionChanged = false
      let downstreamOrientationChanged = false
      for (let j = index + 1; j < 6; j += 1) {
        if (vecDistance(baseRef.joints[j].position, refAfter.joints[j].position) > 1e-9) {
          downstreamPositionChanged = true
        }
        if (
          quatAngleStable(baseRef.joints[j].quaternion, refAfter.joints[j].quaternion) > 1e-9 ||
          quatAngleStable(baseRef.postJointQuaternions[j], refAfter.postJointQuaternions[j]) > 1e-9
        ) {
          downstreamOrientationChanged = true
        }
      }
      const tcpPositionDelta = vecDistance(baseRef.tcp.position, refAfter.tcp.position)
      const tcpOrientationDelta = quatAngleStable(baseRef.tcp.quaternion, refAfter.tcp.quaternion)
      const effective =
        downstreamPositionChanged || downstreamOrientationChanged || tcpPositionDelta > 1e-9 || tcpOrientationDelta > 1e-9
      expect(effective, `J${index + 1} 必须驱动下游关节或 TCP（位置 0.001 m / 姿态 0.01 rad 量级）`).toBe(true)

      // 生产 FK 与参考的增量结论一致（下游/TCP 使用生产 FK 再算一遍）。
      let fkDownstreamChanged = false
      for (let j = index + 1; j < 6; j += 1) {
        if (
          vecDistance(fkAfter.joints[j].position, baseRef.joints[j].position) > 1e-9 ||
          quatAngleStable(fkAfter.joints[j].quaternion, baseRef.joints[j].quaternion) > 1e-9
        ) {
          fkDownstreamChanged = true
        }
      }
      if (fkDownstreamChanged) {
        expect(effective, `J${index + 1} 生产 FK 的下游结论应与参考一致`).toBe(true)
      }
      if (vecDistance(fkAfter.tcp.position, baseRef.tcp.position) > 1e-9 || quatAngleStable(fkAfter.tcp.quaternion, baseRef.tcp.quaternion) > 1e-9) {
        expect(effective, `J${index + 1} 生产 FK 的 TCP 结论应与参考一致`).toBe(true)
      }

      return {
        joint: joint.id,
        selfPostRotation,
        selfPositionDelta,
        upstreamMaxPosition,
        upstreamMaxOrientation,
        downstreamPositionChanged,
        downstreamOrientationChanged,
        tcpPositionDelta,
        tcpOrientationDelta,
        effective,
      }
    })

    expect(summaries).toHaveLength(6)
    expect(summaries.every((item) => item.effective), '六个关节逐个都应有效').toBe(true)
    expect(summaries.every((item) => Math.abs(item.selfPostRotation - delta) < 1e-9), '每个关节自身旋转均 +0.2 rad').toBe(true)
    expect(summaries.every((item) => item.upstreamMaxPosition < 1e-12 && item.upstreamMaxOrientation < 1e-12), '每个关节上游均不变').toBe(true)
    // 一般位形（J5 = -52°）：J4 同时改变下游位置/姿态，TCP 位置也随动；J6 至少改变 TCP 姿态。
    const j4 = summaries[3]
    expect(j4.downstreamPositionChanged || j4.tcpPositionDelta > 1e-9, '一般位形 J4 应改变下游/TCP 位置').toBe(true)
    expect(j4.tcpOrientationDelta, '一般位形 J4 应改变 TCP 姿态').toBeGreaterThan(1e-6)
    expect(j4.tcpPositionDelta, '一般位形 J4 应改变 TCP 位置').toBeGreaterThan(1e-6)
    const j6 = summaries[5]
    expect(j6.tcpOrientationDelta, 'J6 应改变 TCP 姿态').toBeGreaterThan(1e-6)
    expect(Math.abs(j6.tcpOrientationDelta - delta), 'J6 的 TCP 姿态变化应约等于 +0.2 rad').toBeLessThan(1e-9)
    expect(j6.tcpPositionDelta, 'J6 绕工具轴自转不改变 TCP 位置').toBeLessThan(1e-12)
    // 汇总打印到测试输出，便于人工核对。
    console.info(
      '独立驱动摘要(一般位形, +0.2 rad):',
      JSON.stringify(
        summaries.map((item) => ({
          joint: item.joint,
          self: Number(item.selfPostRotation.toFixed(12)),
          upstreamP: item.upstreamMaxPosition,
          upstreamQ: item.upstreamMaxOrientation,
          downPos: item.downstreamPositionChanged,
          downOri: item.downstreamOrientationChanged,
          tcpP: Number(item.tcpPositionDelta.toFixed(6)),
          tcpOri: Number(item.tcpOrientationDelta.toFixed(6)),
        })),
      ),
    )
  })

  it('零位时 J4 / J6 只改变姿态：TCP 位置不变，姿态改变 +0.2 rad（故一般位形另测位置随动）', () => {
    const zero = [...ZERO_DEG].map(degToRad)
    const zeroRef = referenceFk(AXIS_6R, zero)
    for (const index of [3, 5]) {
      const next = [...zero]
      next[index] += delta
      expectFkMatchesReference(next, 1e-12, `零位 J${index + 1} 增量后`)
      const after = referenceFk(AXIS_6R, next)
      expect(
        Math.abs(quatAngleStable(zeroRef.postJointQuaternions[index], after.postJointQuaternions[index]) - delta),
        `零位 J${index + 1} 自身应旋转 +0.2 rad`,
      ).toBeLessThan(1e-9)
      expect(
        vecDistance(zeroRef.tcp.position, after.tcp.position),
        `零位 J${index + 1} 不改变 TCP 位置`,
      ).toBeLessThan(1e-12)
      expect(
        quatAngleStable(zeroRef.tcp.quaternion, after.tcp.quaternion),
        `零位 J${index + 1} 应改变 TCP 姿态`,
      ).toBeGreaterThan(1e-6)
      for (let j = index + 1; j < 6; j += 1) {
        expect(
          vecDistance(zeroRef.joints[j].position, after.joints[j].position),
          `零位 J${index + 1} 下游 J${j + 1} 中心不变`,
        ).toBeLessThan(1e-12)
      }
      expect(quatAngleStable(zeroRef.tcp.quaternion, after.tcp.quaternion)).toBeCloseTo(delta, 9)
    }
    // J1/J2/J3/J5 在零位则直接改变 TCP 位置（不只是姿态）。
    for (const index of [0, 1, 2, 4]) {
      const next = [...zero]
      next[index] += delta
      const after = referenceFk(AXIS_6R, next)
      expect(
        vecDistance(zeroRef.tcp.position, after.tcp.position),
        `零位 J${index + 1} 应改变 TCP 位置`,
      ).toBeGreaterThan(1e-6)
    }
  })

  it('零位 + 一般位形下全部关节都在限位内（含 home）', () => {
    for (const degrees of [ZERO_DEG, HOME_DEG, GENERAL_DEG, NEAR_SINGULAR_DEG, LIMIT_DEG]) {
      degrees.forEach((value, index) => {
        expect(value, `J${index + 1}=${value}° 应在限位内`).toBeGreaterThanOrEqual(radToDeg(AXIS_6R.joints[index].min) - 1e-9)
        expect(value, `J${index + 1}=${value}° 应在限位内`).toBeLessThanOrEqual(radToDeg(AXIS_6R.joints[index].max) + 1e-9)
      })
    }
  })
})

// ---------------------------------------------------------------------------
// 4. Three.js 渲染坐标一致性（真实 createRobotRig）
// ---------------------------------------------------------------------------

describe('Three.js 渲染坐标与 FK 一致（V0.1-2，createRobotRig 场景读回）', () => {
  const materialStub = { standard: () => new MeshStandardMaterial() } as unknown as SceneMaterials
  const BASE: [number, number, number] = [-0.58, 0.96, 0.08]

  function readRig(
    rig: ReturnType<typeof createRobotRig>,
    jointsRad: readonly number[],
  ): {
    rootWorld: Vec3
    rootQuat: Quat
    joints: { world: Vec3; base: Vec3; parentQuatBase: Quat; postQuatBase: Quat }[]
    tcpWorld: Vec3
    tcpBase: Vec3
    tcpQuatBase: Quat
  } {
    rig.setJoints(jointsRad)
    rig.root.updateMatrixWorld(true)
    const rootWorldVec = rig.root.getWorldPosition(new Vector3())
    const rootWorldQuat = rig.root.getWorldQuaternion(new Quaternion())
    const rootWorld: Vec3 = tupleFromVector(rootWorldVec)
    const rootQuat = quatFromThree(rootWorldQuat)
    const rootInv = rootWorldQuat.clone().invert()
    const joints = rig.jointGroups.map((group) => {
      const worldVec = group.getWorldPosition(new Vector3())
      const world = tupleFromVector(worldVec)
      const base: Vec3 = [world[0] - rootWorld[0], world[1] - rootWorld[1], world[2] - rootWorld[2]]
      const pivot = group.parent
      if (!pivot) throw new Error('jointGroup 缺少父级')
      const parentWorldQuat = pivot.getWorldQuaternion(new Quaternion())
      const parentQuatBase = quatFromThree(rootInv.clone().multiply(parentWorldQuat).normalize())
      const groupWorldQuat = group.getWorldQuaternion(new Quaternion())
      const postQuatBase = quatFromThree(rootInv.clone().multiply(groupWorldQuat).normalize())
      return { world, base, parentQuatBase, postQuatBase }
    })
    const tcpWorldVec = rig.tcpAnchor.getWorldPosition(new Vector3())
    const tcpWorld = tupleFromVector(tcpWorldVec)
    const tcpBase: Vec3 = [tcpWorld[0] - rootWorld[0], tcpWorld[1] - rootWorld[1], tcpWorld[2] - rootWorld[2]]
    const tcpWorldQuat = rig.tcpAnchor.getWorldQuaternion(new Quaternion())
    const tcpQuatBase = quatFromThree(rootInv.clone().multiply(tcpWorldQuat).normalize())
    return { rootWorld, rootQuat, joints, tcpWorld, tcpBase, tcpQuatBase }
  }

  /** 读回 rig，并用“父级世界姿态（基座系）× 模型局部轴”得到场景侧关节轴方向。 */
  function readRigWithAxes(rig: ReturnType<typeof createRobotRig>, jointsRad: readonly number[]) {
    const result = readRig(rig, jointsRad)
    const joints = result.joints.map((joint, index) => {
      const [x, y, z, w] = joint.parentQuatBase
      const q = new Quaternion(x, y, z, w)
      const local = AXIS_6R.joints[index].axis
      const axis = new Vector3(local[0], local[1], local[2]).applyQuaternion(q).normalize()
      return { ...joint, axisBase: tupleFromVector(axis) }
    })
    return { ...result, joints }
  }

  it('零位 / 一般位形 / 近奇异 / 限位附近：关节中心、旋转前后姿态、关节轴、TCP 位置与姿态残差 < 1e-9', () => {
    for (const degrees of [ZERO_DEG, GENERAL_DEG, NEAR_SINGULAR_DEG, LIMIT_DEG]) {
      const jointsRad = degrees.map(degToRad)
      const fk = forwardKinematics(AXIS_6R, jointsRad)
      const rig = createRobotRig(materialStub, BASE, AXIS_6R)
      expect(rig.jointGroups, 'rig 主动关节组数').toHaveLength(6)
      expect(rig.root.name).toBe('AXIS-6R robot')
      const scene = readRigWithAxes(rig, jointsRad)
      const label = degrees.join(',')

      // 基座：root 世界位置 = 显式 BASE；root 世界姿态 = 单位；基座系原点读回 = [0,0,0]。
      expectVecClose(scene.rootWorld, BASE, 1e-12, `${label} root 世界位置`)
      expectQuatClose(scene.rootQuat, [0, 0, 0, 1], 1e-12, `${label} root 世界姿态`)
      const baseReadback: Vec3 = [
        scene.rootWorld[0] - BASE[0],
        scene.rootWorld[1] - BASE[1],
        scene.rootWorld[2] - BASE[2],
      ]
      expectVecClose(baseReadback, [0, 0, 0], 1e-12, `${label} 基座系原点读回`)

      let maxPositionResidual = 0
      let maxOrientationResidual = 0
      let maxAxisResidual = 0
      scene.joints.forEach((jointScene, index) => {
        expect(jointScene.world.length, '关节世界坐标应是三维').toBe(3)
        // 基座平移映射：世界 = BASE + FK(基座系)。
        const mapped: Vec3 = [
          BASE[0] + fk.joints[index].position[0],
          BASE[1] + fk.joints[index].position[1],
          BASE[2] + fk.joints[index].position[2],
        ]
        expectVecClose(jointScene.world, mapped, 1e-9, `${label} J${index + 1} 世界位置映射`)
        // 读回后减去基座世界平移，回到基座系。
        expectVecClose(jointScene.base, fk.joints[index].position, 1e-9, `${label} J${index + 1} 中心残差`)
        // 旋转前父级世界姿态 = FK joints[i].quaternion（四元数 ± 同姿态）。
        expectQuatClose(jointScene.parentQuatBase, fk.joints[index].quaternion, 1e-9, `${label} J${index + 1} 关节姿态残差`)
        // 旋转后 jointGroup 世界姿态 = FK 的关节后姿态（下一关节旋转前 / TCP 姿态）。
        const fkPost = index < 5 ? fk.joints[index + 1].quaternion : fk.tcp.quaternion
        expectQuatClose(jointScene.postQuatBase, fkPost, 1e-9, `${label} J${index + 1} 旋转后姿态残差`)
        // 父级世界姿态 × 局部轴 = FK joints[i].axis。
        expectVecClose(jointScene.axisBase, fk.joints[index].axis, 1e-9, `${label} J${index + 1} 关节轴残差`)
        maxPositionResidual = Math.max(maxPositionResidual, vecDistance(jointScene.base, fk.joints[index].position))
        maxOrientationResidual = Math.max(
          maxOrientationResidual,
          quatAngleStable(jointScene.parentQuatBase, fk.joints[index].quaternion),
          quatAngleStable(jointScene.postQuatBase, fkPost),
        )
        maxAxisResidual = Math.max(maxAxisResidual, vecAngleStable(jointScene.axisBase, fk.joints[index].axis))
      })

      // TCP：世界位置 = BASE + FK TCP；读回基座系与姿态与 FK 一致；getTcpLocalPosition 同步。
      const tcpMapped: Vec3 = [
        BASE[0] + fk.tcp.position[0],
        BASE[1] + fk.tcp.position[1],
        BASE[2] + fk.tcp.position[2],
      ]
      expectVecClose(scene.tcpWorld, tcpMapped, 1e-9, `${label} TCP 世界位置映射`)
      expectVecClose(scene.tcpBase, fk.tcp.position, 1e-9, `${label} TCP 位置残差`)
      expectQuatClose(scene.tcpQuatBase, fk.tcp.quaternion, 1e-9, `${label} TCP 姿态残差`)
      expect(
        rig.getTcpLocalPosition().distanceTo(new Vector3(fk.tcp.position[0], fk.tcp.position[1], fk.tcp.position[2])),
        `${label} rig.getTcpLocalPosition() 与 FK TCP 一致`,
      ).toBeLessThan(1e-9)
      expect(maxPositionResidual, `${label} 位置最大残差 < 1e-9 m`).toBeLessThan(1e-9)
      expect(maxOrientationResidual, `${label} 姿态最大残差 < 1e-9 rad`).toBeLessThan(1e-9)
      expect(maxAxisResidual, `${label} 轴角最大残差 < 1e-9 rad`).toBeLessThan(1e-9)
    }
  })

  it('基座平移映射一致：同一关节角下换基座，所有场景世界坐标等量平移，基座系读回与 FK 不变', () => {
    const baseA: [number, number, number] = [0.42, 0, -0.28]
    const baseB: [number, number, number] = [-0.58, 0.96, 0.08]
    const shift: Vec3 = [baseB[0] - baseA[0], baseB[1] - baseA[1], baseB[2] - baseA[2]]
    for (const degrees of [ZERO_DEG, GENERAL_DEG]) {
      const jointsRad = degrees.map(degToRad)
      const fk = forwardKinematics(AXIS_6R, jointsRad)
      const rigA = createRobotRig(materialStub, baseA, AXIS_6R)
      const rigB = createRobotRig(materialStub, baseB, AXIS_6R)
      const a = readRigWithAxes(rigA, jointsRad)
      const b = readRigWithAxes(rigB, jointsRad)
      for (let index = 0; index < 6; index += 1) {
        const expectedWorldA: Vec3 = [
          baseA[0] + fk.joints[index].position[0],
          baseA[1] + fk.joints[index].position[1],
          baseA[2] + fk.joints[index].position[2],
        ]
        expectVecClose(a.joints[index].world, expectedWorldA, 1e-9, `基座 A 世界 J${index + 1}`)
        const shifted: Vec3 = [a.joints[index].world[0] + shift[0], a.joints[index].world[1] + shift[1], a.joints[index].world[2] + shift[2]]
        expectVecClose(b.joints[index].world, shifted, 1e-9, `换基座后世界 J${index + 1} 等量平移`)
        expectVecClose(b.joints[index].base, fk.joints[index].position, 1e-9, `基座 B 读回 J${index + 1} 与 FK 一致`)
        expectVecClose(a.joints[index].axisBase, b.joints[index].axisBase, 1e-9, `换基座后 J${index + 1} 轴方向不变`)
        expectQuatClose(a.joints[index].parentQuatBase, b.joints[index].parentQuatBase, 1e-9, `换基座后 J${index + 1} 姿态不变`)
      }
      const tcpShifted: Vec3 = [a.tcpWorld[0] + shift[0], a.tcpWorld[1] + shift[1], a.tcpWorld[2] + shift[2]]
      expectVecClose(b.tcpWorld, tcpShifted, 1e-9, '换基座后 TCP 世界坐标等量平移')
      expectVecClose(b.tcpBase, fk.tcp.position, 1e-9, '基座 B TCP 读回与 FK 一致')
      expectQuatClose(a.tcpQuatBase, b.tcpQuatBase, 1e-9, '换基座后 TCP 姿态（基座系）不变')
    }
  })

  it('rig 只旋转关节组：修改关节角不改变 root 平移、组数与 TCP 锚点父子关系', () => {
    const rig = createRobotRig(materialStub, BASE, AXIS_6R)
    expect(rig.jointGroups).toHaveLength(6)
    expect(rig.tcpAnchor.parent).not.toBeNull()
    expect(rig.gripper.name).toBe('AXIS parallel gripper')
    rig.setJoints([...ZERO_DEG].map(degToRad))
    rig.root.updateMatrixWorld(true)
    const before = rig.tcpAnchor.getWorldPosition(new Vector3())
    rig.setJoints([...GENERAL_DEG].map(degToRad))
    rig.root.updateMatrixWorld(true)
    const after = rig.tcpAnchor.getWorldPosition(new Vector3())
    expect(before.distanceTo(after), '修改关节角后 TCP 世界位置应改变').toBeGreaterThan(0.1)
    expect(rig.root.position.x).toBeCloseTo(BASE[0], 12)
    expect(rig.root.position.y).toBeCloseTo(BASE[1], 12)
    expect(rig.root.position.z).toBeCloseTo(BASE[2], 12)
    expect(() => rig.setJoints([0, 0, 0])).toThrow()
  })
})

// ---------------------------------------------------------------------------
// 5. 独立 v01 页面 + Vite 多页静态契约
// ---------------------------------------------------------------------------

describe('v01 独立预研页与 Vite 多页入口静态契约', () => {
  it('v01.html 是独立入口（加载 /src/v01/main.ts），主应用 index.html 仍加载 /src/main.ts 且未引入 v01', () => {
    const v01Html = readFileSync(path.join(ROOT, 'v01.html'), 'utf8')
    expect(v01Html).toContain('src="/src/v01/main.ts"')
    expect(v01Html).not.toContain('src="/src/main.ts"')
    expect(v01Html).toMatch(/<title>[^<]*V0\.1[^<]*<\/title>/)
    expect(v01Html).toContain('data-theme="blueprint"')
    const indexHtml = readFileSync(path.join(ROOT, 'index.html'), 'utf8')
    expect(indexHtml).toContain('src="/src/main.ts"')
    expect(indexHtml).not.toContain('v01')
    // 主工作台入口/组件不被本次预研页改动（只做文件存在性检查，不读取全部源码）。
    expect(readFileSync(path.join(ROOT, 'src', 'App.vue'), 'utf8')).not.toContain('v01-lab')
  })

  it('v01 源码用真实 AXIS-6R / createRobotRig / FK 与场景对象构建覆盖层、读回与独立性 API', () => {
    const dir = path.join(ROOT, 'src', 'v01')
    const files = readdirSync(dir).filter((name) => /\.(ts|css)$/.test(name))
    expect(files, 'src/v01 至少包含入口 TS 与样式').toContain('main.ts')
    expect(files).toContain('lab.ts')
    const source = files.map((name) => readFileSync(path.join(dir, name), 'utf8')).join('\n')

    // 模型/渲染同源、真实场景读回与 API。
    for (const marker of [
      'createRobotRig',
      'forwardKinematics',
      'AXIS_6R',
      'getWorldPosition',
      'getWorldQuaternion',
      'getWorldQuaternion',
      'ArrowHelper',
      'SphereGeometry',
      'Sprite',
      'measureJointIndependence',
      'setJointsRad',
      'setJoints(',
      'setSingleJoint(',
      'setPose(',
      'getSnapshot(',
      'setSingleJoint(',
      '__V01_LAB__',
    ]) {
      expect(source, `src/v01 应包含 ${marker}`).toContain(marker)
    }
    // 覆盖层对象名：基座三轴、六关节中心/轴、TCP 标记/坐标系、文字标签。
    for (const marker of [
      'v01:base-axis-',
      'v01:joint-center-',
      'v01:joint-axis-',
      'v01:tcp-marker',
      'v01:tcp-axis-',
      'v01:label-',
      "'X'",
      "'Y'",
      "'Z'",
      'J1',
      'TCP',
    ]) {
      expect(source, `覆盖层应声明 ${marker}`).toContain(marker)
    }
    // 覆盖层是真实添加到场景图的对象（不是只写 HTML 数字）。
    expect(source).toMatch(/parent\.add\(arrow\)/)
    expect(source).toMatch(/parent\.add\(marker\)/)
    expect(source).toContain('this.scene.add(this.rig.root)')
    expect(source).toContain('root.updateMatrixWorld(true)')
    // 残差来自 FK 与场景读回比较，而非把同一变量复制给两侧。
    expect(source).toContain('compareFkScene')
    expect(source).toContain('readScene()')
    expect(source).toContain('const fkRaw = forwardKinematics')
    expect(source).toContain('const scene = this.readScene()')
    // 独立页不引用主工作台组件，避免污染产品界面。
    expect(source).not.toContain('WorkcellScene')
    expect(source).not.toContain('App.vue')
    // v01 DOM 入口与测试钩子。
    const main = readFileSync(path.join(dir, 'main.ts'), 'utf8')
    for (const marker of [
      'joint-input-',
      'data-testid="pose-',
      'data-pose=',
      'pose-reset',
      'verify-table',
      'tcp-readout',
      'independence-joint-',
      'run-independence',
      'V01_PRESETS',
    ]) {
      expect(main, `v01 页面应包含 ${marker}`).toContain(marker)
    }
    // 预设名称来自 lab.ts 的显式 V01_PRESETS；核验全部必需位形名都在源码中。
    const lab = readFileSync(path.join(dir, 'lab.ts'), 'utf8')
    for (const name of ["'zero'", "'safe'", "'general'", "'near-singular'", "'limit'"]) {
      expect(lab, `lab.ts 的 V01_PRESETS 应包含 ${name}`).toContain(name)
    }
  })

  it('vite.config.ts：build.rollupOptions.input 同时包含 index.html 与 v01.html，监听白名单纳入 v01.html，端口保持 5690/5691', () => {
    const viteSource = readFileSync(path.join(ROOT, 'vite.config.ts'), 'utf8')
    expect(viteSource).toContain('rollupOptions')
    expect(viteSource).toMatch(/rollupOptions:\s*\{\s*input:/)
    // 两个入口都以 URL 解析到项目根（路径解析不依赖当前工作目录）。
    expect(viteSource).toContain("new URL('index.html', import.meta.url)")
    expect(viteSource).toContain("new URL('v01.html', import.meta.url)")
    // 开发监听白名单加入 v01.html（源码中为正则 \.html）。
    expect(viteSource).toContain('v01\\.html')
    expect(viteSource).toMatch(/const devWatchPath =/)
    // 端口与严格端口不变。
    expect(viteSource).toMatch(/server:\s*\{[^}]*port:\s*5690/s)
    expect(viteSource).toMatch(/preview:\s*\{[^}]*port:\s*5691/s)
    expect((viteSource.match(/strictPort: true/g) ?? []).length).toBeGreaterThanOrEqual(2)
  })
})
