import {
  Body,
  Box,
  Quaternion as CannonQuaternion,
  SAPBroadphase,
  Vec3 as CannonVec3,
  World,
} from 'cannon-es'
import { assetDefinition, type AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { buildStaticColliders } from './collision'

export const PHYSICS_STEP = 1 / 120
export const PHYSICS_MAX_STEPS = 480

export interface PhysicsPose {
  position: Vec3
  quaternion: Quat
}

/**
 * 仅在浏览器 / Node 本地运行的刚体世界：台面、传送带、料箱和机器人安装座为静态体，
 * 工件与障碍物为动态 OBB。重力、摩擦与接触求解会产生真实的下落、堆叠和越界倾倒。
 */
export class AssetPhysicsWorld {
  readonly world: World
  readonly bodies = new Map<string, Body>()
  /** 越界后冻结的最终位姿；冻结的 body 已从 world 移除，不再继续积分。 */
  private readonly frozenPoses = new Map<string, PhysicsPose>()
  elapsed = 0

  constructor(cell: CellDefinition, assets: readonly AssetInstance[]) {
    this.world = new World({ gravity: new CannonVec3(0, -9.82, 0), allowSleep: true })
    this.world.broadphase = new SAPBroadphase(this.world)
    const solver = this.world.solver as unknown as { iterations: number; tolerance: number }
    solver.iterations = 16
    solver.tolerance = 0.0005
    this.world.defaultContactMaterial.friction = 0.62
    this.world.defaultContactMaterial.restitution = 0.03
    this.world.defaultContactMaterial.contactEquationStiffness = 1e7
    this.world.defaultContactMaterial.contactEquationRelaxation = 4
    this.world.allowSleep = true

    for (const collider of buildStaticColliders(cell)) {
      this.addStaticBox(collider.center, collider.halfExtents, collider.quaternion)
    }
    // 地面用于接住被拖出工作台或从边缘倾倒的物体；不进入机械臂碰撞体积。
    this.addStaticBox([0, -0.1, 0], [8, 0.1, 8])

    for (const asset of assets) {
      const definition = assetDefinition(asset.kind)
      const body = new Body({
        mass: definition.mass,
        shape: new Box(new CannonVec3(definition.dims[0] / 2, definition.dims[1] / 2, definition.dims[2] / 2)),
        position: new CannonVec3(asset.position[0], asset.position[1], asset.position[2]),
        quaternion: new CannonQuaternion(asset.quaternion[0], asset.quaternion[1], asset.quaternion[2], asset.quaternion[3]),
        linearDamping: 0.24,
        angularDamping: 0.42,
        allowSleep: true,
        sleepSpeedLimit: 0.16,
        sleepTimeLimit: 0.45,
      })
      this.world.addBody(body)
      this.bodies.set(asset.id, body)
    }
  }

  private addStaticBox(center: Vec3, halfExtents: Vec3, quaternion: Quat = [0, 0, 0, 1]): void {
    const body = new Body({
      mass: 0,
      type: Body.STATIC,
      shape: new Box(new CannonVec3(halfExtents[0], halfExtents[1], halfExtents[2])),
      position: new CannonVec3(center[0], center[1], center[2]),
      quaternion: new CannonQuaternion(quaternion[0], quaternion[1], quaternion[2], quaternion[3]),
    })
    this.world.addBody(body)
  }

  /** 手动推进一个固定步长（1/120 s），不依赖实时时钟，便于 Node 测试和浏览器逐帧播放。 */
  step(): void {
    this.world.step(PHYSICS_STEP)
    this.elapsed += PHYSICS_STEP
  }

  /** 浏览器动画帧调用：给定真实帧间隔，最多推进 0.05 s，避免切后台回来时爆炸。 */
  advance(realDt: number): void {
    const steps = Math.max(1, Math.min(6, Math.ceil(Math.min(0.05, Math.max(0, realDt)) / PHYSICS_STEP)))
    for (let index = 0; index < steps; index += 1) this.step()
  }

  allAsleep(): boolean {
    for (const body of this.bodies.values()) {
      if (body.sleepState !== Body.SLEEPING) return false
    }
    return true
  }

  /** 接触求解的微小抖动可能让 Cannon 的 sleepTick 偶尔重置；以速度阈值作为实际“已稳定”判据。 */
  isSettled(): boolean {
    for (const body of this.bodies.values()) {
      if (body.sleepState === Body.SLEEPING) continue
      if (body.velocity.length() > 0.065 || body.angularVelocity.length() > 0.16) return false
    }
    return true
  }

  getPoses(): Record<string, PhysicsPose> {
    const result: Record<string, PhysicsPose> = {}
    for (const [id, pose] of this.frozenPoses) result[id] = pose
    for (const [id, body] of this.bodies) {
      const q = body.quaternion
      const normalized = new CannonQuaternion(q.x, q.y, q.z, q.w)
      normalized.normalize()
      result[id] = {
        position: [body.position.x, body.position.y, body.position.z],
        quaternion: [normalized.x, normalized.y, normalized.z, normalized.w],
      }
    }
    return result
  }

  /** 读取每个仍参与积分的物体的线速度 / 角速度（用于 motion 分类与静止阈值）。 */
  getMotionStates(): Record<string, { linear: Vec3; angular: Vec3; sleeping: boolean }> {
    const result: Record<string, { linear: Vec3; angular: Vec3; sleeping: boolean }> = {}
    for (const [id, body] of this.bodies) {
      result[id] = {
        linear: [body.velocity.x, body.velocity.y, body.velocity.z],
        angular: [body.angularVelocity.x, body.angularVelocity.y, body.angularVelocity.z],
        sleeping: body.sleepState === Body.SLEEPING,
      }
    }
    return result
  }

  /** 越出世界边界：冻结当年位姿并停止该对象继续积分，返回最终位姿。 */
  freezeBody(id: string): PhysicsPose | null {
    const body = this.bodies.get(id)
    if (!body) return this.frozenPoses.get(id) ?? null
    const q = new CannonQuaternion(body.quaternion.x, body.quaternion.y, body.quaternion.z, body.quaternion.w)
    q.normalize()
    const pose: PhysicsPose = {
      position: [body.position.x, body.position.y, body.position.z],
      quaternion: [q.x, q.y, q.z, q.w],
    }
    this.frozenPoses.set(id, pose)
    this.world.removeBody(body)
    this.bodies.delete(id)
    return pose
  }

  /** 同步推进到所有物体休眠或达到步数上限；用于单元测试与确定性搜索。 */
  simulate(maxSteps = PHYSICS_MAX_STEPS): Record<string, PhysicsPose> {
    for (let index = 0; index < maxSteps; index += 1) {
      this.step()
      if (index > 20 && this.isSettled()) break
    }
    return this.getPoses()
  }
}

export function simulateSettle(
  cell: CellDefinition,
  assets: readonly AssetInstance[],
  maxSteps = PHYSICS_MAX_STEPS,
): Record<string, PhysicsPose> {
  return new AssetPhysicsWorld(cell, assets).simulate(maxSteps)
}
