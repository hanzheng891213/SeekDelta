import { readFileSync } from 'node:fs'
import { describe, expect, it } from 'vitest'
import { BoxGeometry, Euler, Group, Mesh, PCFShadowMap, PerspectiveCamera, Quaternion, Vector3 } from 'three'
import { getConveyorContainerLayout, getConveyorFrame, WORKCELL, type CellDefinition } from '../src/domain/cell'
import type { AssetInstance } from '../src/domain/assets'
import type { Quat, Vec3 } from '../src/domain/math'
import { pruneSmallShadowCasters, SHADOW_CASTER_PRUNE_LIMITS } from '../src/rendering/primitives'
import { formatContainerCount, normalizeContainerCount, SceneMaterials } from '../src/rendering/sceneMaterials'
import { SCENE_PALETTE_TOKENS } from '../src/rendering/palette'
import {
  binFloorLayers,
  CONTAINER_CORNER_POST_PROUD,
  CONTAINER_CORNER_POST_SIZE,
  CONTAINER_COUNT_PLATE,
  containerCountPlateLayout,
  LABEL_TOP_CLEARANCE,
  obstacleLabelAnchor,
  rotatedAabbHalfHeight,
  TARGET_ARROW_CLEARANCE,
  TARGET_ARROW_MAX_OPACITY,
  TARGET_ARROW_MIN_OPACITY,
  TARGET_ARROW_PERIOD,
  TARGET_LABEL_CLEARANCE,
  targetArrowOpacity,
  targetMarkerLayout,
  targetMarkerWorld,
  TARGET_BEACON_HALF_HEIGHT,
  TARGET_BEACON_RADIUS,
  TARGET_STEM_BOTTOM_CLEARANCE,
  TARGET_STEM_RADIUS,
  TARGET_ARROW_TIP_OFFSET,
  TARGET_ARROW_TOP_OFFSET,
  TARGET_RING_CLEARANCE,
} from '../src/rendering/workcellObjects'
import {
  accumulateWheelRotation,
  computeCameraPresets,
  CONTEXT_MENU_DRAG_THRESHOLD_PX,
  CONVEYOR_WHEEL_ROTATE_STEP_DEG,
  DRAG_START_THRESHOLD_PX,
  IDLE_RENDER_FPS,
  IDLE_RENDER_INTERVAL_MS,
  normalizeWheelDelta,
  resolveContextMenuTarget,
  rotateAxisForWheel,
  SELECTION_OVERLAY_EXCLUDED_IDS,
  shadowSignature,
  SHADOW_CONFIG,
  shouldShowSelectionOverlay,
  TRAJECTORY_HALO_WIDTH_PX,
  TRAJECTORY_LINE_WIDTH_PX,
  wheelRotateStepDeg,
  WHEEL_ROTATE_STEP_DEG,
  WHEEL_ROTATE_THRESHOLD,
} from '../src/rendering/WorkcellScene'

const readSource = (file: string): string => readFileSync(new URL(`../src/rendering/${file}`, import.meta.url), 'utf8')

const WORKCELL_OBJECTS_SOURCE = readSource('workcellObjects.ts')
const WORKCELL_SCENE_SOURCE = readSource('WorkcellScene.ts')
const SCENE_MATERIALS_SOURCE = readSource('sceneMaterials.ts')

/**
 * 提取方法 / 函数体（花括号配对；用于不依赖 DOM/WebGL 的源码契约断言）。
 * 同名声明可能同时出现在 interface（无函数体）与实现里：无花括号的左花括号不在同一行时跳过。
 */
function block(source: string, signature: string): string {
  let from = 0
  while (from < source.length) {
    const start = source.indexOf(signature, from)
    if (start < 0) break
    let open = -1
    if (signature.trimEnd().endsWith('{')) {
      open = start + signature.lastIndexOf('{')
    } else {
      const candidate = source.indexOf('{', start + signature.length)
      // interface 成员没有函数体：到下一个 `{` 之间会出现 `}`（接口结束）或 `;`；实现体头部不会。
      if (candidate >= 0 && !/[;}]/.test(source.slice(start, candidate))) open = candidate
    }
    if (open >= 0) {
      let cursor = open
      while (cursor >= 0 && cursor < source.length) {
        let depth = 0
        let close = -1
        for (let index = cursor; index < source.length; index += 1) {
          const char = source[index]
          if (char === '{') depth += 1
          else if (char === '}') {
            depth -= 1
            if (depth === 0) {
              close = index
              break
            }
          }
        }
        if (close < 0) throw new Error(`代码块未闭合：${signature}`)
        // 返回类型是对象字面量（`): { ... } {`）时继续找真正的函数体。
        let next = close + 1
        while (next < source.length && /\s/.test(source[next])) next += 1
        if (source[next] === '{') {
          cursor = next
          continue
        }
        return source.slice(start, close + 1)
      }
    }
    from = start + signature.length
  }
  throw new Error(`源码中找不到：${signature}`)
}

function quatFromEuler(x: number, y: number, z: number): Quat {
  const q = new Quaternion().setFromEuler(new Euler(x, y, z, 'XYZ'))
  return [q.x, q.y, q.z, q.w]
}

/** 旋转 OBB 的 8 个顶点中的最大世界 Y。 */
function maxCornerY(position: Vec3, quaternion: Quat, dims: Vec3): number {
  const q = new Quaternion(...quaternion)
  let maxY = Number.NEGATIVE_INFINITY
  for (const sx of [-1, 1]) {
    for (const sy of [-1, 1]) {
      for (const sz of [-1, 1]) {
        const corner = new Vector3((sx * dims[0]) / 2, (sy * dims[1]) / 2, (sz * dims[2]) / 2).applyQuaternion(q)
        maxY = Math.max(maxY, corner.y + position[1])
      }
    }
  }
  return maxY
}

function project(preset: { position: Vec3; target: Vec3 }, aspect: number, point: Vec3): Vector3 {
  const camera = new PerspectiveCamera(35, aspect, 0.05, 60)
  camera.position.set(...preset.position)
  camera.lookAt(...preset.target)
  camera.updateMatrixWorld()
  camera.updateProjectionMatrix()
  return new Vector3(...point).project(camera)
}

function maxNdc(preset: { position: Vec3; target: Vec3 }, aspect: number, points: Vec3[]): number {
  let worst = 0
  for (const point of points) {
    const ndc = project(preset, aspect, point)
    worst = Math.max(worst, Math.abs(ndc.x), Math.abs(ndc.y))
  }
  return worst
}

const tableTopPoints = (width: number): Vec3[] => {
  const points: Vec3[] = []
  for (const x of [-1.15, 1.65]) for (const z of [-width / 2, width / 2]) points.push([x, 0.78, z])
  return points
}

const workAreaPoints = (width: number): Vec3[] => {
  const points: Vec3[] = []
  for (const x of [-1.42, 1.9]) for (const z of [-(width / 2 + 0.27), width / 2 + 0.27]) points.push([x, 0.02, z])
  return points
}

const containerAndRobotPoints: Vec3[] = [
  [1.6, 1.08, 0.55],
  [1.6, 0.78, 0.55],
  [1.6, 1.08, 0.17],
  [-0.58, 1.95, 0.08],
  [-1.0, 1.06, 0.36],
  [1.34, 0.995, 0.315],
]

const CONVEYOR_YAW_DEGREES = [0, 90, 180, 270] as const

function cellWithConveyorYaw(yawDeg: number): CellDefinition {
  return {
    ...WORKCELL,
    conveyor: { ...WORKCELL.conveyor, yawDeg },
  }
}

function sampleAsset(
  id = 'P-01',
  position: Vec3 = [0.3, 0.806, 0.12],
  quaternion: Quat = [0, 0, 0, 1],
): AssetInstance {
  return { id, code: id, kind: 'cube', category: 'workpiece', position, quaternion }
}

/* ------------------------------------------------------------------ 阴影 */

describe('阴影：料箱共面 z-fighting 修复', () => {
  it('底板顶面比箱底低 2 mm，内衬顶面 = 箱底，侧壁从底板顶面起', () => {
    const floor = WORKCELL.bin.floor
    const height = WORKCELL.bin.outer[1]
    const layers = binFloorLayers(floor, height)
    expect(layers.baseTop).toBeCloseTo(floor - 0.002, 12)
    expect(layers.linerTop).toBeCloseTo(floor, 12)
    // 底板与内衬的可见顶面不再共面。
    expect(layers.linerTop - layers.baseTop).toBeGreaterThanOrEqual(0.002)
    // 内衬向下包住底板，遮住接缝；侧壁从底板顶面起，不与底板外侧面共面。
    expect(layers.linerBottom).toBeLessThan(layers.baseTop)
    expect(layers.linerBottom).toBeCloseTo(floor - layers.linerHeight, 12)
    expect(layers.wallBottom).toBeCloseTo(layers.baseTop, 12)
    expect(layers.wallHeight).toBeGreaterThan(0)
    expect(layers.wallBottom + layers.wallHeight).toBeCloseTo(height, 12)
  })

  it('buildBin 使用统一分层 helper，且不再把衬板嵌进箱底或使用旧共面写法', () => {
    const body = block(WORKCELL_OBJECTS_SOURCE, 'function buildBin(')
    expect(body).toContain('binFloorLayers(floor, height)')
    expect(body).toContain('const baseTop = layers.baseTop')
    // 旧实现：liner 顶面 = floor、底板顶面也 = floor（z-fighting 根因）。
    expect(body).not.toContain('floor + 0.0008')
    expect(body).not.toContain('floor / 2, 0]')
    // 内衬顶面明确等于箱底：几何 y = floor - linerHeight / 2，加上半高即 floor。
    expect(body).toContain('[0, floor - linerHeight / 2, 0]')
  })
})

describe('阴影：PCF 软阴影与按需更新', () => {
  it('配置为 r187 的软 PCF（PCFShadowMap + radius），关闭自动更新并调优 bias', () => {
    expect(SHADOW_CONFIG.type).toBe(PCFShadowMap)
    expect(SHADOW_CONFIG.autoUpdate).toBe(false)
    // 移动阴影质量：2048 贴图（约 4.3 mm / texel，1024 为 8.6 mm）+ 软半径，减轻容器 / 工件移动时投影边缘抖动；
    // 仍保持 autoUpdate=false 按需更新，静态帧不增加阴影 pass 成本。
    expect(SHADOW_CONFIG.mapSize).toBe(2048)
    expect(SHADOW_CONFIG.radius).toBeGreaterThan(1)
    expect(SHADOW_CONFIG.bias).toBeLessThan(0)
    expect(SHADOW_CONFIG.normalBias).toBeGreaterThan(0)
    expect(SHADOW_CONFIG.cameraBounds).toBeGreaterThanOrEqual(4)
    // 覆盖 4.0 m 宽台面 + 容器：阴影视锥不小于 8.8 m 见方，远端足够。
    expect(SHADOW_CONFIG.cameraBounds * 2).toBeGreaterThanOrEqual(8.8)
    expect(SHADOW_CONFIG.cameraFar).toBeGreaterThanOrEqual(12)
    // 光锥分辨率与贴图尺寸同步生效（不是只改常量）。
    expect(WORKCELL_SCENE_SOURCE).toContain('this.keyLight.shadow.mapSize.set(SHADOW_CONFIG.mapSize, SHADOW_CONFIG.mapSize)')
  })

  it('阴影签名：只随几何 / 位姿 / 布局实际变化；同值重复 set 不刷，目标点不计入', () => {
    const baseAssets = [sampleAsset()]
    const base = shadowSignature(WORKCELL, baseAssets)

    // 同值的新对象 / 新数组（Vue 重渲染、回放同一状态）→ 签名不变 → 不标脏阴影。
    const sameCell: CellDefinition = {
      ...WORKCELL,
      workbench: { ...WORKCELL.workbench, topSize: [...WORKCELL.workbench.topSize] as Vec3 },
      conveyor: { ...WORKCELL.conveyor, container: { ...WORKCELL.conveyor.container } },
    }
    const sameAssets: AssetInstance[] = [
      { ...baseAssets[0], position: [...baseAssets[0].position] as Vec3, quaternion: [...baseAssets[0].quaternion] as Quat },
    ]
    expect(shadowSignature(sameCell, sameAssets)).toBe(base)

    // 工件 / 障碍物拖动（位置）、旋转（四元数）、数量 / 类型变化 → 签名变化。
    expect(shadowSignature(WORKCELL, [{ ...baseAssets[0], position: [0.55, 0.81, 0.1] }])).not.toBe(base)
    expect(shadowSignature(WORKCELL, [{ ...baseAssets[0], quaternion: quatFromEuler(0, 0.5, 0) }])).not.toBe(base)
    expect(shadowSignature(WORKCELL, [...baseAssets, sampleAsset('O-01', [0.45, 0.88, 0.1])])).not.toBe(base)
    expect(shadowSignature(WORKCELL, [{ ...baseAssets[0], kind: 'slab' }])).not.toBe(base)

    // 料箱移动、传送带平移（pivot）、传送带 yaw、加宽台面（workbench / workArea）→ 签名变化。
    expect(
      shadowSignature(
        { ...WORKCELL, bin: { ...WORKCELL.bin, position: [0.05, WORKCELL.bin.position[1], WORKCELL.bin.position[2]] } },
        baseAssets,
      ),
    ).not.toBe(base)
    expect(
      shadowSignature(
        {
          ...WORKCELL,
          conveyor: {
            ...WORKCELL.conveyor,
            startX: WORKCELL.conveyor.startX + 0.12,
            endX: WORKCELL.conveyor.endX + 0.12,
          },
        },
        baseAssets,
      ),
    ).not.toBe(base)
    expect(shadowSignature(cellWithConveyorYaw(90), baseAssets)).not.toBe(base)
    expect(
      shadowSignature(
        {
          ...WORKCELL,
          workbench: { ...WORKCELL.workbench, topSize: [2.8, 0.06, 2.4] },
          workArea: { ...WORKCELL.workArea, minZ: -1.5, maxZ: 1.5 },
        },
        baseAssets,
      ),
    ).not.toBe(base)

    // 目标点不投影：目标位置 / 偏航变化不影响阴影签名（setTargetPose 不标脏）。
    expect(shadowSignature({ ...WORKCELL, target: { position: [0.7, 0.86, -0.3], yawDeg: 45 } }, baseAssets)).toBe(base)
  })

  it('three r187 已移除 PCFSoftShadowMap：源码不使用旧常量，避免运行时移除警告', () => {
    const removedShadowType = ['PCF', 'Soft', 'ShadowMap'].join('')
    expect(WORKCELL_SCENE_SOURCE).not.toContain(removedShadowType)
    expect(WORKCELL_SCENE_SOURCE).toContain('PCFShadowMap,')
    expect(WORKCELL_SCENE_SOURCE).toContain('renderer.shadowMap.type = SHADOW_CONFIG.type')
    expect(WORKCELL_SCENE_SOURCE).toContain('renderer.shadowMap.autoUpdate = SHADOW_CONFIG.autoUpdate')
    expect(WORKCELL_SCENE_SOURCE).toContain('keyLight.shadow.radius = SHADOW_CONFIG.radius')
    expect(WORKCELL_SCENE_SOURCE).toContain('keyLight.shadow.normalBias = SHADOW_CONFIG.normalBias')
  })

  it('容器等大面积平整面抗色带：标准材质默认开启 dithering，仍可被调用方显式关闭', () => {
    // 容器外壁 / 台面在平行光下只有 1–2 个 8 位色阶的缓慢高光渐变，量化后会出现斜向色带（像多余阴影）。
    // 在输出前做屏幕空间抖动打散色阶边界；这是材质默认值而非某个主题的特例。
    const palette = new Proxy<Record<string, string>>({}, { get: () => '#ffffff' })
    const materials = new SceneMaterials(palette as never)
    const shaded = materials.standard('bin')
    expect(shaded.dithering).toBe(true)
    const optedOut = materials.standard('bin', { dithering: false })
    expect(optedOut.dithering).toBe(false)
    materials.dispose()
    expect(SCENE_MATERIALS_SOURCE).toMatch(/dithering:\s*true/)
  })

  it('阴影 pass 减负：微小 / 细长装饰件关闭 castShadow，主体块体保留投影', () => {
    expect(SHADOW_CASTER_PRUNE_LIMITS.maxSize).toBeLessThan(0.05)
    const group = new Group()
    const add = (name: string, size: [number, number, number], cast = true): Mesh => {
      const mesh = new Mesh(new BoxGeometry(...size))
      mesh.name = name
      mesh.castShadow = cast
      mesh.receiveShadow = true
      group.add(mesh)
      return mesh
    }
    const wall = add('wall', [0.42, 0.072, 0.014])
    const top = add('top', [2.8, 0.065, 1.5])
    const cube = add('workpiece-cube', [0.05, 0.05, 0.05])
    const bolt = add('bolt', [0.024, 0.007, 0.024])
    const strip = add('thin-strip', [1.16, 0.007, 0.004])
    const plate = add('flat-plate', [0.13, 0.026, 0.13])
    const rail = add('rail', [1.38, 0.094, 0.04])
    const nonCaster = add('label-plane', [0.01, 0.01, 0.01], false)
    const disabled = pruneSmallShadowCasters(group)
    expect(disabled).toBe(2)
    expect(wall.castShadow).toBe(true)
    expect(top.castShadow).toBe(true)
    expect(cube.castShadow).toBe(true)
    expect(rail.castShadow).toBe(true)
    expect(bolt.castShadow).toBe(false)
    expect(strip.castShadow).toBe(false)
    // 13 cm × 13 cm 的平垫块仍算主体（次长边 ≥ 40 mm），保留投影。
    expect(plate.castShadow).toBe(true)
    expect(nonCaster.castShadow).toBe(false)
    // 只动 castShadow，不改几何 / 其它渲染属性。
    expect(bolt.receiveShadow).toBe(true)
    expect(bolt.visible).toBe(true)
  })

  it('工作台 / 料箱 / 传送带（含容器）/ 资产构建时应用阴影减负', () => {
    for (const signature of [
      'function buildWorkbench(',
      'function buildBin(',
      'function buildConveyor(',
      'function buildObstacle(',
      'function buildWorkpiece(',
      'function buildTarget(',
      'function buildWorkArea(',
    ]) {
      expect(block(WORKCELL_OBJECTS_SOURCE, signature), signature).toContain('pruneSmallShadowCasters(group)')
    }
    // 机械臂 rig 同样只关闭微小装饰件的 castShadow（构造时与 setRobot 时各一次）。
    expect(WORKCELL_SCENE_SOURCE).toContain('pruneSmallShadowCasters(this.robotRig.root)')
    const setRobot = block(WORKCELL_SCENE_SOURCE, 'setRobot(robot: RobotDefinition): void {')
    expect(setRobot).toContain('pruneSmallShadowCasters(rig.root)')
  })

  it('loop 仅在 dirty 时置 needsUpdate=true，且只在一处写入', () => {
    const loopBody = block(WORKCELL_SCENE_SOURCE, 'private loop = (now: number): void => {')
    expect(loopBody).toMatch(/if \(this\.shadowDirty\) \{[\s\S]*?this\.renderer\.shadowMap\.needsUpdate = true[\s\S]*?this\.shadowDirty = false/)
    expect((WORKCELL_SCENE_SOURCE.match(/shadowMap\.needsUpdate\s*=\s*true/g) ?? []).length).toBe(1)
    expect(loopBody).toContain('this.workcellObjects.update(')
    expect(loopBody).toContain('this.renderer.render(this.scene, this.camera)')
  })

  it('关节 / 夹爪、资产、布局、显隐、主题、机械臂变化都会标脏阴影', () => {
    const robotState = block(WORKCELL_SCENE_SOURCE, 'setRobotState(joints: readonly number[], aperture: number): void {')
    expect(robotState).toContain('this.markShadowDirty()')
    expect(robotState).toContain('jointsChanged')
    expect(robotState).toContain('apertureChanged')

    const setAssets = block(WORKCELL_SCENE_SOURCE, 'setAssets(assets: readonly AssetInstance[]): void {')
    expect(setAssets).toContain('const previousShadowKey = this.shadowKey')
    expect(setAssets).toContain('this.shadowKey = shadowSignature(this.cell, assets)')
    expect(setAssets).toMatch(/if \(structuralChange \|\| this\.shadowKey !== previousShadowKey\) this\.markShadowDirty\(\)/)
    expect(setAssets).toContain('this.applyVisibility(this.visibility)')

    const setWorkcell = block(WORKCELL_SCENE_SOURCE, 'setWorkcell(cell: CellDefinition, assets: readonly AssetInstance[]): void {')
    expect(setWorkcell).toContain('const previousShadowKey = this.shadowKey')
    expect(setWorkcell).toContain('this.shadowKey = shadowSignature(cell, assets)')
    expect(setWorkcell).toMatch(/if \(structuralChange \|\| this\.shadowKey !== previousShadowKey\) this\.markShadowDirty\(\)/)
    expect(setWorkcell).toContain('this.applyVisibility(this.visibility)')

    const applyVisibility = block(WORKCELL_SCENE_SOURCE, 'private applyVisibility(visibility: Record<string, boolean>): void {')
    expect(applyVisibility).toContain('this.markShadowDirty()')
    expect(applyVisibility).toContain('this.workcellObjects.setObjectVisibility(this.visibility)')
    // 显隐只在真实变化时标脏：连续同值 setVisibility 不重绘阴影。
    expect(applyVisibility).toContain('const nextKey = visibilitySignature(visibility)')
    expect(applyVisibility).toContain('const changed = nextKey !== this.visibilityKey')
    expect(applyVisibility).toContain('if (changed) this.markShadowDirty()')

    const setTheme = block(WORKCELL_SCENE_SOURCE, 'setTheme(_theme: ThemeName): void {')
    expect(setTheme).toContain('this.markShadowDirty()')

    const setRobot = block(WORKCELL_SCENE_SOURCE, 'setRobot(robot: RobotDefinition): void {')
    expect(setRobot).toContain('this.markShadowDirty()')
  })

  it('桌面坐标轴已从渲染层移除：无 axesGroup / axisLabels / buildAxes / setAxesVisible', () => {
    for (const token of [
      'setAxesVisible',
      'buildAxes',
      'axesGroup',
      'axisLabels',
      'applyAxesLabelVisibility',
      'axisVisible',
      'BASE FRAME',
      'Base coordinate axes',
    ]) {
      expect(WORKCELL_SCENE_SOURCE, token).not.toContain(token)
    }
    expect(WORKCELL_SCENE_SOURCE).not.toMatch(/\baxis(X|Y|Z)\b/)
    expect(WORKCELL_SCENE_SOURCE).not.toContain('--scene-axis-')
    // 不再为了坐标轴引入标签 / 圆锥 / 圆柱 helper。
    expect(WORKCELL_SCENE_SOURCE).not.toContain('createLabelSprite')
    expect(WORKCELL_SCENE_SOURCE).not.toContain('coneAlong')
    expect(WORKCELL_SCENE_SOURCE).not.toContain('cylinderY')
  })

  it('目标移动 / 信标闪烁 / 标签显隐 / 计数牌变化不标脏阴影（只重绘画面，不重绘阴影贴图）', () => {
    const targetPose = block(WORKCELL_SCENE_SOURCE, 'setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {')
    expect(targetPose).not.toContain('markShadowDirty')
    expect(targetPose).not.toContain('needsUpdate')

    const labels = block(WORKCELL_SCENE_SOURCE, 'setLabelsVisible(visible: boolean): void {')
    expect(labels).not.toContain('markShadowDirty')

    const count = block(WORKCELL_SCENE_SOURCE, 'setContainerCount(count: number): void {')
    expect(count).not.toContain('markShadowDirty')

    // 目标图标（圆环 / 菱形信标 / 竖杆）与标签 Sprite 均不投射阴影；容器计数牌平面也不投射。
    const targetRig = block(WORKCELL_OBJECTS_SOURCE, 'function buildTarget(')
    expect(targetRig).toContain('beaconMaterial.opacity = targetArrowOpacity(elapsed)')
    expect(targetRig).not.toContain('castShadow = true')
    expect(WORKCELL_OBJECTS_SOURCE).not.toContain('markShadowDirty')
  })
})

describe('按需渲染：状态 / 相机变化立即渲染，空闲约 15 fps 节流', () => {
  it('空闲渲染帧率目标在 12–20 fps，且不与 rAF 同频空转', () => {
    expect(IDLE_RENDER_FPS).toBeGreaterThanOrEqual(12)
    expect(IDLE_RENDER_FPS).toBeLessThanOrEqual(20)
    expect(IDLE_RENDER_INTERVAL_MS).toBeCloseTo(1000 / IDLE_RENDER_FPS, 9)
    expect(IDLE_RENDER_INTERVAL_MS).toBeGreaterThanOrEqual(50)
  })

  it('loop 始终推进 update(elapsed)，只在 renderDirty 或空闲间隔到点时渲染', () => {
    const loopBody = block(WORKCELL_SCENE_SOURCE, 'private loop = (now: number): void => {')
    expect(loopBody).toContain('this.workcellObjects.update((now - this.startedAt) / 1000)')
    expect(loopBody).toContain('const idleAnimationDue = now - this.lastRenderAt >= IDLE_RENDER_INTERVAL_MS')
    expect(loopBody).toContain('if (this.renderDirty || idleAnimationDue) {')
    expect(loopBody).toContain('this.renderer.render(this.scene, this.camera)')
    expect(loopBody).toContain('this.renderDirty = false')
    expect(loopBody).toContain('this.lastRenderAt = now')
    // update 在渲染判断之前（动画时间持续推进），且渲染只出现在该条件块内。
    expect(loopBody.indexOf('workcellObjects.update(')).toBeLessThan(loopBody.indexOf('if (this.renderDirty || idleAnimationDue)'))
    expect(loopBody.match(/this\.renderer\.render\(/g)?.length).toBe(1)
    expect(WORKCELL_SCENE_SOURCE.match(/this\.renderer\.render\(this\.scene, this\.camera\)/g)?.length).toBe(1)
    // 阴影只在标脏帧重绘，且位于渲染条件内。
    expect(loopBody.indexOf('if (this.shadowDirty)')).toBeGreaterThan(loopBody.indexOf('if (this.renderDirty || idleAnimationDue)'))
    expect(loopBody.indexOf('shadowMap.needsUpdate = true')).toBeLessThan(loopBody.indexOf('this.renderer.render(this.scene, this.camera)'))
  })

  it('OrbitControls 拖动 / 阻尼 / 缩放通过 change 事件持续标脏；start 也标脏', () => {
    expect(WORKCELL_SCENE_SOURCE).toContain("this.controls.addEventListener('change', this.handleControlChange)")
    expect(WORKCELL_SCENE_SOURCE).toContain("this.controls.removeEventListener('change', this.handleControlChange)")
    const start = block(WORKCELL_SCENE_SOURCE, 'private handleControlStart = (): void => {')
    expect(start).toContain('this.cameraTween = null')
    expect(start).toContain('this.markRenderDirty()')
    const change = block(WORKCELL_SCENE_SOURCE, 'private handleControlChange = (): void => {')
    expect(change).toContain('this.markRenderDirty()')
    // 相机补间每一帧也标脏。
    const loopBody = block(WORKCELL_SCENE_SOURCE, 'private loop = (now: number): void => {')
    const tweenPart = loopBody.slice(0, loopBody.indexOf('this.controls.update()'))
    expect(tweenPart).toContain('this.markRenderDirty()')
    expect(tweenPart).toContain('this.camera.position.lerpVectors(')
  })

  it('标脏覆盖面：阴影标脏同时标画面；目标 / 标签 / 计数 / 遮罩 / 轨迹 / 相机 / 尺寸变化只标画面', () => {
    const shadowDirty = block(WORKCELL_SCENE_SOURCE, 'markShadowDirty(): void {')
    expect(shadowDirty).toContain('this.shadowDirty = true')
    expect(shadowDirty).toContain('this.renderDirty = true')
    const renderDirty = block(WORKCELL_SCENE_SOURCE, 'private markRenderDirty(): void {')
    expect(renderDirty).toContain('this.renderDirty = true')
    expect(renderDirty).not.toContain('shadowDirty')

    for (const [signature, label] of [
      ['setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {', 'setTargetPose'],
      ['setLabelsVisible(visible: boolean): void {', 'setLabelsVisible'],
      ['setContainerCount(count: number): void {', 'setContainerCount'],
      ['setInteractivity(selectedId: string | null, invalid: boolean, movableIds: readonly string[]): void {', 'setInteractivity'],
      ['setTrajectory(worldPoints: Vec3[]): void {', 'setTrajectory'],
      ['setTrajectoryVisible(visible: boolean): void {', 'setTrajectoryVisible'],
      ['setView(view: CameraView, immediate = false): void {', 'setView'],
      ['private snapToView(view: CameraView): void {', 'snapToView'],
    ] as const) {
      expect(block(WORKCELL_SCENE_SOURCE, signature), label).toContain('this.markRenderDirty()')
    }
    const resize = block(WORKCELL_SCENE_SOURCE, 'resize(): void {')
    expect(resize).toContain('this.markRenderDirty()')
    const interaction = block(WORKCELL_SCENE_SOURCE, 'setInteractivity(selectedId: string | null, invalid: boolean, movableIds: readonly string[]): void {')
    // 仅 invalid 变化分支 & 选择变化分支都标脏；仅 movableIds 变化不触发渲染。
    expect(interaction.match(/this\.markRenderDirty\(\)/g)?.length).toBe(2)
    // 阴影类变化经 applyVisibility / markShadowDirty 自动标画面。
    const applyVisibility = block(WORKCELL_SCENE_SOURCE, 'private applyVisibility(visibility: Record<string, boolean>): void {')
    expect(applyVisibility).toContain('this.markShadowDirty()')
    const setRobot = block(WORKCELL_SCENE_SOURCE, 'setRobot(robot: RobotDefinition): void {')
    expect(setRobot).toContain('this.markShadowDirty()')
    const robotState = block(WORKCELL_SCENE_SOURCE, 'setRobotState(joints: readonly number[], aperture: number): void {')
    expect(robotState).toContain('this.markShadowDirty()')
  })
})

/* ------------------------------------------------------------------ 标签 */

describe('标签：世界标签层与 AABB 锚定', () => {
  it('障碍物标签锚点 = 世界 AABB 顶面 maxY + 0.075，水平居中', () => {
    expect(LABEL_TOP_CLEARANCE).toBeCloseTo(0.075, 12)
    const wallDims: Vec3 = [0.34, 0.26, 0.08]
    const position: Vec3 = [0.5, 0.91, -0.2]
    const rotations: Quat[] = [
      [0, 0, 0, 1],
      quatFromEuler(0, Math.PI / 2, 0),
      quatFromEuler(0, 0.6, 0),
      quatFromEuler(Math.PI / 2, 0, 0),
      quatFromEuler(0, 0, Math.PI / 2),
      quatFromEuler(Math.PI, 0, 0),
      quatFromEuler(0.5, 0.9, -0.7),
      quatFromEuler(-1.2, 0.3, 2.1),
    ]
    for (const quaternion of rotations) {
      const anchor = obstacleLabelAnchor(position, quaternion, wallDims)
      const expectedTop = maxCornerY(position, quaternion, wallDims) + LABEL_TOP_CLEARANCE
      expect(anchor[1]).toBeCloseTo(expectedTop, 9)
      // 水平坐标保持在资产中心（世界 AABB 中心与 OBB 中心一致）。
      expect(anchor[0]).toBe(position[0])
      expect(anchor[2]).toBe(position[2])
      // 无论怎么翻转，标签都在物体最高点之上，不会穿入台面 / 物体。
      expect(anchor[1]).toBeGreaterThan(maxCornerY(position, quaternion, wallDims))
    }
  })

  it('rotatedAabbHalfHeight 与 three 旋转后的包围盒一致', () => {
    const dims: Vec3 = [0.34, 0.26, 0.08]
    const quaternion = quatFromEuler(0.7, -0.4, 1.1)
    const half = rotatedAabbHalfHeight(dims, quaternion)
    const q = new Quaternion(...quaternion)
    let maxAbsY = 0
    for (const sx of [-1, 1]) {
      for (const sy of [-1, 1]) {
        for (const sz of [-1, 1]) {
          const corner = new Vector3((sx * dims[0]) / 2, (sy * dims[1]) / 2, (sz * dims[2]) / 2).applyQuaternion(q)
          maxAbsY = Math.max(maxAbsY, Math.abs(corner.y))
        }
      }
    }
    expect(half).toBeCloseTo(maxAbsY, 9)
  })

  it('障碍物标签挂在 root 的世界标签层，不进旋转资产组；目标 / 传送带 / 作业区标签同层', () => {
    expect(WORKCELL_OBJECTS_SOURCE).toContain("labelRoot.name = 'World labels'")
    expect(WORKCELL_OBJECTS_SOURCE).toContain('root.add(labelRoot)')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('labelRoot.add(conveyorLabel, workAreaLabel, targetLabel)')
    // buildObstacle 内不再创建标签（旧实现挂在资产组里随翻转穿模）。
    const obstacleBody = block(WORKCELL_OBJECTS_SOURCE, 'function buildObstacle(')
    expect(obstacleBody).not.toContain('createLabelSprite')
    // 障碍物标签在世界层创建并记录，资产组只放几何。
    const rebuild = block(WORKCELL_OBJECTS_SOURCE, 'function rebuildAssets(assets: readonly AssetInstance[]): void {')
    expect(rebuild).toContain('labelRoot.add(label)')
    expect(rebuild).toContain('obstacleLabels.set(asset.id, label)')
    expect(rebuild).toContain('assetRoot.add(group)')
    // 标签位置由世界 AABB 锚点驱动。
    const anchors = block(WORKCELL_OBJECTS_SOURCE, 'function updateObstacleLabelAnchors(): void {')
    expect(anchors).toContain('obstacleLabelAnchor(asset.position, asset.quaternion')
    expect(anchors).toContain('sprite.position.set(anchor[0], anchor[1], anchor[2])')
  })

  it('目标组不旋转：圆环 / 箭头 / 标签都不随目标偏航 / 倾斜', () => {
    const body = block(WORKCELL_OBJECTS_SOURCE, 'setTargetPose(worldPosition: Vec3, _quaternion: Quat, supportHalfHeight: number): void {')
    expect(body).not.toContain('target.quaternion')
    expect(body).not.toContain('target.rotation')
    expect(body).toContain('target.position.set(worldPosition[0], worldPosition[1], worldPosition[2])')
    // 目标标签在标签层创建，带 depthTest:false + renderOrder 6，始终显示在最上层。
    const targetLabelBlock = block(WORKCELL_OBJECTS_SOURCE, "  const targetLabel = createLabelSprite(materials, 'T-01 / TARGET', {")
    expect(targetLabelBlock).toContain('depthTest: false')
    expect(targetLabelBlock).toContain('renderOrder: 6')
  })

  it('标签显隐：运动时隐藏除目标标签外的全部标签；资产 / 目标隐藏时其标签也隐藏；计数牌不受影响', () => {
    const visibility = block(WORKCELL_OBJECTS_SOURCE, 'function applyLabelVisibility(): void {')
    // 目标标签：只受目标本身显隐与是否已设置位姿控制，不受 labelsVisible 影响。
    expect(visibility).toContain('targetLabel.visible = targetPoseReady && (vis.target ?? true)')
    expect(visibility).not.toContain('labelsVisible && targetPoseReady')
    // 障碍物标签：受 labelsVisible 与各自可见性控制。
    expect(visibility).toContain('sprite.visible = labelsVisible && (vis[id] ?? true)')
    expect(visibility).toContain('conveyorLabel.visible = labelsVisible && (vis.conveyor ?? true)')
    expect(visibility).toContain('workAreaLabel.visible = labelsVisible && (vis.workArea ?? true)')
    // 容器计数牌是网格，不随标签显隐。
    expect(visibility).not.toContain('countRig')
    expect(visibility).not.toContain('plate')

    const sceneSetLabels = block(WORKCELL_SCENE_SOURCE, 'setLabelsVisible(visible: boolean): void {')
    expect(sceneSetLabels).toContain('this.workcellObjects.setLabelsVisible(visible)')
    expect(sceneSetLabels).not.toContain('setContainerCount')
    expect(sceneSetLabels).not.toContain('Axes')

    // 目标隐藏 → 目标标签隐藏（同样的可见性表达式）；资产隐藏 → 其标签隐藏。
    const objectVisibility = block(WORKCELL_OBJECTS_SOURCE, 'function applyObjectVisibility(): void {')
    expect(objectVisibility).toContain('workbench.visible = vis.workbench ?? true')
    expect(objectVisibility).toContain('bin.visible = vis.bin ?? true')
    expect(objectVisibility).toContain('conveyor.visible = vis.conveyor ?? true')
    expect(objectVisibility).toContain('target.visible = targetPoseReady && (vis.target ?? true)')
    expect(objectVisibility).toContain('workArea.visible = vis.workArea ?? true')
    expect(objectVisibility).toContain('applyLabelVisibility()')
  })

  it('标签始终世界轴 / 相机朝向：标签直接挂在无旋转的 root 子组，不挂在资产 / 目标组', () => {
    // 所有标签都加入 labelRoot；root 自身无旋转、无缩放。
    expect(WORKCELL_OBJECTS_SOURCE).toContain('const root = new Group()')
    expect(WORKCELL_OBJECTS_SOURCE).not.toContain('root.rotation')
    expect(WORKCELL_OBJECTS_SOURCE).not.toContain('labelRoot.rotation')
    // 传送带标签位置由带局部 along/across + frame.point 换算世界坐标，随 pivot 平移 / yaw 旋转。
    const staticAnchors = block(WORKCELL_OBJECTS_SOURCE, 'function updateStaticLabelAnchors(): void {')
    expect(staticAnchors).toContain('getConveyorFrame(cell)')
    expect(staticAnchors).toContain('frame.point(conveyorRig.labelAlong, conveyorRig.labelY, conveyorRig.labelAcross)')
    expect(staticAnchors).toContain('conveyorLabel.position.set(conveyorAnchor[0], conveyorAnchor[1], conveyorAnchor[2])')
    expect(staticAnchors).toContain('targetMarkerWorld(')
    // 不再使用“conveyor.position + labelLocal”这种忽略 yaw 的旧加法。
    expect(staticAnchors).not.toContain('labelLocal')
  })

  it.each(CONVEYOR_YAW_DEGREES)('传送带标签锚点 yaw=%i：绕 pivot 刚体旋转，yaw=0 与旧数值一致', (yaw) => {
    const cell = cellWithConveyorYaw(yaw)
    const frame = getConveyorFrame(cell)
    // 与 buildConveyor 中的 labelAlong / labelY / labelAcross 一致。
    const anchor = frame.point(frame.length / 2 + 0.34, 1.0, -0.05)
    if (yaw === 0) {
      expect(anchor[0]).toBeCloseTo(cell.conveyor.startX + frame.length / 2 + 0.34, 12)
      expect(anchor[1]).toBe(1.0)
      expect(anchor[2]).toBeCloseTo(cell.conveyor.centerZ - 0.05, 12)
    }
    // 标签相对 pivot 的旋转半径不随 yaw 变化（在带局部系中固定在 (0.34, -0.05)）。
    expect(Math.hypot(anchor[0] - frame.pivot[0], anchor[2] - frame.pivot[2])).toBeCloseTo(Math.hypot(0.34, -0.05), 9)
    // 标签仍在带侧上方（across = -0.05 位于带中心线 -Z 侧）。
    expect(frame.toLocal(anchor[0], anchor[2]).along).toBeCloseTo(frame.length / 2 + 0.34, 9)
    expect(frame.toLocal(anchor[0], anchor[2]).across).toBeCloseTo(-0.05, 9)
  })
})

/* ------------------------------------------------------------------ 目标图标 */

describe('目标图标：圆环居中、悬浮箭头、闪烁与标签', () => {
  it('圆环中心 / 箭头 / 标签的水平坐标严格等于目标 XZ（即圆环中心正上方）', () => {
    const h = 0.026
    const target: Vec3 = [0.2, 0.86, 0.36]
    const marker = targetMarkerWorld(target, h)
    expect(marker.ringCenter[0]).toBe(target[0])
    expect(marker.ringCenter[2]).toBe(target[2])
    expect(marker.arrow[0]).toBe(target[0])
    expect(marker.arrow[2]).toBe(target[2])
    expect(marker.label[0]).toBe(target[0])
    expect(marker.label[2]).toBe(target[2])
    // 改变目标位置（含负坐标）后仍严格居中。
    const moved: Vec3 = [-0.35, 0.9, -0.6]
    const movedMarker = targetMarkerWorld(moved, h)
    expect(movedMarker.ringCenter[0]).toBe(moved[0])
    expect(movedMarker.ringCenter[2]).toBe(moved[2])
    expect(movedMarker.arrow[0]).toBe(moved[0])
    expect(movedMarker.arrow[2]).toBe(moved[2])
    expect(movedMarker.label[0]).toBe(moved[0])
    expect(movedMarker.label[2]).toBe(moved[2])
  })

  it('圆环落在承托面；菱形信标在被放置工件上方；标签在信标上方，随支持半高整体平移', () => {
    const layout = targetMarkerLayout(0.026)
    expect(layout.ringY).toBeCloseTo(-0.026 + 0.004, 12)
    // 旧 arrow 字段现在指向菱形信标：基准点 = 信标中心，tip / top = 信标底端 / 顶端。
    expect(TARGET_ARROW_TIP_OFFSET).toBeCloseTo(TARGET_BEACON_HALF_HEIGHT, 12)
    expect(TARGET_ARROW_TOP_OFFSET).toBeCloseTo(TARGET_BEACON_HALF_HEIGHT, 12)
    expect(layout.arrowTipY).toBeCloseTo(layout.arrowY - TARGET_BEACON_HALF_HEIGHT, 12)
    expect(layout.arrowTopY).toBeCloseTo(layout.arrowY + TARGET_BEACON_HALF_HEIGHT, 12)
    expect(layout.arrowTipY).toBeGreaterThan(0.026)
    expect(layout.labelBottomY).toBeGreaterThan(layout.arrowTopY)
    expect(layout.labelY).toBeCloseTo(0.026 + TARGET_LABEL_CLEARANCE, 12)
    expect(layout.arrowY).toBeCloseTo(0.026 + TARGET_ARROW_CLEARANCE, 12)
    // 支持半高变化（不同工件高度）时，箭头 / 标签同比上移，仍高于工件顶面。
    for (const half of [0.011, 0.018, 0.026, 0.032, 0.05]) {
      const item = targetMarkerLayout(half)
      expect(item.arrowTipY).toBeGreaterThan(half)
      expect(item.arrowTopY).toBeGreaterThan(item.arrowTipY)
      expect(item.labelBottomY).toBeGreaterThan(item.arrowTopY)
      expect(item.arrow[0]).toBe(0)
      expect(item.arrow[2]).toBe(0)
      expect(item.arrow[1]).toBeCloseTo(half + TARGET_ARROW_CLEARANCE, 12)
      expect(item.label[1]).toBeCloseTo(half + TARGET_LABEL_CLEARANCE, 12)
    }
    const a = targetMarkerWorld([0, 0.86, 0], 0.026)
    const b = targetMarkerWorld([0, 0.86, 0], 0.05)
    expect(b.arrow[1] - a.arrow[1]).toBeCloseTo(0.05 - 0.026, 12)
    expect(b.label[1] - a.label[1]).toBeCloseTo(0.05 - 0.026, 12)
  })

  it('菱形与细竖杆较上一版缩小约 10%，竖杆底端悬在圆环上方留出间隙', () => {
    // 上一版：赤道半径 0.031 / 半高 0.04 / 杆半径 0.0032 / 信标中心抬升 0.2；本轮整体约 ×0.9。
    expect(TARGET_BEACON_RADIUS).toBeCloseTo(0.028, 12)
    expect(TARGET_BEACON_HALF_HEIGHT).toBeCloseTo(0.036, 12)
    expect(TARGET_STEM_RADIUS).toBeCloseTo(0.0029, 12)
    expect(TARGET_ARROW_CLEARANCE).toBeCloseTo(0.18, 12)
    expect(TARGET_BEACON_RADIUS / 0.031).toBeGreaterThan(0.87)
    expect(TARGET_BEACON_RADIUS / 0.031).toBeLessThanOrEqual(0.92)
    expect(TARGET_BEACON_HALF_HEIGHT / 0.04).toBeGreaterThan(0.87)
    expect(TARGET_BEACON_HALF_HEIGHT / 0.04).toBeLessThanOrEqual(0.92)
    expect(TARGET_STEM_RADIUS / 0.0032).toBeGreaterThan(0.87)
    expect(TARGET_STEM_RADIUS / 0.0032).toBeLessThanOrEqual(0.92)
    expect(TARGET_ARROW_CLEARANCE / 0.2).toBeGreaterThan(0.87)
    expect(TARGET_ARROW_CLEARANCE / 0.2).toBeLessThanOrEqual(0.92)
    // 竖杆远细于信标，不是旧版 11 mm 粗箭杆。
    expect(TARGET_STEM_RADIUS * 2).toBeLessThan(TARGET_BEACON_RADIUS / 4)
    // 杆底 = 环心上方 5 cm：与底部留出一段高度，不再落到环心 / 带落地轴座。
    expect(TARGET_STEM_BOTTOM_CLEARANCE).toBeCloseTo(0.05, 12)
    expect(TARGET_STEM_BOTTOM_CLEARANCE).toBeGreaterThan(0.03)
    expect(TARGET_STEM_BOTTOM_CLEARANCE).toBeLessThan(0.08)
    const layout = targetMarkerLayout(0.026)
    expect(layout.stemBottomY).toBeCloseTo(layout.ringY + TARGET_STEM_BOTTOM_CLEARANCE, 12)
    expect(layout.stemBottomY - layout.ringY).toBeGreaterThan(0.03)
    const stemHeight = layout.arrowTipY - layout.stemBottomY
    expect(stemHeight).toBeGreaterThan(0.1)
    expect(stemHeight).toBeLessThan(0.2)
    expect(layout.stemBottomY + stemHeight).toBeCloseTo(layout.arrowTipY, 12)
    // 环心仍在承托面附近，信标底端高于被放置工件顶面。
    expect(layout.ringY).toBeCloseTo(-0.026 + TARGET_RING_CLEARANCE, 12)
    expect(layout.arrowTipY).toBeGreaterThan(0.026)
    // 不同支持半高下：杆底始终高于环心且低于菱形底端。
    for (const half of [0, 0.011, 0.018, 0.026, 0.032, 0.05]) {
      const item = targetMarkerLayout(half)
      expect(item.stemBottomY - item.ringY).toBeCloseTo(TARGET_STEM_BOTTOM_CLEARANCE, 12)
      expect(item.stemBottomY).toBeLessThan(item.arrowTipY)
      expect(item.arrowTipY - item.stemBottomY).toBeGreaterThan(0.05)
    }
  })

  it('箭头字段（信标）持续闪烁：透明度 0.2–1.0，周期 0.9–1.2 s，独立材质驱动', () => {
    expect(TARGET_ARROW_MIN_OPACITY).toBe(0.2)
    expect(TARGET_ARROW_MAX_OPACITY).toBe(1)
    expect(TARGET_ARROW_PERIOD).toBeGreaterThanOrEqual(0.9)
    expect(TARGET_ARROW_PERIOD).toBeLessThanOrEqual(1.2)
    let min = Number.POSITIVE_INFINITY
    let max = Number.NEGATIVE_INFINITY
    for (let index = 0; index <= 2000; index += 1) {
      const value = targetArrowOpacity((index / 2000) * TARGET_ARROW_PERIOD * 2)
      expect(value).toBeGreaterThanOrEqual(TARGET_ARROW_MIN_OPACITY - 1e-9)
      expect(value).toBeLessThanOrEqual(TARGET_ARROW_MAX_OPACITY + 1e-9)
      min = Math.min(min, value)
      max = Math.max(max, value)
    }
    expect(min).toBeCloseTo(TARGET_ARROW_MIN_OPACITY, 4)
    expect(max).toBeCloseTo(TARGET_ARROW_MAX_OPACITY, 4)
    expect(targetArrowOpacity(0)).toBeCloseTo(TARGET_ARROW_MIN_OPACITY, 9)
    expect(targetArrowOpacity(TARGET_ARROW_PERIOD / 2)).toBeCloseTo(TARGET_ARROW_MAX_OPACITY, 9)
    // 周期：相隔一个周期的值相同；半周期相位相反。
    for (const t of [0.13, 0.42, 0.77]) {
      expect(targetArrowOpacity(t + TARGET_ARROW_PERIOD)).toBeCloseTo(targetArrowOpacity(t), 9)
    }
    // 连续变化，无跳变。
    let previous = targetArrowOpacity(0)
    for (let t = 0.004; t < TARGET_ARROW_PERIOD * 2; t += 0.004) {
      const current = targetArrowOpacity(t)
      expect(Math.abs(current - previous)).toBeLessThan(0.06)
      previous = current
    }
  })

  it('菱形信标与竖杆使用独立材质（不与圆环共享透明度），闪烁在 update(elapsed) 驱动', () => {
    const targetBody = block(WORKCELL_OBJECTS_SOURCE, 'function buildTarget(')
    expect(targetBody).toContain("const beaconMaterial = materials.basic('target', {")
    expect(targetBody).toContain('opacity: TARGET_ARROW_MAX_OPACITY')
    // 菱形 = 八面体（OctahedronGeometry），竖杆 = 细圆柱（CylinderGeometry）；不再使用粗锥形箭头。
    expect(targetBody).toContain('new OctahedronGeometry(TARGET_BEACON_RADIUS, 0)')
    expect(targetBody).toContain('new CylinderGeometry(TARGET_STEM_RADIUS')
    expect(targetBody).not.toContain('ConeGeometry')
    expect(targetBody).not.toContain('Target arrow')
    expect(targetBody).toContain('beaconMaterial.opacity = targetArrowOpacity(elapsed)')
    // 信标与竖杆共享独立材质，圆环继续使用共享的 m.targetBasic / m.targetSoft。
    expect(targetBody).toContain('stem = mesh(')
    expect(targetBody).toContain('beaconMaterial,')
    expect(targetBody).toContain('m.targetBasic')
    expect(targetBody).toContain('m.targetSoft')
    // 圆环继续使用共享的 m.targetBasic / m.targetSoft，不被箭头透明度影响。
    expect(targetBody).not.toContain('ConeGeometry(')
    // 内环 / 分段外环 / 四向刻度：4 段 Arc + 4 个方向刻度。
    expect(targetBody).toMatch(/for \(let index = 0; index < 4; index \+= 1\)/)
    expect(targetBody).toContain("new RingGeometry(0.0695, 0.074, 72)")
    expect(targetBody).toMatch(/new RingGeometry\(0\.0835, 0\.089, 20, 1, start, arc\)/)
    expect(targetBody).toContain('dx * 0.102')
    const updateBody = block(WORKCELL_OBJECTS_SOURCE, 'update(elapsed: number): void {')
    expect(updateBody).toContain('targetRig.update(elapsed)')
    expect(targetBody).toContain('beacon.rotation.y = elapsed * 0.85')
  })

  it('目标材质只读取 --scene-target / --scene-target-dim 两个 token', () => {
    expect(WORKCELL_OBJECTS_SOURCE).toContain("targetBasic: materials.basic('target',")
    expect(WORKCELL_OBJECTS_SOURCE).toContain('targetSoft: materials.basic(\'targetDim\',')
    // 目标构建中唯一的材质创建只使用 target token；圆环 / 刻度走 targetBasic / targetSoft。
    const targetBody = block(WORKCELL_OBJECTS_SOURCE, 'function buildTarget(')
    expect([...targetBody.matchAll(/materials\.basic\('([^']+)'/g)].map((match) => match[1])).toEqual(['target'])
  })

  it('信标 / 竖杆网格不加选中外壳，避免闪烁被遮罩盖住；T-01 标签在标签层', () => {
    const targetBody = block(WORKCELL_OBJECTS_SOURCE, 'function buildTarget(')
    expect(targetBody).toContain('stem.userData.skipSelectionOverlay = true')
    expect(targetBody).toContain('diamond.userData.skipSelectionOverlay = true')
    expect(targetBody).not.toContain('ConeGeometry')
    // 杆底悬空：不再构建压在环心上的落地轴座，setPose 直接使用布局中的 stemBottomY。
    expect(targetBody).not.toContain('Target stem foot')
    expect(targetBody).toContain('const stemBottom = layout.stemBottomY')
    expect(targetBody).not.toContain('foot.position')
    // 圆环中心在目标局部 (0,0)：pulse 只随布局上下移动，水平不动。
    expect(targetBody).toContain('pulse.position.y = layout.ringY')
    expect(targetBody).not.toContain('pulse.position.x')
    expect(targetBody).not.toContain('pulse.position.z')
    // 菱形信标位于圆环正上方：pulse 不含信标，信标 group 由布局 arrow 定位。
    expect(targetBody).toContain('beacon.position.set(layout.arrow[0], layout.arrow[1], layout.arrow[2])')
  })
})

/* ------------------------------------------------------------------ 规划轨迹 */

describe('规划轨迹：加粗 1 px 与互补描边', () => {
  it('主线由 1 px 加粗到 2 px；4 px 描边在主线下方，真实屏幕空间线宽由 Line2 提供', () => {
    expect(TRAJECTORY_LINE_WIDTH_PX).toBe(2)
    expect(TRAJECTORY_HALO_WIDTH_PX).toBe(4)
    expect(TRAJECTORY_HALO_WIDTH_PX).toBeGreaterThan(TRAJECTORY_LINE_WIDTH_PX)
    const body = block(WORKCELL_SCENE_SOURCE, 'setTrajectory(worldPoints: Vec3[]): void {')
    expect(body).toContain('this.disposeTrajectory()')
    expect(body).toContain('new LineGeometry()')
    expect(body).toContain('geometry.setPositions(values)')
    expect(body).toContain('new LineMaterial({')
    expect(body).toContain('new Line2(geometry, material)')
    expect(body).not.toContain('new Line(')
    expect(body).not.toContain('LineBasicMaterial')
    // 旧实现用 LineBasicMaterial + linewidth，WebGL 会忽略 >1 的线宽；现已不再走该路径。
    expect(body).not.toContain('setAttribute(')
    expect(body).not.toContain('Float32BufferAttribute')
    expect(body).toContain('transparent: true')
    expect(body).toContain('opacity: 1')
    expect(body).toContain('depthWrite: false')
    expect(body).toContain('depthTest: false')
    expect(body).toContain('this.palette.trajectoryHalo, TRAJECTORY_HALO_WIDTH_PX, 2')
    // V2.0：部分候选（未验证）用中性色；正常候选使用主题轨迹色。
    expect(body).toContain('const coreColor =')
    expect(body).toContain("this.trajectoryTone === 'unvalidated' ? this.palette.trajectoryUnvalidated : this.palette.trajectory")
    expect(body).toContain('const core = buildStroke(coreColor, TRAJECTORY_LINE_WIDTH_PX, 3)')
    // 描边先画（renderOrder 2），主线后画（3）；两者都位于标签层（4）之下。
    expect(body.indexOf('this.palette.trajectoryHalo')).toBeLessThan(body.indexOf('const coreColor ='))
    expect(body).toContain("group.name = 'Planned TCP trajectory'")
    expect(body).toContain('group.visible = this.trajectoryVisible')
    expect(body).toContain('this.trajectory = { group, halo, core }')
  })

  it('轨迹使用两个专用主题 token；切主题只改两层颜色，切显隐覆盖整组并释放两层资源', () => {
    expect(SCENE_PALETTE_TOKENS.trajectory).toBe('--scene-trajectory')
    expect(SCENE_PALETTE_TOKENS.trajectoryHalo).toBe('--scene-trajectory-halo')
    const themeBody = block(WORKCELL_SCENE_SOURCE, 'setTheme(_theme: ThemeName): void {')
    expect(themeBody).toContain('this.trajectory.halo.material.color.set(this.palette.trajectoryHalo)')
    expect(themeBody).toContain("this.trajectoryTone === 'unvalidated' ? this.palette.trajectoryUnvalidated : this.palette.trajectory")
    expect(themeBody).not.toContain('this.trajectory.material')
    expect(themeBody).not.toContain('this.palette.target)')
    const visibleBody = block(WORKCELL_SCENE_SOURCE, 'setTrajectoryVisible(visible: boolean): void {')
    expect(visibleBody).toContain('this.trajectory.group.visible = visible')
    const disposeBody = block(WORKCELL_SCENE_SOURCE, 'private disposeTrajectory(): void {')
    expect(disposeBody).toContain('this.scene.remove(trajectory.group)')
    expect(disposeBody).toContain('[trajectory.halo, trajectory.core]')
    expect(disposeBody).toContain('line.geometry.dispose()')
    expect(disposeBody).toContain('line.material.dispose()')
    expect(disposeBody).toContain('this.trajectory = null')
    // 重建前与删除场景时均释放两层；setTheme 不重建。
    const setBody = block(WORKCELL_SCENE_SOURCE, 'setTrajectory(worldPoints: Vec3[]): void {')
    expect(setBody).toContain('this.disposeTrajectory()')
    const sceneDispose = block(WORKCELL_SCENE_SOURCE, 'dispose(): void {')
    expect(sceneDispose).toContain('this.disposeTrajectory()')
    expect(sceneDispose).toContain('this.materials.dispose()')
    expect(themeBody).not.toContain('new Line2')
  })
})

/* ------------------------------------------------------------------ 遮罩 */

describe('选中遮罩排除与复用', () => {
  it('robot / gripper / workbench / workArea 不生成遮罩；资产、目标、bin、conveyor 保留', () => {
    expect([...SELECTION_OVERLAY_EXCLUDED_IDS]).toEqual(['robot', 'gripper', 'workbench', 'workArea'])
    for (const id of ['robot', 'gripper', 'workbench', 'workArea']) {
      expect(shouldShowSelectionOverlay(id), id).toBe(false)
    }
    for (const id of ['target', 'bin', 'conveyor', 'P-01', 'O-01', 'anything-else']) {
      expect(shouldShowSelectionOverlay(id), id).toBe(true)
    }
    expect(shouldShowSelectionOverlay(null)).toBe(false)
  })

  it('refreshSelectionOverlay 先判断排除列表，并跳过计数牌 / 箭头等专用网格', () => {
    const body = block(WORKCELL_SCENE_SOURCE, 'private refreshSelectionOverlay(): void {')
    expect(body).toContain('if (!this.selectedId || !shouldShowSelectionOverlay(this.selectedId)) return')
    expect(body).toContain('if (surface.userData.skipSelectionOverlay) continue')
    expect(body).toContain('this.clearSelectionOverlay()')
    expect(body).toContain('this.selectionInvalid ? this.invalidMaterial : this.selectionMaterial')
  })

  it('setInteractivity：仅 invalid 变化时复用遮罩网格、只切换材质；选择变化才重建', () => {
    const body = block(WORKCELL_SCENE_SOURCE, 'setInteractivity(selectedId: string | null, invalid: boolean, movableIds: readonly string[]): void {')
    expect(body).toContain('const selectionChanged = this.selectedId !== selectedId')
    expect(body).toContain('const invalidChanged = this.selectionInvalid !== invalid')
    expect(body).toMatch(/if \(selectionChanged\) \{[\s\S]*?this\.refreshSelectionOverlay\(\)[\s\S]*?\} else if \(invalidChanged\) \{[\s\S]*?this\.applyOverlayMaterial\(\)/)
    // 同一分支内不重建：invalid 分支只调用 applyOverlayMaterial。
    const invalidBranch = body.slice(body.indexOf('else if (invalidChanged)'))
    expect(invalidBranch).toContain('this.applyOverlayMaterial()')
    expect(invalidBranch).not.toContain('refreshSelectionOverlay')
    expect(invalidBranch).not.toContain('clearSelectionOverlay')
    expect(body.match(/this\.refreshSelectionOverlay\(\)/g)?.length).toBe(1)
    // movableIds 更新不触发遮罩重建（只影响拖拽白名单）。
    expect(body).toContain('this.movableIds.add(id)')
  })

  it('applyOverlayMaterial 只替换材质，不新建 / 销毁网格', () => {
    const body = block(WORKCELL_SCENE_SOURCE, 'private applyOverlayMaterial(): void {')
    expect(body).toContain('this.selectionInvalid ? this.invalidMaterial : this.selectionMaterial')
    expect(body).toContain('shell.material = material')
    expect(body).not.toContain('new Mesh')
    expect(body).not.toContain('removeFromParent')
  })

  it('拖动传送带 / 料箱（仅偏移变化）时 setWorkcell 不重建选中遮罩，保留选中与红色非法遮罩', () => {
    const body = block(WORKCELL_SCENE_SOURCE, 'setWorkcell(cell: CellDefinition, assets: readonly AssetInstance[]): void {')
    expect(body).not.toContain('clearSelectionOverlay')
    expect(body).toContain('if (structuralChange) this.refreshSelectionOverlay()')
    expect(body).toContain('this.workcellObjects.setCell(cell, assets)')
    expect(body).toContain('this.applyVisibility(this.visibility)')
    // 资产结构未变时不会重建遮罩；遮罩网格是 bin / conveyor / asset 网格子节点，随 group 平移。
    const assetsBody = block(WORKCELL_SCENE_SOURCE, 'setAssets(assets: readonly AssetInstance[]): void {')
    expect(assetsBody).not.toContain('clearSelectionOverlay')
    expect(assetsBody).toContain('if (structuralChange) this.refreshSelectionOverlay()')
  })

  it('setTargetPose 不重建遮罩；目标选中遮罩随目标 group 平移', () => {
    const body = block(WORKCELL_SCENE_SOURCE, 'setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {')
    expect(body).not.toContain('refreshSelectionOverlay')
    expect(body).not.toContain('clearSelectionOverlay')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('target.position.set(worldPosition[0], worldPosition[1], worldPosition[2])')
  })
})

/* ------------------------------------------------------------------ 容器与计数 */

describe('传送带末端容器与计数牌', () => {
  it('容器 / 计数牌布局来自 frame + getConveyorContainerLayout；beltFrame 绕 pivot 旋转', () => {
    const layout = getConveyorContainerLayout(WORKCELL)
    expect(layout.center[0]).toBeCloseTo(WORKCELL.conveyor.endX + 0.12, 12)
    expect(layout.center[1]).toBeCloseTo(WORKCELL.tableTopY + 0.15, 12)
    expect(layout.center[2]).toBeCloseTo(WORKCELL.conveyor.centerZ, 12)
    expect(layout.size).toEqual([0.24, 0.3, 0.38])
    expect(layout.baseY).toBe(WORKCELL.tableTopY)
    expect(layout.topY).toBeCloseTo(WORKCELL.tableTopY + 0.3, 12)
    expect(layout.wall).toBe(0.016)
    // yaw=0 兼容：四元数单位、inlet = 旧 endX / beltTopY 位置。
    expect(layout.quaternion).toEqual([0, 0, 0, 1])
    expect(layout.inlet).toEqual([WORKCELL.conveyor.endX, WORKCELL.conveyor.beltTopY, WORKCELL.conveyor.centerZ])
    expect(layout.inletX).toBe(WORKCELL.conveyor.endX)
    expect(layout.inletY).toBe(WORKCELL.conveyor.beltTopY)

    const containerBody = block(WORKCELL_OBJECTS_SOURCE, 'function buildConveyorContainer(')
    expect(containerBody).toContain('getConveyorContainerLayout(cell)')
    expect(containerBody).toContain('containerCountPlateLayout(cell)')
    // 容器 / 计数牌用 frame.toLocal 把世界布局逆变换回带局部坐标，yaw≠0 不会错位。
    expect(containerBody).toContain('getConveyorFrame(cell)')
    expect(containerBody).toContain('frame.toLocal(layout.center[0], layout.center[2])')
    expect(containerBody).toContain('frame.toLocal(plateLayout.center[0], plateLayout.center[2])')
    expect(containerBody).not.toContain('layout.center[0] - cell.conveyor.startX')
    expect(containerBody).not.toContain('plateLayout.center[2] - cell.conveyor.centerZ')

    // beltFrame 保留旧局部 x∈[0,length] 几何，position.x=-length/2 映射到 pivot ± R_y(yaw)·(x-length/2)。
    const conveyorBody = block(WORKCELL_OBJECTS_SOURCE, 'function buildConveyor(')
    expect(conveyorBody).toContain('const beltFrame = new Group()')
    expect(conveyorBody).toContain('beltFrame.position.x = -length / 2')
    expect(conveyorBody).toContain('group.add(beltFrame)')
    expect(conveyorBody).toContain('buildConveyorContainer(beltFrame, m, materials, cell)')
    expect(conveyorBody).not.toContain('group.position.set')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('buildConveyor(conveyor, m, materials, initialCell)')
    expect(WORKCELL_OBJECTS_SOURCE).not.toContain('conveyor.position.set(cell.conveyor.startX')

    // 传送带整体姿态：conveyor 组原点 = frame.pivot，rotation.y = yawRad；setCell / 初始化都会同步。
    const poseBody = block(WORKCELL_OBJECTS_SOURCE, 'function updateConveyorPose(): void {')
    expect(poseBody).toContain('const frame = getConveyorFrame(cell)')
    expect(poseBody).toContain('conveyor.position.set(frame.pivot[0], frame.pivot[1], frame.pivot[2])')
    expect(poseBody).toContain('conveyor.rotation.y = frame.yawRad')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('updateConveyorPose()')
    const setCellBody = block(WORKCELL_OBJECTS_SOURCE, 'setCell(nextCell: CellDefinition, assets: readonly AssetInstance[]): void {')
    expect(setCellBody).toContain('updateConveyorPose()')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('buildConveyor(conveyor, m, materials, initialCell)')
  })

  it('四角护柱比外壁外凸 2 mm：不与 bin 外壁共面，消除竖角 Z-fighting 闪烁', () => {
    expect(CONTAINER_CORNER_POST_SIZE).toBe(0.024)
    expect(CONTAINER_CORNER_POST_PROUD).toBe(0.002)
    const layout = getConveyorContainerLayout(WORKCELL)
    const postHalf = CONTAINER_CORNER_POST_SIZE / 2
    const postInset = postHalf - CONTAINER_CORNER_POST_PROUD
    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        // 护柱中心放在 (L/2 - postInset, W/2 - postInset) 时，外侧面比 bin 外壁多出 PROUD，两个轴的四个角都如此。
        const postOuterX = sx * (layout.size[0] / 2 - postInset) + sx * postHalf
        const postOuterZ = sz * (layout.size[2] / 2 - postInset) + sz * postHalf
        // 朝外方向为 sx / sz：两侧都外凸同样的 2 mm（符号随所在侧面翻转）。
        expect(sx * (postOuterX - sx * (layout.size[0] / 2))).toBeCloseTo(CONTAINER_CORNER_POST_PROUD, 12)
        expect(sz * (postOuterZ - sz * (layout.size[2] / 2))).toBeCloseTo(CONTAINER_CORNER_POST_PROUD, 12)
      }
    }
    const body = block(WORKCELL_OBJECTS_SOURCE, 'function buildConveyorContainer(')
    expect(body).toContain('const postHalf = CONTAINER_CORNER_POST_SIZE / 2')
    expect(body).toContain('const postInset = postHalf - CONTAINER_CORNER_POST_PROUD')
    expect(body).toContain('[centerX + sx * (length / 2 - postInset), baseY + (height + 0.016) / 2, sz * (width / 2 - postInset)]')
    // 旧的 0.012 内缩让护柱外面正好与 bin 外面共面；回归时不能再回去。
    expect(body).not.toContain('length / 2 - 0.012')
    expect(body).not.toContain('width / 2 - 0.012')
  })

  it.each(CONVEYOR_YAW_DEGREES)('传送带 yaw=%i：容器 / 计数牌 / 进料口绕 pivot 旋转，局部尺寸不变', (yaw) => {
    const cell = cellWithConveyorYaw(yaw)
    const frame = getConveyorFrame(cell)
    const layout = getConveyorContainerLayout(cell)
    const container = cell.conveyor.container
    const theta = (yaw * Math.PI) / 180
    const sin = Math.sin(theta)
    const cos = Math.cos(theta)

    // 容器中心 = 带末端沿带方向 offsetX 处，随 yaw 绕 pivot 旋转；局部尺寸不变。
    const expectedCenter = frame.point(
      frame.length + container.offsetX,
      cell.tableTopY + container.height / 2,
      0,
    )
    expect(layout.center[0]).toBeCloseTo(expectedCenter[0], 9)
    expect(layout.center[1]).toBeCloseTo(expectedCenter[1], 9)
    expect(layout.center[2]).toBeCloseTo(expectedCenter[2], 9)
    expect(layout.size).toEqual([container.length, container.height, container.width])
    expect(layout.quaternion).toEqual(frame.quaternion)
    expect(layout.quaternion[1]).toBeCloseTo(Math.sin(theta / 2), 9)
    expect(layout.quaternion[3]).toBeCloseTo(Math.cos(theta / 2), 9)

    // 计数牌：容器局部 +Z 外壁外侧（半宽 + 凸出量），世界坐标由 frame.point 换算。
    const plate = containerCountPlateLayout(cell)
    const across = container.width / 2 + CONTAINER_COUNT_PLATE.surfaceOffset
    const expectedPlate = frame.point(
      frame.length + container.offsetX,
      cell.tableTopY + container.height * CONTAINER_COUNT_PLATE.heightRatio,
      across,
    )
    expect(plate.center[0]).toBeCloseTo(expectedPlate[0], 9)
    expect(plate.center[1]).toBeCloseTo(expectedPlate[1], 9)
    expect(plate.center[2]).toBeCloseTo(expectedPlate[2], 9)
    expect(plate.quaternion).toEqual(frame.quaternion)
    expect(plate.face).toBe('+z')
    expect(plate.outsideFrontFace).toBe(true)
    expect(plate.withinHeight).toBe(true)

    // 逆变换回带局部系：沿带 = 带长 + offsetX，跨带 = 半宽 + 凸出量；不会随 yaw 漂移。
    const local = frame.toLocal(plate.center[0], plate.center[2])
    expect(local.along).toBeCloseTo(frame.length + container.offsetX, 9)
    expect(local.across).toBeCloseTo(across, 9)
    // 牌面相对容器中心的偏移方向 = 容器局部 +Z 的世界方向 (sinθ, cosθ)。
    const dx = plate.center[0] - layout.center[0]
    const dz = plate.center[2] - layout.center[2]
    expect(dx).toBeCloseTo(across * sin, 9)
    expect(dz).toBeCloseTo(across * cos, 9)
    // yaw=0 旧语义：牌面沿世界 +Z 凸出容器外壁；yaw=90 时沿世界 +X 凸出。
    if (yaw === 0) {
      expect(plate.center[2]).toBeGreaterThan(layout.center[2] + layout.size[2] / 2)
      expect(plate.center[0]).toBeCloseTo(layout.center[0], 12)
    }
    if (yaw === 90) {
      expect(plate.center[0]).toBeGreaterThan(layout.center[0] + layout.size[2] / 2)
      expect(plate.center[2]).toBeCloseTo(layout.center[2], 9)
    }
  })

  it('计数牌在容器 +Z 外表面：位于外壁之外、高度在容器范围内、不遮住顶沿', () => {
    const layout = getConveyorContainerLayout(WORKCELL)
    const plate = containerCountPlateLayout(WORKCELL)
    expect(plate.face).toBe('+z')
    expect(plate.outsideFrontFace).toBe(true)
    expect(plate.withinHeight).toBe(true)
    // 牌面中心在容器 +Z 外壁前方，且与容器水平居中对齐。
    const frontFaceZ = layout.center[2] + layout.size[2] / 2
    expect(plate.center[2] - CONTAINER_COUNT_PLATE.surfaceOffset).toBeCloseTo(frontFaceZ, 12)
    expect(plate.center[2]).toBeGreaterThan(frontFaceZ)
    expect(plate.center[0]).toBeCloseTo(layout.center[0], 12)
    // 牌面宽度不超出容器长度，且不碰到顶沿 / 底面。
    expect(plate.center[0] - plate.width / 2).toBeGreaterThan(layout.center[0] - layout.size[0] / 2)
    expect(plate.center[0] + plate.width / 2).toBeLessThan(layout.center[0] + layout.size[0] / 2)
    expect(plate.center[1] + plate.height / 2).toBeLessThan(layout.baseY + layout.size[1])
    expect(plate.center[1] - plate.height / 2).toBeGreaterThan(layout.baseY)
    // 画布宽高比 640:400 与牌面 0.2:0.125 一致，数字不变形。
    expect(CONTAINER_COUNT_PLATE.width / CONTAINER_COUNT_PLATE.height).toBeCloseTo(640 / 400, 12)
  })

  it('计数牌文本格式：OUT 00 / OUT 07 / OUT 42 / OUT 123，非法值归一为 0', () => {
    expect(normalizeContainerCount(-3)).toBe(0)
    expect(normalizeContainerCount(Number.NaN)).toBe(0)
    expect(normalizeContainerCount(3.9)).toBe(3)
    expect(formatContainerCount(0)).toBe('OUT 00')
    expect(formatContainerCount(7)).toBe('OUT 07')
    expect(formatContainerCount(42)).toBe('OUT 42')
    expect(formatContainerCount(100)).toBe('OUT 100')
    expect(formatContainerCount(-1)).toBe('OUT 00')
    expect(formatContainerCount(Number.NaN)).toBe('OUT 00')
  })

  it('初始 0、更新走 setContainerCount；主题切换重绘；计数牌始终可见且随传送带移动', () => {
    const factory = block(SCENE_MATERIALS_SOURCE, 'export function createContainerCountTexture(')
    expect(factory).toContain('let count = normalizeContainerCount(initialCount)')
    expect(factory).toContain('const unsubscribe = materials.onRefresh(draw)')
    expect(factory).toContain('setCount(next: number): void {')
    expect(factory).toContain('draw(materials.palette)')
    expect(factory).toContain('texture.needsUpdate = true')

    expect(WORKCELL_OBJECTS_SOURCE).toContain('createContainerCountTexture(materials, 0)')
    const setCount = block(WORKCELL_OBJECTS_SOURCE, 'setContainerCount(count: number): void {')
    expect(setCount).toContain('conveyorRig.countRig.setCount(count)')
    const sceneSetCount = block(WORKCELL_SCENE_SOURCE, 'setContainerCount(count: number): void {')
    expect(sceneSetCount).toContain('this.workcellObjects.setContainerCount(count)')

    // 计数牌网格不在标签层、不参与标签隐藏；选中传送带时也不叠加遮罩。
    const containerBody = block(WORKCELL_OBJECTS_SOURCE, 'function buildConveyorContainer(')
    expect(containerBody).toContain("plate.name = 'Container count plate'")
    expect(containerBody).toContain('plate.userData.skipSelectionOverlay = true')
    expect(containerBody).not.toContain('labelRoot')

    // 传送带 / 料箱只做 group 平移与绕 pivot 的 yaw；容器 / 计数牌是 beltFrame 子节点，天然随传送带移动 / 旋转。
    const setCellBody = block(WORKCELL_OBJECTS_SOURCE, 'setCell(nextCell: CellDefinition, assets: readonly AssetInstance[]): void {')
    expect(setCellBody).toContain('updateConveyorPose()')
    expect(setCellBody).not.toContain('conveyor.position.set(cell.conveyor.startX')
    expect(setCellBody).not.toContain('conveyor.rotation.y =') // yaw 由 updateConveyorPose 统一同步
    expect(setCellBody).toContain('bin.position.set(cell.bin.position[0], cell.bin.position[1], cell.bin.position[2])')
    expect(setCellBody).not.toContain('buildConveyor')
    expect(setCellBody).not.toContain('buildBin')
    expect(setCellBody).not.toContain('buildWorkbench')
    expect(setCellBody).not.toContain('buildWorkArea')
    expect(setCellBody).toContain('ensureWorkbench()')
    expect(setCellBody).toContain('ensureWorkArea()')
    // 传送带（含 yaw 旋转后的世界坐标）/ 料箱标签锚点刷新。
    expect(setCellBody).toContain('updateStaticLabelAnchors()')
  })
})

/* ------------------------------------------------------------------ 场景更新与性能 */

describe('场景更新与性能：不重建工作台 / 传送带 / 遮罩', () => {
  it('ensureWorkbench / ensureWorkArea 仅在几何 key 变化时重建', () => {
    const workbench = block(WORKCELL_OBJECTS_SOURCE, 'function ensureWorkbench(): void {')
    expect(workbench).toContain('if (key === workbenchKey) return')
    expect(workbench).toContain('workbenchKey = key')
    expect(workbench).toContain('clearGroup(workbench)')
    expect(workbench).toContain('buildWorkbench(workbench, m, cell)')
    const workArea = block(WORKCELL_OBJECTS_SOURCE, 'function ensureWorkArea(): void {')
    expect(workArea).toContain('if (key === workAreaKey) return')
    expect(workArea).toContain('clearGroup(workArea)')
    expect(workArea).toContain('buildWorkArea(workArea, m, cell)')
    // 宽度变化由 workbench key（topSize Z）驱动；偏移变化不影响 key。
    expect(WORKCELL_OBJECTS_SOURCE).toContain('...value.workbench.topSize')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('value.workArea.minZ')
  })

  it('static 几何只构建一次（料箱、传送带），setCell 只更新平移 / 朝向', () => {
    expect(WORKCELL_OBJECTS_SOURCE).toContain('buildBin(bin, m, initialCell)')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('buildConveyor(conveyor, m, materials, initialCell)')
    // 构造函数里没有重复构建。
    expect(WORKCELL_OBJECTS_SOURCE.match(/buildConveyor\(/g)?.length).toBe(2) // 定义 + 调用一次
    expect(WORKCELL_OBJECTS_SOURCE.match(/buildBin\(/g)?.length).toBe(2) // 定义 + 调用一次
  })

  it('宽度变化且当前视角仍在 preset 时跟随；用户手动旋转 / 缩放（currentView=null）后不强制重置', () => {
    const setWorkcell = block(WORKCELL_SCENE_SOURCE, 'setWorkcell(cell: CellDefinition, assets: readonly AssetInstance[]): void {')
    expect(setWorkcell).toContain('if (nextWidth !== previousWidth && this.currentView !== null) this.setView(this.currentView)')
    // 手动交互检测：指针拖动超过阈值 / 滚轮缩放时清除 currentView。
    expect(WORKCELL_SCENE_SOURCE).toContain('this.currentView = null')
    const wheelBody = block(WORKCELL_SCENE_SOURCE, 'private handleWheel = (event: WheelEvent): void => {')
    expect(wheelBody).toContain('this.currentView = null')
    const moveBody = block(WORKCELL_SCENE_SOURCE, 'private handlePointerMove = (event: PointerEvent): void => {')
    expect(moveBody).toContain('this.currentView = null')
    expect(moveBody).toContain('POINTER_ORBIT_THRESHOLD_PX')
    // 宽度变化时相机不重置的路径：仅 currentView 非空才 setView。
    expect(setWorkcell).not.toContain('snapToView')
  })
})

/* ------------------------------------------------------------------ 相机 */

describe('相机：宽度适配（top 看全 4.0 m 深，iso 默认不显小）', () => {
  const aspect = 1.127

  it('默认 1.5 m 宽：iso 与旧版一致（距离 4.76 m），且台面 / 容器 / 机械臂在画面内', () => {
    const presets = computeCameraPresets(1.5, aspect)
    const isoDistance = Math.hypot(
      presets.iso.position[0] - presets.iso.target[0],
      presets.iso.position[1] - presets.iso.target[1],
      presets.iso.position[2] - presets.iso.target[2],
    )
    expect(isoDistance).toBeCloseTo(4.76, 2)
    expect(presets.iso.position[0]).toBeCloseTo(1.95, 1)
    expect(presets.iso.position[1]).toBeCloseTo(2.22, 1)
    expect(presets.iso.position[2]).toBeCloseTo(4.25, 1)
    const worst = maxNdc(presets.iso, aspect, [...tableTopPoints(1.5), ...containerAndRobotPoints])
    expect(worst).toBeLessThanOrEqual(1)
  })

  it('4.0 m 宽：top 视角看全 4.0 m 台面深度与作业区边界', () => {
    const presets = computeCameraPresets(4, aspect)
    const worst = maxNdc(presets.top, aspect, [...tableTopPoints(4), ...workAreaPoints(4), ...containerAndRobotPoints])
    expect(worst).toBeLessThanOrEqual(1)
    // 纵深两端（z=±2.0）与作业区边界（z=±2.27）都落在画面内。
    for (const z of [-2, 2, -2.27, 2.27]) {
      for (const x of [-1.15, 1.65]) {
        const ndc = project(presets.top, aspect, [x, 0.78, z])
        expect(Math.abs(ndc.x)).toBeLessThan(1)
        expect(Math.abs(ndc.y)).toBeLessThan(1)
      }
    }
  })

  it('4.0 m 宽：iso / front 仍能看全台面与容器（不裁掉台角）', () => {
    const presets = computeCameraPresets(4, aspect)
    expect(maxNdc(presets.iso, aspect, [...tableTopPoints(4), ...containerAndRobotPoints])).toBeLessThanOrEqual(1)
    expect(maxNdc(presets.front, aspect, [...tableTopPoints(4), ...containerAndRobotPoints])).toBeLessThanOrEqual(1)
  })

  it('相机随宽度单调拉远；top 在 1.5 m 时保持原构图（不显小）', () => {
    const distance = (preset: { position: Vec3; target: Vec3 }): number =>
      Math.hypot(preset.position[0] - preset.target[0], preset.position[1] - preset.target[1], preset.position[2] - preset.target[2])
    const widths = [1.5, 2, 2.5, 3, 3.5, 4]
    let previousIso = 0
    let previousTop = 0
    for (const width of widths) {
      const presets = computeCameraPresets(width, aspect)
      const iso = distance(presets.iso)
      const top = distance(presets.top)
      expect(iso).toBeGreaterThanOrEqual(previousIso - 1e-9)
      expect(top).toBeGreaterThanOrEqual(previousTop - 1e-9)
      previousIso = iso
      previousTop = top
    }
    const base = computeCameraPresets(1.5, aspect)
    expect(distance(base.top)).toBeCloseTo(4.5, 2)
    expect(distance(computeCameraPresets(4, aspect).top)).toBeGreaterThan(7)
    // 画面越窄，相机越远（同宽度）。
    const narrow = computeCameraPresets(4, 1.0)
    expect(distance(narrow.iso)).toBeGreaterThan(distance(computeCameraPresets(4, 1.3).iso))
  })
})

/* ------------------------------------------------------------------ 滚轮旋转 */

describe('滚轮旋转：选中资产 / 传送带 / 目标时拦截缩放，累计到阈值后按对象步进', () => {
  it('滚轮方向规范化：向上滚为正；行 / 页模式换算为像素当量', () => {
    expect(normalizeWheelDelta(-100, 0)).toBe(100)
    expect(normalizeWheelDelta(100, 0)).toBe(-100)
    expect(normalizeWheelDelta(-3, 1)).toBe(96)
    expect(normalizeWheelDelta(-1, 2)).toBe(320)
    expect(normalizeWheelDelta(Number.NaN, 0)).toBe(0)
  })

  it('小 delta 累计到阈值才发一步；达到阈值后清零；方向翻转丢弃余量', () => {
    expect(WHEEL_ROTATE_THRESHOLD).toBe(80)
    expect(WHEEL_ROTATE_STEP_DEG).toBe(15)
    let state = accumulateWheelRotation(0, 30)
    expect(state).toEqual({ accumulator: 30, steps: 0 })
    state = accumulateWheelRotation(state.accumulator, 30)
    expect(state).toEqual({ accumulator: 60, steps: 0 })
    state = accumulateWheelRotation(state.accumulator, 19.9)
    expect(state).toEqual({ accumulator: 79.9, steps: 0 })
    state = accumulateWheelRotation(state.accumulator, 0.1)
    expect(state.steps).toBe(1)
    expect(state.accumulator).toBe(0)

    // 鼠标一格（约 100 像素）立即一步：向上滚 = +15°，向下滚 = -15°。
    expect(accumulateWheelRotation(0, 100).steps).toBe(1)
    expect(accumulateWheelRotation(0, -100).steps).toBe(-1)
    // 方向翻转：旧方向余量被丢弃，新方向从本次 delta 重新累计。
    expect(accumulateWheelRotation(70, -30)).toEqual({ accumulator: -30, steps: 0 })
    expect(accumulateWheelRotation(70, -100)).toEqual({ accumulator: 0, steps: -1 })
    // 非法输入不改变累计器。
    expect(accumulateWheelRotation(30, 0)).toEqual({ accumulator: 30, steps: 0 })
    expect(accumulateWheelRotation(30, Number.NaN)).toEqual({ accumulator: 30, steps: 0 })
  })

  it('Shift = roll；目标 / 传送带只允许 yaw；默认 yaw', () => {
    expect(rotateAxisForWheel(false, false)).toBe('yaw')
    expect(rotateAxisForWheel(false, true)).toBe('yaw')
    expect(rotateAxisForWheel(true, false)).toBe('roll')
    expect(rotateAxisForWheel(true, true)).toBe('yaw')
    // 传送带：Shift 不改变轴，始终 yaw。
    expect(rotateAxisForWheel(false, false, true)).toBe('yaw')
    expect(rotateAxisForWheel(true, false, true)).toBe('yaw')
    expect(rotateAxisForWheel(true, true, true)).toBe('yaw')
  })

  it('滚轮步进：传送带 90°/步，资产 / 目标 15°/步；isRotatableSelection 包含 conveyor', () => {
    expect(CONVEYOR_WHEEL_ROTATE_STEP_DEG).toBe(90)
    expect(WHEEL_ROTATE_STEP_DEG).toBe(15)
    expect(wheelRotateStepDeg('conveyor')).toBe(90)
    for (const id of ['target', 'P-01', 'O-02', null]) {
      expect(wheelRotateStepDeg(id), String(id)).toBe(15)
    }
    const rotatable = block(WORKCELL_SCENE_SOURCE, 'private isRotatableSelection(): boolean {')
    expect(rotatable).toContain("if (id === 'target' || id === 'conveyor') return true")
    expect(rotatable).toContain('this.assets.some((asset) => asset.id === id)')
  })

  it('canvas wheel 监听为 capture + passive:false；拖拽 / 捏合时放行；未选中可旋转物时交还 OrbitControls', () => {
    expect(WORKCELL_SCENE_SOURCE).toContain("canvas.addEventListener('wheel', this.handleWheel, { capture: true, passive: false })")
    expect(WORKCELL_SCENE_SOURCE).toContain("this.canvas.removeEventListener('wheel', this.handleWheel, { capture: true })")
    const body = block(WORKCELL_SCENE_SOURCE, 'private handleWheel = (event: WheelEvent): void => {')
    expect(body).toContain('if (this.activePointerId !== null || this.pendingDrag !== null) return')
    expect(body).toContain('if (!rotating || event.ctrlKey)')
    expect(body).toContain('event.preventDefault()')
    expect(body).toContain('event.stopImmediatePropagation()')
    expect(body).toContain('normalizeWheelDelta(rawDeltaY, event.deltaMode)')
    expect(body).toContain('accumulateWheelRotation(this.wheelAccumulator, delta)')
    expect(body).toContain("const conveyorOnly = this.selectedId === 'conveyor'")
    expect(body).toContain('rotateAxisForWheel(event.shiftKey, targetOnly, conveyorOnly)')
    expect(body).toContain('wheelRotateStepDeg(this.selectedId)')
    expect(body).toContain('this.callbacks.onRotate?.(axis, result.steps * wheelRotateStepDeg(this.selectedId))')
    expect(body).not.toContain('result.steps * WHEEL_ROTATE_STEP_DEG')
    expect(body).toContain('WHEEL_ROTATE_IDLE_MS')
    // 滚轮拦截必须在 OrbitControls 构造之前注册（capture 亦保证先于 bubble 监听）。
    const wheelAt = WORKCELL_SCENE_SOURCE.indexOf("addEventListener('wheel'")
    const controlsAt = WORKCELL_SCENE_SOURCE.indexOf('new OrbitControls(')
    expect(wheelAt).toBeGreaterThan(-1)
    expect(controlsAt).toBeGreaterThan(-1)
    expect(wheelAt).toBeLessThan(controlsAt)
  })

  it('onRotate 回调契约：callbacks.onRotate?(axis, deltaDeg)，axis 为 yaw/pitch/roll', () => {
    expect(WORKCELL_SCENE_SOURCE).toContain('onRotate?(axis: RotateAxis, deltaDeg: number): void')
    expect(WORKCELL_SCENE_SOURCE).toContain("export type RotateAxis = 'yaw' | 'pitch' | 'roll'")
  })
})

/* ------------------------------------------------------------------ 右键菜单 / 拖拽阈值 */

describe('舞台右键菜单回调与左键拖拽阈值', () => {
  it('onContextMenu 回调签名 { id, x, y }，坐标取 clientX/clientY；contextmenu 始终 preventDefault', () => {
    expect(WORKCELL_SCENE_SOURCE).toContain('onContextMenu?(payload: { id: string; x: number; y: number }): void')
    expect(WORKCELL_SCENE_SOURCE).toContain("canvas.addEventListener('contextmenu', this.handleContextMenu)")
    expect(WORKCELL_SCENE_SOURCE).toContain("this.canvas.removeEventListener('contextmenu', this.handleContextMenu)")
    const handler = block(WORKCELL_SCENE_SOURCE, 'private handleContextMenu = (event: MouseEvent): void => {')
    // preventDefault 在拖拽 / 命中判断之前（右键拖动平移也必须阻止浏览器菜单）。
    expect(handler.indexOf('event.preventDefault()')).toBeGreaterThan(-1)
    expect(handler.indexOf('event.preventDefault()')).toBeLessThan(handler.indexOf('if (dragged) return'))
    expect(handler).toContain('this.rightDragExceeded')
    expect(handler).toContain('CONTEXT_MENU_DRAG_THRESHOLD_PX')
    expect(handler).toContain('this.pickSelectableId(event)')
    expect(handler).toContain('resolveContextMenuTarget(hitId, this.selectedId, this.assets)')
    expect(handler).toContain('if (hitId === targetId && this.selectedId !== targetId) this.callbacks.onSelect?.(targetId)')
    expect(handler).toContain('this.callbacks.onContextMenu({ id: targetId, x: event.clientX, y: event.clientY })')
    // 只回传，不创建菜单 UI。
    expect(handler).not.toContain('createElement')
    expect(handler).not.toContain('StageContextMenu')
  })

  it('右键拖拽判定：pointerdown.button=2 记录起点；move / up / contextmenu 均按阈值判定', () => {
    expect(CONTEXT_MENU_DRAG_THRESHOLD_PX).toBeGreaterThanOrEqual(3)
    expect(CONTEXT_MENU_DRAG_THRESHOLD_PX).toBeLessThanOrEqual(10)
    const down = block(WORKCELL_SCENE_SOURCE, 'private handlePointerDown = (event: PointerEvent): void => {')
    expect(down).toContain('if (event.button === 2)')
    expect(down).toContain('this.rightPointerOrigin = { x: event.clientX, y: event.clientY, id: event.pointerId }')
    expect(down).toContain('this.rightDragExceeded = false')
    const move = block(WORKCELL_SCENE_SOURCE, 'private handlePointerMove = (event: PointerEvent): void => {')
    expect(move).toContain('const rightOrigin = this.rightPointerOrigin')
    expect(move).toContain('CONTEXT_MENU_DRAG_THRESHOLD_PX')
    expect(move).toContain('this.rightDragExceeded = true')
    const end = block(WORKCELL_SCENE_SOURCE, 'private handlePointerEnd = (event: PointerEvent): void => {')
    expect(end).toContain('const rightOrigin = this.rightPointerOrigin')
    expect(end).toContain('CONTEXT_MENU_DRAG_THRESHOLD_PX')
    expect(end).toContain('this.rightDragExceeded = true')
    // 右键起点 / 标志保留到 contextmenu 消费（Windows 上可能晚于 pointerup），不能在这里直接清空。
    const endBeforePending = end.slice(0, end.indexOf('const pending = this.pendingDrag'))
    expect(endBeforePending).not.toContain('this.rightPointerOrigin = null')
    expect(endBeforePending).not.toContain('this.rightDragExceeded = false')
  })

  it('resolveContextMenuTarget：命中资产 / 传送带优先；否则回退当前选中；目标等不可操作对象不弹', () => {
    const assets = [sampleAsset('P-01'), sampleAsset('O-01', [0.45, 0.88, 0.1])]
    expect(resolveContextMenuTarget('P-01', null, assets)).toBe('P-01')
    expect(resolveContextMenuTarget('O-01', 'P-01', assets)).toBe('O-01')
    expect(resolveContextMenuTarget('conveyor', 'P-01', assets)).toBe('conveyor')
    expect(resolveContextMenuTarget(null, 'conveyor', assets)).toBe('conveyor')
    expect(resolveContextMenuTarget(null, 'P-01', assets)).toBe('P-01')
    // 不可操作对象：目标 / 料箱 / 机械臂 / 夹爪 / 工作台 / 作业区。
    for (const hit of ['target', 'bin', 'robot', 'gripper', 'workbench', 'workArea', null]) {
      expect(resolveContextMenuTarget(hit, null, assets), String(hit)).toBeNull()
      expect(resolveContextMenuTarget(hit, 'P-01', assets), String(hit)).toBe('P-01')
      expect(resolveContextMenuTarget(hit, 'target', assets), String(hit)).toBeNull()
    }
    // 没有任何资产时，只有传送带可操作。
    expect(resolveContextMenuTarget('conveyor', null, [])).toBe('conveyor')
    expect(resolveContextMenuTarget('P-01', null, [])).toBeNull()
  })

  it('左键 3–4 px 阈值：pointerdown 仅选中并进入 pending；移动超过阈值才 onDragStart + onDragMove', () => {
    expect(DRAG_START_THRESHOLD_PX).toBeGreaterThanOrEqual(3)
    expect(DRAG_START_THRESHOLD_PX).toBeLessThanOrEqual(4)
    const down = block(WORKCELL_SCENE_SOURCE, 'private handlePointerDown = (event: PointerEvent): void => {')
    expect(down).toContain('this.callbacks.onSelect?.(id)')
    expect(down).toContain('this.pendingDrag = { id, pointerId: event.pointerId, startX: event.clientX, startY: event.clientY }')
    expect(down).toContain('this.controls.enabled = false')
    expect(down).toContain('event.stopImmediatePropagation()')
    // 按下时不直接开始拖拽（只做能力检查，不调用回调）。
    expect(down).not.toContain('onDragStart?.(')
    expect(down).not.toContain('this.activePointerId = event.pointerId')

    const move = block(WORKCELL_SCENE_SOURCE, 'private handlePointerMove = (event: PointerEvent): void => {')
    expect(move).toContain('const pending = this.pendingDrag')
    expect(move).toContain('DRAG_START_THRESHOLD_PX')
    expect(move).toContain('this.pendingDrag = null')
    expect(move).toContain('this.activePointerId = event.pointerId')
    expect(move).toContain('const ray = this.rayFromEvent(event)')
    expect(move).toContain('this.callbacks.onDragStart?.(pending.id, ray)')
    expect(move).toContain('this.callbacks.onDragMove?.(ray)')
    expect(move.indexOf('DRAG_START_THRESHOLD_PX')).toBeLessThan(move.indexOf('onDragStart?.('))
    expect(move.indexOf('onDragStart?.(')).toBeLessThan(move.indexOf('onDragMove?.(ray)'))

    const end = block(WORKCELL_SCENE_SOURCE, 'private handlePointerEnd = (event: PointerEvent): void => {')
    const pendingAt = end.indexOf('if (pending && pending.pointerId === event.pointerId)')
    const activeAt = end.indexOf('if (this.activePointerId !== event.pointerId) return')
    expect(pendingAt).toBeGreaterThan(-1)
    expect(activeAt).toBeGreaterThan(pendingAt)
    const pendingBranch = end.slice(pendingAt, activeAt)
    // 未超过阈值：仅结束 pending，恢复控件；不触发 onDragStart / onDragEnd。
    expect(pendingBranch).toContain('this.pendingDrag = null')
    expect(pendingBranch).toContain('this.controls.enabled = true')
    expect(pendingBranch).toContain('return')
    expect(pendingBranch).not.toContain('onDragStart')
    expect(pendingBranch).not.toContain('onDragEnd')
    // 正式拖拽结束仍调用 onDragEnd。
    expect(end).toContain('this.callbacks.onDragEnd?.()')
  })
})

/* ------------------------------------------------------------------ 新 API / 机械臂切换 */

describe('WorkcellScene / WorkcellObjects 新 API 与机械臂切换', () => {
  it('WorkcellScene 暴露 setRobot / setLabelsVisible / setContainerCount / markShadowDirty', () => {
    expect(WORKCELL_SCENE_SOURCE).toContain('setRobot(robot: RobotDefinition): void {')
    expect(WORKCELL_SCENE_SOURCE).toContain('setLabelsVisible(visible: boolean): void {')
    expect(WORKCELL_SCENE_SOURCE).toContain('setContainerCount(count: number): void {')
    expect(WORKCELL_SCENE_SOURCE).toContain('markShadowDirty(): void {')
    // 兼容旧构造参数：robot 可选 / 新 options 均可选。
    expect(WORKCELL_SCENE_SOURCE).toContain('robot?: RobotDefinition')
    expect(WORKCELL_SCENE_SOURCE).toContain('labelsVisible?: boolean')
    expect(WORKCELL_SCENE_SOURCE).toContain('containerCount?: number')
  })

  it('setRobot 移除旧 rig、创建并挂载唯一新 rig、恢复显隐 / 遮罩 / 阴影', () => {
    const body = block(WORKCELL_SCENE_SOURCE, 'setRobot(robot: RobotDefinition): void {')
    expect(body).toContain('this.scene.remove(previous.root)')
    expect(body).toContain('disposeRigGeometries(previous.root)')
    expect(body).toContain('createRobotRig(this.materials, this.cell.robotBase, robot)')
    expect(body).toContain('this.scene.add(rig.root)')
    expect(body).toContain('this.robotRig = rig')
    expect(body).toContain('this.applyRobotVisibility(this.visibility)')
    expect(body).toContain('this.workcellObjects.setObjectVisibility(this.visibility)')
    expect(body).toContain('shouldShowSelectionOverlay(this.selectedId)')
    expect(body).toContain('this.markShadowDirty()')
    expect(body).not.toContain('Axes')
    // 唯一 rig：一次创建、一次挂载。
    expect(body.match(/createRobotRig\(/g)?.length).toBe(1)
    expect(body.match(/this\.scene\.add\(rig\.root\)/g)?.length).toBe(1)
    // 支持 3R / 6R / 6RW / 7R：按 robot.joints.length 安全恢复关节；不硬编码 6 关节。
    expect(body).toContain('this.lastJoints.length === robot.joints.length')
    expect(body).not.toContain('=== 6')
    expect(body).not.toContain('!== 6')
  })

  it('WorkcellObjects 暴露 setLabelsVisible / setObjectVisibility / setContainerCount', () => {
    for (const signature of [
      'setLabelsVisible(visible: boolean): void',
      'setObjectVisibility(visibility: Record<string, boolean>): void',
      'setContainerCount(count: number): void',
    ]) {
      expect(WORKCELL_OBJECTS_SOURCE).toContain(signature)
    }
    expect(WORKCELL_OBJECTS_SOURCE).toContain('setObjectVisibility(visibility: Record<string, boolean>): void {')
    expect(WORKCELL_OBJECTS_SOURCE).toContain('setLabelsVisible(visible: boolean): void {')
  })
})

/* ------------------------------------------------------------------ 场景对象接口一致性 */

describe('场景调用契约（现有 SimulationStage 兼容）', () => {
  it('保留旧方法签名，供当前 Vue 组件继续调用', () => {
    for (const signature of [
      'setWorkcell(cell: CellDefinition, assets: readonly AssetInstance[]): void {',
      'setAssets(assets: readonly AssetInstance[]): void {',
      'setRobotState(joints: readonly number[], aperture: number): void {',
      'setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {',
      'setInteractivity(selectedId: string | null, invalid: boolean, movableIds: readonly string[]): void {',
      'setVisibility(visibility: Record<string, boolean>): void {',
      'setTheme(_theme: ThemeName): void {',
      'setTrajectory(worldPoints: Vec3[]): void {',
      'setTrajectoryVisible(visible: boolean): void {',
      'setView(view: CameraView, immediate = false): void {',
      'dispose(): void {',
    ]) {
      expect(WORKCELL_SCENE_SOURCE, signature).toContain(signature)
    }
  })

  it('契约更新：setAxesVisible 已删除，新增 onContextMenu 回调（不保留兼容壳）', () => {
    expect(WORKCELL_SCENE_SOURCE).not.toContain('setAxesVisible')
    expect(WORKCELL_SCENE_SOURCE).toContain('onContextMenu?(payload: { id: string; x: number; y: number }): void')
  })
})
