import {
  CanvasTexture,
  DoubleSide,
  Group,
  Mesh,
  MeshBasicMaterial,
  MeshStandardMaterial,
  OctahedronGeometry,
  PlaneGeometry,
  RingGeometry,
  Vector3,
  type Material,
} from 'three'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { quatFromTuple } from '../simulation/math'
import {
  box,
  cableTube,
  cylinderAlong,
  cylinderY,
  mesh,
  roundedBox,
  torusAlong,
} from './primitives'
import {
  createBeltTexture,
  createHazardTexture,
  createLabelSprite,
  type SceneMaterials,
} from './sceneMaterials'

export interface WorkcellObjectTree {
  workbench: Group
  bin: Group
  conveyor: Group
  workpiece: Group
  obstacle: Group
  target: Group
  workArea: Group
}

export interface WorkcellObjects {
  root: Group
  groups: WorkcellObjectTree
  update(elapsed: number): void
  setTargetPose(worldPosition: Vec3, quaternion: Quat): void
  setWorkpiecePose(worldPosition: Vec3, quaternion: Quat): void
  dispose(): void
}

interface CellMaterials {
  benchTop: MeshStandardMaterial
  benchEdge: MeshStandardMaterial
  benchFrame: MeshStandardMaterial
  steel: MeshStandardMaterial
  joint: MeshStandardMaterial
  accent: MeshStandardMaterial
  rubber: MeshStandardMaterial
  bin: MeshStandardMaterial
  binInside: MeshStandardMaterial
  obstacle: MeshStandardMaterial
  workpiece: MeshStandardMaterial
  targetBasic: MeshBasicMaterial
  targetSoft: MeshBasicMaterial
  areaLine: MeshBasicMaterial
  areaFill: MeshStandardMaterial
}

function createCellMaterials(materials: SceneMaterials): CellMaterials {
  return {
    benchTop: materials.standard('benchTop', { metalness: 0.38, roughness: 0.56 }),
    benchEdge: materials.standard('benchEdge', { metalness: 0.72, roughness: 0.3 }),
    benchFrame: materials.standard('benchFrame', { metalness: 0.68, roughness: 0.4 }),
    steel: materials.standard('metal', { metalness: 0.86, roughness: 0.26 }),
    joint: materials.standard('robotJoint', { metalness: 0.72, roughness: 0.34 }),
    accent: materials.standard('robotAccent', { metalness: 0.35, roughness: 0.25 }, { role: 'robotAccent', intensity: 0.5 }),
    rubber: materials.standard('rubber', { metalness: 0.05, roughness: 0.88 }),
    bin: materials.standard('bin', { metalness: 0.22, roughness: 0.55 }),
    binInside: materials.standard('binInside', { metalness: 0.18, roughness: 0.74 }),
    obstacle: materials.standard('obstacle', { metalness: 0.42, roughness: 0.5 }),
    workpiece: materials.standard('workpiece', { metalness: 0.62, roughness: 0.24 }, { role: 'workpieceEmissive', intensity: 0.16 }),
    targetBasic: materials.basic('target', { transparent: true, opacity: 0.95, side: DoubleSide, depthWrite: false }),
    targetSoft: materials.basic('targetDim', { transparent: true, opacity: 0.72, side: DoubleSide, depthWrite: false }),
    areaLine: materials.basic('area', { transparent: true, opacity: 0.76, side: DoubleSide, depthWrite: false }),
    areaFill: materials.standard('areaFill', { metalness: 0, roughness: 0.95, transparent: true, opacity: 0.42, depthWrite: false }),
  }
}

export function createWorkcellObjects(materials: SceneMaterials, cell: CellDefinition): WorkcellObjects {
  const m = createCellMaterials(materials)
  const root = new Group()
  root.name = 'Workcell A-01'

  const workbench = new Group()
  workbench.name = 'Workbench'
  buildWorkbench(workbench, m, cell)
  root.add(workbench)

  const bin = new Group()
  bin.name = 'Material bin'
  buildBin(bin, m, cell)
  root.add(bin)

  const conveyor = new Group()
  conveyor.name = 'Conveyor'
  const beltTexture = buildConveyor(conveyor, m, materials, cell)
  root.add(conveyor)

  const workpiece = new Group()
  workpiece.name = 'Workpiece P-01'
  buildWorkpiece(workpiece, m, cell)
  root.add(workpiece)

  const obstacle = new Group()
  obstacle.name = 'Fixed obstacle'
  buildObstacle(obstacle, m, materials, cell)
  root.add(obstacle)

  const target = new Group()
  target.name = 'Place target'
  const targetRig = buildTarget(target, m, materials)
  root.add(target)

  const workArea = new Group()
  workArea.name = 'Work area A-01'
  buildWorkArea(workArea, m, materials, cell)
  root.add(workArea)

  return {
    root,
    groups: { workbench, bin, conveyor, workpiece, obstacle, target, workArea },
    setTargetPose(worldPosition: Vec3, quaternion: Quat): void {
      target.position.set(worldPosition[0], worldPosition[1], worldPosition[2])
      targetRig.updateOrientation(quaternion)
    },
    setWorkpiecePose(worldPosition: Vec3, quaternion: Quat): void {
      const q = quatFromTuple(quaternion)
      workpiece.position.set(worldPosition[0], worldPosition[1], worldPosition[2])
      workpiece.quaternion.copy(q)
    },
    update(elapsed: number): void {
      beltTexture.offset.x = -((elapsed * 0.06) % 1)
      targetRig.update(elapsed)
    },
    dispose(): void {
      root.traverse((object) => {
        const node = object as { geometry?: { dispose(): void }; material?: Material | Material[] }
        node.geometry?.dispose()
        const materialsToDispose = Array.isArray(node.material) ? node.material : node.material ? [node.material] : []
        materialsToDispose.forEach((mat) => {
          const mapped = mat as Material & { map?: { dispose(): void } }
          mapped.map?.dispose()
          mat.dispose()
        })
      })
      beltTexture.dispose()
    },
  }
}

function buildWorkbench(group: Group, m: CellMaterials, cell: CellDefinition): void {
  const { centerX, topSize, thickness, topY } = cell.workbench
  const [topWidth, , topDepth] = topSize
  const slabCenterY = topY - thickness / 2
  group.add(roundedBox(topWidth, thickness, topDepth, 0.018, m.benchTop, [centerX, slabCenterY, 0]))
  group.add(roundedBox(topWidth - 0.12, 0.036, topDepth - 0.14, 0.01, m.benchFrame, [centerX, slabCenterY - thickness / 2 - 0.018, 0]))

  // 前沿金属包边、四个台面紧固件与右侧工具柜，形成有层次的工业工作台。
  group.add(roundedBox(topWidth - 0.01, 0.024, 0.022, 0.006, m.benchEdge, [centerX, topY - 0.033, topDepth / 2 + 0.002]))
  group.add(roundedBox(0.26, 0.014, 0.025, 0.004, m.accent, [centerX - 1.02, topY - 0.032, topDepth / 2 + 0.005]))
  for (const x of [centerX - topWidth / 2 + 0.1, centerX + topWidth / 2 - 0.1]) {
    for (const z of [-topDepth / 2 + 0.09, topDepth / 2 - 0.09]) {
      group.add(cylinderY(0.012, 0.012, 0.007, m.steel, [x, topY + 0.003, z], 16))
    }
  }

  const legXs = [centerX - topWidth / 2 + 0.14, centerX, centerX + topWidth / 2 - 0.14]
  const legZs = [-topDepth / 2 + 0.13, topDepth / 2 - 0.13]
  for (const x of legXs) {
    for (const z of legZs) {
      const leg = roundedBox(0.074, 0.694, 0.074, 0.014, m.benchFrame, [x, 0.375, z])
      group.add(leg)
      group.add(roundedBox(0.13, 0.026, 0.13, 0.007, m.joint, [x, 0.015, z]))
      group.add(cylinderY(0.026, 0.026, 0.03, m.steel, [x, 0.042, z], 20))
      group.add(box(0.006, 0.48, 0.006, m.benchEdge, [x + 0.039, 0.37, z + 0.039]))
    }
  }
  for (const z of legZs) {
    group.add(roundedBox(topWidth - 0.25, 0.045, 0.045, 0.008, m.benchFrame, [centerX, 0.19, z]))
    group.add(roundedBox(topWidth - 0.25, 0.04, 0.04, 0.008, m.benchFrame, [centerX, 0.63, z]))
  }
  for (const x of [legXs[0], legXs[2]]) {
    group.add(roundedBox(0.045, 0.04, topDepth - 0.25, 0.008, m.benchFrame, [x, 0.63, 0]))
    group.add(roundedBox(0.04, 0.045, topDepth - 0.25, 0.008, m.benchFrame, [x, 0.19, 0]))
  }

  // 台下工具柜。
  const cabinetX = 0.73
  group.add(roundedBox(0.76, 0.48, 0.56, 0.022, m.benchFrame, [cabinetX, 0.495, 0.02]))
  group.add(roundedBox(0.77, 0.022, 0.57, 0.008, m.benchTop, [cabinetX, 0.745, 0.02]))
  for (let index = 0; index < 3; index += 1) {
    const y = 0.64 - index * 0.15
    group.add(roundedBox(0.7, 0.128, 0.022, 0.008, m.benchTop, [cabinetX, y, 0.303]))
    group.add(roundedBox(0.2, 0.018, 0.018, 0.005, m.steel, [cabinetX, y + 0.027, 0.326]))
    group.add(cylinderY(0.007, 0.007, 0.012, m.accent, [cabinetX - 0.28, y + 0.035, 0.32], 12))
  }

  // 抬高机器人基座的安装柱，使工作台面与连杆在取件构型下保持间隙。
  const pedestalX = cell.robotBase[0]
  const pedestalZ = cell.robotBase[2]
  const baseY = topY
  const targetTop = cell.robotBase[1]
  group.add(roundedBox(0.43, 0.024, 0.43, 0.009, m.benchFrame, [pedestalX, baseY + 0.012, pedestalZ]))
  group.add(roundedBox(0.25, targetTop - baseY - 0.048, 0.25, 0.024, m.benchFrame, [pedestalX, (baseY + 0.024 + targetTop - 0.022) / 2, pedestalZ]))
  group.add(roundedBox(0.4, 0.024, 0.4, 0.008, m.benchEdge, [pedestalX, targetTop - 0.012, pedestalZ]))
  group.add(roundedBox(0.14, 0.012, 0.008, 0.003, m.accent, [pedestalX, baseY + 0.1, pedestalZ + 0.13]))
  for (const side of [-1, 1]) {
    group.add(roundedBox(0.012, 0.09, 0.1, 0.004, m.joint, [pedestalX + side * 0.126, baseY + 0.09, pedestalZ]))
  }
}

function buildBin(group: Group, m: CellMaterials, cell: CellDefinition): void {
  const [outerWidth, height, outerDepth] = cell.bin.outer
  const wall = cell.bin.wall
  const floor = cell.bin.floor
  group.position.set(cell.bin.position[0], cell.bin.position[1], cell.bin.position[2])

  group.add(roundedBox(outerWidth, floor, outerDepth, 0.007, m.joint, [0, floor / 2, 0]))
  const innerFace = roundedBox(outerWidth - wall * 2 - 0.008, 0.003, outerDepth - wall * 2 - 0.008, 0.002, m.binInside, [0, floor + 0.0015, 0], false, true)
  group.add(innerFace)
  for (const side of [-1, 1]) {
    group.add(roundedBox(outerWidth, height, wall, 0.0035, m.bin, [0, height / 2, side * (outerDepth / 2 - wall / 2)]))
    group.add(roundedBox(outerWidth + 0.008, 0.007, wall + 0.012, 0.003, m.benchEdge, [0, height - 0.002, side * (outerDepth / 2 - wall / 2)]))
    group.add(roundedBox(wall, height, outerDepth - wall * 2, 0.0035, m.bin, [side * (outerWidth / 2 - wall / 2), height / 2, 0]))
    group.add(roundedBox(wall + 0.012, 0.007, outerDepth - wall * 2 + 0.008, 0.003, m.benchEdge, [side * (outerWidth / 2 - wall / 2), height - 0.002, 0]))
    // 侧壁提手与识别条。
    group.add(roundedBox(0.018, 0.025, 0.118, 0.007, m.joint, [side * (outerWidth / 2 + 0.006), height * 0.58, 0]))
    group.add(box(0.004, 0.008, 0.07, m.accent, [side * (outerWidth / 2 + 0.017), height * 0.58, 0]))
    for (const z of [-outerDepth / 2 + 0.045, outerDepth / 2 - 0.045]) {
      group.add(roundedBox(0.022, 0.03, 0.02, 0.005, m.benchEdge, [side * (outerWidth / 2 - wall / 2), height + 0.008, z]))
    }
  }
  // 内壁的定位刻线（仅视觉，不改变工件静止高度）。
  const lineMaterial = m.targetSoft
  const crossA = box(0.12, 0.002, 0.003, lineMaterial, [0, floor + 0.004, 0], false, false)
  const crossB = box(0.003, 0.002, 0.12, lineMaterial, [0, floor + 0.004, 0], false, false)
  group.add(crossA, crossB)
}

function buildConveyor(
  group: Group,
  m: CellMaterials,
  materials: SceneMaterials,
  cell: CellDefinition,
): CanvasTexture {
  const { startX, endX, centerZ, width, beltTopY } = cell.conveyor
  const length = endX - startX
  const centerX = (startX + endX) / 2
  group.position.set(0, 0, centerZ)

  const railZ = width / 2 - 0.02
  const beltWidth = width - 0.075
  const beltThickness = 0.026
  const beltCenterY = beltTopY - beltThickness / 2
  const railHeight = 0.094
  const railCenterY = beltTopY + 0.02 - railHeight / 2

  const beltTexture = createBeltTexture(materials)
  const beltMaterial = new MeshStandardMaterial({
    map: beltTexture,
    color: '#ffffff',
    metalness: 0.08,
    roughness: 0.84,
  })
  const belt = box(length - 0.04, beltThickness, beltWidth, beltMaterial, [centerX, beltCenterY, 0], false, true)
  group.add(belt)

  for (const side of [-1, 1]) {
    group.add(roundedBox(length + 0.06, railHeight, 0.04, 0.012, m.benchEdge, [centerX, railCenterY, side * railZ]))
    group.add(box(length - 0.16, 0.007, 0.004, m.accent, [centerX, beltTopY - 0.013, side * (railZ + 0.022)]))
    group.add(roundedBox(length - 0.12, 0.008, 0.008, 0.003, m.joint, [centerX, beltTopY + 0.016, side * (railZ + 0.022)]))
    for (const x of [startX + 0.11, endX - 0.11]) {
      group.add(cylinderY(0.008, 0.008, 0.007, m.steel, [x, beltTopY + 0.022, side * railZ], 12))
    }
    for (const x of [startX + 0.13, centerX, endX - 0.13]) {
      group.add(roundedBox(0.085, 0.022, 0.07, 0.007, m.joint, [x, 0.791, side * railZ]))
    }
  }

  for (const x of [startX + 0.025, endX - 0.025]) {
    group.add(cylinderAlong(0.046, 0.046, width - 0.09, 'z', m.steel, [x, beltTopY - 0.046, 0]))
  }
  for (const x of [centerX - 0.42, centerX, centerX + 0.42]) {
    group.add(box(0.04, 0.022, beltWidth, m.benchFrame, [x, beltTopY - 0.057, 0]))
  }

  // 末端驱动电机与侧面走线。
  group.add(roundedBox(0.13, 0.14, 0.115, 0.016, m.joint, [endX + 0.055, 0.838, -railZ - 0.038]))
  group.add(cylinderAlong(0.056, 0.056, 0.105, 'z', m.steel, [endX + 0.055, 0.838, -railZ - 0.112]))
  group.add(cylinderAlong(0.024, 0.024, 0.016, 'z', m.accent, [endX + 0.055, 0.838, -railZ - 0.172], 24))
  for (const x of [endX + 0.02, endX + 0.09]) {
    group.add(roundedBox(0.012, 0.11, 0.07, 0.006, m.benchFrame, [x, 0.836, -railZ - 0.04]))
  }
  group.add(
    cableTube(
      [
        [endX + 0.055, 0.897, -railZ - 0.08],
        [endX - 0.02, 0.916, -railZ - 0.06],
        [endX - 0.16, 0.92, -railZ - 0.027],
      ],
      0.008,
      m.rubber,
    ),
  )

  // 目标工位旁边的光电传感器（视觉提示，不参与核心计算）。
  const sensorX = cell.target.position[0]
  group.add(roundedBox(0.032, 0.072, 0.03, 0.007, m.joint, [sensorX, beltTopY + 0.026, railZ + 0.03]))
  group.add(box(0.012, 0.009, 0.005, m.accent, [sensorX, beltTopY + 0.048, railZ + 0.048]))
  group.add(roundedBox(0.014, 0.018, 0.04, 0.004, m.steel, [sensorX, beltTopY + 0.064, railZ + 0.027]))

  const label = createLabelSprite(materials, 'C-01 / OUTFEED', { width: 0.5, role: 'labelMuted' })
  label.position.set(centerX + 0.44, 0.995, -0.045)
  group.add(label)

  return beltTexture
}

function buildWorkpiece(group: Group, m: CellMaterials, cell: CellDefinition): void {
  const size = cell.workpiece.size
  group.add(roundedBox(size, size, size, 0.0065, m.workpiece, [0, 0, 0]))
  group.add(roundedBox(size * 0.48, 0.0028, size * 0.48, 0.0015, m.joint, [0, size / 2 + 0.0007, 0], false, false))
  group.add(box(size * 0.3, 0.0022, size * 0.055, m.accent, [0, size / 2 + 0.0027, 0], false, false))
  group.add(box(size * 0.055, 0.0022, size * 0.22, m.accent, [0, size / 2 + 0.0027, 0], false, false))
  for (const side of [-1, 1]) {
    group.add(box(size * 0.22, 0.004, 0.002, m.accent, [0, 0.008, side * (size / 2 + 0.001)], false, false))
  }
}

function buildObstacle(
  group: Group,
  m: CellMaterials,
  materials: SceneMaterials,
  cell: CellDefinition,
): void {
  const [width, height, depth] = cell.obstacle.size
  group.position.set(cell.obstacle.position[0], cell.tableTopY, cell.obstacle.position[2])

  const hazardTexture = createHazardTexture(materials)
  const hazardMaterial = new MeshStandardMaterial({
    map: hazardTexture,
    roughness: 0.58,
    metalness: 0.18,
    color: '#ffffff',
  })

  group.add(roundedBox(width + 0.03, 0.024, depth + 0.028, 0.006, m.joint, [0, 0.012, 0]))
  group.add(roundedBox(width - 0.012, height * 0.66, depth - 0.012, 0.018, m.obstacle, [0, 0.086, 0]))
  group.add(roundedBox(width + 0.002, 0.034, depth + 0.004, 0.005, hazardMaterial, [0, 0.165, 0]))
  group.add(roundedBox(width + 0.012, 0.014, depth + 0.012, 0.005, m.benchEdge, [0, 0.189, 0]))
  group.add(torusAlong(0.022, 0.0055, 'z', m.steel, [0, 0.212, 0]))
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      group.add(cylinderY(0.006, 0.006, 0.007, m.steel, [sx * (width / 2 - 0.035), 0.199, sz * (depth / 2 - 0.035)], 12))
      group.add(roundedBox(0.028, 0.032, 0.012, 0.005, m.joint, [sx * (width / 2 - 0.026), 0.094, sz * (depth / 2 + 0.003)]))
    }
  }
  group.add(box(0.008, 0.084, 0.004, m.joint, [0, 0.087, depth / 2 - 0.004]))
  const label = createLabelSprite(materials, 'O-01 / FIXED', { width: 0.4, role: 'labelMuted' })
  label.position.set(0, 0.33, 0.01)
  group.add(label)
}

interface TargetRig {
  updateOrientation(quaternion: Quat): void
  update(elapsed: number): void
}

function buildTarget(group: Group, m: CellMaterials, materials: SceneMaterials): TargetRig {
  const pulse = new Group()
  group.add(pulse)

  pulse.add(mesh(new RingGeometry(0.049, 0.056, 64), m.targetBasic, [0, 0.003, 0], [-Math.PI / 2, 0, 0], false, false))
  for (let index = 0; index < 4; index += 1) {
    const arc = Math.PI / 2 - 0.34
    const start = index * (Math.PI / 2) + 0.17
    const geometry = new RingGeometry(0.066, 0.069, 14, 1, start, arc)
    pulse.add(mesh(geometry, m.targetSoft, [0, 0.003, 0], [-Math.PI / 2, 0, 0], false, false))
  }
  for (const [dx, dz] of [
    [0.032, 0],
    [-0.032, 0],
    [0, 0.032],
    [0, -0.032],
  ]) {
    pulse.add(box(0.016, 0.002, 0.003, m.targetBasic, [dx, 0.004, dz], false, false))
    pulse.add(box(0.003, 0.002, 0.016, m.targetBasic, [dx, 0.004, dz], false, false))
  }
  pulse.add(cylinderY(0.0017, 0.0017, 0.088, m.targetSoft, [0, 0.046, 0], 8))
  const beacon = mesh(new OctahedronGeometry(0.012, 0), m.targetBasic, [0, 0.1, 0], [0, 0, 0], false, false)
  pulse.add(beacon)

  const jawMarkers: Mesh[] = []
  for (let index = 0; index < 2; index += 1) {
    const marker = box(0.006, 0.002, 0.03, m.targetSoft, [0, 0.005, 0], false, false)
    group.add(marker)
    jawMarkers.push(marker)
  }

  const label = createLabelSprite(materials, 'T-01 / TARGET', { width: 0.4, role: 'label' })
  // 标签放在目标右上方（世界 +X），避免在默认轴测/俯视视角下遮住料箱或工件。
  label.position.set(0.3, 0.085, 0)
  group.add(label)

  return {
    updateOrientation(quaternion: Quat): void {
      const axis = new Vector3(0, 0, 1).applyQuaternion(quatFromTuple(quaternion))
      let x = axis.x
      let z = axis.z
      const length = Math.hypot(x, z)
      if (length < 1e-4) {
        x = 0
        z = 1
      } else {
        x /= length
        z /= length
      }
      jawMarkers.forEach((marker, index) => {
        const sign = index === 0 ? 1 : -1
        marker.position.set(sign * x * 0.078, 0.005, sign * z * 0.078)
        marker.rotation.y = Math.atan2(x, z)
      })
    },
    update(elapsed: number): void {
      const scale = 1 + 0.035 * Math.sin(elapsed * 2.4)
      pulse.scale.setScalar(scale)
      beacon.rotation.y = elapsed * 0.8
    },
  }
}

function buildWorkArea(
  group: Group,
  m: CellMaterials,
  materials: SceneMaterials,
  cell: CellDefinition,
): void {
  const { minX, maxX, minZ, maxZ } = cell.workArea
  const centerX = (minX + maxX) / 2
  const centerZ = (minZ + maxZ) / 2
  const width = maxX - minX
  const depth = maxZ - minZ

  const fill = mesh(new PlaneGeometry(width - 0.05, depth - 0.05), m.areaFill, [centerX, 0.001, centerZ], [-Math.PI / 2, 0, 0], false, false)
  fill.renderOrder = 0
  group.add(fill)

  group.add(box(width, 0.0015, 0.008, m.areaLine, [centerX, 0.006, minZ], false, false))
  group.add(box(width, 0.0015, 0.008, m.areaLine, [centerX, 0.006, maxZ], false, false))
  group.add(box(0.008, 0.0015, depth, m.areaLine, [minX, 0.006, centerZ], false, false))
  group.add(box(0.008, 0.0015, depth, m.areaLine, [maxX, 0.006, centerZ], false, false))

  const bracketLength = 0.3
  const bracketThickness = 0.03
  for (const sx of [-1, 1]) {
    for (const sz of [-1, 1]) {
      const cornerX = sx > 0 ? maxX : minX
      const cornerZ = sz > 0 ? maxZ : minZ
      group.add(box(bracketLength, 0.002, bracketThickness, m.areaLine, [cornerX - sx * bracketLength / 2, 0.008, cornerZ - sz * bracketThickness / 2], false, false))
      group.add(box(bracketThickness, 0.002, bracketLength, m.areaLine, [cornerX - sx * bracketThickness / 2, 0.008, cornerZ - sz * bracketLength / 2], false, false))
    }
  }
  for (let x = minX + 0.4; x < maxX - 0.2; x += 0.4) {
    group.add(box(0.007, 0.0015, 0.045, m.targetSoft, [x, 0.006, minZ + 0.035], false, false))
    group.add(box(0.007, 0.0015, 0.045, m.targetSoft, [x, 0.006, maxZ - 0.035], false, false))
  }
  for (let z = minZ + 0.35; z < maxZ - 0.2; z += 0.4) {
    group.add(box(0.045, 0.0015, 0.007, m.targetSoft, [minX + 0.035, 0.006, z], false, false))
    group.add(box(0.045, 0.0015, 0.007, m.targetSoft, [maxX - 0.035, 0.006, z], false, false))
  }

  const label = createLabelSprite(materials, 'SAFE WORK ENVELOPE / A-01', { width: 0.9, role: 'labelMuted', panel: false })
  label.position.set(minX + 0.86, 0.14, maxZ - 0.13)
  group.add(label)
}
