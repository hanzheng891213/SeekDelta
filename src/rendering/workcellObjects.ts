import {
  CanvasTexture,
  DoubleSide,
  Group,
  MeshBasicMaterial,
  MeshStandardMaterial,
  OctahedronGeometry,
  PlaneGeometry,
  RingGeometry,
  type Material,
  type Object3D,
} from 'three'
import {
  assetDefinition,
  type AssetDefinition,
  type AssetInstance,
} from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { quatFromTuple } from '../simulation/math'
import {
  box,
  cableTube,
  cylinderAlong,
  cylinderY,
  extrudeProfile,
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
  target: Group
  workArea: Group
}

export interface WorkcellObjects {
  root: Group
  groups: WorkcellObjectTree
  update(elapsed: number): void
  setCell(cell: CellDefinition, assets: readonly AssetInstance[]): void
  setAssets(assets: readonly AssetInstance[]): void
  setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void
  getAssetGroup(id: string): Group | undefined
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
  workpieceAlt: MeshStandardMaterial
  workpieceWarm: MeshStandardMaterial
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
    workpieceAlt: materials.standard('assetAlt', { metalness: 0.56, roughness: 0.28 }, { role: 'assetAlt', intensity: 0.12 }),
    workpieceWarm: materials.standard('assetWarm', { metalness: 0.44, roughness: 0.34 }, { role: 'assetWarm', intensity: 0.1 }),
    targetBasic: materials.basic('target', { transparent: true, opacity: 0.95, side: DoubleSide, depthWrite: false }),
    targetSoft: materials.basic('targetDim', { transparent: true, opacity: 0.72, side: DoubleSide, depthWrite: false }),
    areaLine: materials.basic('area', { transparent: true, opacity: 0.76, side: DoubleSide, depthWrite: false }),
    areaFill: materials.standard('areaFill', { metalness: 0, roughness: 0.95, transparent: true, opacity: 0.42, depthWrite: false }),
  }
}

function disposeNode(node: Object3D): void {
  node.traverse((object) => {
    const entry = object as Object3D & {
      geometry?: { dispose(): void }
      material?: Material | Material[]
      isSprite?: boolean
      userData: { disposeRefresh?: () => void }
    }
    entry.geometry?.dispose()
    if (entry.isSprite) {
      entry.userData.disposeRefresh?.()
      const materials = Array.isArray(entry.material) ? entry.material : entry.material ? [entry.material] : []
      for (const material of materials) {
        const mapped = material as Material & { map?: { dispose(): void } }
        mapped.map?.dispose()
        material.dispose()
      }
    }
  })
}

function clearGroup(group: Group): void {
  for (const child of [...group.children]) {
    group.remove(child)
    disposeNode(child)
  }
}

export function createWorkcellObjects(materials: SceneMaterials, initialCell: CellDefinition): WorkcellObjects {
  const m = createCellMaterials(materials)
  const root = new Group()
  root.name = 'Workcell A-01'
  let cell = initialCell

  const workbench = new Group()
  workbench.name = 'Workbench'
  root.add(workbench)

  const bin = new Group()
  bin.name = 'Material bin'
  buildBin(bin, m, cell)
  root.add(bin)

  const conveyor = new Group()
  conveyor.name = 'Conveyor'
  const beltTexture = buildConveyor(conveyor, m, materials, cell)
  root.add(conveyor)

  const hazardTexture = createHazardTexture(materials)
  const hazardMaterial = materials.standard('white', {
    map: hazardTexture,
    roughness: 0.58,
    metalness: 0.18,
  })

  const target = new Group()
  target.name = 'Place target'
  const targetRig = buildTarget(target, m, materials)
  root.add(target)

  const workArea = new Group()
  workArea.name = 'Work area A-01'
  root.add(workArea)

  const assetRoot = new Group()
  assetRoot.name = 'Movable assets'
  root.add(assetRoot)
  let assetSignature = ''
  const assetGroups = new Map<string, Group>()

  function rebuildCellGeometry(): void {
    clearGroup(workbench)
    buildWorkbench(workbench, m, cell)
    clearGroup(workArea)
    buildWorkArea(workArea, m, materials, cell)
  }

  function rebuildAssets(assets: readonly AssetInstance[]): void {
    clearGroup(assetRoot)
    assetGroups.clear()
    for (const asset of assets) {
      const group = new Group()
      group.name = `${asset.category === 'workpiece' ? 'Workpiece' : 'Obstacle'} ${asset.code}`
      group.userData.selectableId = asset.id
      const definition = assetDefinition(asset.kind)
      if (asset.category === 'workpiece') {
        buildWorkpiece(group, m, definition)
      } else {
        buildObstacle(group, m, materials, hazardMaterial, definition, asset.code)
      }
      group.position.set(asset.position[0], asset.position[1], asset.position[2])
      group.quaternion.copy(quatFromTuple(asset.quaternion))
      assetRoot.add(group)
      assetGroups.set(asset.id, group)
    }
    assetSignature = assets.map((asset) => `${asset.id}:${asset.kind}`).join('|')
  }

  function applyAssetPoses(assets: readonly AssetInstance[]): void {
    const signature = assets.map((asset) => `${asset.id}:${asset.kind}`).join('|')
    if (signature !== assetSignature) rebuildAssets(assets)
    for (const asset of assets) {
      const group = assetGroups.get(asset.id)
      if (!group) continue
      group.position.set(asset.position[0], asset.position[1], asset.position[2])
      group.quaternion.copy(quatFromTuple(asset.quaternion))
    }
  }

  rebuildCellGeometry()

  return {
    root,
    groups: { workbench, bin, conveyor, target, workArea },
    update(elapsed: number): void {
      beltTexture.offset.x = -((elapsed * 0.06) % 1)
      targetRig.update(elapsed)
    },
    setCell(nextCell: CellDefinition, assets: readonly AssetInstance[]): void {
      cell = nextCell
      rebuildCellGeometry()
      applyAssetPoses(assets)
    },
    setAssets(assets: readonly AssetInstance[]): void {
      applyAssetPoses(assets)
    },
    setTargetPose(worldPosition: Vec3, quaternion: Quat, supportHalfHeight: number): void {
      target.position.set(worldPosition[0], worldPosition[1], worldPosition[2])
      targetRig.setPose(quaternion, supportHalfHeight)
    },
    getAssetGroup(id: string): Group | undefined {
      return assetGroups.get(id)
    },
    dispose(): void {
      disposeNode(root)
      beltTexture.dispose()
      hazardTexture.dispose()
    },
  }
}

function buildWorkbench(group: Group, m: CellMaterials, cell: CellDefinition): void {
  const { centerX, topSize, thickness, topY } = cell.workbench
  const [topWidth, , topDepth] = topSize
  const slabCenterY = topY - thickness / 2
  group.add(roundedBox(topWidth, thickness, topDepth, 0.018, m.benchTop, [centerX, slabCenterY, 0]))
  group.add(roundedBox(topWidth - 0.12, 0.036, topDepth - 0.14, 0.01, m.benchFrame, [centerX, slabCenterY - thickness / 2 - 0.018, 0]))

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
      group.add(roundedBox(0.074, 0.694, 0.074, 0.014, m.benchFrame, [x, 0.375, z]))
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

  const cabinetX = 0.73
  group.add(roundedBox(0.76, 0.48, 0.56, 0.022, m.benchFrame, [cabinetX, 0.495, 0.02]))
  group.add(roundedBox(0.77, 0.022, 0.57, 0.008, m.benchTop, [cabinetX, 0.745, 0.02]))
  for (let index = 0; index < 3; index += 1) {
    const y = 0.64 - index * 0.15
    group.add(roundedBox(0.7, 0.128, 0.022, 0.008, m.benchTop, [cabinetX, y, 0.303]))
    group.add(roundedBox(0.2, 0.018, 0.018, 0.005, m.steel, [cabinetX, y + 0.027, 0.326]))
    group.add(cylinderY(0.007, 0.007, 0.012, m.accent, [cabinetX - 0.28, y + 0.035, 0.32], 12))
  }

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
  // 内底衬板顶面与碰撞体 / 工件静止高度使用同一 floor 值，避免旧的 3 mm 嵌入。
  const liner = roundedBox(outerWidth - wall * 2 - 0.008, 0.002, outerDepth - wall * 2 - 0.008, 0.001, m.binInside, [0, floor - 0.001, 0], false, true)
  group.add(liner)
  for (const side of [-1, 1]) {
    group.add(roundedBox(outerWidth, height, wall, 0.0035, m.bin, [0, height / 2, side * (outerDepth / 2 - wall / 2)]))
    group.add(roundedBox(outerWidth + 0.008, 0.007, wall + 0.012, 0.003, m.benchEdge, [0, height - 0.002, side * (outerDepth / 2 - wall / 2)]))
    group.add(roundedBox(wall, height, outerDepth - wall * 2, 0.0035, m.bin, [side * (outerWidth / 2 - wall / 2), height / 2, 0]))
    group.add(roundedBox(wall + 0.012, 0.007, outerDepth - wall * 2 + 0.008, 0.003, m.benchEdge, [side * (outerWidth / 2 - wall / 2), height - 0.002, 0]))
    group.add(roundedBox(0.018, 0.025, 0.118, 0.007, m.joint, [side * (outerWidth / 2 + 0.006), height * 0.58, 0]))
    group.add(box(0.004, 0.008, 0.07, m.accent, [side * (outerWidth / 2 + 0.017), height * 0.58, 0]))
    for (const z of [-outerDepth / 2 + 0.045, outerDepth / 2 - 0.045]) {
      group.add(roundedBox(0.022, 0.03, 0.02, 0.005, m.benchEdge, [side * (outerWidth / 2 - wall / 2), height + 0.008, z]))
    }
  }
  const crossA = box(0.12, 0.001, 0.003, m.targetSoft, [0, floor + 0.0008, 0], false, false)
  const crossB = box(0.003, 0.001, 0.12, m.targetSoft, [0, floor + 0.0008, 0], false, false)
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
  const beltMaterial = materials.standard('white', {
    map: beltTexture,
    metalness: 0.08,
    roughness: 0.84,
  })
  group.add(box(length - 0.04, beltThickness, beltWidth, beltMaterial, [centerX, beltCenterY, 0], false, true))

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

  const label = createLabelSprite(materials, 'C-01 / OUTFEED', { width: 0.5, role: 'labelMuted' })
  label.position.set(centerX + 0.44, 0.995, -0.045)
  group.add(label)
  return beltTexture
}

function buildWorkpiece(group: Group, m: CellMaterials, definition: AssetDefinition): void {
  const [w, h, d] = definition.dims
  const body =
    definition.tone === 'alt' ? m.workpieceAlt : definition.tone === 'warm' ? m.workpieceWarm : m.workpiece

  if (definition.shape === 'cylinder') {
    const radius = (w / 2) * 0.96
    group.add(cylinderY(radius, radius, h * 0.97, body, [0, 0, 0], 36))
    group.add(torusAlong(radius * 0.97, 0.0025, 'y', m.joint, [0, h * 0.475, 0], 8, 36))
    group.add(cylinderY(radius * 0.38, radius * 0.38, 0.003, m.joint, [0, h * 0.488, 0], 24))
    group.add(box(w * 0.46, 0.0016, d * 0.09, m.accent, [0, h * 0.492, 0], false, false))
    group.add(box(w * 0.09, 0.0016, d * 0.46, m.accent, [0, h * 0.492, 0], false, false))
  } else if (definition.shape === 'prism') {
    const points: Array<[number, number]> = [
      [-w * 0.46, -h * 0.46],
      [w * 0.46, -h * 0.46],
      [0, h * 0.46],
    ]
    group.add(extrudeProfile(points, d * 0.9, 0.0015, body))
    group.add(box(w * 0.11, h * 0.36, 0.003, m.accent, [0, -h * 0.15, d * 0.453], false, false))
    group.add(box(w * 0.24, 0.002, 0.003, m.joint, [0, -h * 0.28, d * 0.454], false, false))
  } else {
    const radius = Math.min(0.0065, Math.min(w, h, d) * 0.18)
    group.add(roundedBox(w * 0.96, h * 0.96, d * 0.96, radius, body, [0, 0, 0]))
    const topY = h * 0.48
    const plateW = Math.min(w * 0.38, 0.042)
    const plateD = Math.min(d * 0.38, 0.025)
    group.add(roundedBox(plateW, 0.0022, plateD, 0.001, m.joint, [0, topY + 0.001, 0], false, false))
    group.add(box(w * 0.28, 0.0018, Math.max(0.003, d * 0.055), m.accent, [0, topY + 0.0026, 0], false, false))
    group.add(box(Math.max(0.003, w * 0.055), 0.0018, d * 0.24, m.accent, [0, topY + 0.0026, 0], false, false))
    group.add(box(w * 0.2, Math.max(0.003, h * 0.1), 0.002, m.accent, [0, -h * 0.05, d * 0.481], false, false))
  }
}

function buildObstacle(
  group: Group,
  m: CellMaterials,
  materials: SceneMaterials,
  hazardMaterial: MeshStandardMaterial,
  definition: AssetDefinition,
  code: string,
): void {
  const [w, h, d] = definition.dims
  const baseH = Math.min(0.022, h * 0.16)
  const capH = Math.min(0.018, h * 0.09)
  const bandH = Math.min(0.042, h * 0.22)
  const bodyH = Math.max(0.01, h - baseH - capH)
  const bodyBottom = -h / 2 + baseH

  group.add(roundedBox(w, baseH, d, Math.min(0.006, baseH / 3), m.joint, [0, -h / 2 + baseH / 2, 0]))
  group.add(
    roundedBox(w - 0.012, bodyH, d - 0.012, Math.min(0.014, Math.min(w, d) * 0.08), m.obstacle, [0, bodyBottom + bodyH / 2, 0]),
  )
  const bandY = h / 2 - capH - bandH / 2
  group.add(roundedBox(w - 0.001, bandH, d - 0.001, 0.003, hazardMaterial, [0, bandY, 0]))
  group.add(roundedBox(w - 0.018, capH, d - 0.018, 0.004, m.benchEdge, [0, h / 2 - capH / 2, 0]))
  if (w > 0.16 && d > 0.07) {
    for (const sx of [-1, 1]) {
      for (const sz of [-1, 1]) {
        group.add(
          roundedBox(
            0.016,
            0.012,
            Math.min(0.01, d * 0.12),
            0.003,
            m.steel,
            [sx * (w / 2 - 0.028), h / 2 - capH - 0.004, sz * (d / 2 - 0.004)],
          ),
        )
      }
    }
  }
  const label = createLabelSprite(materials, `${code} / OBSTACLE`, { width: Math.max(0.32, Math.min(0.48, w * 1.5)), role: 'labelMuted' })
  label.position.set(0, h / 2 + 0.075, 0)
  group.add(label)
}

interface TargetRig {
  setPose(quaternion: Quat, supportHalfHeight: number): void
  update(elapsed: number): void
}

function buildTarget(group: Group, m: CellMaterials, materials: SceneMaterials): TargetRig {
  const marker = new Group()
  group.add(marker)

  const pulse = new Group()
  marker.add(pulse)
  pulse.add(mesh(new RingGeometry(0.068, 0.074, 64), m.targetBasic, [0, 0.002, 0], [-Math.PI / 2, 0, 0], false, false))
  for (let index = 0; index < 4; index += 1) {
    const arc = Math.PI / 2 - 0.36
    const start = index * (Math.PI / 2) + 0.18
    pulse.add(mesh(new RingGeometry(0.081, 0.085, 14, 1, start, arc), m.targetSoft, [0, 0.002, 0], [-Math.PI / 2, 0, 0], false, false))
  }
  for (const [dx, dz] of [
    [0.091, 0],
    [-0.091, 0],
    [0, 0.091],
    [0, -0.091],
  ]) {
    pulse.add(box(0.012, 0.002, 0.003, m.targetBasic, [dx, 0.003, dz], false, false))
    pulse.add(box(0.003, 0.002, 0.012, m.targetBasic, [dx, 0.003, dz], false, false))
  }
  // 信标柱位于目标占地半径之外，避免旧版光柱与光柱内部工件发生穿插。
  pulse.add(cylinderY(0.0017, 0.0017, 0.084, m.targetSoft, [0.091, 0.043, 0], 8))
  const beacon = mesh(new OctahedronGeometry(0.011, 0), m.targetBasic, [0.091, 0.097, 0], [0, 0, 0], false, false)
  pulse.add(beacon)

  const axisA = mesh(new PlaneGeometry(0.057, 0.004), m.targetSoft, [0, 0.002, 0.082], [-Math.PI / 2, 0, 0], false, false)
  const axisB = mesh(new PlaneGeometry(0.057, 0.004), m.targetSoft, [0, 0.002, -0.082], [-Math.PI / 2, 0, 0], false, false)
  pulse.add(axisA, axisB)

  const label = createLabelSprite(materials, 'T-01 / TARGET', { width: 0.4, role: 'label' })
  label.position.set(0.19, 0.105, 0)
  marker.add(label)

  let markerBaseY = 0
  return {
    setPose(quaternion: Quat, supportHalfHeight: number): void {
      marker.quaternion.copy(quatFromTuple(quaternion))
      // group 原点仍是目标工件中心；标记面下移到承托面，避免穿入被放置的工件。
      markerBaseY = -supportHalfHeight + 0.004
      marker.position.y = markerBaseY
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
