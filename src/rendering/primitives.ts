import {
  BoxGeometry,
  BufferGeometry,
  CatmullRomCurve3,
  ConeGeometry,
  CylinderGeometry,
  ExtrudeGeometry,
  Float32BufferAttribute,
  LineBasicMaterial,
  LineSegments,
  Mesh,
  Shape,
  TorusGeometry,
  TubeGeometry,
  Vector3,
  type Material,
  type Object3D,
} from 'three'
import { RoundedBoxGeometry } from 'three/addons/geometries/RoundedBoxGeometry.js'

export type Axis = 'x' | 'y' | 'z'
export type Point2 = readonly [number, number]

export function applyShadow<T extends Mesh>(mesh: T, cast = true, receive = true): T {
  mesh.castShadow = cast
  mesh.receiveShadow = receive
  return mesh
}

export function mesh(
  geometry: BufferGeometry,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
  rotation: [number, number, number] = [0, 0, 0],
  castShadow = true,
  receiveShadow = true,
): Mesh {
  const result = new Mesh(geometry, material)
  result.position.set(position[0], position[1], position[2])
  result.rotation.set(rotation[0], rotation[1], rotation[2])
  result.castShadow = castShadow
  result.receiveShadow = receiveShadow
  return result
}

export function roundedBox(
  width: number,
  height: number,
  depth: number,
  radius: number,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
  castShadow = true,
  receiveShadow = true,
): Mesh {
  return mesh(new RoundedBoxGeometry(width, height, depth, 3, Math.min(radius, width / 2, height / 2, depth / 2)), material, position, [0, 0, 0], castShadow, receiveShadow)
}

export function box(
  width: number,
  height: number,
  depth: number,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
  castShadow = true,
  receiveShadow = true,
): Mesh {
  return mesh(new BoxGeometry(width, height, depth), material, position, [0, 0, 0], castShadow, receiveShadow)
}

/** 以 Y 轴圆柱为基元，按指定轴摆放。 */
export function cylinderAlong(
  radiusTop: number,
  radiusBottom: number,
  length: number,
  axis: Axis,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
  radialSegments = 40,
  openEnded = false,
): Mesh {
  const rotation: [number, number, number] = axis === 'x' ? [0, 0, -Math.PI / 2] : axis === 'z' ? [Math.PI / 2, 0, 0] : [0, 0, 0]
  return mesh(new CylinderGeometry(radiusTop, radiusBottom, length, radialSegments, 1, openEnded), material, position, rotation)
}

export function cylinderY(
  radiusTop: number,
  radiusBottom: number,
  height: number,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
  radialSegments = 48,
): Mesh {
  return mesh(new CylinderGeometry(radiusTop, radiusBottom, height, radialSegments), material, position)
}

export function torusAlong(
  radius: number,
  tube: number,
  axis: Axis,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
  radialSegments = 10,
  tubularSegments = 64,
): Mesh {
  const rotation: [number, number, number] = axis === 'x' ? [0, Math.PI / 2, 0] : axis === 'y' ? [Math.PI / 2, 0, 0] : [0, 0, 0]
  return mesh(new TorusGeometry(radius, tube, radialSegments, tubularSegments), material, position, rotation)
}

export function coneAlong(
  radius: number,
  height: number,
  axis: Axis,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
): Mesh {
  const rotation: [number, number, number] = axis === 'x' ? [0, 0, -Math.PI / 2] : axis === 'z' ? [Math.PI / 2, 0, 0] : [0, 0, 0]
  return mesh(new ConeGeometry(radius, height, 24), material, position, rotation)
}

export function extrudeProfile(
  points: readonly Point2[],
  depth: number,
  bevel: number,
  material: Material,
  position: [number, number, number] = [0, 0, 0],
): Mesh {
  if (points.length < 3) throw new Error('轮廓至少需要三个点')
  const shape = new Shape()
  shape.moveTo(points[0][0], points[0][1])
  for (let index = 1; index < points.length; index += 1) shape.lineTo(points[index][0], points[index][1])
  shape.closePath()
  const geometry = new ExtrudeGeometry(shape, {
    depth,
    bevelEnabled: true,
    bevelThickness: bevel,
    bevelSize: bevel * 0.8,
    bevelSegments: 3,
    curveSegments: 8,
    steps: 1,
  })
  geometry.translate(0, 0, -depth / 2)
  return mesh(geometry, material, position)
}

export function cableTube(
  points: readonly [number, number, number][],
  radius: number,
  material: Material,
): Mesh {
  const curve = new CatmullRomCurve3(points.map((point) => new Vector3(point[0], point[1], point[2])))
  const geometry = new TubeGeometry(curve, 36, radius, 8, false)
  return applyShadow(new Mesh(geometry, material))
}

/** 扁平地面/台面线条用的水平矩形轮廓。 */
export function horizontalRectangleOutline(minX: number, maxX: number, minZ: number, maxZ: number, y: number, material: LineBasicMaterial): LineSegments {
  const geometry = new BufferGeometry()
  geometry.setAttribute(
    'position',
    new Float32BufferAttribute(
      [
        minX, y, minZ, maxX, y, minZ,
        maxX, y, minZ, maxX, y, maxZ,
        maxX, y, maxZ, minX, y, maxZ,
        minX, y, maxZ, minX, y, minZ,
      ],
      3,
    ),
  )
  const lines = new LineSegments(geometry, material)
  lines.renderOrder = 1
  return lines
}

export function disposeObjectTree(root: { traverse: (callback: (object: unknown) => void) => void }): void {
  const geometries = new Set<BufferGeometry>()
  const materials = new Set<Material>()
  root.traverse((object) => {
    const node = object as { geometry?: BufferGeometry; material?: Material | Material[] }
    if (node.geometry) geometries.add(node.geometry)
    if (Array.isArray(node.material)) node.material.forEach((item) => materials.add(item))
    else if (node.material) materials.add(node.material)
  })
  geometries.forEach((geometry) => geometry.dispose())
  materials.forEach((material) => material.dispose())
}

export interface ShadowCasterPruneLimits {
  /** 最大边长小于该值的零件不投影（螺栓、小饰条等）。 */
  maxSize: number
  /** 次长边小于该值且最短边小于 thinSmallest 的细长 / 薄片零件不投影（长饰条、线缆、薄包边）。 */
  thinSecond: number
  thinSmallest: number
}

/**
 * 只影响阴影 pass 的轻量优化：把微小 / 细长装饰件的 castShadow 关掉，主体块体仍正常投影。
 * 在 1024 阴影贴图（约 8.6 mm / texel）下，这些零件原本也投不出可辨识的阴影。
 */
export const SHADOW_CASTER_PRUNE_LIMITS: ShadowCasterPruneLimits = {
  maxSize: 0.03,
  thinSecond: 0.04,
  thinSmallest: 0.03,
}

export function pruneSmallShadowCasters(root: Object3D, limits: ShadowCasterPruneLimits = SHADOW_CASTER_PRUNE_LIMITS): number {
  let disabled = 0
  const size = new Vector3()
  root.traverse((object) => {
    const mesh = object as Mesh
    if (!mesh.isMesh || !mesh.castShadow) return
    const geometry = mesh.geometry
    if (!geometry) return
    if (!geometry.boundingBox) geometry.computeBoundingBox()
    const box = geometry.boundingBox
    if (!box) return
    box.getSize(size)
    const dims = [size.x, size.y, size.z].sort((a, b) => b - a)
    const [largest, second, smallest] = dims
    if (largest < limits.maxSize || (second < limits.thinSecond && smallest < limits.thinSmallest)) {
      mesh.castShadow = false
      disabled += 1
    }
  })
  return disabled
}
