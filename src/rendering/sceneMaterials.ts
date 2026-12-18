import {
  CanvasTexture,
  Color,
  LinearFilter,
  LineBasicMaterial,
  MeshBasicMaterial,
  MeshStandardMaterial,
  RepeatWrapping,
  SRGBColorSpace,
  Sprite,
  SpriteMaterial,
} from 'three'
import type { PaletteKey, ScenePalette } from './palette'

interface EmissiveSpec {
  role: PaletteKey
  intensity?: number
}

interface TrackedMaterial {
  role: PaletteKey
  emissiveRole?: PaletteKey
  emissiveIntensity: number
}

type ColorMaterial = MeshStandardMaterial | MeshBasicMaterial | LineBasicMaterial

/**
 * 场景材质登记表：同一份主题色同时驱动所有 3D 材质与 Canvas 贴图，切换主题无需重建场景。
 */
export class SceneMaterials {
  palette: ScenePalette
  private readonly tracked = new Map<ColorMaterial, TrackedMaterial>()
  private readonly refreshers = new Set<(palette: ScenePalette) => void>()

  constructor(palette: ScenePalette) {
    this.palette = palette
  }

  standard(
    role: PaletteKey,
    options: ConstructorParameters<typeof MeshStandardMaterial>[0] = {},
    emissive?: EmissiveSpec,
  ): MeshStandardMaterial {
    const material = new MeshStandardMaterial({
      roughness: 0.5,
      metalness: 0.35,
      ...options,
      color: this.palette[role],
    })
    if (emissive) {
      material.emissive.set(this.palette[emissive.role])
      material.emissiveIntensity = emissive.intensity ?? 1
    }
    this.tracked.set(material, {
      role,
      emissiveRole: emissive?.role,
      emissiveIntensity: emissive?.intensity ?? 1,
    })
    return material
  }

  basic(role: PaletteKey, options: ConstructorParameters<typeof MeshBasicMaterial>[0] = {}): MeshBasicMaterial {
    const material = new MeshBasicMaterial({ ...options, color: this.palette[role] })
    this.tracked.set(material, { role, emissiveIntensity: 1 })
    return material
  }

  line(role: PaletteKey, options: ConstructorParameters<typeof LineBasicMaterial>[0] = {}): LineBasicMaterial {
    const material = new LineBasicMaterial({ ...options, color: this.palette[role] })
    this.tracked.set(material, { role, emissiveIntensity: 1 })
    return material
  }

  onRefresh(callback: (palette: ScenePalette) => void): () => void {
    this.refreshers.add(callback)
    callback(this.palette)
    return () => this.refreshers.delete(callback)
  }

  setPalette(palette: ScenePalette): void {
    this.palette = palette
    for (const [material, record] of this.tracked) {
      material.color.set(palette[record.role])
      if (record.emissiveRole && material instanceof MeshStandardMaterial) {
        material.emissive.set(palette[record.emissiveRole])
        material.emissiveIntensity = record.emissiveIntensity
      }
    }
    for (const refresh of this.refreshers) refresh(palette)
  }

  dispose(): void {
    for (const material of this.tracked.keys()) material.dispose()
    this.tracked.clear()
    this.refreshers.clear()
  }
}

export interface LabelOptions {
  role?: PaletteKey
  width?: number
  panel?: boolean
}

/** 3D 标签：Canvas 2D 生成，不依赖外部字体或图片资源。 */
export function createLabelSprite(materials: SceneMaterials, text: string, options: LabelOptions = {}): Sprite {
  const canvas = document.createElement('canvas')
  canvas.width = 720
  canvas.height = 180
  const context = canvas.getContext('2d')
  if (!context) throw new Error('无法创建 2D 标签画布')
  const texture = new CanvasTexture(canvas)
  texture.colorSpace = SRGBColorSpace
  texture.minFilter = LinearFilter
  texture.generateMipmaps = false

  const material = new SpriteMaterial({
    map: texture,
    transparent: true,
    depthWrite: false,
    depthTest: true,
  })
  const sprite = new Sprite(material)
  const width = options.width ?? 0.74
  sprite.scale.set(width, width / 4, 1)
  sprite.renderOrder = 4
  const role = options.role ?? 'label'
  const showPanel = options.panel ?? true

  materials.onRefresh((palette) => {
    const textColor = palette[role]
    context.clearRect(0, 0, canvas.width, canvas.height)
    if (showPanel) {
      context.fillStyle = palette.stageBg
      context.globalAlpha = 0.58
      context.fillRect(6, 25, canvas.width - 12, canvas.height - 50)
      context.globalAlpha = 0.34
      context.strokeStyle = palette.labelMuted
      context.lineWidth = 1.5
      context.strokeRect(6, 25, canvas.width - 12, canvas.height - 50)
      context.fillStyle = palette.stageAccent
      context.fillRect(6, 25, 6, canvas.height - 50)
      context.globalAlpha = 1
    }

    let fontSize = 46
    context.textAlign = showPanel ? 'left' : 'center'
    context.textBaseline = 'middle'
    const fontFamily = "'Cascadia Code', 'JetBrains Mono', 'Consolas', 'Microsoft YaHei', monospace"
    const maxWidth = canvas.width - (showPanel ? 78 : 26)
    do {
      context.font = `600 ${fontSize}px ${fontFamily}`
      if (context.measureText(text).width <= maxWidth) break
      fontSize -= 2
    } while (fontSize > 24)
    context.fillStyle = textColor
    const x = showPanel ? 44 : canvas.width / 2
    context.fillText(text, x, canvas.height / 2 + 2)
    texture.needsUpdate = true
  })

  return sprite
}

/** 工业警示斜纹（模块内自绘，随主题重绘）。 */
export function createHazardTexture(materials: SceneMaterials): CanvasTexture {
  const canvas = document.createElement('canvas')
  canvas.width = 256
  canvas.height = 128
  const context = canvas.getContext('2d')
  if (!context) throw new Error('无法创建警示斜纹画布')
  const texture = new CanvasTexture(canvas)
  texture.colorSpace = SRGBColorSpace
  texture.wrapS = RepeatWrapping
  texture.wrapT = RepeatWrapping
  texture.anisotropy = 4

  materials.onRefresh((palette) => {
    context.fillStyle = palette.hazard
    context.fillRect(0, 0, canvas.width, canvas.height)
    context.fillStyle = palette.hazardInk
    const stripeWidth = 25
    const period = 64
    for (let x = -canvas.height; x < canvas.width + canvas.height; x += period) {
      context.beginPath()
      context.moveTo(x, canvas.height)
      context.lineTo(x + stripeWidth, canvas.height)
      context.lineTo(x + canvas.height + stripeWidth, 0)
      context.lineTo(x + canvas.height, 0)
      context.closePath()
      context.fill()
    }
    texture.needsUpdate = true
  })

  return texture
}

/** 传送带表面纹路；纹理偏移即带面的视觉运动。 */
export function createBeltTexture(materials: SceneMaterials): CanvasTexture {
  const canvas = document.createElement('canvas')
  canvas.width = 128
  canvas.height = 64
  const context = canvas.getContext('2d')
  if (!context) throw new Error('无法创建传送带纹路画布')
  const texture = new CanvasTexture(canvas)
  texture.colorSpace = SRGBColorSpace
  texture.wrapS = RepeatWrapping
  texture.wrapT = RepeatWrapping
  texture.repeat.set(26, 1)
  texture.anisotropy = 8

  materials.onRefresh((palette) => {
    context.fillStyle = palette.belt
    context.fillRect(0, 0, canvas.width, canvas.height)
    const ribColor = new Color(palette.beltRib)
    ribColor.lerp(new Color(palette.belt), 0.32)
    context.fillStyle = `#${ribColor.getHexString()}`
    context.fillRect(0, 0, 7, canvas.height)
    context.fillRect(64, 0, 4, canvas.height)
    context.globalAlpha = 0.25
    context.fillStyle = palette.beltRib
    context.fillRect(24, 18, 20, 3)
    context.fillRect(88, 42, 20, 3)
    context.globalAlpha = 1
    texture.needsUpdate = true
  })

  return texture
}
