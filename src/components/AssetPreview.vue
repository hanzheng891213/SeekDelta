<script setup lang="ts">
import { computed } from 'vue'
import type { AssetDefinition } from '../domain/assets'

const props = defineProps<{ definition: AssetDefinition }>()

interface Point {
  x: number
  y: number
}

type RawPoint = [number, number, number]

const COS = Math.cos(Math.PI / 6)
const SIN = 0.5

function buildProjection(points: RawPoint[]): (point: RawPoint) => Point {
  const raw = points.map(([x, y, z]) => ({ x: (x - z) * COS, y: (x + z) * SIN - y }))
  const minX = Math.min(...raw.map((point) => point.x))
  const maxX = Math.max(...raw.map((point) => point.x))
  const minY = Math.min(...raw.map((point) => point.y))
  const maxY = Math.max(...raw.map((point) => point.y))
  const scale = Math.min(72 / Math.max(0.001, maxX - minX), 40 / Math.max(0.001, maxY - minY))
  const offsetX = 90 - ((minX + maxX) / 2) * scale
  const offsetY = 54 - ((minY + maxY) / 2) * scale
  return ([x, y, z]) => ({ x: offsetX + (x - z) * COS * scale, y: offsetY + ((x + z) * SIN - y) * scale })
}

function polygon(points: Point[]): string {
  return points.map((point) => `${point.x.toFixed(2)},${point.y.toFixed(2)}`).join(' ')
}

const role = computed(() => {
  if (props.definition.category === 'obstacle') return 'var(--scene-obstacle)'
  if (props.definition.tone === 'alt') return 'var(--scene-asset-alt)'
  if (props.definition.tone === 'warm') return 'var(--scene-asset-warm)'
  return 'var(--scene-workpiece)'
})

const boxPreview = computed(() => {
  if (props.definition.shape !== 'box') return null
  const [w, h, d] = props.definition.dims
  const x = w / 2
  const y = h / 2
  const z = d / 2
  const corners: RawPoint[] = []
  for (const sx of [-1, 1]) for (const sy of [-1, 1]) for (const sz of [-1, 1]) corners.push([sx * x, sy * y, sz * z])
  const project = buildProjection(corners)
  const front = polygon([
    project([-x, -y, z]),
    project([x, -y, z]),
    project([x, y, z]),
    project([-x, y, z]),
  ])
  const side = polygon([
    project([x, -y, -z]),
    project([x, -y, z]),
    project([x, y, z]),
    project([x, y, -z]),
  ])
  const top = polygon([
    project([-x, y, z]),
    project([x, y, z]),
    project([x, y, -z]),
    project([-x, y, -z]),
  ])
  let bandFront = ''
  let bandSide = ''
  if (props.definition.category === 'obstacle') {
    const topY = y * 0.42
    const bottomY = y * 0.08
    bandFront = polygon([
      project([-x, bottomY, z]),
      project([x, bottomY, z]),
      project([x, topY, z]),
      project([-x, topY, z]),
    ])
    bandSide = polygon([
      project([x, bottomY, -z]),
      project([x, bottomY, z]),
      project([x, topY, z]),
      project([x, topY, -z]),
    ])
  }
  return { front, side, top, bandFront, bandSide }
})

const prismPreview = computed(() => {
  if (props.definition.shape !== 'prism') return null
  const [w, h, d] = props.definition.dims
  const x = w / 2
  const y = h / 2
  const z = d / 2
  const corners: RawPoint[] = [
    [-x, -y, -z], [x, -y, -z], [0, y, -z],
    [-x, -y, z], [x, -y, z], [0, y, z],
  ]
  const project = buildProjection(corners)
  const topEdgePoints = [project([0, y, z]), project([x, -y, z]), project([-x, -y, z])]
  return {
    front: polygon([project([-x, -y, z]), project([x, -y, z]), project([0, y, z])]),
    slope: polygon([project([x, -y, z]), project([0, y, z]), project([0, y, -z]), project([x, -y, -z])]),
    topEdge: polygon(topEdgePoints),
  }
})

const cylinderPreview = computed(() => {
  if (props.definition.shape !== 'cylinder') return null
  const [w] = props.definition.dims
  const rx = 16 + (w / 0.06) * 10
  const ry = rx * 0.32
  const top = 31
  const bottom = 78
  const cx = 90
  return {
    cx,
    rx,
    ry,
    top,
    bottom,
    body: `M ${cx - rx} ${top} L ${cx - rx} ${bottom - ry} A ${rx} ${ry} 0 0 0 ${cx + rx} ${bottom - ry} L ${cx + rx} ${top} Z`,
    topEllipse: { cx, cy: top, rx, ry },
    ring: { cx, cy: top + (bottom - top) * 0.2, rx, ry },
    accent: { cx, cy: bottom - ry * 0.5, rx: rx * 0.9, ry: ry * 0.9 },
    accentTop: top,
  }
})
</script>

<template>
  <div class="asset-preview" :class="`asset-preview--${definition.category}`" aria-hidden="true">
    <svg viewBox="0 0 180 108" preserveAspectRatio="xMidYMid meet" role="presentation">
      <defs>
        <pattern :id="`hazard-${definition.kind}`" patternUnits="userSpaceOnUse" width="14" height="14" patternTransform="rotate(35)">
          <rect width="14" height="14" fill="var(--scene-hazard)" />
          <rect width="5" height="14" fill="var(--scene-hazard-ink)" />
        </pattern>
      </defs>
      <g v-if="boxPreview">
        <polygon :points="boxPreview.front" :fill="role" fill-opacity="0.66" />
        <polygon :points="boxPreview.side" :fill="role" fill-opacity="0.84" />
        <polygon :points="boxPreview.top" :fill="role" fill-opacity="1" />
        <polygon v-if="boxPreview.bandFront" :points="boxPreview.bandFront" :fill="`url(#hazard-${definition.kind})`" />
        <polygon v-if="boxPreview.bandSide" :points="boxPreview.bandSide" :fill="`url(#hazard-${definition.kind})`" fill-opacity="0.82" />
        <polyline :points="boxPreview.top" fill="none" stroke="var(--scene-stage-fg)" stroke-opacity="0.35" stroke-width="1" />
      </g>
      <g v-else-if="prismPreview">
        <polygon :points="prismPreview.slope" :fill="role" fill-opacity="0.78" />
        <polygon :points="prismPreview.front" :fill="role" fill-opacity="0.94" />
        <polyline :points="prismPreview.topEdge" fill="none" stroke="var(--scene-stage-fg)" stroke-opacity="0.4" stroke-width="1.2" />
        <polyline :points="prismPreview.topEdge" fill="none" stroke="var(--scene-stage-fg)" stroke-opacity="0.18" stroke-width="5" />
      </g>
      <g v-else-if="cylinderPreview">
        <path :d="cylinderPreview.body" :fill="role" fill-opacity="0.74" />
        <ellipse :cx="cylinderPreview.ring.cx" :cy="cylinderPreview.ring.cy" :rx="cylinderPreview.ring.rx" :ry="cylinderPreview.ring.ry" fill="none" stroke="var(--scene-stage-fg)" stroke-opacity="0.24" stroke-width="1.2" />
        <ellipse :cx="cylinderPreview.topEllipse.cx" :cy="cylinderPreview.topEllipse.cy" :rx="cylinderPreview.topEllipse.rx" :ry="cylinderPreview.topEllipse.ry" :fill="role" />
        <ellipse :cx="cylinderPreview.topEllipse.cx" :cy="cylinderPreview.topEllipse.cy" :rx="cylinderPreview.topEllipse.rx * 0.45" :ry="cylinderPreview.topEllipse.ry * 0.45" fill="var(--scene-stage-fg)" fill-opacity="0.22" />
        <ellipse :cx="cylinderPreview.accent.cx" :cy="cylinderPreview.accent.cy" :rx="cylinderPreview.accent.rx" :ry="cylinderPreview.accent.ry" fill="none" stroke="var(--scene-stage-fg)" stroke-opacity="0.24" stroke-width="1.2" stroke-dasharray="5 5" />
      </g>
    </svg>
  </div>
</template>

<style scoped>
.asset-preview {
  position: relative;
  display: flex;
  align-items: center;
  justify-content: center;
  aspect-ratio: 5 / 3;
  width: 100%;
  overflow: hidden;
  border: 1px solid var(--color-border-subtle);
  background:
    linear-gradient(90deg, transparent 49.5%, var(--color-border-subtle) 49.5%, var(--color-border-subtle) 50.5%, transparent 50.5%),
    linear-gradient(0deg, transparent 49%, var(--color-border-subtle) 49%, var(--color-border-subtle) 51%, transparent 51%),
    var(--color-surface-sunken);
  background-size: 24px 24px, 24px 24px, auto;
}

.asset-preview::after {
  content: '';
  position: absolute;
  inset: 7px;
  border: 1px solid var(--color-border-subtle);
  pointer-events: none;
  opacity: 0.6;
}

.asset-preview svg {
  position: relative;
  z-index: 1;
  display: block;
  width: 90%;
  height: 90%;
}
</style>
