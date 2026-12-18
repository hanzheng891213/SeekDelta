<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'
import type { AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { AXIS_6R } from '../domain/robot'
import { useI18n } from '../i18n/messages'
import type { ThemeName } from '../rendering/palette'
import { WorkcellScene, type CameraView, type SceneRay } from '../rendering/WorkcellScene'

const props = defineProps<{
  theme: ThemeName
  cell: CellDefinition
  joints: number[]
  aperture: number
  assets: AssetInstance[]
  targetWorldPosition: Vec3
  targetQuaternion: Quat
  targetSupportHalfHeight: number
  visibility: Record<string, boolean>
  trajectoryWorldPoints: Vec3[]
  selectionId: string | null
  selectionInvalid: boolean
  movableIds: string[]
}>()

const emit = defineEmits<{
  (event: 'select', id: string | null): void
  (event: 'drag-start', id: string, ray: SceneRay): void
  (event: 'drag-move', ray: SceneRay): void
  (event: 'drag-end'): void
}>()

const containerRef = ref<HTMLDivElement | null>(null)
const canvasRef = ref<HTMLCanvasElement | null>(null)
const renderFailed = ref(false)
const { t } = useI18n()
let scene: WorkcellScene | null = null

function applySceneState(): void {
  if (!scene) return
  scene.setWorkcell(props.cell, props.assets)
  scene.setRobotState(props.joints, props.aperture)
  scene.setTargetPose(props.targetWorldPosition, props.targetQuaternion, props.targetSupportHalfHeight)
  scene.setInteractivity(props.selectionId, props.selectionInvalid, props.movableIds)
}

onMounted(() => {
  const canvas = canvasRef.value
  const container = containerRef.value
  if (!canvas || !container) return
  try {
    scene = new WorkcellScene(canvas, container, {
      theme: props.theme,
      robot: AXIS_6R,
      cell: props.cell,
      assets: props.assets,
      visibility: { ...props.visibility },
      selectionId: props.selectionId,
      selectionInvalid: props.selectionInvalid,
      movableIds: props.movableIds,
      trajectoryWorldPoints: props.trajectoryWorldPoints.map((point) => [...point] as Vec3),
      callbacks: {
        onSelect: (id) => emit('select', id),
        onDragStart: (id, ray) => emit('drag-start', id, ray),
        onDragMove: (ray) => emit('drag-move', ray),
        onDragEnd: () => emit('drag-end'),
      },
    })
    applySceneState()
  } catch (error) {
    console.error('WebGL scene init failed', error)
    renderFailed.value = true
    scene = null
  }
})

watch(
  () => [props.joints, props.aperture] as const,
  () => scene?.setRobotState(props.joints, props.aperture),
)

watch(
  () => props.cell,
  (cell) => scene?.setWorkcell(cell, props.assets),
)

watch(
  () => props.assets,
  (assets) => scene?.setAssets(assets),
  { deep: true },
)

watch(
  () => [props.targetWorldPosition, props.targetQuaternion, props.targetSupportHalfHeight] as const,
  ([position, quaternion, supportHalfHeight]) => scene?.setTargetPose(position, quaternion, supportHalfHeight),
  { deep: true },
)

watch(
  () => [props.selectionId, props.selectionInvalid, props.movableIds.join('|')] as const,
  ([selectionId, invalid, movable]) => scene?.setInteractivity(selectionId, invalid, movable.split('|').filter(Boolean)),
)

watch(
  () => props.visibility,
  (visibility) => scene?.setVisibility({ ...visibility }),
  { deep: true },
)

watch(
  () => props.theme,
  (theme) => scene?.setTheme(theme),
)

watch(
  () => props.trajectoryWorldPoints,
  (points) => scene?.setTrajectory(points),
  { deep: true },
)

function setView(view: CameraView): void {
  scene?.setView(view)
}

function setAxesVisible(visible: boolean): void {
  scene?.setAxesVisible(visible)
}

function setTrajectoryVisible(visible: boolean): void {
  scene?.setTrajectoryVisible(visible)
}

onBeforeUnmount(() => {
  scene?.dispose()
  scene = null
})

defineExpose({ setView, setAxesVisible, setTrajectoryVisible })
</script>

<template>
  <div ref="containerRef" class="simulation-stage">
    <canvas
      ref="canvasRef"
      class="simulation-canvas"
      role="img"
      :aria-label="t('stage.canvasAria')"
    ></canvas>
    <div v-if="renderFailed" class="stage-fallback" role="alert">
      <strong>3D RENDERER OFFLINE</strong>
      <p>{{ t('stage.webglError') }}</p>
    </div>
  </div>
</template>

<style scoped>
.simulation-stage {
  position: absolute;
  inset: 0;
  overflow: hidden;
  background: var(--stage-bg);
}

.simulation-canvas {
  display: block;
  width: 100%;
  height: 100%;
  outline: none;
  touch-action: none;
}

.stage-fallback {
  position: absolute;
  inset: 0;
  display: flex;
  flex-direction: column;
  align-items: center;
  justify-content: center;
  gap: 8px;
  padding: 30px;
  background: var(--stage-bg);
  color: var(--stage-fg);
  text-align: center;
}

.stage-fallback strong {
  font-family: var(--font-mono);
  font-size: 12px;
  letter-spacing: 0.12em;
  color: var(--stage-accent);
}

.stage-fallback p {
  max-width: 420px;
  margin: 0;
  font-size: 12px;
  line-height: 1.7;
  color: var(--stage-fg);
  opacity: 0.78;
}
</style>
