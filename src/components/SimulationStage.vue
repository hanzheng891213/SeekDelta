<script setup lang="ts">
import { computed, onBeforeUnmount, onMounted, ref, watch } from 'vue'
import type { AssetInstance } from '../domain/assets'
import type { CellDefinition } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { AXIS_6R, type RobotDefinition } from '../domain/robot'
import { useI18n } from '../i18n/messages'
import type { ThemeName } from '../rendering/palette'
import {
  WorkcellScene,
  type CameraView,
  type DiagnosticMarkers,
  type TeachPointMarker,
  type PosePreviewState,
  type SceneRay,
  type WorkcellSceneCallbacks,
  type WorkcellSceneOptions,
} from '../rendering/WorkcellScene'

type RotateAxis = 'yaw' | 'pitch' | 'roll'

/** 场景新增回调；渲染层实现后保持同一签名即可。 */
type StageCallbacks = WorkcellSceneCallbacks & {
  onRotate?: (axis: RotateAxis, deltaDeg: number) => void
}

/** 场景新增方法；渲染层落地前用可选调用保持组件可独立编译。 */
type StageScene = WorkcellScene & {
  setRobot?: (robot: RobotDefinition) => void
  setLabelsVisible?: (visible: boolean) => void
  setContainerCount?: (count: number) => void
}

type StageOptions = WorkcellSceneOptions & {
  labelsVisible?: boolean
  containerCount?: number
}

const props = withDefaults(
  defineProps<{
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
    workspaceWorldPoints?: Vec3[]
    workspaceVisible?: boolean
    eventHighlightIds?: string[]
    trajectoryTone?: 'normal' | 'unvalidated'
    diagnosticMarkers?: DiagnosticMarkers | null
    teachPointMarkers?: readonly TeachPointMarker[] | null
    posePreview?: PosePreviewState | null
    selectionId: string | null
    selectionInvalid: boolean
    movableIds: string[]
    robot?: RobotDefinition
    labelsVisible?: boolean
    containerCount?: number
  }>(),
  {
    robot: undefined,
    labelsVisible: true,
    containerCount: 0,
    workspaceWorldPoints: () => [],
    workspaceVisible: false,
    eventHighlightIds: () => [],
    trajectoryTone: 'normal',
    diagnosticMarkers: null,
    teachPointMarkers: null,
    posePreview: null,
  },
)

const emit = defineEmits<{
  (event: 'select', id: string | null): void
  (event: 'drag-start', id: string, ray: SceneRay): void
  (event: 'drag-move', ray: SceneRay): void
  (event: 'drag-end'): void
  (event: 'rotate', axis: RotateAxis, deltaDeg: number): void
  (event: 'context-menu', id: string, x: number, y: number): void
}>()

const containerRef = ref<HTMLDivElement | null>(null)
const canvasRef = ref<HTMLCanvasElement | null>(null)
const renderFailed = ref(false)
const { t } = useI18n()
let scene: StageScene | null = null

const activeRobot = computed<RobotDefinition>(() => props.robot ?? AXIS_6R)

function applySceneState(): void {
  if (!scene) return
  scene.setWorkcell(props.cell, props.assets)
  scene.setRobotState(props.joints, props.aperture)
  scene.setTargetPose(props.targetWorldPosition, props.targetQuaternion, props.targetSupportHalfHeight)
  scene.setInteractivity(props.selectionId, props.selectionInvalid, props.movableIds)
  scene.setLabelsVisible?.(props.labelsVisible)
  scene.setContainerCount?.(props.containerCount)
}

onMounted(() => {
  const canvas = canvasRef.value
  const container = containerRef.value
  if (!canvas || !container) return
  try {
    const callbacks: StageCallbacks = {
      onSelect: (id) => emit('select', id),
      onDragStart: (id, ray) => emit('drag-start', id, ray),
      onDragMove: (ray) => emit('drag-move', ray),
      onDragEnd: () => emit('drag-end'),
      onRotate: (axis, deltaDeg) => emit('rotate', axis, deltaDeg),
      onContextMenu: (payload) => emit('context-menu', payload.id, payload.x, payload.y),
    }
    const options: StageOptions = {
      theme: props.theme,
      robot: activeRobot.value,
      cell: props.cell,
      assets: props.assets,
      visibility: { ...props.visibility },
      selectionId: props.selectionId,
      selectionInvalid: props.selectionInvalid,
      movableIds: props.movableIds,
      trajectoryWorldPoints: props.trajectoryWorldPoints.map((point) => [...point] as Vec3),
      workspaceWorldPoints: props.workspaceWorldPoints.map((point) => [...point] as Vec3),
      workspaceVisible: props.workspaceVisible,
      eventHighlightIds: props.eventHighlightIds,
      trajectoryTone: props.trajectoryTone,
      diagnosticMarkers: props.diagnosticMarkers,
      teachPointMarkers: props.teachPointMarkers,
      posePreview: props.posePreview,
      labelsVisible: props.labelsVisible,
      containerCount: props.containerCount,
      callbacks,
    }
    scene = new WorkcellScene(canvas, container, options) as StageScene
    applySceneState()
  } catch (error) {
    console.error('WebGL scene init failed', error)
    renderFailed.value = true
    scene = null
  }
})

watch(
  () => props.robot,
  (robot) => scene?.setRobot?.(robot ?? AXIS_6R),
)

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

watch(
  () => props.workspaceWorldPoints,
  (points) => scene?.setWorkspacePoints(points),
  { deep: true },
)

watch(
  () => props.workspaceVisible,
  (visible) => scene?.setWorkspaceVisible(visible),
)

watch(
  () => props.eventHighlightIds,
  (ids) => scene?.setEventHighlight(ids ?? []),
  { deep: true },
)

watch(
  () => props.trajectoryTone,
  (tone) => scene?.setTrajectoryTone(tone),
)

watch(
  () => props.diagnosticMarkers,
  (markers) => scene?.setDiagnosticMarkers(markers ?? null),
  { deep: true },
)

watch(
  () => props.teachPointMarkers,
  (markers) => scene?.setTeachPointMarkers(markers ?? null),
  { deep: true },
)

watch(
  () => props.posePreview,
  (preview) => scene?.setPosePreview(preview ?? null),
  { deep: true },
)

watch(
  () => props.labelsVisible,
  (visible) => scene?.setLabelsVisible?.(visible),
)

watch(
  () => props.containerCount,
  (count) => scene?.setContainerCount?.(count),
)

function setView(view: CameraView): void {
  scene?.setView(view)
}

function setTrajectoryVisible(visible: boolean): void {
  scene?.setTrajectoryVisible(visible)
}

onBeforeUnmount(() => {
  scene?.dispose()
  scene = null
})

defineExpose({ setView, setTrajectoryVisible })
</script>

<template>
  <div
    ref="containerRef"
    class="simulation-stage"
    :data-labels-visible="labelsVisible"
    :data-robot-id="activeRobot.id"
  >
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
