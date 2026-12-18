<script setup lang="ts">
import { onBeforeUnmount, onMounted, ref, watch } from 'vue'
import { WORKCELL, type SceneObjectId } from '../domain/cell'
import type { Quat, Vec3 } from '../domain/math'
import { AXIS_6R } from '../domain/robot'
import type { ThemeName } from '../rendering/palette'
import { WorkcellScene, type CameraView } from '../rendering/WorkcellScene'

const props = defineProps<{
  theme: ThemeName
  joints: number[]
  aperture: number
  workpiecePose: { position: Vec3; quaternion: Quat }
  targetWorldPosition: Vec3
  targetQuaternion: Quat
  visibility: Record<SceneObjectId, boolean>
  trajectoryWorldPoints: Vec3[]
}>()

const containerRef = ref<HTMLDivElement | null>(null)
const canvasRef = ref<HTMLCanvasElement | null>(null)
const errorMessage = ref<string | null>(null)
let scene: WorkcellScene | null = null

onMounted(() => {
  const canvas = canvasRef.value
  const container = containerRef.value
  if (!canvas || !container) return
  try {
    scene = new WorkcellScene(canvas, container, {
      theme: props.theme,
      robot: AXIS_6R,
      cell: WORKCELL,
      visibility: { ...props.visibility },
      trajectoryWorldPoints: props.trajectoryWorldPoints.map((point) => [...point] as Vec3),
    })
    scene.setRobotState(props.joints, props.aperture)
    scene.setWorkpiecePose(props.workpiecePose.position, props.workpiecePose.quaternion)
    scene.setTargetPose(props.targetWorldPosition, props.targetQuaternion)
  } catch (error) {
    console.error('WebGL scene init failed', error)
    errorMessage.value = 'WebGL 场景初始化失败。请确认浏览器已启用硬件加速，并使用支持 WebGL 2 的现代浏览器。'
    scene = null
  }
})

watch(
  () => [props.joints, props.aperture] as const,
  () => scene?.setRobotState(props.joints, props.aperture),
)

watch(
  () => props.workpiecePose,
  (pose) => scene?.setWorkpiecePose(pose.position, pose.quaternion),
)

watch(
  () => [props.targetWorldPosition, props.targetQuaternion] as const,
  ([position, quaternion]) => scene?.setTargetPose(position, quaternion),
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
      aria-label="AXIS-6R 六自由度机械臂三维仿真场景，包含工作台、物料箱、传送带、夹爪、工件、障碍物、目标点和作业区域"
    ></canvas>
    <div v-if="errorMessage" class="stage-fallback" role="alert">
      <strong>3D RENDERER OFFLINE</strong>
      <p>{{ errorMessage }}</p>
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
