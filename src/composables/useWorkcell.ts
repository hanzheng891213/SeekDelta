import { Euler } from 'three'
import { computed, onScopeDispose, reactive, ref, watch } from 'vue'
import {
  SCENE_OBJECTS,
  WORKCELL,
  getWorkpieceRestPose,
  type SceneObjectId,
} from '../domain/cell'
import {
  clamp,
  degToRad,
  radToDeg,
  type Pose,
  type Quat,
  type Vec3,
} from '../domain/math'
import {
  MOTION_KIND_LABELS,
  WORKPIECE_STATE_LABELS,
  type MotionPhase,
  type WorkpieceState,
} from '../domain/motion'
import { AXIS_6R, toolDownQuaternion } from '../domain/robot'
import type { ThemeName } from '../rendering/palette'
import { forwardKinematics, generateDefaultSeeds, solveIK, type IKResult } from '../simulation/kinematics'
import {
  PRESET_SEQUENCE,
  TARGET_FIELDS,
  TARGET_PRESETS,
  type TargetField,
  type TargetFields,
  type TargetPresetKey,
} from '../simulation/preset'
import { sampleSequence } from '../simulation/sequence'
import { quatFromTuple } from '../simulation/math'

export type PlaybackSpeed = 0.5 | 1 | 2
export type InteractionSource = 'sequence' | 'manual'
export type RunStateKey = 'ready' | 'running' | 'paused' | 'complete' | 'manual'
export type FeedbackTone = 'idle' | 'success' | 'warning' | 'danger'

export interface IKFeedback {
  tone: FeedbackTone
  title: string
  detail: string
}

const REST_POSE = getWorkpieceRestPose(WORKCELL)
const MIN_TARGET_Y = WORKCELL.tableTopY - WORKCELL.robotBase[1] - 0.005
const PLACED_QUATERNION = toolDownQuaternion(degToRad(WORKCELL.target.yawDeg))
const FIELD_DEFINITIONS = Object.fromEntries(TARGET_FIELDS.map((field) => [field.key, field])) as Record<
  TargetField,
  (typeof TARGET_FIELDS)[number]
>

function readStoredTheme(): ThemeName {
  if (typeof window === 'undefined') return 'blueprint'
  try {
    const stored = window.localStorage.getItem('axis6.theme')
    return stored === 'paper' ? 'paper' : 'blueprint'
  } catch {
    return 'blueprint'
  }
}

export function useWorkcell() {
  const robot = AXIS_6R
  const cell = WORKCELL
  const sequence = PRESET_SEQUENCE

  const theme = ref<ThemeName>(readStoredTheme())
  const source = ref<InteractionSource>('sequence')
  const isPlaying = ref(false)
  const time = ref(0)
  const speed = ref<PlaybackSpeed>(1)
  const manualJoints = ref<number[]>([...sequence.homeJoints])
  const visibility = reactive<Record<SceneObjectId, boolean>>(
    Object.fromEntries(SCENE_OBJECTS.map((object) => [object.id, object.visibleByDefault])) as Record<SceneObjectId, boolean>,
  )
  const target = reactive<TargetFields>({ ...TARGET_PRESETS.find((preset) => preset.key === 'place')!.values })
  const ikResult = ref<IKResult | null>(null)

  let playbackRaf = 0
  let tweenRaf = 0

  watch(
    theme,
    (next) => {
      if (typeof document !== 'undefined') {
        document.documentElement.dataset.theme = next
      }
      if (typeof window !== 'undefined') {
        try {
          window.localStorage.setItem('axis6.theme', next)
        } catch {
          // 本地存储被禁用时仍允许切换主题。
        }
      }
      const meta = typeof document !== 'undefined' ? document.querySelector('meta[name="theme-color"]') : null
      meta?.setAttribute('content', next === 'paper' ? '#11110E' : '#070D16')
    },
    { immediate: true },
  )

  const sequenceFrame = computed(() => (source.value === 'sequence' ? sampleSequence(sequence, time.value, robot) : null))

  const currentJoints = computed<number[]>(() => {
    return source.value === 'manual' ? [...manualJoints.value] : (sequenceFrame.value?.joints ?? [...sequence.homeJoints])
  })

  const currentTcp = computed<Pose>(() => {
    return source.value === 'manual'
      ? forwardKinematics(robot, manualJoints.value).tcp
      : (sequenceFrame.value?.tcp ?? forwardKinematics(robot, sequence.homeJoints).tcp)
  })

  const currentAperture = computed(() => (source.value === 'manual' ? 1 : (sequenceFrame.value?.aperture ?? 1)))

  const workpieceState = computed<WorkpieceState>(() =>
    source.value === 'manual' ? 'bin' : (sequenceFrame.value?.workpiece ?? 'bin'),
  )

  const currentStepIndex = computed(() => (source.value === 'sequence' ? (sequenceFrame.value?.stepIndex ?? 0) : -1))

  const currentPhase = computed<MotionPhase>(() =>
    source.value === 'sequence' ? (sequenceFrame.value?.phase ?? 'approach') : 'approach',
  )

  const currentStep = computed(() => sequence.steps[currentStepIndex.value] ?? sequence.steps[0])
  const currentStepProgress = computed(() =>
    source.value === 'sequence' ? (sequenceFrame.value?.progress ?? 0) : 0,
  )

  const isComplete = computed(() => source.value === 'sequence' && time.value >= sequence.duration - 1e-6)

  const runState = computed<{ key: RunStateKey; label: string; code: string }>(() => {
    if (source.value === 'manual') return { key: 'manual', label: '手动点动', code: 'MANUAL' }
    if (isPlaying.value) return { key: 'running', label: '自动演示中', code: 'RUNNING' }
    if (isComplete.value) return { key: 'complete', label: '任务完成', code: 'COMPLETE' }
    if (time.value > 1e-6) return { key: 'paused', label: '已暂停', code: 'HOLD' }
    return { key: 'ready', label: '待机就绪', code: 'READY' }
  })

  const stepKindLabel = computed(() =>
    source.value === 'sequence' ? MOTION_KIND_LABELS[currentStep.value.spec.kind] : '手动示教',
  )
  const workpieceLabel = computed(() => WORKPIECE_STATE_LABELS[workpieceState.value])
  const apertureLabel = computed(() => `${Math.round(currentAperture.value * 100)}%`)

  const tcpEulerDeg = computed<[number, number, number]>(() => {
    const euler = new Euler().setFromQuaternion(quatFromTuple(currentTcp.value.quaternion), 'XYZ')
    return [radToDeg(euler.x), radToDeg(euler.y), radToDeg(euler.z)]
  })

  const activeTime = computed(() => (source.value === 'sequence' ? time.value : 0))
  const progressPercent = computed(() => (source.value === 'sequence' ? clamp(time.value / sequence.duration, 0, 1) : 0))

  const workpiecePose = computed<{ position: Vec3; quaternion: Quat }>(() => {
    if (workpieceState.value === 'gripped') {
      return {
        position: [
          cell.robotBase[0] + currentTcp.value.position[0],
          cell.robotBase[1] + currentTcp.value.position[1],
          cell.robotBase[2] + currentTcp.value.position[2],
        ],
        quaternion: [...currentTcp.value.quaternion] as Quat,
      }
    }
    if (workpieceState.value === 'placed') {
      return { position: [...REST_POSE.placed] as Vec3, quaternion: [...PLACED_QUATERNION] as Quat }
    }
    return { position: [...REST_POSE.bin] as Vec3, quaternion: [0, 0, 0, 1] }
  })

  const targetPoseBase = computed<Pose>(() => ({
    position: [target.x, target.y, target.z],
    quaternion: toolDownQuaternion(degToRad(target.yawDeg)),
  }))
  const targetWorldPosition = computed<Vec3>(() => [
    cell.robotBase[0] + target.x,
    cell.robotBase[1] + target.y,
    cell.robotBase[2] + target.z,
  ])
  const targetQuaternion = computed<Quat>(() => targetPoseBase.value.quaternion)

  const ikFeedback = computed<IKFeedback>(() => {
    const result = ikResult.value
    if (!result) {
      return {
        tone: 'idle',
        title: '等待求解 · 工具朝下',
        detail: '设定目标后执行求解；若失败，当前机械臂姿态保持不变，不会应用候选解。',
      }
    }
    if (result.status === 'solved') {
      return {
        tone: 'success',
        title: '求解成功 · 已应用',
        detail:
          `DLS 迭代 ${result.iterations} 次 · 种子 #${result.usedSeedIndex + 1} · ` +
          `位置 ${(result.positionError * 1000).toFixed(3)} mm · 姿态 ${radToDeg(result.orientationError).toFixed(3)}°`,
      }
    }
    if (result.status === 'unreachable') {
      if (result.reason === 'beyond-reach') {
        return {
          tone: 'danger',
          title: '几何不可达 · 超出臂展',
          detail: `TCP 到肩部距离超过最大伸展 ${robot.reachRadius.toFixed(3)} m；当前姿态未变更。`,
        }
      }
      if (result.reason === 'below-mount-plane') {
        return {
          tone: 'danger',
          title: '几何不可达 · 低于安全高度',
          detail: '目标低于工作台面安全下限；当前姿态未变更。',
        }
      }
      return { tone: 'danger', title: '目标数据无效', detail: '目标位姿包含非有限数值，未执行求解。' }
    }
    if (result.reason === 'joint-limit') {
      return {
        tone: 'warning',
        title: '数值未收敛 · 关节限位',
        detail:
          `已尝试 ${result.seedsTried} 个确定性种子，末次残差 ` +
          `${(result.positionError * 1000).toFixed(1)} mm / ${radToDeg(result.orientationError).toFixed(2)}°；当前姿态未变更。`,
      }
    }
    if (result.reason === 'iteration-limit') {
      return {
        tone: 'warning',
        title: '数值未收敛 · 达到迭代上限',
        detail:
          `已尝试 ${result.seedsTried} 个确定性种子，末次残差 ` +
          `${(result.positionError * 1000).toFixed(1)} mm / ${radToDeg(result.orientationError).toFixed(2)}°；当前姿态未变更。`,
      }
    }
    return {
      tone: 'warning',
      title: '数值未收敛 · 迭代停滞',
      detail:
        `已尝试 ${result.seedsTried} 个确定性种子，末次残差 ` +
        `${(result.positionError * 1000).toFixed(1)} mm / ${radToDeg(result.orientationError).toFixed(2)}°；当前姿态未变更。`,
    }
  })

  function stopPlaybackLoop(): void {
    if (playbackRaf) cancelAnimationFrame(playbackRaf)
    playbackRaf = 0
  }

  function cancelTween(): void {
    if (tweenRaf) cancelAnimationFrame(tweenRaf)
    tweenRaf = 0
  }

  function runPlaybackLoop(): void {
    stopPlaybackLoop()
    let last = performance.now()
    const tick = (now: number): void => {
      if (!isPlaying.value) return
      const dt = Math.min(0.06, Math.max(0, (now - last) / 1000))
      last = now
      const next = time.value + dt * speed.value
      if (next >= sequence.duration) {
        time.value = sequence.duration
        isPlaying.value = false
        playbackRaf = 0
        return
      }
      time.value = next
      playbackRaf = requestAnimationFrame(tick)
    }
    playbackRaf = requestAnimationFrame(tick)
  }

  function pause(): void {
    isPlaying.value = false
    stopPlaybackLoop()
  }

  function play(): void {
    cancelTween()
    source.value = 'sequence'
    ikResult.value = null
    if (time.value >= sequence.duration - 1e-6) time.value = 0
    if (isPlaying.value) return
    isPlaying.value = true
    runPlaybackLoop()
  }

  function togglePlay(): void {
    if (isPlaying.value) pause()
    else play()
  }

  function resetSequence(): void {
    pause()
    cancelTween()
    source.value = 'sequence'
    ikResult.value = null
    time.value = 0
  }

  function seek(nextTime: number): void {
    if (!Number.isFinite(nextTime)) return
    pause()
    cancelTween()
    source.value = 'sequence'
    ikResult.value = null
    time.value = clamp(nextTime, 0, sequence.duration)
  }

  function setSpeed(nextSpeed: PlaybackSpeed): void {
    speed.value = nextSpeed
  }

  function enterManual(): void {
    if (isPlaying.value) pause()
    cancelTween()
    if (source.value !== 'manual') {
      manualJoints.value = [...currentJoints.value]
      source.value = 'manual'
    }
    time.value = 0
  }

  function tweenManualTo(nextJoints: readonly number[]): void {
    cancelTween()
    const from = [...manualJoints.value]
    const targetValues = [...nextJoints]
    const started = performance.now()
    const duration = 420
    const step = (now: number): void => {
      const u = clamp((now - started) / duration, 0, 1)
      const eased = u * u * (3 - 2 * u)
      manualJoints.value = from.map((value, index) => value + (targetValues[index] - value) * eased)
      if (u < 1) {
        tweenRaf = requestAnimationFrame(step)
      } else {
        tweenRaf = 0
      }
    }
    tweenRaf = requestAnimationFrame(step)
  }

  function onJointInput(index: number, degrees: number): void {
    if (isPlaying.value || !Number.isFinite(degrees)) return
    const joint = robot.joints[index]
    if (!joint) return
    if (source.value !== 'manual') enterManual()
    else cancelTween()
    const clamped = clamp(degrees, radToDeg(joint.min), radToDeg(joint.max))
    manualJoints.value = manualJoints.value.map((value, jointIndex) =>
      jointIndex === index ? degToRad(clamped) : value,
    )
    ikResult.value = null
  }

  function resetManualHome(): void {
    pause()
    cancelTween()
    source.value = 'manual'
    time.value = 0
    manualJoints.value = [...sequence.homeJoints]
    ikResult.value = null
  }

  function onTargetInput(field: TargetField, value: number): void {
    if (!Number.isFinite(value)) return
    const definition = FIELD_DEFINITIONS[field]
    target[field] = clamp(value, definition.min, definition.max)
    ikResult.value = null
  }

  function solveTarget(): void {
    if (source.value !== 'manual' || isPlaying.value) enterManual()
    const currentPose = targetPoseBase.value
    const seeds = [[...manualJoints.value], ...generateDefaultSeeds(robot, currentPose)]
    const result = solveIK(robot, currentPose, {
      seeds,
      minY: MIN_TARGET_Y,
      maxIterations: 220,
      maxStepRad: 0.3,
      positionTolerance: 5e-4,
      orientationTolerance: 2e-3,
    })
    ikResult.value = result
    if (result.status === 'solved' && result.joints) {
      tweenManualTo(result.joints)
    }
  }

  function applyTargetPreset(key: TargetPresetKey): void {
    const preset = TARGET_PRESETS.find((item) => item.key === key)
    if (!preset) return
    Object.assign(target, preset.values)
    ikResult.value = null
    solveTarget()
  }

  function toggleVisibility(id: SceneObjectId): void {
    visibility[id] = !visibility[id]
  }

  function setTheme(next: ThemeName): void {
    theme.value = next
  }

  const visibleCount = computed(() => SCENE_OBJECTS.filter((object) => visibility[object.id]).length)

  onScopeDispose(() => {
    stopPlaybackLoop()
    cancelTween()
  })

  return {
    robot,
    cell,
    sequence,
    theme,
    source,
    isPlaying,
    time,
    speed,
    visibility,
    visibleCount,
    target,
    ikResult,
    ikFeedback,
    currentJoints,
    currentTcp,
    currentAperture,
    apertureLabel,
    workpieceState,
    workpieceLabel,
    workpiecePose,
    currentStepIndex,
    currentStep,
    currentStepProgress,
    currentPhase,
    isComplete,
    runState,
    stepKindLabel,
    tcpEulerDeg,
    activeTime,
    progressPercent,
    targetPoseBase,
    targetWorldPosition,
    targetQuaternion,
    play,
    pause,
    togglePlay,
    resetSequence,
    seek,
    setSpeed,
    enterManual,
    onJointInput,
    resetManualHome,
    onTargetInput,
    solveTarget,
    applyTargetPreset,
    toggleVisibility,
    setTheme,
  }
}

export function getTargetFieldDefinition(field: TargetField) {
  return FIELD_DEFINITIONS[field]
}
