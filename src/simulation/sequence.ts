import type { CompiledSequence, SequenceSample } from '../domain/motion'
import type { RobotDefinition } from '../domain/robot'
import { forwardKinematics } from './kinematics'

export { buildDefaultSequence } from './planner'

/**
 * 按模拟时间读取动态规划生成的离散样本；渲染层不再使用另一套公式改变轨迹。
 * 同一时间重复的边界样本遵循“后一条指令起点”语义；插值只在同一条指令的样本间进行。
 */
export function sampleSequence(sequence: CompiledSequence, time: number, robot: RobotDefinition): SequenceSample {
  const rawSamples = sequence.samples
  if (rawSamples.length === 0) throw new Error('无法从不含样本的序列读取轨迹')
  const t = Math.min(sequence.duration, Math.max(0, time))

  let low = 0
  let high = rawSamples.length - 1
  while (low <= high) {
    const mid = (low + high) >> 1
    if (rawSamples[mid].time <= t + 1e-9) low = mid + 1
    else high = mid - 1
  }
  const currentIndex = Math.max(0, high)
  const current = rawSamples[currentIndex]
  const previous = currentIndex > 0 ? rawSamples[currentIndex - 1] : null
  if (!previous || current.time - previous.time <= 1e-12 || previous.stepIndex !== current.stepIndex) {
    return {
      ...current,
      time: t,
      joints: [...current.joints],
      tcp: forwardKinematics(robot, current.joints).tcp,
    }
  }

  const span = current.time - previous.time
  const w = Math.min(1, Math.max(0, (t - previous.time) / span))
  const joints = previous.joints.map((value, index) => value + ((current.joints[index] ?? value) - value) * w)
  return {
    time: t,
    stepIndex: current.stepIndex,
    progress: previous.progress + (current.progress - previous.progress) * w,
    joints,
    tcp: forwardKinematics(robot, joints).tcp,
    aperture: previous.aperture + (current.aperture - previous.aperture) * w,
    workpiece: current.workpiece,
    phase: current.phase,
  }
}

/**
 * 按模拟时间读取“仅有部分样本”的证据（partial-samples 诊断回放）：只在这些样本内插值，
 * 时间上限为最后一个已保留样本的时间；不存在补造后续样本的路径。
 */
export function samplePartialSamples(
  samples: readonly SequenceSample[],
  time: number,
  robot: RobotDefinition,
): SequenceSample | null {
  if (samples.length === 0) return null
  const lastTime = samples[samples.length - 1].time
  const t = Math.min(lastTime, Math.max(0, time))
  let low = 0
  let high = samples.length - 1
  while (low <= high) {
    const mid = (low + high) >> 1
    if (samples[mid].time <= t + 1e-9) low = mid + 1
    else high = mid - 1
  }
  const currentIndex = Math.max(0, high)
  const current = samples[currentIndex]
  const previous = currentIndex > 0 ? samples[currentIndex - 1] : null
  if (!previous || current.time - previous.time <= 1e-12 || previous.stepIndex !== current.stepIndex) {
    return {
      ...current,
      time: t,
      joints: [...current.joints],
      tcp: forwardKinematics(robot, current.joints).tcp,
    }
  }
  const span = current.time - previous.time
  const w = Math.min(1, Math.max(0, (t - previous.time) / span))
  const joints = previous.joints.map((value, index) => value + ((current.joints[index] ?? value) - value) * w)
  return {
    time: t,
    stepIndex: current.stepIndex,
    progress: previous.progress + (current.progress - previous.progress) * w,
    joints,
    tcp: forwardKinematics(robot, joints).tcp,
    aperture: previous.aperture + (current.aperture - previous.aperture) * w,
    workpiece: current.workpiece,
    phase: current.phase,
  }
}
