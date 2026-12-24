/**
 * V1.0 受控输入研究脚本：生成 docs/验收记录/V1.0.md 引用的 JSON 证据。
 *
 * 运行：npx tsx scripts/v10-studies.ts
 * 输出：test-results/v10/controlled-inputs.json
 *
 * 四个受控输入：完整且通过（默认 6R 任务）、完整但验证失败（同候选 + 合法新增高塔）、
 * 无完整候选（台面远右端的几何不可达目标）、部分候选（MoveJ 已采样后 MoveL 终点不可解）。
 * 工作空间采样：同一固定种子执行两次并核对逐点一致（sha256）。
 */
import { createHash } from 'node:crypto'
import { mkdirSync, writeFileSync } from 'node:fs'
import path from 'node:path'
import { fileURLToPath } from 'node:url'
import {
  createAssetInstance,
  createInitialWorkcellState,
  getCellForState,
  yawQuaternion,
} from '../src/domain/assets'
import { WORKCELL, getWorkpieceRestPose } from '../src/domain/cell'
import { degToRad } from '../src/domain/math'
import {
  MOTION_PLAN_FORMAT,
  motionPlanCommandCounts,
  type MotionPlan,
} from '../src/domain/motionPlan'
import { AXIS_6R } from '../src/domain/robot'
import { compileMotionPlan } from '../src/simulation/motionPlanCompiler'
import { planWorkcellMotionPlan, type PlanRequest } from '../src/simulation/planner'
import {
  hashCandidateEvidence,
  hashCompiledSequence,
  validateEvaluationInvariants,
  type CandidateEvaluation,
} from '../src/simulation/resultContract'
import { simulate, type SimulationScenario } from '../src/simulation/simulate'
import {
  sampleWorkspace,
  WORKSPACE_DISTRIBUTION,
  WORKSPACE_SAMPLE_COUNT,
  WORKSPACE_SEED,
} from '../src/simulation/workspaceStudy'

const root = path.resolve(path.dirname(fileURLToPath(import.meta.url)), '..')
const outDir = path.join(root, 'test-results', 'v10')
mkdirSync(outDir, { recursive: true })

function check(condition: unknown, message: string): asserts condition {
  if (!condition) throw new Error(`V1.0 study check failed: ${message}`)
}

function sha256(text: string): string {
  return createHash('sha256').update(text).digest('hex')
}

function evaluationSummary(evaluation: CandidateEvaluation) {
  const { candidate, validation, permit, replay } = evaluation
  const seq = candidate.sequence
  const checks = validation.checks
  return {
    candidateId: candidate.id,
    source: candidate.source,
    generation: candidate.generation,
    provenance: candidate.provenance,
    permit,
    replay,
    issues: evaluation.issues.map((issue) => issue.code),
    candidateSamples: seq?.samples.length ?? candidate.partial?.samples.length ?? 0,
    validation: {
      status: validation.status,
      samples: validation.samples,
      substeps: validation.substeps,
      violations: validation.violations.length,
      events: validation.events.length,
      detail: validation.detail,
      note: validation.note,
      checks: checks
        ? {
            sampleInterval: checks.sampleInterval,
            samplesChecked: checks.samplesChecked,
            substepsChecked: checks.substepsChecked,
            midpointChecks: checks.midpointChecks,
            adaptiveSubsteps: checks.adaptiveSubsteps,
            maxSubstepAngleRad: checks.maxSubstepAngleRad,
            maxSubstepLinearM: checks.maxSubstepLinearM,
            contactToleranceM: checks.contactToleranceM,
            collisionModel: checks.collisionModel,
            jointLimitsChecked: checks.jointLimitsChecked,
            activeWorkpieceId: checks.activeWorkpieceId,
            assetIds: checks.assetIds,
          }
        : null,
      firstEvents: validation.events.slice(0, 3).map((event) => ({
        id: event.id,
        kind: event.kind,
        source: event.source,
        targetId: event.targetId,
        targetKind: event.targetKind,
        stepId: event.stepId,
        stepIndex: event.stepIndex,
        fromSampleIndex: event.fromSampleIndex,
        toSampleIndex: event.toSampleIndex,
        firstTime: event.firstTime,
        lastTime: event.lastTime,
        violationCount: event.violationCount,
        sampleKind: event.sampleKind,
        label: event.label,
      })),
    },
    failure: candidate.failure
      ? {
          category: candidate.failure.category,
          phase: candidate.failure.phase,
          stage: candidate.failure.stage,
          reason: candidate.failure.reason,
          wording: candidate.failure.wording,
          ik: candidate.failure.ik
            ? {
                stage: candidate.failure.ik.stage,
                status: candidate.failure.ik.status,
                reason: candidate.failure.ik.reason,
                outcome: candidate.failure.ik.outcome,
                positionError: candidate.failure.ik.positionError,
                orientationError: candidate.failure.ik.orientationError,
                iterations: candidate.failure.ik.iterations,
                maxIterations: candidate.failure.ik.maxIterations,
                lastJoints: candidate.failure.ik.lastJoints,
              }
            : null,
          notes: candidate.failure.notes,
        }
      : null,
    partial: candidate.partial
      ? {
          samples: candidate.partial.samples.length,
          failureIndex: candidate.partial.failureIndex,
          failureAtTime: candidate.partial.failureAtTime,
          nextMissingTime: candidate.partial.nextMissingTime,
          nextMissingStepId: candidate.partial.nextMissingStepId,
          note: candidate.partial.note,
          lastValidPose: candidate.partial.lastValidPose,
        }
      : null,
    sequence: seq
      ? {
          id: seq.id,
          duration: seq.duration,
          sampleInterval: seq.sampleInterval,
          steps: seq.steps.length,
          samples: seq.samples.length,
          moveLMaxPositionError: seq.diagnostics.moveLMaxPositionError,
          moveLMaxOrientationError: seq.diagnostics.moveLMaxOrientationError,
          hash: hashCompiledSequence(seq),
        }
      : null,
    evidenceHash: hashCandidateEvidence(candidate),
  }
}

const state = createInitialWorkcellState(WORKCELL)
const cell = getCellForState(WORKCELL, state)
const placed = getWorkpieceRestPose(cell).placed
const target = {
  position: [...placed] as [number, number, number],
  quaternion: yawQuaternion(degToRad(cell.target.yawDeg)),
}
const request: PlanRequest = {
  robot: AXIS_6R,
  cell,
  workpieces: state.workpieces,
  obstacles: state.obstacles,
  activeWorkpieceId: state.activeWorkpieceId!,
  target,
  startJoints: AXIS_6R.homeJointsDeg.map(degToRad),
  homeJoints: AXIS_6R.homeJointsDeg.map(degToRad),
}
const scenario: SimulationScenario = {
  cell,
  workpieces: state.workpieces,
  obstacles: state.obstacles,
  activeWorkpieceId: state.activeWorkpieceId!,
  target,
}

/* 1) 完整且通过：默认 6R 任务的结构化 MotionPlan → compileMotionPlan → simulate。 */
const planStarted = performance.now()
const planResult = planWorkcellMotionPlan(request)
check(planResult.ok, '默认 6R 任务求解应成功')
const plan: MotionPlan = planResult.plan
const compileResult = compileMotionPlan(plan, { robot: AXIS_6R, cell })
check(compileResult.ok, '默认 MotionPlan 编译应成功')
const normal = simulate(plan, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
check(validateEvaluationInvariants(normal).ok, 'normal 评估应满足契约不变量')
check(normal.candidate.generation === 'complete', 'normal generation=complete')
check(normal.validation.status === 'passed', 'normal validation=passed')
check(normal.permit.normalExecution, 'normal permit=true')
check(normal.replay.eligibility === 'full-candidate', 'normal replay=full-candidate')
const planElapsedMs = performance.now() - planStarted

/* 2) 完整但验证失败：同候选 + 只在校验场景副本中追加 O-02 高塔（不修改候选）。 */
const collisionState = structuredClone(state)
const tower = createAssetInstance('tower', 2, [0.25, WORKCELL.tableTopY + 0.17, 0])
collisionState.obstacles.push(tower)
const collisionScenario: SimulationScenario = { ...scenario, obstacles: collisionState.obstacles }
const failed = simulate(plan, { robot: AXIS_6R }, collisionScenario, { source: 'auto-planner' })
check(validateEvaluationInvariants(failed).ok, 'validation-failed 评估应满足契约不变量')
check(failed.candidate.generation === 'complete', '失败候选仍是 complete')
check(failed.validation.status === 'failed', '失败候选 validation=failed')
check(!failed.permit.normalExecution, '失败候选 permit=false')
check(failed.replay.eligibility === 'full-candidate', '失败候选仍可 full-candidate 回放')
check(failed.candidate.sequence?.samples.length === normal.candidate.sequence?.samples.length, '失败候选未改写原样本')
check(hashCompiledSequence(failed.candidate.sequence!) === hashCompiledSequence(normal.candidate.sequence!), '失败候选与原候选内容哈希一致')

/* 3) 无完整候选：台面远右端的几何不可达目标（仍在支撑面上，但超出解析臂展）。 */
const farRequest: PlanRequest = {
  ...request,
  target: { position: [1.5, WORKCELL.tableTopY + 0.026, 0], quaternion: target.quaternion },
}
const farPlan = planWorkcellMotionPlan(farRequest)
check(!farPlan.ok, '远右端目标应在规划阶段失败')
if (farPlan.ok) throw new Error('unreachable')
check(farPlan.error.diagnostics?.category === 'geometric-unreachable', '远右端目标是 geometric-unreachable')
const noneEvaluation = simulate({ ok: false, error: farPlan.error }, { robot: AXIS_6R }, scenario, {
  source: 'auto-planner',
})
check(validateEvaluationInvariants(noneEvaluation).ok, 'none 评估应满足契约不变量')
check(noneEvaluation.candidate.generation === 'none', 'none generation=none')
check(noneEvaluation.candidate.sequence === null, 'none 无完整 sequence')
check(noneEvaluation.validation.status === 'not-validated', 'none validation=not-validated')
check(!noneEvaluation.permit.normalExecution, 'none permit=false')
check(noneEvaluation.replay.eligibility === 'none', 'none replay=none')

/* 4) 编译中断：MoveJ 已采样，随后 MoveL 终点不可解 → 只保留真实 partial 样本。 */
const partialPlan: MotionPlan = {
  ...plan,
  id: 'v10-partial-study',
  description: 'V1.0 受控部分候选：保留第一条 MoveJ 后以不可达 MoveL 终点中断。',
  commands: [
    plan.commands[0],
    {
      id: 'step-02-unreachable',
      label: '不可达 MoveL 终点',
      kind: 'MoveL',
      phase: 'approach',
      targetPose: {
        position: [5, 1.2, 0],
        quaternion: plan.commands[1].kind === 'MoveL' ? plan.commands[1].targetPose.quaternion : [0, 0, 0, 1],
      },
    },
  ],
}
const partial = simulate(partialPlan, { robot: AXIS_6R }, scenario, { source: 'auto-planner' })
check(validateEvaluationInvariants(partial).ok, 'partial 评估应满足契约不变量')
check(partial.candidate.generation === 'partial', 'partial generation=partial')
check(partial.candidate.sequence === null, 'partial 不携带完整 sequence')
check((partial.candidate.partial?.samples.length ?? 0) > 0, 'partial 保留真实样本')
check(partial.validation.status === 'incomplete', 'partial validation=incomplete')
check(!partial.permit.normalExecution, 'partial permit=false')
check(partial.replay.eligibility === 'partial-samples', 'partial replay=partial-samples')
check(partial.candidate.failure?.stage === 'step-02-unreachable', 'partial failure 记录中断指令')
check(
  JSON.stringify(partial.candidate.partial?.samples[0]) ===
    JSON.stringify(normal.candidate.sequence?.samples[0]),
  'partial 首样本与真实 MoveJ 样本一致',
)

/* 5) 工作空间：同一种子同一点数重复执行，逐点一致（sha256）。 */
const workspaceA = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED, sampleCount: WORKSPACE_SAMPLE_COUNT })
const workspaceB = sampleWorkspace(AXIS_6R, { seed: WORKSPACE_SEED, sampleCount: WORKSPACE_SAMPLE_COUNT })
const workspaceHashA = sha256(JSON.stringify(workspaceA.points))
const workspaceHashB = sha256(JSON.stringify(workspaceB.points))
check(workspaceHashA === workspaceHashB, '固定种子工作空间重复采样点集哈希应一致')
check(workspaceA.points.length === WORKSPACE_SAMPLE_COUNT, '工作空间样本数等于固定点数')
check(workspaceA.distribution === WORKSPACE_DISTRIBUTION, '工作空间分布=joint-space-uniform')

const output = {
  formatVersion: 'seekdelta.v10-study/1',
  generatedAt: new Date().toISOString(),
  environment: { node: process.version, platform: `${process.platform}-${process.arch}` },
  plan: {
    format: plan.format,
    equalsExpectedFormat: plan.format === MOTION_PLAN_FORMAT,
    id: plan.id,
    source: plan.source,
    robotId: plan.robotId,
    cellId: plan.cellId,
    commandCounts: motionPlanCommandCounts(plan),
    commands: plan.commands.map((command) => ({
      id: command.id,
      kind: command.kind,
      phase: command.phase,
      label: command.label,
      ...(command.kind === 'MoveJ'
        ? {
            targetJoints: command.targetJoints,
            waypointCount: command.waypoints?.length ?? 0,
            duration: command.duration ?? null,
          }
        : command.kind === 'MoveL'
          ? {
              targetPose: command.targetPose,
              resolvedTargetJoints: command.targetJoints ?? null,
              duration: command.duration ?? null,
            }
          : { targetAperture: command.targetAperture, endWorkpieceState: command.endWorkpieceState }),
    })),
    sampleInterval: plan.sampleInterval,
    initialJoints: plan.initialJoints,
    workpieceId: plan.workpieceId,
    timing: { planAndSimulateMs: Math.round(planElapsedMs) },
  },
  normal: evaluationSummary(normal),
  validationFailed: {
    ...evaluationSummary(failed),
    injectedObstacle: { id: tower.id, kind: tower.kind, position: tower.position, quaternion: tower.quaternion },
  },
  noCandidate: evaluationSummary(noneEvaluation),
  partial: evaluationSummary(partial),
  workspace: {
    seed: WORKSPACE_SEED,
    seedHex: `0x${WORKSPACE_SEED.toString(16)}`,
    sampleCount: workspaceA.sampleCount,
    distribution: workspaceA.distribution,
    prng: workspaceA.prng,
    pointsSha256: workspaceHashA,
    repeatedPointsSha256: workspaceHashB,
    repeatIdentical: workspaceHashA === workspaceHashB,
    tcpBounds: workspaceA.summary.tcpBounds,
    notes: workspaceA.notes,
  },
}

const outputPath = path.join(outDir, 'controlled-inputs.json')
writeFileSync(outputPath, `${JSON.stringify(output, null, 2)}\n`, 'utf8')

console.log(`V1.0 controlled inputs → ${path.relative(root, outputPath)}`)
console.log(
  JSON.stringify(
    {
      normal: { generation: normal.candidate.generation, validation: normal.validation.status, permit: normal.permit.normalExecution, samples: normal.validation.samples },
      validationFailed: { generation: failed.candidate.generation, validation: failed.validation.status, permit: failed.permit.normalExecution, events: failed.validation.events.length },
      noCandidate: { generation: noneEvaluation.candidate.generation, validation: noneEvaluation.validation.status, replay: noneEvaluation.replay.eligibility, category: farPlan.error.diagnostics?.category },
      partial: { generation: partial.candidate.generation, samples: partial.candidate.partial?.samples.length, validation: partial.validation.status, replay: partial.replay.eligibility },
      workspace: { sampleCount: workspaceA.sampleCount, sha256: workspaceHashA, repeatIdentical: workspaceHashA === workspaceHashB },
    },
    null,
    2,
  ),
)
