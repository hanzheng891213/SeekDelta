import { runMotionJob, type MotionJob } from './motionJobs'

self.addEventListener('message', (event: MessageEvent<MotionJob>) => {
  self.postMessage(runMotionJob(event.data))
})
