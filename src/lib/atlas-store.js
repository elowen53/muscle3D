import { ACTION_BY_ID, MUSCLE_BY_ID } from '../data/anatomy.js'

export const LIFT_DURATION = 1.6
const HOLD_DURATION = 0.55
export const CYCLE_DURATION = 2 * (LIFT_DURATION + HOLD_DURATION)

export function getCycleFrame(time) {
  const t = ((time % CYCLE_DURATION) + CYCLE_DURATION) % CYCLE_DURATION
  const ease = (x) => x * x * (3 - 2 * x)
  if (t < LIFT_DURATION) return { progress: ease(t / LIFT_DURATION), direction: 1 }
  if (t < LIFT_DURATION + HOLD_DURATION) return { progress: 1, direction: 0 }
  if (t < 2 * LIFT_DURATION + HOLD_DURATION) {
    return { progress: 1 - ease((t - LIFT_DURATION - HOLD_DURATION) / LIFT_DURATION), direction: -1 }
  }
  return { progress: 0, direction: 0 }
}

// Invert smoothstep so resuming after scrubbing starts from the displayed pose.
export function seekTime(progress) {
  const value = Math.max(0, Math.min(1, progress))
  return (0.5 - Math.sin(Math.asin(1 - 2 * value) / 3)) * LIFT_DURATION
}

export function createAtlasStore() {
  let state = {
    tab: 'm', muscle: null, action: null, playing: true, spin: false, deep: false, skeleton: false,
    view: { angle: 25, focus: null, version: 0 }, seek: { progress: 0, version: 0 },
  }
  let playback = { progress: 0, direction: 0 }
  const listeners = new Set()
  const playbackListeners = new Set()
  const emit = (patch) => {
    state = { ...state, ...patch }
    listeners.forEach((listener) => listener())
  }
  const view = (angle,focus=null) => ({ angle, focus, version: state.view.version + 1 })

  return {
    getSnapshot: () => state,
    subscribe: (listener) => { listeners.add(listener); return () => listeners.delete(listener) },
    getPlaybackSnapshot: () => playback,
    subscribePlayback: (listener) => { playbackListeners.add(listener); return () => playbackListeners.delete(listener) },
    updatePlayback: (next) => {
      if (playback.progress === next.progress && playback.direction === next.direction) return
      playback = next
      playbackListeners.forEach((listener) => listener())
    },
    selectMuscle: (id) => {
      const muscle = MUSCLE_BY_ID[id]
      if (!muscle) return
      emit({ muscle: id, action: null, tab: 'm', spin: false, skeleton: false,
        deep: muscle.deep ? true : muscle.cover ? false : state.deep, view: view(muscle.v) })
    },
    selectAction: (id) => {
      const action = ACTION_BY_ID[id]
      if (!action) return
      playback = { progress: 0, direction: 0 }
      emit({ action: id, muscle: null, tab: 'a', playing: true, spin: false, view: view(action.view,state.view.focus),
        seek: { progress: 0, version: state.seek.version + 1 } })
      playbackListeners.forEach((listener) => listener())
    },
    setTab: (tab) => {
      if (tab !== 'm' && tab !== 'a') return
      emit({ tab, ...(tab === 'm' ? { action: null } : { muscle: null }) })
    },
    clearSelection: () => emit({ muscle: null, action: null }),
    lookFrom: (angle) => emit({ view: view(angle,state.view.focus), spin: false }),
    focusPelvis: () => emit({ skeleton: true, spin: false, view: view(25,state.view.focus==='pelvis'?null:'pelvis') }),
    focusShoulder: () => emit({ skeleton: true, spin: false, view: view(150,state.view.focus==='shoulder'?null:'shoulder') }),
    focusKnee: () => emit({ skeleton: true, spin: false, view: view(32,state.view.focus==='knee'?null:'knee') }),
    togglePlaying: () => emit({ playing: !state.playing }),
    toggleSkeleton: () => emit({ skeleton: !state.skeleton }),
    toggleDeep: () => {
      const deep = !state.deep
      const muscle = MUSCLE_BY_ID[state.muscle]
      emit({ deep, muscle: muscle && (deep ? muscle.cover : muscle.deep) ? null : state.muscle })
    },
    setSpin: (spin) => { if (state.spin !== spin) emit({ spin }) },
    seek: (progress) => {
      const value = Math.max(0, Math.min(1, progress))
      const direction = Math.sign(value - playback.progress) || playback.direction
      playback = { progress: value, direction }
      emit({ playing: false, seek: { progress: value, version: state.seek.version + 1 } })
      playbackListeners.forEach((listener) => listener())
    },
  }
}
