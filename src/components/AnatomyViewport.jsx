import { lazy, Suspense, useState, useSyncExternalStore } from 'react'
import { Layers, LoaderCircle, RotateCw } from 'lucide-react'
import { Badge } from '@/components/ui/badge'
import { Button } from '@/components/ui/button'
import { Switch } from '@/components/ui/switch'
import { MUSCLE_BY_ID } from '@/data/anatomy'

const Scene = lazy(() => import('./Scene.jsx'))
const VIEWS = [[0, '正面'], [180, '背面'], [90, '左侧'], [-90, '右侧']]

export function AnatomyViewport({ store }) {
  const state = useSyncExternalStore(store.subscribe, store.getSnapshot)
  const [hover, setHover] = useState(null)
  const muscle = hover && MUSCLE_BY_ID[hover.id]
  return (
    <section className="anatomy-viewport" aria-label="3D 解剖视图">
      <div className="stage-heading">
        <Badge variant="outline" className="viewport-badge"><span className="status-dot" />交互式解剖模型</Badge>
        <h1>看见每一次发力</h1>
        <p>探索肌肉结构，理解运动原理。</p>
      </div>
      <Suspense fallback={<div className="scene-status"><LoaderCircle className="size-5 animate-spin" />正在加载 3D 引擎…</div>}>
        <Scene store={store} onHover={setHover} />
      </Suspense>
      {muscle && <div className="muscle-tooltip" style={{ left: hover.x, top: hover.y }}>
        {muscle.cn}{muscle.alias && <span>{muscle.alias}</span>}
      </div>}
      <div className="stage-footer">
        {state.skeleton && <div className="model-legend" aria-label="骨骼颜色图例"><span>米白 · 骨骼</span><span>蓝灰 · 软骨 / 盂唇 / 半月板</span>{state.view.focus==='knee' && <span>浅黄 · 韧带</span>}</div>}
        {state.action && !state.skeleton && <div className="model-legend" aria-label="肌肉颜色图例">
          <span><i className="role-dot ago" />原动肌</span>
          <span><i className="role-dot syn" />协同 / 稳定肌</span>
          <span><i className="role-dot ant" />拮抗肌</span>
        </div>}
        <div className="viewport-controls">
          <div className="view-buttons" aria-label="模型视角">
            {VIEWS.map(([angle, label]) => <Button key={label} size="sm" variant="ghost" onClick={() => store.lookFrom(angle)}>{label}</Button>)}
          </div>
          <Button variant={state.spin ? 'default' : 'outline'} size="sm" aria-pressed={state.spin} onClick={() => store.setSpin(!state.spin)}>
            <RotateCw className={state.spin ? 'animate-spin [animation-duration:6s]' : ''} />自动旋转
          </Button>
          <Button variant={state.skeleton ? 'default' : 'outline'} size="sm" aria-pressed={state.skeleton} onClick={() => store.toggleSkeleton()}>骨骼</Button>
          <Button variant="outline" size="sm" onClick={() => store.focusPelvis()}>{state.view.focus==='pelvis'?'全身视图':'骨盆特写'}</Button>
          <Button variant="outline" size="sm" onClick={() => store.focusShoulder()}>{state.view.focus==='shoulder'?'全身视图':'肩部特写'}</Button>
          <Button variant="outline" size="sm" onClick={() => store.focusKnee()}>{state.view.focus==='knee'?'全身视图':'膝部特写'}</Button>
          <label className="deep-control" htmlFor="deep-layer"><Layers className="size-4" />深层肌
            <Switch id="deep-layer" checked={state.deep} disabled={state.skeleton} onCheckedChange={() => store.toggleDeep()} aria-label="显示深层肌" />
          </label>
        </div>
        <p className="interaction-hint">拖动旋转 · 滚轮缩放 · 右键平移 · 点击肌肉查看详情</p>
      </div>
    </section>
  )
}
