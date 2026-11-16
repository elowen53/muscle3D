import { useSyncExternalStore } from 'react'
import { Lightbulb, Pause, Play, X } from 'lucide-react'
import { Badge } from '@/components/ui/badge'
import { Button } from '@/components/ui/button'
import { Card, CardContent, CardDescription, CardHeader, CardTitle } from '@/components/ui/card'
import { Separator } from '@/components/ui/separator'
import { Slider } from '@/components/ui/slider'
import { ACTIONS, MUSCLE_BY_ID } from '@/data/anatomy'

function DetailSection({ title, children }) {
  return <section className="detail-section"><h3>{title}</h3>{children}</section>
}

function Note({ children }) {
  return <div className="training-note"><Lightbulb className="size-4 shrink-0" /><p>{children}</p></div>
}

function DetailHeader({ title, description, onClose }) {
  return <CardHeader className="detail-header">
    <div className="flex min-w-0 flex-1 flex-col gap-1.5"><CardTitle>{title}</CardTitle><CardDescription>{description}</CardDescription></div>
    <Button variant="ghost" size="icon" aria-label="取消选择" onClick={onClose}><X /></Button>
  </CardHeader>
}

export function MuscleDetail({ muscle, store }) {
  const actions = ACTIONS.filter((action) => action.ago.includes(muscle.id) || action.syn.includes(muscle.id))
  return <Card className="detail-card" aria-label={`${muscle.cn}详情`}>
    <DetailHeader title={muscle.cn} description={`${muscle.en}${muscle.alias ? ` · ${muscle.alias}` : ''}`} onClose={store.clearSelection} />
    <CardContent>
      <div className="flex gap-2"><Badge variant="secondary">{muscle.r}</Badge>{muscle.deep && <Badge variant="outline">深层肌</Badge>}</div>
      <DetailSection title="起点"><p>{muscle.o}</p></DetailSection>
      <DetailSection title="止点"><p>{muscle.i}</p></DetailSection>
      <Separator className="my-4" />
      <DetailSection title="肌肉功能"><ul className="detail-list">{muscle.f.map((item) => <li key={item}>{item}</li>)}</ul></DetailSection>
      <DetailSection title="代表训练动作"><div className="chip-list">{muscle.ex.map((item) => <Badge variant="secondary" key={item}>{item}</Badge>)}</div></DetailSection>
      <Note>{muscle.tip}</Note>
      {actions.length > 0 && <DetailSection title="参与的关节动作 · 点击演示"><div className="chip-list">
        {actions.map((action) => <Button key={action.id} variant="outline" size="sm" className="chip-button" onClick={() => store.selectAction(action.id)}>
          <i className={`role-dot ${action.ago.includes(muscle.id) ? 'ago' : 'syn'}`} />{action.cn}
        </Button>)}
      </div></DetailSection>}
    </CardContent>
  </Card>
}

function ActionPlayer({ action, store, playing }) {
  const { progress, direction } = useSyncExternalStore(store.subscribePlayback, store.getPlaybackSnapshot)
  const concentric = action.eccFirst ? -1 : 1
  const phase = direction === 0 ? '等长收缩' : direction === concentric ? '向心收缩' : '离心收缩'
  const explanation = direction === 0 ? '保持张力，长度不变' : direction === concentric ? '发力并缩短' : '在张力下被拉长'
  return <div className="action-player">
    <div className="flex items-center gap-4">
      <Button size="icon" className="rounded-full shrink-0" aria-label={playing ? '暂停动作' : '播放动作'} onClick={store.togglePlaying}>
        {playing ? <Pause className="size-4" /> : <Play className="size-4" />}
      </Button>
      <Slider aria-label="动作进度" value={[Math.round(progress * 1000)]} max={1000} step={1} onValueChange={([value]) => store.seek(value / 1000)} />
    </div>
    <p className="phase-text">原动肌：<strong>{phase}</strong><span>（{explanation}）</span>{!playing && <Badge variant="outline">已暂停</Badge>}</p>
    <div className="angle-readings">
      {action.angs.map(([label, from, to]) => {
        const value = Math.round(from + (to - from) * progress)
        return <div key={label} className="angle-row"><span>{label}</span><div className="angle-track"><i style={{ width: `${progress * 100}%` }} /></div><output>{value}{label.includes('%') ? '' : '°'}</output></div>
      })}
    </div>
  </div>
}

export function ActionDetail({ action, store, playing }) {
  const roles = [['原动肌 · 主要发力', action.ago, 'ago'], ['协同肌 / 稳定肌', action.syn, 'syn'], ['拮抗肌 · 被拉长、需放松', action.ant, 'ant']]
  const hasDeep = [...action.ago, ...action.syn, ...action.ant].some((id) => MUSCLE_BY_ID[id].deep)
  return <Card className="detail-card" aria-label={`${action.cn}详情`}>
    <DetailHeader title={action.cn} description={action.en} onClose={store.clearSelection} />
    <CardContent>
      <dl className="action-meta"><dt>运动平面 / 轴</dt><dd>{action.plane}</dd><dt>活动范围</dt><dd>{action.rom}</dd>
        {action.side === 'L' && <><dt>演示侧</dt><dd>左腿（另一侧支撑）</dd></>}
      </dl>
      <ActionPlayer action={action} store={store} playing={playing} />
      {roles.map(([title, ids, role]) => ids.length > 0 && <DetailSection key={role} title={title}><div className="chip-list">
        {ids.map((id) => <Button key={id} variant="outline" size="sm" className="chip-button" onClick={() => store.selectMuscle(id)}>
          <i className={`role-dot ${role}`} />{MUSCLE_BY_ID[id].cn}{MUSCLE_BY_ID[id].deep && <span className="text-muted-foreground text-[10px]">深层</span>}
        </Button>)}
      </div></DetailSection>)}
      {hasDeep && <p className="subtle-note">开启视图下方的「深层肌」，可在演示中查看被覆盖的肌肉。</p>}
      {action.deep.length > 0 && <DetailSection title="深层肌 · 模型未显示"><div className="chip-list">{action.deep.map((item) => <Badge key={item} variant="outline" className="border-dashed">{item}</Badge>)}</div></DetailSection>}
      <DetailSection title="代表训练动作"><div className="chip-list">{action.ex.map((item) => <Badge key={item} variant="secondary">{item}</Badge>)}</div></DetailSection>
      <Note>{action.note}</Note>
    </CardContent>
  </Card>
}
