import { useEffect, useRef, useState, useSyncExternalStore } from 'react'
import { Activity, ArrowUpRight, BookOpen, Dumbbell, Search } from 'lucide-react'
import { AnatomyViewport } from '@/components/AnatomyViewport'
import { ActionDetail, MuscleDetail } from '@/components/DetailCards'
import { Badge } from '@/components/ui/badge'
import { Button } from '@/components/ui/button'
import { Input } from '@/components/ui/input'
import { ScrollArea } from '@/components/ui/scroll-area'
import { Tabs, TabsContent, TabsList, TabsTrigger } from '@/components/ui/tabs'
import { ACTIONS, ACTION_BY_ID, AGROUPS, MUSCLES, MUSCLE_BY_ID, REGIONS } from '@/data/anatomy'
import { createAtlasStore } from '@/lib/atlas-store'
import { cn } from '@/lib/utils'

function AtlasList({ groups, items, groupKey, selected, onSelect, query }) {
  const term = query.trim().toLowerCase()
  const filtered = items.filter((item) => `${item.cn} ${item.en} ${item.alias || ''} ${item[groupKey]}`.toLowerCase().includes(term))
  if (!filtered.length) return <div className="empty-state"><Search className="size-7" /><p>没有找到相关内容</p><span>试试肌肉名称、英文名或身体部位。</span></div>
  return groups.map((group) => {
    const matches = filtered.filter((item) => item[groupKey] === group)
    if (!matches.length) return null
    return <section className="atlas-group" key={group} aria-label={group}>
      <h3>{group}<span>{matches.length.toString().padStart(2, '0')}</span></h3>
      <div className="atlas-grid">
        {matches.map((item) => <Button variant="outline" key={item.id} aria-pressed={selected === item.id} onClick={() => onSelect(item.id)} className={cn('atlas-item', selected === item.id && 'is-selected')}>
          <span className="atlas-item-copy"><span className="atlas-item-title">{item.cn}{groupKey === 'r' && item.deep && <Badge variant="outline" className="deep-badge">深层</Badge>}</span><span className="atlas-item-english">{item.en}</span></span>
          <ArrowUpRight className="item-arrow" />
        </Button>)}
      </div>
    </section>
  })
}

export default function App() {
  const [store] = useState(createAtlasStore)
  const state = useSyncExternalStore(store.subscribe, store.getSnapshot)
  const [query, setQuery] = useState('')
  const scrollContent = useRef(null)
  useEffect(() => {
    // Radix ScrollArea owns the scrollable viewport, not the content element.
    scrollContent.current?.closest('[data-radix-scroll-area-viewport]')?.scrollTo({ top: 0 })
  }, [state.tab, state.muscle, state.action])
  const muscle = MUSCLE_BY_ID[state.muscle]
  const action = ACTION_BY_ID[state.action]

  return <div className="app-shell">
    <header className="app-header">
      <a href="./" className="brand" aria-label="肌肉解剖图谱首页"><span className="brand-icon"><Activity className="size-5" /></span><span>肌肉解剖图谱<small>ANATOMY ATLAS</small></span></a>
      <div className="header-caption"><span className="header-divider" />健美训练 · 从理解身体开始</div>
      <Badge variant="outline" className="header-badge"><span className="status-dot" />3D 交互学习</Badge>
    </header>
    <main className="workspace">
      <AnatomyViewport store={store} />
      <aside className="library-panel" aria-label="解剖学习资料">
        <div className="library-heading"><div><p className="eyebrow">EXPLORE YOUR BODY</p><h2>身体的运动地图</h2></div><Badge variant="secondary">{MUSCLES.length} 块肌肉</Badge></div>
        <Tabs value={state.tab} onValueChange={(tab) => { setQuery(''); store.setTab(tab) }} className="library-tabs">
          <TabsList className="library-tab-list"><TabsTrigger value="m"><BookOpen className="size-4" />肌肉图谱</TabsTrigger><TabsTrigger value="a"><Dumbbell className="size-4" />关节动作</TabsTrigger></TabsList>
          <div className="search-field"><Search className="size-4" /><Input aria-label="搜索肌肉或动作" placeholder={state.tab === 'm' ? '搜索肌肉、英文名或部位…' : '搜索关节或训练动作…'} value={query} onChange={(event) => setQuery(event.target.value)} /></div>
          <ScrollArea className="library-scroll"><div ref={scrollContent} className="library-content">
            <TabsContent value="m" className="m-0" tabIndex={0}>
              {muscle && <MuscleDetail muscle={muscle} store={store} />}
              <AtlasList groups={REGIONS} items={MUSCLES} groupKey="r" selected={state.muscle} onSelect={store.selectMuscle} query={query} />
              <p className="library-note">肌肉按解剖学起止点和纤维走向建模，随关节运动被拉长或缩短。白色部分为肌腱与腱膜；标有「深层」的肌肉可通过切换图层查看。肩胛下肌、臀小肌等完全被骨骼遮挡的肌肉仅以文字说明。</p>
            </TabsContent>
            <TabsContent value="a" className="m-0" tabIndex={0}>
              {action && <ActionDetail key={action.id} action={action} store={store} playing={state.playing} />}
              <AtlasList groups={AGROUPS} items={ACTIONS} groupKey="g" selected={state.action} onSelect={store.selectAction} query={query} />
              <p className="library-note">活动范围为健康成年人的参考值，个体差异明显。「向心 / 离心」按对抗重力或外部阻力的常规训练情形标注。</p>
            </TabsContent>
          </div></ScrollArea>
        </Tabs>
        <div className="panel-footer"><span className="status-dot" />探索 · 理解 · 科学训练<span>{ACTIONS.length} 组动作演示</span></div>
      </aside>
    </main>
  </div>
}
