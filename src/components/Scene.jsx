import { useEffect, useRef, useState } from 'react'
import { AlertCircle, LoaderCircle } from 'lucide-react'
import { createAtlasScene } from '@/lib/atlas-scene'

export default function Scene({ store, onHover }) {
  const host = useRef(null)
  const [status, setStatus] = useState('loading')
  useEffect(() => {
    try {
      return createAtlasScene(host.current, store, { onHover, onReady: () => setStatus('ready') })
    } catch (error) {
      console.error('Unable to initialize anatomy scene:', error)
      setStatus('error')
    }
  }, [store, onHover])
  return <>
    <div ref={host} className="scene-host" data-scene-status={status} />
    {status === 'loading' && <div className="scene-status"><LoaderCircle className="size-5 animate-spin" />正在构建人体模型…</div>}
    {status === 'error' && <div className="scene-status" role="alert"><AlertCircle className="size-5" />无法启动 3D 视图，请启用浏览器硬件加速后刷新。肌肉资料仍可浏览。</div>}
  </>
}
