# 肌肉解剖图谱

使用 React 19、Vite、Tailwind CSS 4、shadcn/ui 和 Three.js 开发的交互式肌肉解剖与训练学习工具。由原来的单文件 HTML 迁移而来，保留原有肌肉资料和程序化人体模型。

## 本地开发

需要 Node.js 20.19+（20.x）或 22.12+。

```powershell
npm install
npm run dev
```

浏览器打开终端显示的地址，默认是 http://127.0.0.1:5173。React 项目通过开发服务器运行，不再直接双击 `index.html`。

```powershell
npm test          # 数据完整性、交互状态和动画时间轴测试
npm run build     # 生产构建，输出 dist/
npm run preview   # 本地预览生产构建
```

## 功能

- 拖动旋转、滚轮缩放、右键或 Shift 拖动平移，触屏双指缩放。
- 切换前后左右视角、自动旋转、深层肌图层。
- 点击模型或列表选择肌肉，查看起止点、功能和训练建议。
- 演示关节及复合训练动作，显示肌肉分工、收缩阶段及关节角度；支持暂停、继续和拖动进度。
- 中英文搜索及手机上下分栏布局。

所有数据和 3D 资源随应用打包，运行时不再依赖外部 Three.js CDN。3D 视图需要浏览器支持 WebGL 2；初始化失败时仍可浏览文字资料。

## 代码结构

```text
src/
  App.jsx                       主界面、资料列表和搜索
  components/
    AnatomyViewport.jsx         3D 视图与视角/图层控件
    Scene.jsx                   Three.js 与 React 生命周期衔接
    DetailCards.jsx             肌肉详情、动作详情和播放器
    ui/                         shadcn/ui 组件源码
  data/anatomy.js                肌肉与动作资料
  lib/atlas-scene.js             程序化模型、蒙皮、拾取和场景资源管理
  lib/atlas-store.js             界面状态、动作时间轴与订阅
  lib/utils.js                  Tailwind 样式合并
  index.css                     主题与响应式布局
tests/atlas-store.test.js        核心行为测试
```

shadcn/ui 组件通过官方 CLI 生成，可直接修改 `src/components/ui/`。项目配置位于 `components.json`，后续可用 `npx shadcn@latest add <组件名>` 添加组件。`@/` 指向 `src/`。

应用状态通过 `useSyncExternalStore` 与场景同步；WebGL 动画按刷新率运行，播放器读数限制为每秒 20 次更新。场景卸载时会取消动画、断开订阅与观察器、移除事件并释放 GPU 资源，以支持 React StrictMode 和热更新。

原始单文件版本保留在 Git 的首次提交 `efb8114` 中。
