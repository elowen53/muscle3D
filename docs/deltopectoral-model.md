# 三角肌三束与三角肌胸大肌沟实心放样模型

核对日期：2026-11-26。

## 解剖与几何结构

三角肌分为**前束（`delt_ant`）**、**中束（`delt_mid`）**与**后束（`delt_post`）**三块独立水密闭合的圆润实心放样肌腹（代码见 `src/lib/shoulder-loft.js`）：

1. **分束骨面足印**：前束严格起于锁骨外侧 1/3（不跨肩锁关节线性桥接），中束起于肩峰外侧缘弧线，后束起于肩胛冈下唇，远端共同汇入肱骨三角肌粗隆 V 形止点（经 `armBoneField('humerus')` 贴合骨面）。中束表面含多羽状肌束纵向浅起伏。
2. **三角肌胸大肌沟（Deltopectoral groove）**：锁骨端保留约 `29 mm` 的锁骨下三角间隙（参考 [Imazato 等，2023](https://pmc.ncbi.nlm.nih.gov/articles/PMC9983183/) 与 [AO Surgery Reference](https://surgeryreference.aofoundation.org/orthopedic-trauma/adult-trauma/proximal-humerus/approach/deltopectoral-approach-to-the-proximal-humerus)），向下逐渐收窄，远端由三角肌前束覆盖胸大肌止点浅面。

## 动态包绕与防“架空拱桥”

- **导引向量解耦与自适应衰减**：静止位导引偏移拆分为沿弦向峰值位置偏移与正交外凸拱度，随起止点弦长缩短及举升角平滑衰减，配合含深面半厚度的肱骨头/大小结节椭球包绕，消除外展与推举中段（`~90°`）肌腹悬空拱起离开肱骨头的空洞。
- **固定定向正交标架与实心端盖**：静止位一次性确定 `orientSign`，沿中心线限速输运正交标架并仅在纯横向方向施加保体积膨胀，弯曲起点采用对称条带独立顶点端盖，启用 `THREE.FrontSide`。

## 自动化验证

- `tests/deltopectoral.test.js`：验证近端锁骨三角宽度与向下收窄趋势、前束对胸大肌远端止点的浅深覆盖与五束独立拾取、全肩部动作下三束正体积实心流形、肱骨 SDF 防穿透及中段外展/推举贴合肱骨头不架空。
- `tests/anatomy-geometry.test.js`：验证全 26 个动作全程及动作切换插值下关节与肱骨无肌肉穿透。
