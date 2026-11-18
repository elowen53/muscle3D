# 锁骨的建模依据

坐标单位为米，左侧 +X 向外、+Y 向上、+Z 向前，右侧镜像。此模型是适配现有约 1.8 m 人体的教学示意，不是 CT 分割或个体解剖测量。

## 文献与几何选择

1. **Bernat et al., 2014 — The anatomy of the clavicle: a three-dimensional cadaveric study.** 68 根成人锁骨的 CT 重建：中心线长 159.0 ± 11.0 mm，两端直线距 149.4 ± 10.3 mm；男性中心线长 166.8 ± 7.3 mm。必须区分曲线骨长和端点距，不能把两者混用。[PubMed](https://pubmed.ncbi.nlm.nih.gov/24142486/)，DOI: 10.1002/ca.22288。
2. **Bachoura et al., 2013（2012 年在线发表） — Clavicle morphometry revisited: a 3-dimensional study with relevance to operative fixation.** 25 根锁骨的三维测量中，中段直径平均 10.9 mm；水平面弯曲明显，而冠状面角度接近直线。采用约 11–13 mm 的中段截面，不再使用整根等粗的 22 mm 管径。[PubMed](https://pubmed.ncbi.nlm.nih.gov/22541870/)。
3. **Gray's Anatomy, clavicle section.** 内侧 2/3 向前凸、外侧 1/3 向前凹；胸骨端较大，肩峰端上下扁平，连接肩峰内侧面。正面应近乎水平，不能把 S 形主要画在上下方向。[章节](https://resources.saylor.org/wwwresources/archived/site/wp-content/uploads/2011/07/BIO302-ch2with6c6d.pdf#page=177)。
4. **Ludewig et al., 2009 — Motion of the Shoulder Complex During Multiplanar Humeral Elevation.** 抬臂伴锁骨上提、后缩及后轴向旋转，研究平均后轴向旋转约 31°。当前版本分别处理这三个自由度，并以 SC–AC 等长约束闭合肩带连接；详见 [肩部模型](shoulder-anatomy.md)。[研究全文](https://pmc.ncbi.nlm.nih.gov/articles/PMC2657311/)。

## 本模型的实际参数

| 参数 | 采用值 / 处理 |
|---|---|
| 单侧中心线长 | 约 171 mm，成人较大体型的示意取值 |
| 胸锁端至肩锁端直线距 | 160.11 mm |
| 胸骨端中心 | (26, 1482, 66) mm；右侧 X 镜像 |
| 肩峰端中心 | (179, 1478, 19) mm |
| 两端高度差 | −4 mm，近乎水平 |
| 胸骨端上下 / 前后径 | 18 / 21 mm |
| 中段上下 / 前后径 | 最细约 11 / 12 mm |
| 外侧扁平段上下 / 前后径 | 约 7.6 / 22 mm |
| 肩峰接触标志 | (182, 1478, 19) mm，中心标志间保留 3 mm 示意间隔 |

截面值是结合文献量级与当前模型比例的建模参数，并非同一个受试者的测量数据。肩锁标志间距表示此模型的连接间隔，不作为临床正常关节间隙的断言。左右镜像是教学简化，真实人体并非严格对称。

## 连接与运动

- 锁骨用闭合的变截面曲面重建，两端是完整关节面；轴向首尾接缝平滑，端面保持独立法线。
- 增加带颈静脉切迹的胸骨柄作为胸锁关节参照；调整肩峰前内侧末端以邻接锁骨。
- 胸大肌锁骨部、三角肌前束的起点，以及斜方肌上束的锁骨止点，跟随同一锁骨刚体变换。
- 胸骨端固定于胸廓，骨体绕它转动；肩胛骨以肩锁端为连接约束进行刚性三维运动，保持锁骨长度并让肩峰持续邻接。
- 背阔肌在过顶推举末段固定包绕方向，避免最邻近方向突变导致三角面跨过肱骨头。

现有肩胛胸壁滑动仍为参考模型，未复现个体后缩轨迹、韧带受力和细小骨性附着隆起。因此不能将演示动画用于临床运动学测量。

## 验证

`tests/clavicle.test.js` 检查骨长与截面量级、S 形、网格闭合与法线，以及全部动作中刚体尺寸、胸骨端锚定、肩锁连接和左右对称性。原有 `tests/anatomy-geometry.test.js` 继续按每 5% 的动作进度检查肱骨头、股骨头和膝关节球穿模，并检查动作切换姿态。
