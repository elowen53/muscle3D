# 大腿肌群建模核对

核对日期：2026-11-17。范围：股四头肌、内收肌群、股二头肌、半腱肌与半膜肌，以及其与臀髋、髌骨和小腿近端的衔接。

## 解剖依据

以华盛顿大学放射科肌肉图谱核对附着点，以该校[肌肉解剖教学材料](https://courses.washington.edu/pbio375/muscle/muscle-anatomy-material.html)核对前、内、后侧层次：

- [股直肌](https://rad.uw.edu/muscle-atlas/rectus-femoris)起于髂前下棘与髋臼上方，位于股中间肌浅面；[股外侧肌](https://rad.uw.edu/muscle-atlas/vastus-lateralis)、[股内侧肌](https://rad.uw.edu/muscle-atlas/vastus-medialis)和[股中间肌](https://rad.uw.edu/muscle-atlas/vastus-intermedius)起于股骨，向髌骨上缘及两侧汇合。实现中缩小股直肌相对横径、增加股中间肌的深层覆盖，延长股内侧肌近端，并将其较饱满的肌腹保留在远端。三个股肌不再随小腿直接牵走髌骨端。
- [长收肌](https://rad.uw.edu/muscle-atlas/adductor-longus)从耻骨向股骨粗线中段展开；[短收肌](https://rad.uw.edu/muscle-atlas/adductor-brevis)止于更近端的耻骨肌线及粗线。[大收肌](https://rad.uw.edu/muscle-atlas/adductor-magnus)包括向股骨后面广泛附着的内收部，以及从坐骨结节向收肌结节走行的腘绳部。分别用扇面和纵向部件表示，避免全部画成直达膝下的平行肌束。
- 补入[耻骨肌](https://rad.uw.edu/muscle-atlas/pectineus)；[股薄肌](https://rad.uw.edu/muscle-atlas/gracilis)保留细长形态，跨膝进入胫骨近端内侧。五块内收肌仍在原有合并条目中共同选择。
- [股二头肌长头](https://rad.uw.edu/muscle-atlas/biceps-femoris-long-head)从坐骨结节区域走向腓骨头；补入从股骨起始的[短头](https://rad.uw.edu/muscle-atlas/biceps-femoris-short-head)，避免把短头也画成跨髋结构。[半腱肌](https://rad.uw.edu/muscle-atlas/semitendinosus)位于较浅层，延长细长远端腱至鹅足；[半膜肌](https://rad.uw.edu/muscle-atlas/semimembranosus)较宽扁、偏深，其远端止于胫骨内侧髁后面。近端位于臀大肌覆盖之下，保留膝后内、外侧肌腱分离。

比例参考同时考虑 [Handsfield 等，2014，35 块下肢肌肉 MRI 研究](https://pubmed.ncbi.nlm.nih.gov/24368144/)：肌肉体积与体型相关，肌长与肢段长度相关，不能以一套绝对尺寸代表所有人。本次未使用受试者分割网格或逐肌实测体积进行拟合。

## 建模与运动

仍使用原有约 1.8 m 示意人体和 430 mm 大腿骨段。股直肌上端参考高度 947 mm，股内侧肌近端延至 875 mm；四头肌远端集中在约 535–540 mm 的髌骨上部区域。坐骨起始区域约 880–889 mm，鹅足参考高度约 450–452 mm。这里的坐标是适配现有骨架的参数，**不是正常人体的测量标准**。

跨关节的长肌束先根据骨盆、股骨和胫骨运动更新中心路径，再沿路径平行输运截面方向，减少原先逐顶点混合蒙皮造成的肌腱挤折。短头仅接受股骨与小腿运动，三个股肌仅随股骨。跨髋腘绳肌的近端在需要时沿髋内侧避让关节球，同时保留两端附着。内收肌扇面保留骨盆端与股骨端；大收肌内收部在大幅屈髋时平滑过渡到髋内侧弧形路径，避免扇面内翻。片状肌的背面厚度较薄，作为避免弯曲内侧自交的可视化近似。

## 验证与边界

`tests/thigh-muscles.test.js` 检查肌头及成员完整性、前后层次、臀大肌对腘绳肌近端的覆盖、四头肌相对横径与髌骨衔接，以及单独屈膝不牵动三个股肌。对髋屈伸、外展内收、屈伸膝、深蹲和髋铰链共 168 个姿态检查双侧表面与背面法线、有限坐标、跨关节肌腱两端和内收肌股骨附着点。另保留全模型动作穿出、胸腹部和臀髋回归。

当前骨骼仍为简化结构，未细分髂前下棘、粗线、收肌结节、腓骨头及全部髌骨支持带。股直肌两近端头、半膜肌腱膜和大收肌裂孔未完整重建；肌束体积、滑移与接触为教学近似，不是个体 MRI 模型或有限元模拟。抽样检查不能保证所有任意组合姿态都无自交。
