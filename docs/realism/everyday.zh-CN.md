# 日常精细操作的两轮实景对照

这里覆盖 29 个日常工位。[键帽压装](keycap.zh-CN.md)另有专门的偏心与卸载试验。下表工位链接打开相应实景，零件资料和每个来源的适用范围见[实景索引](everyday.json)。部分照片展示同类产品或拆卸过程，仅用于判断可见结构、用料与遮挡。照明、粗糙度、层高与边缘尺寸属于建模假设，仍需带标尺的近摄与测量数据校准。

1. `reference-r1` 区分接触件与外壳的材料。沿工件自身坐标布置抛光纹、织物、纸纤维或薄膜的微表面，保留原件色层和运动关系。
2. `reference` 加入与工件一起运动的接缝、收口或工艺层，再处理实际支撑面与入窗光线。重点核对运动件与配合面有没有被新几何封住。部分细节小于远景像素，应在腕部近景核对。
3. 两轮沿用现有碰撞体、求解器和判分。桌面作业区保持净空。没有按照片塞入夹手、邻瓶或散件，避免出现视觉上妨碍操作、碰撞模型里却不存在的物体。

## 逐站记录

末列为种子 4 和 13 各自的最大采样位移差，单位 mm。每次对同一物体比较静置与侧推，见下文试验条件。数值大小不能用来给工位真实度排序。

| 实景与工位 | 取证重点和第一轮材料 | 第二轮工件和环境 | 受力体 | 4 / 13 |
| --- | --- | --- | --- | --- |
| [活页本](<https://www.wellappointeddesk.com/2015/01/inside-my-filofax-original-planner-personal-size/>) `binder` | 侧签、纸边与镀铬扣环 | 沿 6 个冲孔补纸浆切边，保留孔内径，浅色层板台面 | `punched` | 4.93e-05 / 0.00138 |
| [瓶盖](<https://cdnimg.webstaurantstore.com/images/products/large/800622/2762729.jpg>) `bottle` | 手遮住盖缘时的注塑纹与 PET 瓶身 | 盖顶模具同心痕，细亮石英台面，保留螺纹模型 | `cap` | 0.204 / 0.204 |
| [木柜](<https://www.ikea.com/gb/en/p/ivar-cabinet-pine-40033763/>) `cabinet` | 木柜纹理、层板阴影与锁芯金属 | 沿转子端面加工细圈，孔口保持通畅，深色木桌 | `key` | 0.296 / 0.272 |
| [置物木柜](<https://www.ikea.com/gb/en/p/ivar-cabinet-pine-40033763/>) `cabinet-stocked` | 层板遮挡、釉面、书页和木材 | 给可移动书芯补分帖边，与柜门转子独立运动 | `journal` | 0.522 / 0.524 |
| [换芯](<https://static2.jetpens.com/images/a/000/128/128952.jpg?q=90&s=bb26ffab34a47462f60ef0b138e337b6>) `change-refill` | 退芯后笔杆与旧芯分离，树脂与金属笔头 | 新旧芯分别收口，保留套筒滑动，浅色工作台 | `spent` | 0.72 / 0.00846 |
| [木箱](<https://thumbnail.coupangcdn.com/thumbnails/remote/657x657q90trim/image/vendor_inventory/e0be/36faee0fb5b9fe72456d2d68073bec01183922f8ead2bdae20320b76d7c9.jpeg>) `chest` | 箱盖、铰链、绒衬和清漆木面 | 按箱锁半径重做端面细圈，区别于柜锁，浅色层板 | `key` | 0.278 / 0.277 |
| [置物木箱](<https://i.etsystatic.com/19004331/r/il/1eb909/1928163440/il_794xN.1928163440_8eg3.jpg>) `chest-stocked` | 盖板撑杆遮挡与首饰金属面 | 手镯外沿补拉丝带，保留与衬里的相对运动 | `bangle` | 0.0703 / 0.0702 |
| [门钥匙](<https://www.ikea.com/gb/en/p/ivar-cabinet-pine-40033763/>) `door-key` | 木门、铜件与钥匙握持位置 | 钥匙柄穿孔两侧压边，门厅地砖用室内柔光釉 | `key` | 0.069 / 0.069 |
| [耳套](<https://img.ixbt.site/live/images/original/00/96/98/2023/08/11/852d467b41.jpg>) `ear-tip` | 硅胶边缘与刚性耳机壳 | 在裙边卡口上方补分型痕，耳套底部留净空，客厅木桌 | `sleeve` | 3.9 / 5.4 |
| [充电盒](<https://unsplash.com/photos/a-pair-of-ear-buds-sitting-next-to-a-laptop-ysGi_INOZsQ>) `earbuds` | 盒盖、耳机与木桌反差 | 补随盒盖转动的两端铰筒边，细木纹台面 | `bud_L` | 0.546 / 0.782 |
| [金属笔](<https://www.wellappointeddesk.com/2014/12/review-parker-jotter-ballpoint-pen/>) `jotter` | 笔筒拉丝、按键与金属笔芯 | 笔尾卷边与按键肩独立定位，暖色木桌 | `cartridge` | 5.32 / 4.53 |
| [金属笔换芯](<https://images.squarespace-cdn.com/content/v1/5005c8fc84ae929b37214ebd/1404706359527-F2R1ZBSTSHSFG1UCP8D9/image-asset.jpeg>) `jotter-change` | 分开的旧芯、笔杆与钢簧 | 新旧笔芯各自卷边，弹簧保持在机械模型位置 | `spent` | 2.48 / 2.47 |
| [MNT 圆口](<https://www.jeffgeerling.com/blog/2024/mnt-reform-hackable-laptop-not-everyone/>) `laptop-power` | 手腕、引线和电源口的遮挡，橡胶与镀层 | 沿锥形握把两侧补合模线，金属端口收口，浅木桌 | `lead` | 0.718 / 0.794 |
| [MNT USB-C](<https://mntre.com/media/reform_md/2022-07-01-july-update.html>) `laptop-usbc` | 线缆弯曲、胶套和插头外壳 | 胶套与线皮交界补两条压边，偏灰层板 | `lead` | 0.137 / 0.000237 |
| [相机镜头](<https://i1.adis.ws/i/canon/3086C003_Battery-Grip-BG-E22_03?aspect=1%3A1&bg=rgb%28245%2C246%2C246%29&fmt=webp&qlt=80&sm=aspect&w=940>) `lens` | 镜尾、卡口与防滑胶圈的反差 | 前端压圈车纹，保留光学通径与标记，2.8 mm 皮垫 | `lens` | 0.281 / 0.274 |
| [洗衣滤网](<https://hc.com.vn/i/ecommerce/media/ck2943518-bo-loc-xo-vai-bi-tac-may-giat-khong-xa-duoc-nuoc.jpg>) `lint-filter` | 内桶侧壁、拨片、白色树脂和滤丝 | 经纬实际上下交替，滤盒周围采用磨砂矿物台面 | `filter` | 7.33e-05 / 7.19e-05 |
| [打印宝箱](<https://raw.githubusercontent.com/DrLex0/print3D-hinged-locked-treasure-chest/36c6c585fdd85482ad17b132da84be9e6bab284b/images/chest1.jpg>) `lockbox` | 成品合页、扣钩和打印层纹 | 保留零件原形，以 0.20 mm 假设层高替换箱体木纹，木桌承托 | `bow` | 0.232 / 0.2 |
| [磁吸供电](<https://dpg.danawa.com/mobile/community/view?boardSeq=28&listSeq=5069525>) `mac-mag` | 侧接口、编织线和铝壳的反射 | 灯孔与尾套分别压边，木桌纹理与 USB-C 款一致 | `plug` | 0.000206 / 0.0002 |
| [USB-C 供电](<https://dpg.danawa.com/mobile/community/view?boardSeq=28&listSeq=5069525>) `mac-usb` | 侧面净空、插片与线编织层 | 沿尾套两处不同直径收口，保留接口内部净空 | `plug` | 0.000352 / 0.000226 |
| [方口供电](<https://frankfurt.apollo.olxcdn.com/v1/files/hukr07ztfkad-BG/image%3Bs%3D3024x4032>) `p52` | 开盖角度与线圈，黑胶和黄色绝缘体 | 方形插头两宽面补椭圆冲压痕，浅色工作台 | `plug` | 0.0966 / 0.000324 |
| [椭圆耳套](<https://cdn.mobilecity.vn/mobilecity-vn/images/2022/09/cach-thay-num-tai-nghe-airpods-pro-va-test-do-vua-van-1.jpg>) `pods` | 硅胶套口与细金属网 | 沿椭圆声孔做贴合压边，暖灰桌面 | `tip` | 2.15e-05 / 2.03e-05 |
| [笔芯装配](<https://pilotpen.com.au/img/containers/images/pens/g2-retractable/g2-refilling.jpg/25c22c14e9f403aa877cd92da4dce80f/g2-refilling.jpg>) `refill` | 笔芯两端支撑与手指遮挡，树脂和铜材 | 黄铜笔尖缩口与套筒收边，浅色工作台 | `cartridge` | 5.8 / 2.68 |
| [遥控器](<https://retrounit.com.au/cdn/shop/products/284894014342-2.jpg?v=1658866083&width=1946>) `remote` | 双槽、弹簧与电池包膜 | 两节电池各有包膜搭缝与端部卷边，修正沙发与地毯支撑 | `aa1` | 0.581 / 6.4 |
| [衬衫扣](<https://dziendobry.tvn.pl/_e/i/najnowsze/cdn-zdjecie-twc2jp-guziki-w-damskich-i-meskich-koszulach-dlaczego-znajduja-sie-po-przeciwnych-stronach-ph5780764/alternates/WEBP_SQUARE_1280>) 与[扣眼试验](shirt-closure.zh-CN.md) `shirt-button` | 牛津纺正反面、缝线与门襟重叠 | 补齐交叉缝线和包绕线柄，按受力位置重建扣眼边缘，保留上层门襟对纽扣的遮挡 | `band` | 1.7e-05 / 1.27e-05 |
| [订书机](<https://i5.walmartimages.com/asr/527d342a-18cb-4528-9af4-0cbd9fffeace.bd42092ce2c08cc6340038d3c5952188.jpeg?odnBg=FFFFFF&odnHeight=768&odnWidth=768>) `stapler` | 压盖、金属导轨、整排钉冠 | 两条薄胶跨钉冠，避开钉腿，中色木桌 | `staples` | 3.15 / 3.16 |
| [圆口供电](<https://miro.medium.com/v2/resize%3Afit%3A1400/1%2A03t0XaU-YAcPiNwAUVyQzg.jpeg>) `x230` | 线圈与电源头，黑色外壳及金属套 | 在绝缘环后补车削端面和金属肩，木质书桌 | `plug` | 2.73 / 2.24 |
| [绿萝](<https://hort.extension.wisc.edu/articles/pothos-epipremmum-aureum/>) `yellow-leaf` | 叶面蜡质、枝叶层次与陶盆 | 按盆壁局部半径补拉坯纹，阳台保留低光泽防滑砖 | `leaf0/blade` | 0.426 / 0.314 |
| [自封袋](<https://static01.galaxus.com/productimages/5/3/5/1/0/8/7/8/4/3/0/2/8/9/1/1/1/6/0/d056dd80-f132-4817-a291-d2707a0fd18c_cropped.jpg_720.jpeg>) `zip-bag` | 透明膜与边缘压合区 | 边焊线共用薄膜变形权重，厨房石面采用柔光釉 | `pouch` | 5.91e-05 / 5.71e-05 |
| [夹克拉链](<https://guide-images.cdn.ifixit.com/igi/lWCWBgmBBOTEcUey.medium>) `zipper` | 布带、缝线与金属拉片 | 在摆动拉片两侧补压铸边，保留穿孔，灰木工作台 | `slider` | 0.000559 / 0.000532 |

## 可核对的几何改动

- 洗衣滤网原来两组丝中心面分别为 4.57 和 4.62 mm，丝半径为 0.100 和 0.074 mm。两丝交叠 0.124 mm，影响 57 × 141 个交叉点。新版保留平面节距，在 4.595 mm 上下交替偏移 0.104 mm。按折线最大斜率计算，相邻经纬中心线的最小距离扣除半径后仍大于 0.009 mm，滤丝保持在托板与格栅之间。接触仍用滤盒包络，未模拟单丝弹性。
- 原住宅桌腿端点为 −20.5 和 −721.5 mm。桌板下表面在 −32 或 −34 mm，地板在 −732.5 mm，因此上端穿入 11.5 或 13.5 mm，下端悬空 11 mm。新版按桌板厚度调整腿长。客厅先将地毯落地，再以地毯顶面支承桌脚和沙发脚。原有五间桌面摄影棚补入地板、四腿与横撑。支承结构属于布景，未加进可操作区域的碰撞模型。
- 设有格窗的住宅房间将一整块斜穿窗框的面光拆分为窗外四个光源，保留总功率 21.1 W 和原天光环境。阳台和使用独立灯组的摄影棚保留各自照明。

## 机载画面的局限

在种子 4 的 384 × 288 重置画面中，木柜换用深木桌后与浅色柜体边缘更容易区分。门钥匙和瓶盖的细圈在头部远景下很难辨认。带物品的木箱仍然合盖，手镯被遮住，钥匙在头部画面下边缘被裁切，左腕也只拍到一部分。笔芯拆换工位两侧腕图主要是夹爪和桌面。保留这些初始可视性限制与机载相机标定。要评价箱内物品、锁芯或笔头细节，还需要执行靠近和开盖动作，不能仅靠初始图作结论。

按同一标定把每站受力物体和两把置物柜箱的钥匙投影到三个 640 × 480 原生相机平面，共 31 个点。种子 4 下，`chest` 和 `chest-stocked` 钥匙中心都在头部 (313.70, 491.42)、左腕 (646.15, 55.46)、右腕 (−85.40, 40.37)，三个中心投影均出界。种子 0、13 和 26 复测时两把钥匙中心都在头部视场内。种子 4 下 `mac-mag` 与 `x230` 的插头中心位于头部视场下方，左腕均可见。这里只检查视锥，不推断无遮挡，也不向策略提供投影信息。

三视角复查还发现 `mac-mag`、`mac-usb`、`p52` 和 `x230` 的铝盖、掌托或黑色外壳有错误的三角形高光。模型导出曾将 5° 的平滑阈值转成布尔值，使平面与倒角共用法线。仅在这四台电脑的最终档保留角度，重新渲染 12 张图，四个初始状态摘要逐一一致，三角形高光消失。部分腕图仍能看到短线缆的自由端。模型只计算有限长度链节，没有用一条穿过夹爪的虚构延长线掩盖截尾。

## 物理试验和边界

[58 对试验原始记录](everyday-response.jsonl)包含每次运行的模型摘要、目标质心、力值、三次位移向量、网格与碰撞检查。AC-One 保持初始关节和夹爪目标。每对试验同模型、同起点，分别静置和沿世界正 X 方向对指定体质心施加自身重力大小的 0.8 倍，持续 25 ms，卸力后继续 50 ms。每 25 ms 记录一次两条轨迹的质心间距。表中只取三个采样值的最大值，未测连续峰值。

116 次运行均完成三步控制，几何和网格检查有效，无求解器警告，也没有在机器人保持原位时被误判成功。两个布局下遥控器电池分别偏离 0.581 和 6.40 mm，值得进一步检查电池朝向、接触法向和滚动约束。固定方向小载荷不能验证沿插入轴的阻力，也不能证明夹取、旋转或扣合成功。用两颗种子筛查异常无法代替实物力曲线和完整闭环策略评测。

## 复查

在仓库根目录运行。物理记录使用新文件以免覆盖既有试验。支撑检查使用实际 Blender 网格的世界坐标，覆盖书桌、摄影台、置柜台、客厅、叠衣台和厨房六种结构，每种各测一次整板和一次带立柱开口的布局。12 组均通过，脚高和板高容差为 0.002 mm。最后一条仅示范对比三站，替换工位名可重复其他项目。

```bash
bash milli python -m unittest tools.test_living_reference
bash milli python -m tools.check_living_response runs/living-response.jsonl
engine/optics/cpu/bin/python tools/check_living_support.py
bash milli python -m tools.check_living_framing --seed 4
bash milli python -m tools.realism runs/living-review --capture --cells lint-filter remote lens --profiles realistic reference-r1 reference --seed 4
```
