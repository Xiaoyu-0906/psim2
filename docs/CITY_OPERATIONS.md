# 城市交通操作、编辑颗粒度与仿真反馈

读这份说明时可以跟着[城市样例](../examples/live_city.py)和[接入指南](CITY_TRAFFIC.md)操作。下表中“已接入”指仓库内的实验接口，“文件”指已有的 SUMO 文件输入，“受限”标明需要保护的状态，“待做”是下一步设计。宿主负责城市逻辑和画面，psim2 负责交通结果。下文描述项目自己的接口，未假设商业游戏提供了相同的接口。

## 怎样把玩家操作落到仿真里

```mermaid
flowchart LR
    edit["道路编辑器"] --> draft["道路草稿与车道名"]
    draft --> gen["后台编译候选图"]
    gen --> commit{"步边界核对版本和占用"}
    commit -->|不兼容| old["保留旧图并报告原因"]
    commit -->|通过| net["已生效路网与信号"]
    buildings["住宅、工厂和站台"] --> doors["方向、入口和里程"]
    doors --> need["有界出行队列"]
    need --> plan["查路与批量派车"]
    net --> plan
    plan --> agents["车辆、行人和乘客"]
    net --> agents
    agents -->|原路不通| repair{"剩余路线可达"}
    repair -->|可达| agents
    repair -->|不可达| wait["保留任务或走一次合法回路"]
    wait -->|连通性变化| repair
    agents --> output["姿态、活动、灯光、站点和转移事件"]
    output --> host["宿主显示与业务结算"]
```

以工厂新开一条装卸口为例。建筑系统先给出货车能进出的道路、方向和里程。订单系统决定这次货物的去处、允许的车型和最早发车时间。宿主可以先查几个门的路线与成本，再提交一趟货运任务。提交后还需等待可用车道和足够的发车间距。卡车在途中遇到施工，由微观仿真根据剩余通路决定绕行、等待或重入。只有仿真报告到达，宿主才有依据执行交货。入口移走、任务取消、施工离网和抵达需要分别记账。

| 决策 | 长期拥有这份数据的系统 | 交接内容 |
|---|---|---|
| 在哪里画路、道路属于谁、花费多少、怎样表现挖填方 | 城市编辑器 | 定稿的有向路、节点、XYZ 折线、断面、通行条件、车道连接和控制方案 |
| 谁上班、哪座厂要货、哪里需要消防车 | 城市需求系统 | 任务 ID、出发位置、目的地、最早时间、可用的交通方式和车型。到达期限与订单优先级留在宿主 |
| 选哪个门、去哪个停车场、派哪辆车 | 城市调度系统 | 可分批询问不同起终点的道路通路，综合服务能力和价格后派单。当前查路不预占车位或座位 |
| 走哪条路、换道、跟车、让行、排队和进出站 | psim2 | 车辆或行人的实际行程、位置、速度、前后车、路口状态和完成情况 |
| 是否显示、怎样插值、播放哪组灯光与动画 | 游戏客户端 | 接收可见姿态和不连续事件。渲染延迟、摄像机和模型偏移不改变仿真状态 |

参照范围来自公开的[道路工具](https://www.paradoxinteractive.com/games/cities-skylines-ii/features/road-tools)、[交通与寻路](https://www.paradoxinteractive.com/games/cities-skylines-ii/features/traffic-ai)和[客货运输](https://www.paradoxinteractive.com/games/cities-skylines-ii/features/public-cargo-transportation)。道路断面参考 Road Builder 的[道路配置](https://github.com/JadHajjar/RoadBuilder-CSII/blob/ceae1d9b1163825f1511a790c2b0b9c97588a948/RoadBuilder/Domain/Configurations/RoadConfig.cs)和[单段配置](https://github.com/JadHajjar/RoadBuilder-CSII/blob/ceae1d9b1163825f1511a790c2b0b9c97588a948/RoadBuilder/Domain/Configurations/LaneConfig.cs)。车道连接参考 Traffic 的[修改记录](https://github.com/krzychu124/Traffic/blob/541052af35b3d60ed1004e1fd65a2560a894fe59/Code/Components/LaneConnections/ModifiedLaneConnections.cs)，其中有车道序号、方向组、位置和原道路。相位顺序另参考 [Traffic Lights Enhancement 的说明](https://github.com/slyh/Cities2-TrafficLightsEnhancement/blob/7dabdeedab984333b836c8a6fc022446b9e2bc8a/GUIDE.md)及[按汽车、轨道、行人区分信号组的方式](https://github.com/slyh/Cities2-TrafficLightsEnhancement/blob/7dabdeedab984333b836c8a6fc022446b9e2bc8a/TrafficLightsEnhancement/Components/SubLaneGroupMask.cs)。这些来源有不同的作者和功能范围。信号方案与秒数分开存，固定时长属于本项目提供的控制方式。

## 道路、车道与路口

| 玩家动作 | 交通输入与处理 | 边界与验收 |
|---|---|---|
| 直路、弯路、自由曲线、网格 | 已接入 `RoadPlan.junction` 与 `road`。编辑器采样曲线为 XY 或 XYZ 折线，给出道路 ID、起终点与速度 | 检查方向、端点、转弯半径和零长段。吸附、平滑、道路自动相交切分由编辑器负责 |
| 双向、单行、逆向改造、中央隔离带 | 每个通行方向一条有向路。左右行由草稿的 `left_hand` 指定。分隔带占用的宽度体现在两条线的几何间距 | 调换起终点要新建有向路 ID。旧路不能改成无关方向后复用身份。分隔带开口需要真实连接 |
| 高速主线、集散道、加减速车道、匝道、编织区 | 已接入多条有向道路、路段优先级、限速、车类、换道权限、加速道标记、连接速度和视距 | 汇入和分流要给足可换道长度。匝道桥下面的街道只在平面相交，不共享节点。匝道坡度与结构净空由宿主检查 |
| 桥、隧道、跨层车站 | 输入高程，按三维折线返回车道位置和高程。各层用独立节点和道路 | 几何 Z 不构成通行许可。当前施工车身相交检查以平面为主，可能保守地延后上下层重入 |
| 在原路中间拉出新路口 | 已接入整图替换。拆分旧路、新建中间节点和新路段，重连车道和灯组 | 分段后按原上下游节点、投影与里程寻找候选。无真实空位继续等。门、站台、检测器的旧引用要一并审查 |
| 拆路、拆路口、合并路口 | `remove_road` 和 `remove_junction(cascade=True)` 移除关联的箭头与过街配置。运行时 `live=True` 维护任务 | 草稿转换或迁移失败保留旧图。没有目标路时等恢复，禁止把任意最近道路当作已到达。整张图不能变成零条边 |
| 改变道路模板、加公交道或重排断面 | `section` 替换单方向断面，`lane` 修改一条车道。每方向最多 8 条，包括单独定义的人行道。路内可命名 `key` | `lane_ids()` 只表示这份草稿的名字到编译编号映射。以生效版本交换，不能把上次的 2 号车道视为永久对象 |
| 细化实线、虚线、导流线和虚实并线 | `changeLeft`、`changeRight` 指定允许向相邻方向变道的车辆类别。路内分段的规则应先拆边。纯装饰线由渲染器处理 | 装饰纹理不限制车流。换道许可、通行车种和路口转向是三个独立条件。车道长短和排队可能让一次合法换道来不及发生 |
| 车道宽度、限速、停车线、专用车道 | `width`、`speed`、`endOffset`、`allow` 或 `disallow`、`acceleration`。按车种设限。临时规则可发[批量命令](NET_UPDATES.md) | 车道数、长度或拓扑变化仍需候选图。校验车型宽度、停靠侧和剩余距离。没有把标线颜色当作交通规则 |
| 画一根转向箭头或禁左 | `connections` 给出某个进口的完整机动车箭头。`prohibit` 单独屏蔽一个来路与去路的组合。`[]` 全关，`None` 恢复推断 | 由有向边对定义禁转，几何左或右由编辑器判定。保留自动生成的步行区入口。编译后逐一反查实际箭头，缺失车道或悄悄多出的车辆连接都要退回 |
| 调整某条连接的行为 | 每个箭头可附 `visibility`、`keepClear`、`speed`、`contPos`、`indirect`，由 netconvert 生成内部连接 | 前两项进入通行视距与路口留空判断。其余按编译得到的内部车道和转向生效。完整的每冲突对优先级绘制、可视冲突图仍待做 |
| 让行、停牌、拉链合流、环岛 | `priority`、`right_before_left`、`allway_stop`、`zipper`，配合有向环路和进出口。道路级优先级与连接级规则分开 | 整体优先级可表达。自动把任意路口转换成环岛、还原各进口几何，以及按车道组设全套优先关系需编辑器支持 |
| 添加或撤除信号灯、调整相位 | `traffic_light` 生成初始方案。`signal_groups` 读取实际动作，`signal_cycle` 绑定固定相位和偏移，`reset_cycle` 恢复生成方案 | 组次序、成员、车道名绑定变化时废弃旧方案。禁止未经原方案联合放行的多组同时保护绿。该检查不证明黄灯清空、安全绿间隔或行人最短清空时间 |
| 斑马线、行人灯、人行道、步行街 | 人行道由车种许可表达。`crossing` 给出节点、被跨道路、宽度和优先设置，`remove_crossing` 删除。生成后核对路口与道路集合 | 保留已占用的实体通道。前方过街被撤销时，可从普通人行道重算剩余路径，断路时进入 `waiting-path`。正在使用的通道、过街优先权或步行模型改变时仍可拒绝 |
| 临时封闭、施工与撤销 | 能用通行权限或限速批次表达就无需重编全图。结构变更在草稿里组合成自洽候选，按版本提交。撤销用新版本重发上一个有效设计 | 恢复路网设计不会倒回仿真时间，也不会让已经抵达的人车重新出发。需要完整时光倒流时使用存档 |

道路输入的编译语义以 [SUMO 1.28.0 PlainXML](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/docs/web/docs/Networks/PlainXML.md) 和[本项目转换器](../tools/psim2net.py)为准。对每条路最多 8 车道的约束来自内核。不同车行方向各自编号。SUMO 车道从索引 0 开始，默认右侧通行从右向左，左侧通行按其对应布局设定。输出几何才是最终车道中心线。

### 一个有名字的进口

以下片段作用于[四臂交叉口测试](../tests/test_city_context.py)中的 `intersection()`。`wi` 表示西侧进口，`no` 是北侧出口。宿主给车道取稳定名字，底层方向、变道权限和箭头仍逐条明确。

```python
plan = intersection()
foot = {"key": "foot", "allow": ["pedestrian"]}
through = {"key": "through", "allow": ["passenger", "bus"]}
left = {"key": "left", "allow": ["passenger"]}
plan.section("wi", [foot, through, left])
plan.lane("wi", "through", speed=10, width=3.5, changeLeft=["passenger"])
plan.connections("wi", [
    ("left", "no", 2),
    ("through", "eo", 1, {"visibility": 8, "keepClear": False}),
])
first = plan.compile()
plan.section("wi", [foot, {"key": "bus", "allow": ["bus"]}, through, left])
second = plan.compile()
assert plan.lane_ids()["wi"]["through"] == "wi_2"
```

`section` 是完整替换。第二次替换要保留专门限速和宽度，应把它们写进新的断面记录。名字只追踪逻辑车道。示例新增的公交道还没有配置出口，宿主在发布前需按线路补足箭头。`keepClear=False` 是显式放宽路口留空的示例，默认沿用 SUMO 的通行规则。`CityTraffic.publish` 只在真正生效时返回 `laneIDs`，它来自准备时冻结的断面，未提交的新草稿不会改变此次映射。

### 信号控制要保存的内容

一盏灯在屏幕上的模型、它管的交通动作、相位中的颜色和相位时钟有不同的生命周期。把相位直接绑定在老的数字下标上，拆掉两根左转箭头就可能把其它信号的颜色整体错移。草稿先编译，再用 `signal_groups(xml, junction)` 取出每个位置的来源路、来源车道、目标路和目标车道。配置方案后重新编译时再次核对。真正进入游戏画面的字段来自每步的 `signals[].movements`。

宿主可保留分相位、保护转向、行人专用、可变时长和公交优先等较高层的意图。当前草稿能写固定控制器。已有其它控制器、检测器、外部控制或程序切换时，热更新的可改范围更小。后续控制器需要额外检查冲突矩阵、绿间隔、余绿、已承诺车辆和过街中的行人。先在旧控制器结束安全阶段，再切换新动作集合。

如果道路连接没变，只是游戏控制当前相位或时长，可直接调用已有的 `api.trafficlight.setPhase`、`setPhaseDuration`、`setProgram` 或 `setProgramLogic`。读取 `getControlledLinks` 和 `getRedYellowGreenState` 核对每个位置。`setRedYellowGreenState` 直接交由客户端控制，下一次结构编辑需先检查控制权与程序兼容。接口范围见[交通灯命令表](TRACI.md)。这些命令沿用原 TraCI 的秒制时间，不能把城建请求的毫秒值原样传入。

## 建筑、寻路与出行

### 谁先选目的地

厂门到住宅门是交通问题。工厂雇用哪名居民、住宅有几户、某个商家愿意支付多少钱留在城市系统。一个建筑有几个门，宿主就可以维护几个锚点。例如同一工厂的员工入口连人行道，装卸入口连货车道，消防门平时关闭。每个锚点映射到公开有向边 ID 和里程。搬门只修改未受理任务的解析结果。已受理的任务要单独更改目的地或取消，不能靠偷偷改入口表让在途车辆换任务。

| 需求来源 | 代表性输入 | 目前处理 | 下一层边界 |
|---|---|---|---|
| 住宅、学校、办公、商业 | 出发门、候选目的门、最早出发时刻、步行或汽车 | `CityTraffic.routes` 查道路，`drive` 发车，`walk` 走人行路网 | 日程、是否出行、多人同车、停车地点与返程由宿主决定 |
| 工厂、仓库、港口和商铺 | 装货口、收货口、车型、时间 | 使用货车类型和道路许可，返回实际运输行程 | 载重、订单分拆、装卸工位、铁路换装和库存不由车辆位置自动推出 |
| 服务车、消防、垃圾车 | 多个车库到目标的路线查询、车型、发车 | 先比较可达性和道路成本，再由宿主择车。可在文件里定义固定停靠计划 | 到场服务时长、优先级、联动信号和多站最优派车仍需调度策略 |
| 延迟或取消 | 任务 ID、队列、截止时间 | 宿主可取消队列中的任务。已入引擎的普通车辆受 TraCI 当前状态约束 | 不把未出发、无路、已取消、超时移除计作正常送达。多人、多站任务需要联合撤销 |
| 施工造成需求暂时无路 | 仍存在的端点和旧目的地 | `planRoutes` 立即回报无路。已提交的普通车可在 `live=True` 下持有任务等连通性恢复 | 还没建好的门或全新道路无法解析时，宿主保留待派任务。不能用凭空补一条直线来结单 |

### 先询价，再派车

`api.planRoutes(rows, expectedRevision=rev)` 查询当前时刻的道路，`city.routes(rows)` 还可解析宿主入口。每批最多 4096 行。原生批次返回 `timeMs`、`revision`、`epoch`、去重后的 `queries`、求解区间数 `legs`、复用公共搜索树的额外区间数 `sharedLegs` 和逐行 `rows`。使用 `queue_routes` 和 `flush_routes` 可以[分帧查路](CITY_TRAFFIC.md#把查路分到多帧)。结果有以下含义。

| 状态 | 宿主能据此做的决定 |
|---|---|
| `routed` | 读取 `edges` 和 `costSeconds`。道路选路成本按当前路况、车型平均速度因子、通行限制、连接和已启用的路由权重计算。部分首末路段按给定里程计价 |
| `unreachable` | 当前没有合法通路。可换入口、换车型或在相关变更后再查。不生成占路的占位车 |
| `rejected` | ID、车型、道路、站点或里程等请求有错误。按 `reason` 反馈给编辑器或需求端 |
| 批次版本已过期 | 当前图没有被查询或写入。重新读取版本和入口后再提交 |

示例假定已启动[城市样例](../examples/live_city.py)，已登记各入口。查询与派车是两个明确动作。

```python
choices = city.routes([
    {"id": "drive.1", "type": "car", "fromAccess": "homes.drive", "toAccess": "factory.staff"},
    {"id": "drive.2", "type": "car", "from": "approach", "to": "exit", "arrivalPos": 120},
    {"id": "line.1", "kind": "bus", "type": "shuttle", "stops": ["residential", "factory"]},
])
bus = choices["rows"][2]
if bus["status"] == "routed":
    result = api.submitTrips([{
        "id": "line.1", "kind": "bus", "line": "line-1", "type": "shuttle",
        "edges": bus["edges"], "stops": ["residential", "factory"], "dwellMs": 6000
    }], expectedRevision=choices["revision"])
```

估计使用同一套路由搜索和车道许可。它不会生成车辆槽、占用站台、抽取驾驶随机数，或保证实际出发时间。允许成本随机化时请求 ID 参与计算。不同的实际速度因子、排队、配时、再次施工和动态流量都会改变真实结果。`costSeconds` 是权重折算的成本，不含停车、候车、票价、装卸和线路停站时间。以此比较门到门方案时，宿主还需合入站外接驳和等待。后续应让各模式共用可解释的分项成本，保留车种、可换乘站、服务时间和容量约束，防止只凭直线距离选派。

### 出发和持续寻路

发车请求的 `departMs` 是仿真时间，过期时间按当前步受理。`departPos`、`arrivalPos` 从有向边的起点以米计。车辆可指定 `departLane` 和 `departSpeed`，如车库从 0 起步、主路流量采用 `avg`。动态接口缺省使用 `best` 车道和 `avg` 速度。原版对照明确设置相同车道选择，避免把出发差异误判成跟驰差异。提交时显式发车速度超过可用上限会退回该行。在城建模式下，受理后限速变小会按实际出发车道上限约束给定速度。同一路上目的地在出发点后方时必须走合法回路，未接通时继续等待。

查询复用以相同快照、车型、速度条件、权重和位置为界。并行求解阶段只读当前图，输出按请求次序恢复。实际发车继续遵守前后车间距、车道容量和路口占用。游戏每步可以放行一小批新需求。突发时只计算同一版本中仍有用的结果，跨版本不得直接套用旧答案。当前的道路维修事务在一个提交边界内完成受影响的寻路，跨多帧的路网分片和路线抢占仍待做。

## 公交、铁路、乘客与货物

[公交与站台规则](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/docs/web/docs/Simulation/Public_Transport.md)和[铁路运行规则](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/docs/web/docs/Simulation/Railways.md)给出了 SUMO 的输入语义。这里区分站台、线路和真实班次。一条线每天可能有许多班次，几条线也可能共用同一站台。乘客按线路和上下车位置等待，在乘车状态中引用实际车辆。不能从站点图标的位置直接推出人已上车。

| 对象 | 输入及当前入口 | 对宿主可见的结果和限制 |
|---|---|---|
| 公交站、铁路站台 | 场景的 `busStop` 或 `trainStop`。给出 ID、车道、起止里程，可在文件模式定义接入路径 | `stops` 中的车道、里程和候车数。站台有长度、方向、停靠占用和步行接入。运行中搬走这样的站台仍受保护 |
| 公交线路 | `kind="bus"` 逐班提交。班次 ID、线路、车型、出发时间、完整有向路段、站序、停站时间。也能先查询站间道路 | 反馈下一站、乘客数、路线和实际停靠。站间在途车辆失去当前道路时允许带乘客离网，按剩余站序找路。站点被拆或正在停靠的载客车要整体移走时可能拒绝 |
| 站台乘客 | `kind="ride"` 给出行人类型、上车站、下车站和线路。使用零时长候车阶段登记站位 | `waiting-transit`、`riding`、`arrived`，以及 `vehicle` 和 `line`。未等到可用班次时不能凭时刻表强行上车 |
| 从楼门到站、下车到楼门 | 在同一 `ride` 请求中增加 `fromAccess` 或 `toAccess`，也可以直接给 `from`、`to` 和对应里程 | 先验证两端步行路径。站台路段没有人行道时使用显式的站点接入。接入有歧义或不可达则不创建半个任务。途中保持同一人员 ID 和 `finalDestination` |
| 列车班次 | [固定轨道示例](../examples/live_rail.py)用 `kind="train"` 提交轨道列表、车型、班次、线路、发车和停站。预先建设定向铁路和信号 | 通过原有的进路建立、运行、信号和停站步骤。增量班次限明确轨道路径，不在此入口生成反向调车、拆编或双向共轨方案 |
| 轨道与道岔 | 文件输入定义轨道、连接、方向、会车设施、信号和约束。已有场景也可包含铁路道口、折返和拆编 | `railSignals` 给出信号 ID、状态和移动闭塞标记。`occupiedRailRoutes` 列出存在列车的进路、轨道和列车 ID。这个集合只描述实际占用，不能据此推断全部授权或空闲股道 |
| 场站、车辆段、发班频率、间隔调节 | 当前由宿主排班，按班次派车。多次停靠同一条路要保留出现顺序，起终点可包含出入段道路 | 宿主根据晚点、车距、客流和折返时间决定加车或撤班。首版动态入口使用统一停站时长，复杂逐站时刻仍走文件 |
| 换乘与步行接入 | 文件模式支持已有多阶段计划。动态输入支持两端步行和一段指定线路，也可仅步行 | 需要继续补多次换乘、失接后的再规划、满载滞留和站外横穿。切勿把两条不连通的站台线当作可换乘通道 |
| 货运与联运 | 普通货车使用 `drive`，列车可走明确的固定路径。已有货物场景走文件输入 | 车到站不等于货完成交接。需要额外的装卸事件、运单与运载工具分离、站场容量和换装计划 |

### 轨道改建的边界

运行中固定轨道派车和正在使用的轨道改建需要不同的验收。当前版保留对铁路整图修改的保护。带信号进路的整图改建会拒绝，普通 `drive` 的施工模式也不能直接在这类混合场景启用。游戏可先用固定铁路场景和可编辑道路场景分别验证。共用世界时需要一个时钟协调点，才能让换乘、站口人流与道口信号保持因果一致。当前适配器每个进程只拥有一个会话。

可先在同一场景内支持与铁路无连接的道路改造，前提是能完整保留轨道、道岔、信号、约束对象和进路引用。第二步让空闲轨道允许局部重建。第三步处理影响行车的改建，先停止新进路、等待车尾出清，再切换连接、重建进路和重查时刻表。受影响的旅客必须有明确的后继任务。列车长度、站台有效长、道岔区段、占用和折返冲突需要单独验证。普通汽车的重入判据不能担任铁路行车授权。

### 一名乘客从住宅到工厂

在[城市样例](../examples/live_city.py)里使用 `setup(folder, sidewalk=True)`，再用 `commute(city)` 登记任务。下面是它的乘客部分，站点与班次仍需分别提供。撤销、改派、完成均按一条人员行程记账。

```python
city.entrance("front.door", "local", 8)
city.entrance("office.door", "local", 280)
city.enqueue([{
    "id": "worker", "kind": "ride", "type": "walker", "line": "line-1",
    "stops": ["residential", "factory"],
    "fromAccess": "front.door", "toAccess": "office.door"
}])
```

同一站点有多个接入道路时，优先使用与请求所在道路一致的接入，再检查站台所属道路能否步行。只能选到一个远端接入时才自动采用它。接入通道由站点文件指定，不能从平面距离推断。这里没有按城市客流自动选择最佳换乘方案。没有首段步行的乘客使用零时长站台等待阶段，步行到站的乘客在实际抵达后加入候车队列。

## 输出如何驱动车、人、路口和线路

### 采样时刻和身份

用 `epoch` 区分每次启动和读档，`revision` 对齐当前路网，`timeMs` 是宿主能读到的当前步边界。SUMO FCD 把同一次移动写在该步的开始时刻。对照飞行记录时，步末的 `timeMs` 减一个步长才与这批 FCD 记录对应。不能把这一帧错位当作驾驶滞后一帧。

建议把输出按用途分送。以下方法是同步的进程内读取，必须由仿真所有者线程调用。渲染器只消费已经复制出的数据。

| 读取入口 | 宿主用途 | 读取代价和约束 |
|---|---|---|
| `getMobilityClock()` | 检查时钟、版本和代次 | 不枚举车辆和路网 |
| `getLaneGeometry(lanes)` | 读取本版本指定车道的几何，作为道路模型与插值的坐标参照 | 不给 ID 时只返回已有局部形变集合。几何帧是 XY，高程由三维路网与活动帧提供。换图需清理相关缓存 |
| `getVehicleFrameBytes(bounds=...)` | 高频车辆位置、角度和速度，支持视窗范围 | 紧凑字节布局见[二进制帧](INPROCESS.md#reading-the-binary-frame)。车种、车辆、车道是三个独立标识 |
| `getMobilityFrame()` | 活动车辆和行人。用 `includePending` 查预约和排队，用 `includeFinished` 回看终止对象 | 完整 JSON 枚举、格式化和解码有实际成本。人员和历史对象目前没有与车辆二进制视窗等价的增量订阅 |
| `getMobilityDetails(snapshot, vehicleSlots=..., personSlots=...)` | 对选中车辆、可见车辆和关注人员批量取明细，按请求顺序返回。只要路口设施时不传任何槽位，设置 `includeInfrastructure=True` | 代次、路网版本或时间有一项不匹配就拒绝。对象总数上限 65,536。即使后车不在画面里，仍会反映其对当前车的间距 |
| `includeRoutes=True` | 当前和剩余路径、历史、当前所在路线位置 | 路线按有向边的出现次序记录。重复经过同一路段要按 `routeIndex` 区分。较长路线无需每个渲染帧都传 |
| `includeContext=True` | 详细驾驶、转向和路口状态 | 当前活动车逐辆生成。前后车指相同主车道上的邻车。跨车道、车尾侵占、预测冲突和下一条路的领车仍由内核处理 |
| `includeInfrastructure=True` | 交通灯、动作绑定、站台、铁路信号及占用 | 当前按全图输出。信号组与站台 ID 按路网版本解析 |
| `getRoadWorkState(includeRoads=True)` | 施工原因、累计移位、当前稳定道路键 | 用稳定键对照不同版本的道路，车道名称对应表由宿主按照发布成功的草稿更新 |
| `getTransferEvents(after=..., epoch=...)` | 普通超时、碰撞、预设跳跃、施工移位、重入和取消 | 按事件读取，支持同一步离开又返回。最多保留最近 4096 条，溢出时明确报告丢失数 |

车辆与人各有独立的 `slot` 空间。画面跟踪键至少需要代次、主体类别和槽位，车辆再检查 `segment`。同名道路的紧凑内存下标在编辑后可能变化。道路的稳定寻路键、引擎车道 ID、宿主断面车道名、信号动作组和车辆槽不能互换。

```python
window = api.getVehicleFrame(bounds=(0., -20., 400., 100.))
onscreen = api.getMobilityDetails(window, vehicleSlots=[v.slot for v in window.vehicles])
lights = api.getMobilityDetails(window, includeInfrastructure=True)
```

`window` 到两次明细读取之间不要推进仿真或提交编辑。若只读若干远处车辆和行人，可以传 `api.getMobilityClock()` 与已登记的槽位。若宿主错过了边界，需要重新选择当前对象。跨线程传送的是已复制出的结果，不让渲染线程直接进引擎。

### 每辆车能回答的问题

| 面向游戏的问题 | 当前字段 | 解释 |
|---|---|---|
| 它在哪，朝哪里，跑多快 | `pose.edge`、`lane`、`pose.position`、`pose.x/y/z`、`pose.angle`、`pose.speed` | 米、导航角度、米每秒。位置参考车前部。不可见时返回 `pose=null`，不要画在原点 |
| 从哪里来，还要去哪 | `requestedMs`、`departedMs`、`arrivedMs`、`destination`、`history`、`route`、`routeIndex`、`reroutes` | `history` 是已冻结的旧路段。`route` 可能只含未连通的端点或尚待首次求解的任务。按 `state` 判断能否画成通路 |
| 在做什么 | `scheduled`、`queued`、`driving`、`standing`、`stopped`、`parked`、`waiting-road`、`circulating`、`relocating`、`teleporting`、`arrived`、`removed` | 预约、排队、在途、低速停住、按计划停靠和施工中断要分别处理。`waiting-road` 可以仍在向断点靠近。强制移除还要联合事件原因判断 |
| 上一步速度和本步运动 | `driving.previousSpeed`、`acceleration`、`lastStepDistance`、`speedLimit`、`timeLoss` | 速度上限含车型和速度因子。本步加速度在特殊工况下还受模型与控制器约束。未来速度未定，不能把上一时刻外推当作下一步承诺 |
| 前车和后车 | `leader`、`follower` 的 `id`、`speed`、`gap`、`gapAfterMin` | 非负几何间隙和扣除跟车者最小间距后的余量含义不同。余量可为负，不能单凭它判定车身碰撞。最近邻空缺不等于前方路口无冲突 |
| 是否打转向灯、刹车灯 | `lampHints.left/right/brake/source` | 根据换道意图、连续换道、接下来的转向与减速判断，首次发车尚无移动决策。结果供表现层使用，未完整实现停靠双闪、外部覆盖或特殊车辆全灯组 |
| 在面对哪个路口 | `junction.id/distance/inside`、`turn`、`toLane`、`viaLane`、`state`、`priority`、`signal`、`group` | 距离为当前车道剩余距离，内部车道需看 `inside`。缺少已选连接时没有转向字段。禁止凭缺字段假定车辆能直行 |
| 有冲突或请求通行吗 | `hasFoes`、`crossingFoe`、`request.willPass/arrivalMs/arrivalSpeed` | 冲突标志表示连接的结构属性，不能据此判定此刻有一个人在横穿。`request` 仅在实际存在申请时返回，下一步仍可撤销 |
| 为什么没动，何时可能被转移 | `waitingMs`、`jamWaitingMs`、`jamTimeoutMs`、`teleports`、`reason` | 实际连续等待、用于普通拥堵判断的时间和配置阈值分别报告。车辆还可能受另一条超时规则、前车和站停影响。没有一个字段能承诺精确瞬移时刻 |
| 它在载谁 | `line`、`passengers`、`nextStop`，配合人员的 `vehicle` | 车端可用于车厢满载显示。乘客个体归属从人员记录读取。一个班次和永久车队资产仍需外部关联 |

灯光规则参考 [SUMO 刹车信号](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/src/microsim/MSVehicle.cpp#L4275-L4288)和[转向信号](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/src/microsim/MSVehicle.cpp#L6846-L6904)。常规转向提示在接近路口、剩余距离小于约 7 秒的车辆允许速度行程时启用。换道意图优先。姿态与灯光是同一时刻的观测，不会倒过来驱动微观运动。

### 每个人能回答的问题

步行者在 `walking` 时返回当前姿态、当前步行阶段和可用路径。人行道、步行区和斑马线可以有独立的内部边名。乘客在 `waiting-transit` 时可以读取 `fromStop`、`toStop` 和 `lines`。`riding` 时读取承运车及其实际位置，可隐藏独立人模以免把人画在车顶。换乘接入为 `transferring`，一般停留为 `waiting`，正在生成复合行程时可见 `routing`。到达和终止后没有可见位置。

建筑内人物工作、购物、吃饭等并非路网中的运动。游戏按任务 ID 关联这些活动。公交发车晚点时，乘客要继续等到真实上车。列车或公交暂时不可见时，车内乘客也不得独立沿直线穿越断点。

### 断路、堵车和瞬移要分账

| 发生的事 | 引擎动作 | 游戏端的处理 |
|---|---|---|
| 前方禁转或删除桥梁，有合法通路 | 从当前位置修复剩余行程，校验剩余必停站 | 刷新路径，原来还在路上的车辆无需额外传送 |
| 目的地暂时不可达 | 在可保留的道路上等候，或 `roam=True` 时最多先走一次可返回的合法环路，限制为 32 条边 | 原任务保持未完成。无路时不要按直线画最后一段，避免把一辆车重复派出去 |
| 当前车道、车尾或已进入的路口通路消失 | 保留车辆槽和原出发时间，必要时离网。根据可达上游、替代路径、间距、车身和允许车型尝试重入 | 看见 `relocating` 隐藏旧车。新 `segment` 的第一帧直接落位。没有空间就等。`relocationMeters` 记录施工位移，不计作车辆行驶里程 |
| 载客公交在站间断路 | 乘客保持 `riding` 和原 `vehicle`，车与人暂时都没有可见位置。无路时等待重连，有路时保住必停顺序并重新入场 | 不可单独删除正在离网且仍载客的公交。站台或停靠定义不兼容时拒绝整次改建。允许普通计时站，复杂触发、按需停靠或拆编仍在范围外 |
| 重新接通后遇红灯 | 恢复可用路径，施工等待与普通堵车计时分开。红灯足够久仍可能触发原版超时 | 显示真实等待和新的超时判定时长。不要把每次红灯停车都解释成死锁 |
| 交通堵塞、错道、长期让行、碰撞 | 按原有交通转移机制处理。报告 `start`、`reinserted`、`arrived` 或 `removed` 等事件，记录原因和特定超时类型 | 统计交通转移。即使普通转移导致行程结束，业务端也要按原因判定是否认作交货或接送成功 |
| 铁路循环等待 | 已有铁路内核可在配置条件下判定约束或进路相关死锁 | `timeoutKind=rail-deadlock` 只在相应转移发生时报告。若通过解除约束解决，不能从没有瞬移推出没有发生死锁 |

原版的[车辆转移原因和过程](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/docs/web/docs/Simulation/Why_Vehicles_are_teleporting.md)与施工重入有不同的语义。施工转移事件按 `reason=road-work` 识别，按计划预设的跳跃另看 `jump`。开始事件保留清零前的等待时间。普通车流的超时机制可能向下游移动，施工不能靠这种移动越过断网缺口。

```python
first = api.getTransferEvents()
api.simulationStep()
more = api.getTransferEvents(after=first["latest"], epoch=first["epoch"])
if more["missed"]:
    current = api.getMobilityFrame(includePending=True, includeRoutes=True)
else:
    for entry in more["events"]:
        print(entry["id"], entry["timeMs"], entry["event"], entry["reason"])
```

换会话或读档后从无游标重新读取。日志保留最近 4096 条，恢复快照可重建当前显示，不能补回丢失的历史事件。需要审计时应及时持久化。网络回执的 `demandMigration.journeyCount` 表示触发修复的行程数，`searches` 统计求解任务。多辆同类车可以共用一个搜索，一个任务也可能尝试多个候选入口。精简回执的 `journeyDetails=false` 和空明细不能解释成无车受到影响。

`waiting-path` 表示当前步行段暂时断路。可观察的路线只保留已连接的前缀，目的地另存。`waiting-transit` 则表明乘客已经到站。示例见[同一次施工里的车和人](CITY_TRAFFIC.md#同一次施工里的车和人)。

## 验证和接续

[普通拥堵转移的周期寻路](../tests/test_transfer_routing.py)把一辆车挡在红灯前，下一段路的直行车道已有停靠车辆。转移期间调低直行方向的限速。周期为 4.5 秒时，原版与 psim2 都能在 4.5 秒改走旁路，随后从另一条合法车道重入。周期为 8 秒时，车辆在设备到期之前就已经返回原路线。订阅时间位于步末，在 0.5 秒步长下分别于 5 秒和 6 秒读到重入事件。施工离网时没有可用的当前车道，必须继续遵守施工等待和空位检查。

**运行中限行**用[逐步对照](../tests/test_live_reference.py)检查一条主路和一条弯曲旁路。原版需要给已选路的任务显式请求改道，包括已定路线但还未进入车道的车。psim2 使用 `live=True` 的自动修复。保留车道上的真实占用，用订阅数据比位置和速度，用轨迹文件补查车辆 ID 与时刻是否遗漏。若原车道允许全部车种，原版试验用 `setAllowed("B_0", ["all"])` 明确重开。psim2 使用 `restoreLaneOverrides` 还原原始权限。

**双桥集中发车**使用 `--scenario bridges`。7×7 网格，道路间距 120 米，双车道。D、E 两列之间只留第 1 和 5 行的双向连接。六个信号位于 B2、B4、D1、D5、F2、F4。每隔 40 秒发布 80 趟车，共六波，四个入口各 20 趟。对岸七个出口按固定种子 20270102 抽取。每种车型内部保持速度因子一致，保留跟驰随机性。两座桥的每个方向、每条车道各设一个检测器，共八个。以实际发车和通过时刻计量，排队等待纳入任务总量。与原网格相同，仿真步长 0.5 秒，观察 420 秒，周期性重寻路间隔 20 秒，堵塞转移阈值 90 秒。

| 双桥阶段 | SUMO 和有序并行 | 普通并行 |
|---|---|---|
| `--pilot` 输入核查 | 40001–40002 | 41001–41002 |
| 默认配对诊断 | 11001–11020 | 13001–13020 |
| `--confirm` 独立复核 | SUMO 21001–21160，不另跑有序并行 | 31001–31160 |

双桥和原网格共用下文的三个主指标和预设界限，分开报告。批量发车的直接证据来自原生场景 `summary.txt` 中的 `sharedDepartureSearches`，该计数不代表车辆节省的行程时间。

同起点查询的独立参考为 SUMO 自己的 `traci.simulation.findRoute`。运行 `python3 tests/test_city_reference.py -v CityReference.test_common_origins_match_find_route`。用固定 6×6 空载路网的两条起点道路，分别以普通车和限速货车到其余 119 条有向道路，打乱次序并改变端点里程。对 476 行逐条比较路径和两个以秒计的数值。对照侧运行独立的 SUMO 进程，批处理侧只查询费用。拥堵、实际发车和统计分布由下述其他场景验证。

在有序执行模式中，行人先完成自己的移动，普通道路上的车辆读取已完成的行人状态。涉及乘降、过街冲突、拉链合并、撤回路口申请等操作的车道仍按原顺序执行。运行 `python3 tests/test_ordered_workers.py -v OrderedWorkers.test_walkers_do_not_serialize_distant_lanes` 可同时核对并行调用和轨迹。线程池调用次数只能证明执行路径，是否更快要单独计时。

在 [README](../README.md#testing) 的 Python 和 SUMO 1.28.0 环境中，从仓库根目录运行。多种子测试会建立新目录，保留所有原始输入、命令、输出和指标，输出路径不能预先存在。

```sh
make -C psim2 -j3 all inprocess
make -C psim2 check-network check-inprocess
python3 -m unittest discover -s tests -v -k test_city_ -k test_live_ -k test_ordered_workers
python3 -m tools.city_compare --out work/city-pilot --pilot
python3 -m tools.city_compare --out work/city-runs
python3 -m tools.city_compare --out work/city-confirm --confirm
```

[小场景](../tests/test_city_reference.py)比较相同任务从 SUMO 文件、psim2 文件和运行中批量请求进入时的结果。车与人比较输出文件精度下的 XY、速度和行程时刻。灯光测试另在六个场景比较左右转向灯和刹车灯位，位置与速度按原版六位小数核对。单车网格回归保留了一个对代价累加顺序敏感的分段左转场景。每次按原版[内部边累加方式](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/src/utils/router/SUMOAbstractRouter.h)逐段加到当前总成本，防止舍入打破对称路网的择路顺序。

[城市对照脚本](../tools/city_compare.py)用 `netgenerate` 创建 6×6 双车道路网，四个信号路口，480 个任务含 40 辆货车。出发时刻间隔 0.5 秒，运行 420 秒，每 20 秒重寻路，拥堵转移阈值 90 秒。四条有向道路各放两个 E1 检测器，按 60 秒统计区间观测流量和占有率，同时记录全路网边数据。普通并行与原版使用互不重合的驾驶随机种子。所有运行使用同一份需求。样本单位是一轮仿真，不能把同一张网里的 480 辆车当成独立重复。

| 试验 | 随机种子与用途 |
|---|---|
| `--pilot` | 各 2 个种子，只检查生成、读取、观测窗口和过程，不能用来宣告统计相似 |
| 默认 | SUMO 901 至 920，普通并行 1901 至 1920。额外用原版随机流的有序并行重复 901 至 920，逐种子统计全局、分位数、时序、边和检测器的不同项数 |
| `--confirm` | 另取 SUMO 5001 至 5160，普通并行 7001 至 7160。独立复核先前确定的界限，单列结果，不合并早期试验 |

`manifest.json` 标识环境和输入。`runs.json` 包含逐次完成量、行程时间、等待、时间损失、未完成、碰撞和转移。`primary.json` 检查三个主指标。完成率的绝对容差是 1 个百分点，平均行程时长的相对容差是 3%，每轮第 95 百分位行程时长的相对容差是 5%。完成率分母包括所有提交任务。行程时长只取已完成且未被强制移除的车辆，另查未完成量及转移原因。一轮的第 95 百分位采用升序数组从 0 起算的 `floor(0.95 n)` 位置，报告各轮该指标的均值。

两组独立运行用 Welch 方法分别对上下界做单侧检验。对相对容差 δ，以普通并行的样本 Y、原版的样本 X 计算 Y − (1 − δ)X 和 Y − (1 + δ)X 的均值差区间，两边都计入参照组方差。绝对容差用 X ± δ。前一个 90% 区间全在零上方、后一个全在零下方才记 `within`。区间明确跨到容差外记 `outside`。其它情况记 `inconclusive`。这是本合成场景的诊断界限，实际城市的延迟、路口回溢和可接受偏差应按用途另定。

`report/report.json` 和同目录的压缩表由[现有统计工具](../tools/statcheck/README.md)生成，按自身描述性界限检查分项和整体分布。与 `primary.json` 的固定界限分开解释。20 组匹配随机流的观测只用来定位细微机制差异，单个路口改道可能使后续样本一起变化。没有检测到差异不能推导所有城市等效。

[已测结果](CITY_RESULTS.md)保留早期偏差、独立复核、未完成车辆和低流量指标。用 `python3 tools/live_road_bench.py --out work/cuts.json --vehicles 320 --cycles 200 --threads 1 4 6` 单独测施工时的后台准备、前台预览、提交和重入第一步。使用逐车微观运动，改路期间重复提交，途中读档。该基准需要进程内库和支持 `resource` 的 POSIX Python，例如 WSL。计时含宿主调用与回执处理，不含渲染。其热更新场景为彼此独立的走廊。

用 `python3 tools/visibility_bench.py --out work/view.json --vehicles 8000 --steps 21` 检查位置、视窗、选中对象和全城明细的调用时间。预热三步后逐帧核对目标行与全量行。单次读数包含进程内传输和 Python 解码，不包含显示设备或画面渲染时间。仿真步进、校验和写报告都在计时区间外。

### 动态施工对照如何拆开

| 需要分清的效果 | 参照与验收 |
|---|---|
| 一项无关编辑会否扰动原交通 | 插入和移除独立路段，与相同种子、相同路线的无编辑轨迹逐点对照 |
| 禁转是否真正改变通行 | 记录最后一辆开始使用该动作的时间，核对新动作绑定、已承诺车辆、禁止后驶入次数、合法绕行路线和等待原因。对原版能表达的关闭操作使用同等限行和重寻路 |
| 物理拆路是否还等同于限行 | 用修改后的同图进行静态对照。删边可能改变合流优先和冲突判定，限行只能做干预参照。不要把两图后续的时刻差全归为驾驶误差 |
| 施工离网、环路和恢复 | [施工测试](../tests/test_live_roads.py)核对同一 ID 只发车和到达一次。无处重入时继续持有任务，累计撤离数等于仍在离网、已重入和已取消之和。检查等待中、重连后和重入后的读档 |
| 可否在画面中连续观察 | [活动帧测试](../tests/test_city_context.py)对照普通状态、信号、灯光和邻车。验证同一步转移、旧游标、过街中改无关道路、另一个草稿已在编辑以及进路占用保护 |
| 并行是否真实并且有益 | 同一份输入比较 1、4、6 线程输出。核对实际并行批次、路线、轨迹和事件。计时分别记录后台准备、前台预览、提交、首步与稳态，不用一次发车提速推算整城速度 |

### 下一轮开发顺序

| 顺序 | 开发内容 | 达到什么条件再扩大范围 |
|---|---|---|
| A | 已有[按请求和行程段分帧的查路队列](CITY_TRAFFIC.md#把查路分到多帧)、同起点共享搜索和限行反向索引。继续做可中断的长搜索、站点和转向依赖以及局部拓扑重建 | 保留全量核验。检查过期任务、拒绝原因、等待和恢复，按工作量与实际时间分别报告 |
| B | 已有步行绕行、等候和接续。继续处理迁站、撤站、在用步行区重建、失接和满载 | 按站台与过街几何保留当前占用，验证乘客不会跨层或跨河漂移，行程和座位守恒 |
| C | 细化分区观测与长期运行。按视窗或兴趣列表增量读取人车、灯组和站点，分离可回收的存储槽与不会误认旧对象的公开代次 | 高频进出画面、反复撤销和读档不产生幽灵车，长跑记录峰值、常驻内存、历史增长和输出丢失 |
| D | 同图保护既有铁路，先开放无相互作用的道路编辑，再验证空闲轨道改造和有列车时的封锁、待清、换图和恢复 | 进路和占用在过渡期间关联正确，车尾未清前不切换冲突道岔。信号、旅客和停站顺序与独立原版场景核对 |
| E | 补充现实城市的固定走廊、峰谷需求、极端堵塞和施工复现。记录车辆来源、目的地、行人换乘和道路规则的真实输入 | 在独立城市、需求和种子上报告容差区间、失败样本、尚未支持的功能以及实际游戏帧预算 |

整体开发背景、历史基线和分阶段验收见[全动态路网计划](DYNAMIC_NETWORK_PLAN.md#live-trial)。
