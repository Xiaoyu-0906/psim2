# 把 psim2 接进城市建设系统

**接入目标**　玩家画路，外部系统决定谁在何时从哪里去哪里，psim2 负责把任务放到路网上、求路、行驶或步行、等车、乘车和反馈状态。游戏读取同一仿真时刻的人车数据，用自己的模型、动画和镜头显示。建筑经济、人口生成、就业与订单撮合继续由外部系统负责。

查阅[完整操作与字段对照](CITY_OPERATIONS.md)，其中包含车道命名、禁转、斑马线、信号分组、先查路再派车、列车、相邻车辆、灯光、路口申请和施工时间线。

[完整例子](../examples/live_city.py) · [编辑和队列](../experimental/inprocess/city.py) · [Python 入口](../experimental/inprocess/libsumo.py) · [原生 C 接口](../experimental/inprocess/psim2.h) · [验证用例](../tests/test_city_traffic.py) · [后续工作](DYNAMIC_NETWORK_PLAN.md)

## 从游戏操作拆出交通输入

《城市：天际线 II》的公开资料给出了可观察的玩家操作和交通需求。道路工具涵盖不同断面、单行路、高速路和公共交通专用设施。[道路工具](https://www.paradoxinteractive.com/games/cities-skylines-ii/features/road-tools) 交通决策涉及居民出行、商家获取物资和服务车辆的目的地。[交通 AI](https://www.paradoxinteractive.com/games/cities-skylines-ii/features/traffic-ai) 公交与物流还涉及站点、线路和场站。[公共交通与货运](https://www.paradoxinteractive.com/games/cities-skylines-ii/features/public-cargo-transportation)

公开的社区 [Traffic 模组](https://github.com/krzychu124/Traffic) 提供车道连接和优先权编辑。它的[车道修改记录](https://github.com/krzychu124/Traffic/blob/541052af35b3d60ed1004e1fd65a2560a894fe59/Code/Components/LaneConnections/ModifiedLaneConnections.cs)同时保留道路实体、车道序号和几何位置。下面是 psim2 自己的接口设计。这里只参考已公开的操作和数据关系，无须加载游戏、读取存档或依赖其内部接口。

| 城市事件 | 城市系统交来什么 | 这一版如何处理 | 返回给游戏什么 |
|---|---|---|---|
| 画路、拉曲线、造高架和匝道 | 节点 ID、XYZ、方向、道路折线、车道宽度和速度 | `RoadPlan.junction` 与 `road`。双向路拆为两条有向道路。高架相交但没有共享节点时不建立转向 | 生效版本、车道几何、路段稳定编号 |
| 划车道、加公交道、改转向箭头 | 车道允许的车型、换道规则、来源车道和目标车道 | `lanes` 和 `connections`。静态连接交给 netconvert 校验。临时限行可用车道命令 | 成功或退回的原因、车辆新路线、等待状态 |
| 删路、改路口、分段、合并、改固定信号 | 生效版本及完整候选图，保留未改对象的 ID | `live=True`。先保护在途车和车尾，再修复路线、撤离或等待。`roam=True` 允许一次有合法连接的回路 | 迁移回执、落点等待、施工累计次数和位移、车辆帧断点 |
| 新住宅或工厂 | 车行门、员工门、装卸口等独立入口 ID，各自映射到有向道路和里程 | `entrance` 只登记空间锚点。新增建筑本身不产生任意数量的汽车 | 后续任务受理时解析到当前入口 |
| 通勤、购物、送货、服务车辆 | 任务 ID、车型、起终点、出发时刻，可单独给起终点里程 | `drive`。货运使用已声明的货车类型。道路寻路和发车由引擎执行 | 预约、排队、行驶、停车、改道、到达、施工离网 |
| 产生步行需求 | 人员 ID、行人类型、起终点道路和位置 | `walk` 使用行人路由和现有步行模型。无有效路线时给出具体拒绝原因 | 当前步行路段、路线、位置、方向与速度 |
| 公交发班 | 班次 ID、公交车型、线路 ID、完整有向路线、已登记的停靠站顺序和停站时间 | `bus` 按指定路线行驶并实际停站。首版使用已载入的站台 | 班次位置、下一站、车内人数、当前线路 |
| 固定轨道发班 | 轨道列表、车型、线路、班次和站点，可指定出发速度和每站停留时间 | `train` 沿现有单向专用轨道运行。使用原有进路、信号和停站机制 | 列车姿态、信号、进路占用和实际乘车人 |
| 上下车 | 乘客 ID、行人类型、上车站、下车站、要等的线路 | `ride` 在上车站等候，按线路、容量和停站条件上车并在目的站下车 | 等车、乘车、所乘车辆 ID、下车与完成 |
| 工厂关门、入口迁移 | 移除或重定向入口，撤销尚未受理的请求 | `remove_entrance`、`cancel_pending`。已受理的普通车辆可按现有 TraCI 约束改目的地或取消 | 原请求 ID 和处理结果，已发车车辆不会因改了一张入口表自动改目的地 |

## 运行示例

在仓库[构建说明](../README.md#build)指定的 Python 环境下，从项目根目录执行。需要 SUMO 1.28.0 的 `netconvert`。示例在临时目录生成一份小城市输入。

```sh
make -C psim2 -j3 all inprocess
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/live_city.py
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/live_rail.py
python3 tests/test_city_traffic.py -v
python3 tests/test_city_context.py -v
python3 tests/test_city_reference.py -v
python3 tests/test_live_roads.py -v
```

示例登记住宅车行门、员工门、货运装卸口和步行入口。依次提交一辆通勤车、一辆货车、一名步行者、一班公交和一名乘客。随后在仿真运行中拆掉主路。观察输出中的 `route`、`state`、`pose`、`vehicle`、`nextStop` 和 `passengers`。各主体的起终点和班次由例子明确给出，仿真自行推进实际通行。

## 道路编辑的生效时序

`RoadPlan` 是可编辑的城市道路草稿。它接受米制坐标和米每秒速度，每个方向最多 8 车道。默认右侧通行，车道序号从右向左，从 0 开始。`left_hand=True` 可选择左侧通行。一个箭头由来源道路、来源车道、目标道路、目标车道四项确定。给某条来路设置完整箭头列表，`[]` 关闭全部机动车出口，`None` 恢复推断。编译后重新读取连接，如果与显式要求不符就报告错误。[SUMO 1.28.0 PlainXML 定义](https://github.com/eclipse-sumo/sumo/blob/v1_28_0/docs/web/docs/Networks/PlainXML.md)

```python
from city import RoadPlan

draft = RoadPlan()
draft.junction("h0", 0, 0, 8).junction("fork", 180, 0, 8)
draft.junction("h1", 400, 0, 8).junction("ground", 320, -70)
draft.road("highway", "h0", "fork", speed=28, lanes=2, priority=4)
draft.road("next", "fork", "h1", speed=28, lanes=2, priority=4)
draft.road("ramp", "fork", "ground", speed=12,
           shape=[(180, 0, 8), (230, -25, 4), (320, -70, 0)])
draft.connections("highway", [(0, "ramp", 0), (1, "next", 1)])
network_xml = draft.compile()
```

初始场景可将 XML 保存到文件后传给 `api.start`。在载入原地图后调用 `api.publishNetwork(path, expectedRevision=api.getNetworkRevision(), live=True)` 来开启城建策略。检查返回的 `status`。之后的结构编辑也使用城建策略。不能同时要求 `construction=True` 和 `live=True`。完整替换仍受[路网更新边界](NET_UPDATES.md)约束。

运行期间由所有者线程调用 `city.prepare(draft)`。后台先编译草稿的副本，下一次 `city.publish()` 在 XML 就绪后启动原生预处理。重复轮询，返回 `None` 时旧图仍可推进。拿到回执后检查 `status` 与 `revision`。放弃草稿用 `discard()`。新草稿覆盖未提交的旧草稿，已经生效的事务不会丢失。`publish(block=True)` 供确定性回放或主动暂停时使用。交互场景仍需要为最后一次提交预留主线程时间。

## 按批次提交需求

`city.publish()` 对已生效的草稿返回 `laneIDs`，不受排队后继续编辑的影响。默认只返回迁移汇总，调试时传 `includeJourneys=True`。直接调用 `api.publishNetwork` 则默认保留完整明细。

`city.routes(rows)` 可先问当前道路是否可达，以及按平均车型和当前权重的路线和成本。它不消耗排队任务。也可直接用 `api.planRoutes(rows, expectedRevision=revision)`，每批最多 4096 行，支持车行端点和按站序查询的公交。调度时检查回执与当前时刻、路网版本和会话代次是否仍相符。

下面假设 `api` 是已启动的进程内适配器，类型、平台和道路与示例一致。一个建筑可以同时登记多个出入口。原生接口接收道路和里程，建筑 ID 只存在于接入层。

```python
from city import CityTraffic

with CityTraffic(api) as city:
    city.entrance("residence.drive", "approach", 10)
    city.entrance("factory.dock", "exit", 185)
    city.enqueue([
        {"id": "delivery.81", "kind": "drive", "type": "freight",
         "fromAccess": "residence.drive", "toAccess": "factory.dock", "departMs": 12000},
        {"id": "worker.9", "kind": "ride", "type": "walker",
         "line": "line-1", "stops": ["residential", "factory"]},
    ])
    receipts = city.flush(limit=128)
    api.simulationStep()
    frame = api.getMobilityFrame(includeRoutes=True, includePending=True)
```

`flush` 的上限是一次送进引擎的请求数。上例中的乘车任务需要另有真实班次才会离站。入口在取出任务时解析，未处理的请求会跟随迁移后的入口。任务涉及的类型和站点必须预先存在，示例的 `types.xml`、`stops.xml` 由 `setup` 生成。

也可以直接调用 `api.submitTrips(rows, expectedRevision=revision)`。每次调用最多 65,536 行，字段结构错误会在 Python 侧拦下整批。已过期的路网版本不会写入需求。引擎按提交顺序返回 `accepted` 或 `rejected`，例如 `unknown-road`、`duplicate-id`、`unknown-stop`、`no-walking-route`。已受理表示任务已登记，实际出发仍取决于发车时刻、连通性和车道容量。车辆与人员的任务 ID 在该次运行内保持唯一，重复请求不会重复发车。

## 如何驱动画面

- `getMobilityClock()` 快速读取 `timeMs`、`revision`、`epoch`。换图按版本丢弃旧几何，读档或重启按代次丢弃旧消息。
- `getMobilityFrame()` 默认返回活动车辆和人员。`includeRoutes=True` 附加路线，`includePending=True` 加入预约及待发请求，`includeFinished=True` 加入已完成的历史对象。后两项会增加遍历和传输量。
- `pose` 包含当前道路、XYZ、导航角、速度和沿道路的位置。高程来自车道几何，不可见对象返回 `null`。车辆的 `history` 是由于路网变更而冻结的前缀，`route` 是当前可寻址的行程，`routeIndex` 指向该数组。`waiting-road` 时末端可能尚未连通，不能把未连通的两点直接画成可通行线段。
- 乘客进入 `riding` 后，`vehicle` 指向实际乘坐的车辆。可以只显示车身，同时用人数更新拥挤度。`waiting-transit` 表示正在等车。`walking`、`transferring` 和 `waiting` 分别表示步行、站点接入和停留。活动帧还可以读取已有 SUMO 文件中的多阶段计划。
- 高频车辆姿态继续用 `getVehicleFrameBytes`，道路几何用 `getLaneGeometry`。只有 `epoch`、车辆槽、`segment` 都连续时才能插值。`relocating` 期间隐藏旧车身，重入后直接用新位置。`getRoadWorkState(includeRoads=True)` 可查询等待原因及稳定道路键。
- 入口表、未送入引擎的队列、正在编译的草稿由宿主拥有。读档后重建相匹配的宿主状态。旧队列会检测代次变化，避免覆盖读档后的世界。已受理任务与在途对象由引擎存档。

## 分期边界

这一版接普通道路、行人、指定公交与列车班次和乘客。车辆 OD 能处理动态删路。正在使用的人行路线和公交站需要保持几何和连接兼容。固定轨道派车和动态道路使用独立示例。带铁路进路的混合图暂不能按城建策略整图重建。复杂过街改造、在用站台搬迁、客货联运、自动选择公交换乘、自动分配停车位和轨道改建仍需分别验证。已有 SUMO 文件模式继续使用原有支持范围。

后续优先补齐人行路径被切断后的等待与绕行、站台和线路的版本更新、跨模式换乘状态、按区域订阅人员帧以及跨步寻路预算。整体路网编译、提交和高峰期突然涌入的出行需求需要分别测延迟。
