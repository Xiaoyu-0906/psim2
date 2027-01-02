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

`cancel_pending` 只作用于宿主队列。场景中存在人员时，引擎会限制通过 TraCI 删除路上或待发的普通车，详见[车辆命令限制](TRACI.md)。业务端应保留原任务直到收到实际结果。

## 运行示例

在仓库[构建说明](../README.md#build)指定的 Python 环境下，从项目根目录执行。需要 SUMO 1.28.0 的 `netconvert`。示例在临时目录生成一份小城市输入。

```sh
make -C psim2 -j3 all inprocess
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/live_city.py
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/live_rail.py
LIBSUMO_AS_TRACI=quiet PYTHONPATH="$PWD/experimental/inprocess" python3 examples/walk_closure.py
python3 -m unittest discover -s tests -v -k test_live_access -k test_route_tree -k test_walk_edits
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

一次画路操作可以形成几次有效提交。假设先将 B 拆成西段和东段，车辆正准备回到西段，下一笔操作又封闭了西段。引擎会从原施工入口重新选择可通行的道路。替代入口太窄会被排除，暂时被其它车辆占用则等实际间隙。两条出口都关闭时仍保留原任务。`getRoadWorkState()["holds"]` 可以区分断路与等待空间。已处于普通拥堵瞬移的车会保留自己的虚拟道路与探测器记录，封闭下游不能让它跳到目的地。要删除它还在使用的虚拟车道时，整图提交仍可能被拒绝。

通过文件排期的 `--edits` 命令在换图时按原车道名重新绑定。同一步内重复设置同一车道时，以最后一次设置校验。若整批会破坏已占用的人行通道或必停站，拒绝该批并在标准错误中报告，路网版本不增加。要逐笔取得结构化回执，使用 `--psim2.net-updates` 或进程内事务。无人值守的断路回放请设定 `--end`，已受理但不再连通的任务可以一直等候。明确设置的 `--max-depart-delay` 仍可使逾期的候发车被丢弃。

## 按批次提交需求

`city.publish()` 对已生效的草稿返回 `laneIDs`，不受排队后继续编辑的影响。默认只返回迁移汇总，调试时传 `includeJourneys=True`。直接调用 `api.publishNetwork` 则默认保留完整明细。

`city.routes(rows)` 可先问当前道路是否可达，以及按平均车型和当前权重的路线和成本。它不消耗排队任务。也可直接用 `api.planRoutes(rows, expectedRevision=revision)`，每批最多 4096 行，支持车行端点和按站序查询的公交。调度时检查回执与当前时刻、路网版本和会话代次是否仍相符。

公交和列车的固定发车车道必须允许该车种。错误的固定车道会逐行返回 `invalid-departure-lane`，可以更正后用原 ID 再次提交。公交出库位置已达到或越过首站的停靠终点时，需要一条真正返回站台的合法回路。临时限行也要保护车辆尚未完成的必停站，即使旁边另有直行车道。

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

## 把查路分到多帧

市民从同一个车站、住宅出口或工厂出发时，很多目的地共享前几段路。引擎可让起点、车型、速度参数和权重一致的普通车共用一棵最短路树。每条请求单独计算起终点的部分里程。相同端点的重复请求先去重。回执中的 `queries` 是去重后的有效查询数，`legs` 是实际处理的行程段数，`sharedLegs` 是其中借用同起点搜索结果的额外行程段数。需要折返、依次停靠或按司机随机赋权时保留独立求解。结果只在同一次调用内共享。

车和人的派发队列与查路队列各自受 `capacity` 限制。下例使用已登记入口的 `CityTraffic` 实例。保留每个待处理请求的票号，取消时核对票号，避免一个旧操作误删同名的新任务。

```python
city.entrance("homes", "approach", 10).entrance("jobs", "exit", 160)
q = dict(id="trip.1", type="car", fromAccess="homes", toAccess="jobs")
old = city.queue_routes([q])
current = city.queue_routes([dict(q, type="freight")], replace=True)
assert not city.cancel_route("trip.1", old["trip.1"])
batch = city.flush_routes(limit=64, leg_budget=128)
if city.routes_current(batch):
    for row in batch["rows"]:
        if row["ticket"] == current[row["id"]] and row["status"] == "routed":
            print(row["edges"], row["costSeconds"])
```

每帧可调用一次 `flush_routes`，最多取 4096 行。普通起终点预留一段，包含 N 个站点的公交请求预留 N + 1 段。队首班次超出剩余预算时留到下一次，`nextLegs` 告知至少需要多少段。`pending` 是剩余行数，`reservedLegs` 包含已取出但最终被拒绝的请求。预算约束每批工作量，单次本地调用仍可能超过画面帧时限。

入口在取出时解析，保证排队中的请求跟随建筑入口移动。由仿真所属线程用 `entrance` 和 `remove_entrance` 更新入口。使用结果前在原宿主实例调用 `routes_current`，核对仿真时刻、路网版本、会话代次和入口变更序号。同一进程中不同宿主的票号和入口序号相互独立，只用来比较是否一致。读档后重建宿主、入口和未发送队列。查路本身不会创建车辆或占座。

## 同一次施工里的车和人

[混合例子](../examples/walk_closure.py)让一辆通勤车绕行、一名乘客等待步道重开。车辆路线通常在下个步边界更新，步行路径在权限事务提交时生效。应读取同一时刻的完整快照。

| 观察 | 宿主可以怎样处理 |
|---|---|
| `waiting-path` | 行人在原有步道上等候。`route` 到当前落脚点为止，`destination` 仍是本段目标，`finalDestination` 仍是整个出行目标。`reason` 为 `disconnected` 表示断路，`missing-destination` 表示末段目标路暂时消失。不要按路线数组末项把任务完成。 |
| `walking` | 前方有替代通路或已重连，继续使用原人员槽位。改变方向时以新姿态为准。 |
| `waiting-transit` 和 `riding` | 到站后才候车。乘车后从 `vehicle` 读取真实班次，根据实际下车事件恢复步行。 |
| `demandMigration.walks` | 整图发布需要处理步行改道或等待时返回。记录搜索、绕行、等待和恢复的步行段数。目标道路缺失时跳过搜索。 |

`api.getRoadWorkState(includeAccess=True)["lastAccess"]` 返回最近一次机动车限行检查。首次建索引或读档后需要扫描全部槽位。局部改动检查受影响的路线、新增或变更的车辆、被迫暂缓的路口动作和所有断路等待者。即使新路从未出现在原路线里，等待者也有机会恢复。以 `--psim2.access-check verify` 启动，可对照全量扫描核对受影响车辆和共享路线所有权。详见[模式和限制](NET_UPDATES.md#checking-live-permissions)。

## 如何驱动画面

从 TraCI 直接读取的车辆在瞬移期间可能仍有订阅记录，却没有车道，坐标和速度可能是 `INVALID_DOUBLE_VALUE`。这类值是有限浮点数，单用 `isfinite` 无法拦截。跳过缺失车道和无效值，重新出现时建立新的插值起点。使用进程内接口时直接检查 `pose`，并结合会话代次、车辆槽位和连续段号判断是否插值。[实测过程](CITY_RESULTS.md#运行中限行和重开)保留了这类样本出现的条件。

- `getMobilityClock()` 快速读取 `timeMs`、`revision`、`epoch`。换图按版本丢弃旧几何，读档或重启按代次丢弃旧消息。
- `getMobilityFrame()` 默认返回活动车辆和人员。`includeRoutes=True` 附加路线，`includePending=True` 加入预约及待发请求，`includeFinished=True` 加入已完成的历史对象。后两项会增加遍历和传输量。
- `pose` 包含当前道路、XYZ、导航角、速度和沿道路的位置。高程来自车道几何，不可见对象返回 `null`。车辆的 `history` 是由于路网变更而冻结的前缀，`route` 是当前可寻址的行程，`routeIndex` 指向该数组。`waiting-road` 时末端可能尚未连通，不能把未连通的两点直接画成可通行线段。
- 行程完成时，引擎在写出行程文件后释放冻结前缀。若要保存完整轨迹，可在运行中保留 `history` 和 `route`，或使用 `--vehroute-output` 保存路线。`includeFinished=True` 可核对最终状态和到达时刻，完成后再查这一帧可能只剩路线后缀。环形任务可能多次经过同一路段，不能用第一次经过终点边代替到达事件。见[路口与环线回归](../tests/test_live_turn.py)。
- 乘客进入 `riding` 后，`vehicle` 指向实际乘坐的车辆。可以只显示车身，同时用人数更新拥挤度。`waiting-transit` 表示正在等车。`walking`、`transferring` 和 `waiting` 分别表示步行、站点接入和停留。活动帧还可以读取已有 SUMO 文件中的多阶段计划。
- 高频车辆姿态继续用 `getVehicleFrameBytes`，道路几何用 `getLaneGeometry`。只有 `epoch`、车辆槽、`segment` 都连续时才能插值。`relocating` 期间隐藏旧车身，重入后直接用新位置。`getRoadWorkState(includeRoads=True)` 可查询等待原因及稳定道路键。
- 入口表、未送入引擎的队列、正在编译的草稿由宿主拥有。读档后重建相匹配的宿主状态。旧队列会检测代次变化，避免覆盖读档后的世界。已受理任务与在途对象由引擎存档。

同一时刻也能有多笔操作。在同一批读取中，先取车辆帧和所需明细，再执行移动、删除、改路线等写操作。`moveTo` 改变里程会切断插值。Python 的 `getMobilityDetails` 对传入帧中可见且被点选的车辆检查段号、位置等信息。先删车再用旧帧点选会报过期。单独传 `MobilityClock` 只核对时间、路网版本和会话代次。读到的是调用时的状态，不能凭这三个值回放同一步内的旧路线或旧乘客名单。

## 分期边界

行人可以从保留的步道重新寻路或等待。末段步行的目的路暂时被拆时，保留它的公开名称。重建后还要核对原来的有向端点和到达里程。拆动脚下的斑马线、改变过街优先权、移走经过的路段或改变整个步行模型等操作仍可能被拒绝。全新步行请求在无路时仍返回 `no-walking-route`。带等待步行段的原生存档采用格式 17，参见[存档说明](STATE.md)。

有独立步行出入口的公交站允许不改变站台、入口和接入几何的道路更新，重新绑定内部车道编号。移走在用站台、关闭它的接入通道或改变必经站点时保留旧图并拒绝。自动选择公交换乘、带铁路进路的混合图重建和轨道改建仍需分别验证。固定轨道派车和动态道路使用独立示例。

现有预算可以分批处理查询，单次搜索仍需完成后才能让出执行权。后续工作包括站台与线路的版本更新、跨模式换乘、按区域读取人员帧和可中断的长搜索。整体路网编译、提交和高峰期的出行请求需要分别测延迟。
