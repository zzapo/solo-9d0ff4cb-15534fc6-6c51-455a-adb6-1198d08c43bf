# 六槽滤光轮换片 · 接班诊断 + 多步寻槽撤单/改选 API（含 Linux ELF 台架样例）

六槽滤光轮（槽号 0–5）在“从 5 号向前换一片”时驱动中断，编码器仍指原槽 5。
标定员担心：**若补发进位指令，会不会跳过目标滤片 0？**

本项目用真实的多进程 POSIX 同步原语复现“两任驱动交班”，并提供一个 JSON
诊断服务，把每次接班的**实际取锁返回值、编码器最终槽号、台架实收指令数**
作为可核验结果返回。

> **v2 新增（本次任务）**：在保留全部原交班接口的前提下，新增
> **多步寻槽 → 撤单（直撤 / 护航）→ 改选** API。每轮真实拉起
> **台架 `bench` 与常驻控轮 `ctrl` 两个 Linux ELF 进程**，结束回收；
> 规范矩阵（5 起步、寻 3、单步 250ms、80ms 撤单）的结果与任务数字逐字一致：
>
> | 场景 | 共享状态锁 | 撤单时相位/槽 | 控轮线程 | 终槽 | 实收 | 完成 |
> |---|---:|---|---|---:|---:|---:|
> | 不撤单寻 3（5→0→1→2→3，4 步） | 0 OK | — | — | **3** | **4** | **4** |
> | 80ms **直撤** | **16 EBUSY** | moving / 5 | **2→1 回落** | **5** | **1** | **0** |
> | 80ms **护航** | 0 OK | moving / 5 | 撤单时仍 2 | **0** | **1** | **1** |
> | 护航改选 **0**（同落点不补发） | 0 OK | moving / 5 | — | **0** | **1** | **1** |
> | 护航改选 **2**（自落点 0 向前 2 步） | 0 OK | moving / 5 | — | **2** | **3** | **3** |
> | 同槽 5→5（不发令） | 0 OK | — | — | 5 | 0 | 0 |
>
> 一键自检：`python3 scripts/check_seek_matrix.py`（退出码即验收结果）；
> HTTP：`GET /api/v1/seek/acceptance`、`POST /api/v1/seek`。
> 完整机制、字段与调用方式见下文「多步寻槽撤单与改选 API（v2 新增）」章节。

---

## 第一部分 · 原交班诊断（v1，接口保持不变）


## 验收结论（从 5 号起步，向前换一片 → 0 号）

| 场景 | 前任行为 | 接班 `pthread_mutex_lock` 返回 | 编码器终槽 | 台架实收指令 |
|---|---|---:|---:|---:|
| `normal` 正常交班 | 发令→台架实收→干净解锁 | **0 (OK)** | **0** | **1** |
| `exit-before-command` 持锁发令前退出 | 持锁 `_exit(30)`，未发令 | **130 (EOWNERDEAD)** | **0** | **1** |
| `exit-after-receive` 收令后、到位前退出 | 台架已收令，持锁 `_exit(31)` | **130 (EOWNERDEAD)** | **0** | **1** |

三次试验各自使用全新共享状态，互不污染；全部停在 **0 号**，台架**各只收到
一条指令**，没有任何一次发生“补发导致跳过目标”。

> `EOWNERDEAD = 130`（Linux x86-64 / glibc 2.36 实测值，C 程序启动时也会打印）。

## 为什么异常场景也不会多走一片

交班锁是放在 `shm_open + mmap` 共享页里的
`PTHREAD_PROCESS_SHARED | PTHREAD_MUTEX_ROBUST` 互斥锁。前任持锁死亡后，
接班的 `pthread_mutex_lock` 如实返回 `EOWNERDEAD`（锁已由接班线程持有），
接班调用 `pthread_mutex_consistent()` 恢复一致性，然后**对账指令台账**：

- 台账中存在 `queued/received` 的在途指令（场景 `exit-after-receive`）：
  说明指令已经在台架流水线里，台架会走完它（5→0）。接班**绝不补发**，
  只等待 `done_cv` / 轮询 `status` 直到编码器变为 0。
- 台账为空（场景 `exit-before-command`）：前任死于发令之前，台架一条没收到，
  接班才补发**恰好一条**“当前编码器槽 +1 mod 6”的指令。
- 正常交班：前任已发令并等到台架 `received` 后才解锁，接班取锁返回 0，
  直接跟随在途指令。

接班有两种应答风格，API 都支持：

- **wait（等到位再应答）**：`fwdiag new --mode wait` 阻塞到该指令 `done`，
  一次返回终态；
- **poll（先报转动中，稍后查询终态）**：`fwdiag new --mode poll` 取锁对账后
  立即返回 `reported_phase="rotating"`（编码器仍为 5），服务端后台轮询
  `fwdiag status`，客户端通过任务接口查询终态（轨迹可见
  `moving@…/槽5 → settled@…/槽0`）。

## 仓库结构

```
.
├── Dockerfile              # 多阶段: gcc 编译 ELF -> python:3.11-slim 运行 API
├── docker-compose.yml      # docker compose up --build (宿主 8000/8080)
├── Makefile                # make build / check(check-matrix+check-seek) / test / verify / run
├── run_server.py           # API 入口 (把 src/ 加入 path)
├── c/
│   └── fwdiag.c            # ELF 源码 (单文件多子命令, -pthread; 含 v2 ctrl/probe)
├── bin/
│   └── fwdiag              # 编译产物: 真实 Linux ELF x86-64 (make build 生成)
├── src/fwdiag/
│   ├── runner.py           # v1 试验编排: 拉起 init/bench/old/new/status 进程
│   ├── seek.py             # v2 多步寻槽撤单/改选编排 (bench + 常驻 ctrl) + 矩阵
│   ├── jobs.py             # 异步 poll 任务管理器
│   ├── server.py           # 标准库 http.server JSON API + 多端口监听
│   └── static/index.html   # 中文可视化仪表盘 (含撤单/改选面板)
├── scripts/
│   ├── check_matrix.py     # v1 命令行三场景矩阵 (退出码即验收结果)
│   ├── check_seek_matrix.py# v2 命令行五场景+同槽撤单/改选矩阵
│   └── verify.sh           # 编译+新旧矩阵+测试+HTTP 端到端自检
├── tests/
│   ├── __init__.py
│   ├── test_matrix.py      # v1 集成测试 (真实拉起 ELF)
│   └── test_seek.py        # v2 撤单/改选集成测试 (规范数字逐字断言)
└── examples/curl.sh        # 全部 API 的 curl 示例 (含 seek)
```

`fwdiag` 子命令：

| 子命令 | 角色 |
|---|---|
| `init --shm /fwdiag-<id> --start-slot 5 --slots 6` | 创建共享状态，初始化健壮锁与条件变量 |
| `bench --shm … --move-ms 700` | 滤片轮台架：收令→运动→到位更新编码器，走完所有已收指令 |
| `old --shm … --scenario normal\|exit-before-command\|exit-after-receive` | 前任驱动：取交班锁、发令、按场景干净交班或持锁退出 |
| `new --shm … --mode wait\|poll` | 接班驱动：实际取锁并记录返回值、EOWNERDEAD 恢复、对账决策 |
| `probe --shm …` | **v2** `trylock(state)` 非阻塞快照 + 台账 + 控轮进程线程数（直撤报 EBUSY） |
| `ctrl --shm …` | **v2** 常驻控轮进程：stdin JSON 收 `seek/cancel/shutdown`，内含寻槽 worker 线程 |
| `status --shm …` | 台架/锁/台账快照（单行 JSON，阻塞取 state 锁） |
| `unlink --shm …` | 删除共享内存对象 |

## 方式一：Docker Compose 启动诊断服务（推荐）

```bash
docker compose up --build
# 服务在容器内监听 8000 与 8080, 宿主映射同名端口
```

另一个终端执行一键验收：

```bash
curl -s http://localhost:8080/api/v1/acceptance | python3 -m json.tool
```

期望顶层 `"verdict": "PASS"`，`results` 三行分别为
`0 / 0 / 1`、`130 / 0 / 1`、`130 / 0 / 1`（取锁返回 / 终槽 / 实收）。

v2 撤单/改选矩阵（容器内同样真实拉起 bench + ctrl ELF，约 9 秒）：

```bash
curl -s http://localhost:8080/api/v1/seek/acceptance | python3 -m json.tool
# 期望 verdict=PASS；summary.canonical_exact_match=true，
# 五行数字依次为 (终槽,实收,完成,锁):
#   不撤寻3 (3,4,4,0) / 80直撤 (5,1,0,16 EBUSY) / 80护航 (0,1,1,0) /
#   护航改选0 (0,1,1,0) / 护航改选2 (2,3,3,0)
```

浏览器打开 <http://localhost:8080/> 可使用中文仪表盘：一键验收、创建异步任务、
轮询终态、查看原始 JSON。

宿主端口被占用时可覆盖：

```bash
FWDIA_HOST_PORT_8080=18080 FWDIA_HOST_PORT_8000=18000 docker compose up --build
curl -s http://localhost:18080/api/v1/acceptance
```

> 镜像内不依赖 pip：API 仅使用 Python 标准库；ELF 在 builder 阶段由 gcc 编译。
> 运行镜像为 `python:3.11-slim-bookworm`，与编译镜像同为 bookworm/glibc 2.36。

## 方式二：本地直接运行（需要 gcc + python3）

```bash
make build                 # 生成 bin/fwdiag (Linux ELF, 含 ctrl/probe)
make check-matrix          # 命令行跑原规范三场景矩阵 (move_ms=250)
make check-seek            # 命令行跑 v2 撤单/改选规范矩阵 (5/3/250/80)
make check                 # 上面两个矩阵一起跑
make test                  # 集成测试 (13 项, 真实拉起 ELF)
make verify                # 以上全部 + 起 API 并做 HTTP 断言 (端口 18090)
make run                   # 启动 API, 默认监听 0.0.0.0:8000 和 8080
```

也可以单独跑新矩阵：

```bash
python3 scripts/check_seek_matrix.py --json-out /tmp/seek.json
python3 scripts/check_seek_matrix.py --start-slot 5 --target-slot 3 \
        --step-ms 250 --cancel-at-ms 80
```

自定义监听：

```bash
python3 run_server.py --host 127.0.0.1 --port 18080
# 或 FWDIA_PORTS=18000,18080 python3 run_server.py
```

## API 一览

基址 `http://<host>:8080`（同时也监听 8000）。所有响应为 JSON。

| 方法 | 路径 | 说明 |
|---|---|---|
| GET | `/healthz` | 健康检查 |
| GET | `/api/v1/info` | 场景、锁常量、端点说明（含 seek/cancel 契约） |
| GET | `/api/v1/acceptance?start_slot=5&move_ms=600` | **原交班**一键规范三场景验收，返回精简结论 + 完整 trials；全部通过 HTTP 200，否则 500 |
| GET/POST | `/api/v1/matrix` | 完整矩阵；参数 `start_slot, slots, move_ms, scenarios, answer_modes` |
| POST | `/api/v1/trials` | 单个试验：`{"scenario":"exit-after-receive","start_slot":5,"move_ms":600,"answer_mode":"wait"}` |
| GET | `/api/v1/seek/acceptance` | **v2** 多步寻槽撤单/改选规范矩阵（默认 5/3/250/80，含同槽用例） |
| POST | `/api/v1/seek` | **v2** 单轮寻槽：`start_slot,target_slot,step_ms,cancel_at_ms,cancel_mode(direct/escort),reselect_slot`；别名 `/api/v1/seek-cancel`、`/api/v1/cancel` |
| POST | `/api/v1/jobs` | 创建异步 poll 任务（202，响应即含 rotating 首报） |
| GET | `/api/v1/jobs` | 最近任务列表 |
| GET | `/api/v1/jobs/<job_id>` | 查询任务（rotating/settled/failed + 轨迹） |
| POST | `/api/v1/jobs/<job_id>/wait` | 长等终态：`{"timeout_ms":10000}` |
| GET | `/` | 中文仪表盘（含撤单/改选面板） |

场景名同时接受别名与中文：`normal`/`正常交班`、
`exit-before-command`（别名 `dead-before-send`、`发令前退出`）、
`exit-after-receive`（别名 `dead-after-recv`、`收令后到位前退出`）。

### 验收响应关键字段（每个 trial）

```json
{
  "scenario": "exit-after-receive",
  "successor_lock_return": 130,
  "lock_return_name": "EOWNERDEAD",
  "eownerdead": true,
  "consistent_called": true,
  "successor_decision": "follow_existing_in_flight_command",
  "encoder_final_slot": 0,
  "bench_commands_received": 1,
  "command_log": [{"seq": 1, "from_slot": 5, "to_slot": 0, "state": "done"}],
  "checks": { "successor_lock_return_expected": true,
              "encoder_final_equals_target": true,
              "bench_received_exactly_one_command": true, ... },
  "passed": true
}
```

`/api/v1/acceptance` 的 `summary` 直接给出：

```json
{
  "canonical_lock_returns": {"normal": 0, "exit-before-command": 130, "exit-after-receive": 130},
  "canonical_final_slots":  {"normal": 0, "exit-before-command": 0, "exit-after-receive": 0},
  "canonical_bench_received": {"normal": 1, "exit-before-command": 1, "exit-after-receive": 1},
  "all_passed": true
}
```

### 异步 poll 示例

```bash
JID=$(curl -s -X POST localhost:8080/api/v1/jobs \
  -H 'Content-Type: application/json' \
  -d '{"scenario":"exit-after-receive","move_ms":600}' \
  | python3 -c 'import json,sys;print(json.load(sys.stdin)["job_id"])')

curl -s localhost:8080/api/v1/jobs/$JID          # 稍后查询
curl -s -X POST localhost:8080/api/v1/jobs/$JID/wait \
  -H 'Content-Type: application/json' -d '{"timeout_ms":10000}'
```

完整可运行示例见 [`examples/curl.sh`](examples/curl.sh)。

## 不经过 API，直接操作 ELF 台架

```bash
SHM=/fwdiag-demo
bin/fwdiag unlink --shm "$SHM"
bin/fwdiag init  --shm "$SHM" --start-slot 5 --slots 6
bin/fwdiag bench --shm "$SHM" --move-ms 500 &     # 台架常驻
bin/fwdiag old   --shm "$SHM" --scenario exit-after-receive
bin/fwdiag new   --shm "$SHM" --mode wait
bin/fwdiag status --shm "$SHM"
kill %1; bin/fwdiag unlink --shm "$SHM"
```

把 `--scenario` 换成 `normal` 或 `exit-before-command` 可复现另外两条路径；
把 `new --mode wait` 换成 `--mode poll` 可看到接班进程先输出
`"reported_phase":"rotating"` 并退出，随后用 `status` 轮询终态。

## 多步寻槽撤单与改选 API（v2 新增）

### 要复现的故障

六槽轮逐槽向前连进（槽号 `+1 mod 6`）时，控轮进程里的**控轮线程**每发一步
就阻塞在共享到位条件 `done_cv`（底层 `pthread_cond_wait`，持 `state` 锁等待、
等待时原子释放锁）上。转动中**直接取消**这个线程（`pthread_cancel`）：取消发生在
cond_wait 取消点，glibc 的取消清理会**重新取得 `state` 锁**，线程随即退出，
于是这把普通进程共享互斥锁仍被“已死线程”持有。台架走完物理运动后在到位提交处
`pthread_mutex_lock(&state)` 永久阻塞——**台架到位却改不了编码器**；随后任何
`pthread_mutex_trylock(&state)` 都如实返回 **EBUSY(16)**。

本项目把这条路径做成可重复、可核验的 API，并给出两种撤单语义与撤单后的改选：

- **直撤 `direct`**：编排器在指定毫秒时刻向常驻控轮进程发 `cancel/direct`；
  控轮主线程 `pthread_cancel(worker)` + `pthread_join` 收尸，立刻
  `pthread_mutex_trylock(state)` 得到 **EBUSY**，`/proc/<ctrl_pid>/status`
  的 `Threads` 从 2 回落到 1。此后越过一个单步时长取证：台架实收 1、完成 0、
  编码器仍指起始槽 5；台架与控轮两个进程都存活。
- **护航 `escort`**：不杀线程，只置撤单标志。撤单响应在第一个在途步到位前
  （80ms < 250ms）返回，此刻 `state` 空闲，trylock 报 **0**；worker 被
  `done_cv` 唤醒、提交完**已收的那一步**（5→0）后看到撤单标志即停。
- **护航 + 改选 `reselect_slot`**：撤单返回后由**同一个常驻 ctrl 进程**接手。
  worker 在在途步落点（0）上计算到改选槽的向前步数 `(reselect - landing) mod 6`：
  - 改选 0：步数 0，**同落点不补发**，台账仍只有 1 条；
  - 改选 2：步数 2，从落点 0 继续 0→1→2，共再发 2 条。
- **同槽不发令**：`start_slot == target_slot` 时计划步数为 0，ctrl 直接回
  `seek-finished: same_slot_no_command`，台架一条指令都收不到。

### 进程与资源模型（每轮一次）

```
Python 编排器 (fwdiag.seek.SeekCaseRun)
  ├─ fwdiag init   (短命令: 新建 /fwdiag-seek-<uuid> 共享页)
  ├─ fwdiag bench  (常驻 ELF #1  台架: 收令→走 step_ms→到位提交编码器)
  └─ fwdiag ctrl   (常驻 ELF #2  控轮: stdin JSON 控制 + 1 个寻槽 worker 线程)
        stdin:  {"op":"seek","start_slot":5,"target_slot":3,"step_ms":250}
               {"op":"cancel","mode":"direct|escort","reselect_slot":2?}
               {"op":"shutdown"}
        stdout: ctrl-started / seek-started / seek-step-issued /
                seek-step-done / cancel-result / reselect / seek-finished
  取证: fwdiag probe (短命令: trylock(state) 非阻塞快照 + 控轮线程数)
  结束: SIGTERM 进程组回收两个 ELF → 关闭管道 → shm_unlink
```

每个场景使用全新 shm 名，互不污染；矩阵 6 轮顺序执行，可重复运行。

### 命令行直接跑矩阵

```bash
make build
python3 scripts/check_seek_matrix.py            # 默认 5/3/250/80, 退出码即验收
python3 scripts/check_seek_matrix.py --json-out /tmp/seek.json
make check-seek                                  # 仅新矩阵
make check                                       # 原三场景 + 新撤单矩阵
make test                                        # 全部 13 个集成测试
```

输出表逐行给出两 PID、撤单相位/槽号、线程前→后、锁返回、终槽、实收、完成与
判定；规范五场景的汇总 `canonical_exact_match` 必须为 `true`。

### HTTP API

基址 `http://<host>:8080`（同时监听 8000）。

| 方法 | 路径 | 说明 |
|---|---|---|
| `GET` | `/api/v1/seek/acceptance` | 一键规范矩阵（默认 5/3/6 槽/250ms/80ms；可覆盖 `step_ms,cancel_at_ms,same_slot`），返回 `verdict`、每行 `results` 与完整 `cases`；全过 HTTP 200，否则 500 |
| `POST` | `/api/v1/seek` | 单个寻槽/撤单/改选轮次，参数见下；`{"ok":...,"seek":{...}}` |
| `POST` | `/api/v1/seek-cancel`、`/api/v1/seek` 的别名 `/api/v1/cancel`、`/api/v1/cancel-seek` | 同上 |
| `GET` | `/api/v1/seek-matrix`、`/api/v1/cancel/acceptance` | `/seek/acceptance` 别名 |

`POST /api/v1/seek` 请求体（全部可选，除语义组合外都有规范默认值）：

```json
{
  "start_slot": 5,          // 起始槽 0..slots-1, 默认 5
  "target_slot": 3,         // 目标槽, 默认 3; 与 start 相同 => 同槽不发令
  "slots": 6,               // 槽数 2..128, 默认 6
  "step_ms": 250,           // 单步毫秒, 20..60000, 默认 250
  "cancel_at_ms": 80,       // 撤单时刻(相对寻槽发令), 必须 0<=x<step_ms; 省略=不撤单
  "cancel_mode": "direct",  // direct(直撤) | escort(护航); 也接受中文 "直撤"/"护航"
  "reselect_slot": 2        // 仅 escort; 撤单返回后同 ctrl 进程改选的目标槽
}
```

组合约束（违反返回 400）：给了 `cancel_at_ms` 就必须给 `cancel_mode`；
`reselect_slot` 只能与 `escort` 同用；`direct` 不支持改选；撤单时刻必须早于
单步时长（保证撤在第一个在途步到位之前）。

规范一键验收：

```bash
curl -s http://localhost:8080/api/v1/seek/acceptance | python3 -m json.tool
```

单场景直撤：

```bash
curl -s -X POST localhost:8080/api/v1/seek -H 'Content-Type: application/json' \
  -d '{"start_slot":5,"target_slot":3,"step_ms":250,"cancel_at_ms":80,"cancel_mode":"direct"}' \
  | python3 -m json.tool
```

### 返回字段（`seek` 对象，同时提供多种别名）

任务要求的六项可核验结果全部在顶层/`cancel` 块中：

| 要求 | 字段 |
|---|---|
| 两个 PID | `bench_pid`、`controller_pid`（=`ctrl_pid`），以及 `pids:{"bench":..,"controller":..}` |
| 撤单时相位与槽号 | `cancel.phase`（`moving`/`settled`）、`cancel.slot`（另含 `phase_at_cancel`、`slot_at_cancel`、顶层 `cancel_phase/cancel_slot`） |
| 线程数 | `cancel.threads_before`、`cancel.thread_count`、`cancel.threads_after`，以及 Python 独立读 `/proc` 的 `cancel.thread_count_observed`、收尾 `controller_thread_count` |
| 锁结果 | `lock_result`（16/0）、`lock_result_name`（`EBUSY`/`OK`）、`lock_trylock_return`、`probe_lock_result`；`cancel.lock_result` 为控轮进程内撤单后当场 trylock，`probe.*` 为独立 ELF 进程复核 |
| 终槽 | `final_slot`（=`encoder_final_slot`） |
| 实收 / 完成数 | `bench_received`（=`received`）、`bench_completed`（=`completed`） |

另有 `processes_alive` / `both_processes_alive`（取证时刻两进程存活）、
`command_log`（台账每步 from/to/state 与时间戳）、`checks`（逐项布尔判定）、
`passed`、`attempts`（高负载时序不成立时的全新轮次重试次数）、
`controller_events` / `bench_events` 完整事件轨迹与 `probe` 原始快照。

Python 直连（无 HTTP）：

```python
import sys; sys.path.insert(0, "src")
from fwdiag.seek import run_seek_case, run_seek_matrix

r = run_seek_case(start_slot=5, target_slot=3, step_ms=250,
                  cancel_at_ms=80, cancel_mode="direct")
assert (r["lock_result"], r["final_slot"],
        r["bench_received"], r["bench_completed"]) == (16, 5, 1, 0)

report = run_seek_matrix()          # 六个用例的完整矩阵
assert report["summary"]["canonical_exact_match"]
```

`fwdiag.runner` 与包顶层 `fwdiag` 也懒加载重导出了
`run_seek_case / run_seek_matrix / run_cancel_case / run_cancel_matrix /
SeekCaseRun / normalize_cancel_mode`。

### 不经过 Python，直接操作新 ELF 子命令

```bash
SHM=/fwdiag-demo-seek
bin/fwdiag unlink --shm "$SHM"
bin/fwdiag init  --shm "$SHM" --start-slot 5 --slots 6
bin/fwdiag bench --shm "$SHM" --move-ms 250 &       # 台架常驻
BENCH_PID=$!
bin/fwdiag ctrl  --shm "$SHM" &                    # 常驻控轮 (stdin 用管道/重定向)
CTRL_PID=$!
# 用任意 JSON 行客户端向 ctrl 的 stdin 发 seek/cancel; 例如 Python:
python3 - <<'PY'
import json, subprocess, time
p = subprocess.Popen(["bin/fwdiag","ctrl","--shm","/fwdiag-demo-seek"],
                     stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
def cmd(o): p.stdin.write(json.dumps(o)+"\n"); p.stdin.flush()
def ev(name):
    for line in p.stdout:
        o=json.loads(line)
        if o.get("event")==name: return o
cmd({"op":"seek","start_slot":5,"target_slot":3,"step_ms":250})
print(ev("seek-started")); ev("seek-step-issued")
time.sleep(0.08)
cmd({"op":"cancel","mode":"direct"})
print(ev("cancel-result"))      # lock_result=16 EBUSY, threads 2->1
p.terminate()
PY
bin/fwdiag probe --shm "$SHM"                       # trylock 快照: EBUSY / 槽5 / 收1完0
kill $BENCH_PID; bin/fwdiag unlink --shm "$SHM"
```

### 实现要点（v2）

- **真实取消语义**：直撤使用 `pthread_cancel` 打断控轮线程在
  `pthread_cond_wait(done_cv, state)` 的等待（已在本机 glibc 2.36 与
  bookworm 同版本验证：取消+join 后共享锁 trylock 稳定返回 `EBUSY=16`，
  `/proc` Threads 2→1）。
- **数据面锁与故障注入一致**：`state` 是 `PTHREAD_PROCESS_SHARED` 普通互斥锁
  （非 robust），取消后锁主线程死亡但锁不被内核回收，台架到位提交因此阻塞，
  精确复现“台架到位却改不了编码器”；诊断一律走 `probe` 的 trylock，不会卡死。
- **护航/改选无补发歧义**：撤单只取消“剩余计划”，在途步一定走完；改选步数
  以该步**落点编码器**为基准 `(target-landing) mod slots`，为 0 时不入队。
- **时序确定性**：编排器等首条 `seek-step-issued` 后按绝对时刻 sleep 到
  `cancel_at_ms` 发撤单；若高负载导致撤单落在在途步到位之后（实测 4 连跑
  24 轮均未触发），该轮判定为时序不成立并自动开全新 shm 轮次重试一次。
- **零新增依赖**：C 仍单文件 `c/fwdiag.c`（新增 `ctrl/probe` 子命令），
  Python 新模块仅用标准库；Docker 多阶段构建无需改动即可编译新子命令。

---

## 实现要点与可靠性（v1 交班）

- **真实进程与真实锁**：`init/bench/old/new/status` 是独立 ELF 进程；
  交班锁位于共享内存，属性为 `PTHREAD_PROCESS_SHARED` + `PTHREAD_MUTEX_ROBUST`，
  异常场景前任用 `_exit(30/31)` 模拟驱动崩溃（不解锁），由内核 robust list
  机制让接班的取锁得到 `EOWNERDEAD`。
- **数据面与交班锁分离**：另有一把普通进程共享 `state` 互斥锁 + 三个
  进程共享条件变量（`cmd_cv/recv_cv/done_cv`）保护台账与轮体；锁序恒为
  `handover → state`，台架只取 `state`，无死锁环。
- **确定性时序**：编排器等待前任 `old-locked` 事件后才启动接班，因此接班的
  `pthread_mutex_lock` 会真实阻塞在锁上并在交班/死亡时刻返回；台架收令后
  广播 `recv_cv`，异常前任据此精确地在“收令后、到位前”退出。
- **每条试验独立 shm 名**（`/fwdiag-fw-<uuid>`），结束后回收进程组、
  关闭管道、`shm_unlink`，可并发/重复运行。
- **零第三方 Python 依赖**：仅用标准库 `http.server`、`subprocess`、
  `threading`、`mmap` 之外的 JSON 编排；Docker 构建只需 gcc 与 python 镜像。

## 故障排查

- `找不到 ELF 台架样例: .../bin/fwdiag`：先 `make build`；Docker 部署会在
  镜像构建阶段自动编译。
- 8000/8080 端口被占：用 `FWDIA_PORTS` 或 `--port` 改端口，compose 用
  `FWDIA_HOST_PORT_*` 改宿主映射。
- 容器内 `/dev/shm` 过小：compose 已设 `shm_size: "64m"`（单次试验仅约 1 KB）。
- 想快速跑自检：`make verify`（约数秒，move_ms 已调小）。
