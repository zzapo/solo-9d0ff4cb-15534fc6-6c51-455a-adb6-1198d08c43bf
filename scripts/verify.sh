#!/usr/bin/env bash
# 一键端到端自检: 编译 ELF -> 原交班三场景矩阵 -> 多步寻槽撤单/改选矩阵
#                   -> 集成测试 -> 启动 API -> HTTP 断言 (新旧 API)
# 用法: bash scripts/verify.sh [端口]   (默认 18090)
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT"
PORT="${1:-${FWDIA_VERIFY_PORT:-18090}}"

echo "== [1/5] 编译 Linux ELF 台架 (含 ctrl/probe 新子命令) =="
make build

echo "== [2/5] 原交班规范三场景矩阵 (5 号起步, move_ms=200) =="
python3 scripts/check_matrix.py --start-slot 5 --move-ms 200 \
  --json-out /tmp/fw_verify_matrix.json

echo "== [3/5] 多步寻槽撤单/改选规范矩阵 (5 起步/单步 250/撤单 80) =="
python3 scripts/check_seek_matrix.py \
  --json-out /tmp/fw_verify_seek_matrix.json

echo "== [4/5] Python 集成测试 (真实拉起 ELF 进程: 交班 + 寻槽撤单) =="
PYTHONPATH="$ROOT/src" python3 -m unittest discover -s tests

echo "== [5/5] 启动诊断 API 并做 HTTP 验收 (127.0.0.1:$PORT) =="
PYTHONPATH="$ROOT/src" python3 run_server.py --host 127.0.0.1 --port "$PORT" \
  >/tmp/fw_verify_server.log 2>&1 &
SRV_PID=$!
cleanup() {
  kill "$SRV_PID" 2>/dev/null || true
  wait "$SRV_PID" 2>/dev/null || true
}
trap cleanup EXIT

for _ in $(seq 1 50); do
  if curl -sf "http://127.0.0.1:$PORT/healthz" >/dev/null 2>&1; then break; fi
  sleep 0.1
done

python3 - "$PORT" <<'PY'
import json
import sys
import urllib.error
import urllib.request

port = sys.argv[1]
base = f"http://127.0.0.1:{port}"

def get(path, timeout=90):
    with urllib.request.urlopen(base + path, timeout=timeout) as r:
        return json.load(r)

def post(path, payload, timeout=60):
    req = urllib.request.Request(
        base + path,
        data=json.dumps(payload).encode("utf-8"),
        headers={"Content-Type": "application/json"},
        method="POST",
    )
    try:
        with urllib.request.urlopen(req, timeout=timeout) as r:
            return json.load(r)
    except urllib.error.HTTPError as e:
        body = e.read().decode("utf-8", "replace")
        raise AssertionError(f"POST {path} -> HTTP {e.code}: {body[:500]}") from e

# 1) 原交班规范验收端点 (保留接口)
acc = get("/api/v1/acceptance?move_ms=200")
assert acc["verdict"] == "PASS", acc
expect = {
    "normal": (0, 0, 1),
    "exit-before-command": (130, 0, 1),
    "exit-after-receive": (130, 0, 1),
}
for row in acc["results"]:
    got = (row["successor_lock_return"],
           row["encoder_final_slot"],
           row["bench_commands_received"])
    assert got == expect[row["case"]], (row["case"], got, expect[row["case"]])
print("[verify] /api/v1/acceptance 原交班三场景断言通过:")
for row in acc["results"]:
    print(f"           {row['case']:<24} lock={row['successor_lock_return']:>3} "
          f"final={row['encoder_final_slot']} recv={row['bench_commands_received']}")

# 2) 新多步寻槽撤单/改选一键矩阵 (规范数字逐字断言)
seek_acc = get("/api/v1/seek/acceptance")
assert seek_acc["verdict"] == "PASS", seek_acc.get("summary")
measured = {r["case"]: (r["final_slot"], r["bench_received"],
                        r["bench_completed"], r["lock_result"])
            for r in seek_acc["results"]}
want = {
    "seek-no-cancel": (3, 4, 4, 0),
    "cancel-direct": (5, 1, 0, 16),
    "cancel-escort": (0, 1, 1, 0),
    "escort-reselect-same": (0, 1, 1, 0),
    "escort-reselect-change": (2, 3, 3, 0),
    "seek-same-slot-no-command": (5, 0, 0, 0),
}
for case, tuple_want in want.items():
    assert measured[case] == tuple_want, (case, measured[case], tuple_want)
direct_row = next(r for r in seek_acc["results"] if r["case"] == "cancel-direct")
assert direct_row["lock_result_name"] == "EBUSY"
assert direct_row["threads_before"] == 2 and direct_row["threads_after"] == 1
assert direct_row["bench_pid"] != direct_row["controller_pid"]
assert direct_row["processes_alive"] == {"bench": True, "controller": True}
print("[verify] /api/v1/seek/acceptance 五场景+同槽断言通过:")
for r in seek_acc["results"]:
    print(f"           {r['case']:<28} lock={r['lock_result']:>2} "
          f"final={r['final_slot']} recv={r['bench_received']} "
          f"comp={r['bench_completed']} threads={r['threads_before']}->"
          f"{r['threads_after']}")

# 3) POST /api/v1/seek 单场景: 80ms 直撤
d = post("/api/v1/seek", {
    "start_slot": 5, "target_slot": 3, "step_ms": 250,
    "cancel_at_ms": 80, "cancel_mode": "direct",
})
r = d["seek"]
assert d["ok"] and r["passed"], r.get("checks")
assert (r["lock_result"], r["final_slot"], r["bench_received"],
        r["bench_completed"]) == (16, 5, 1, 0)
assert r["cancel"]["phase"] == "moving" and r["cancel"]["slot"] == 5
assert r["cancel"]["threads_after"] == 1
print("[verify] POST /api/v1/seek 直撤断言通过: EBUSY, 停5, 收1完0, 线程2->1")

# 4) POST 护航 + 改选 2 (别名路由 + 中文模式)
d = post("/api/v1/seek-cancel", {
    "cancel_at_ms": 80, "cancel_mode": "护航", "reselect_slot": 2,
})
r = d["seek"]
assert d["ok"] and r["passed"], r.get("checks")
assert (r["final_slot"], r["bench_received"],
        r["bench_completed"]) == (2, 3, 3)
assert r["reselect_event"]["from_landing_slot"] == 0
assert r["reselect_event"]["extra_steps"] == 2
print("[verify] POST /api/v1/seek-cancel 护航改选2断言通过: 停2, 收3完3")

# 5) 原异步 poll 任务接口仍可用
created = post("/api/v1/jobs",
               {"scenario": "exit-after-receive", "start_slot": 5, "move_ms": 200})
job = created["job"]
assert job["status"] == "rotating", job["status"]
assert job["initial"]["lock_return"] == 130
assert job["initial"]["reported_phase"] == "rotating"
jid = job["job_id"]
waited = post(f"/api/v1/jobs/{jid}/wait", {"timeout_ms": 8000})
j = waited["job"]
rr = j["result"]
assert j["status"] == "settled", j["status"]
assert (rr["successor_lock_return"], rr["encoder_final_slot"],
        rr["bench_commands_received"]) == (130, 0, 1), rr
print("[verify] 原异步任务 poll -> wait 断言通过: lock=130 final=0 recv=1")

# 6) 单试验 poll 模式 (发令前退出 -> 接班补发)
trial = post("/api/v1/trials",
              {"scenario": "exit-before-command", "move_ms": 120,
               "answer_mode": "poll"})["trial"]
assert trial["passed"] and trial["successor_lock_return"] == 130
assert trial["encoder_final_slot"] == 0 and trial["bench_commands_received"] == 1
assert trial["successor_decision"] == "recover_and_issue_single_advance"
print("[verify] /api/v1/trials poll 补发路径断言通过")

print("\nVERIFY OK: 编译 / 新旧矩阵 / 全部测试 / HTTP API (新旧端点) 全部通过")
PY

echo "== verify.sh 完成 =="
