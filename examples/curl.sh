#!/usr/bin/env bash
# 诊断 API curl 示例。默认地址 http://localhost:8080 (compose 同时映射 8000)。
set -euo pipefail
BASE="${BASE:-http://localhost:8080}"

echo "### 健康检查"
curl -s "$BASE/healthz" | python3 -m json.tool

echo "### 服务说明 / 场景清单"
curl -s "$BASE/api/v1/info" | python3 -m json.tool

echo "### 一键规范三场景验收 (5 号起步 -> 0 号)"
curl -s "$BASE/api/v1/acceptance?move_ms=500" | python3 -m json.tool

echo "### 完整矩阵 (wait + poll 两种回答风格, 6 个试验)"
curl -s -X POST "$BASE/api/v1/matrix" -H 'Content-Type: application/json' \
  -d '{"start_slot":5,"move_ms":500,"answer_modes":["wait","poll"]}' \
  | python3 -c 'import json,sys; r=json.load(sys.stdin); print(json.dumps(r["summary"], ensure_ascii=False, indent=2))'

echo "### 单个试验: 收令后到位前退出 (wait 等到位)"
curl -s -X POST "$BASE/api/v1/trials" -H 'Content-Type: application/json' \
  -d '{"scenario":"exit-after-receive","start_slot":5,"move_ms":600,"answer_mode":"wait"}' \
  | python3 -m json.tool

echo "### 异步任务: 先报转动中"
JOB=$(curl -s -X POST "$BASE/api/v1/jobs" -H 'Content-Type: application/json' \
  -d '{"scenario":"exit-before-command","start_slot":5,"move_ms":600}')
echo "$JOB" | python3 -m json.tool
JID=$(echo "$JOB" | python3 -c 'import json,sys; print(json.load(sys.stdin)["job_id"])')

echo "### 稍后查询终态"
curl -s "$BASE/api/v1/jobs/$JID" | python3 -m json.tool

echo "### 或长等终态"
curl -s -X POST "$BASE/api/v1/jobs/$JID/wait" -H 'Content-Type: application/json' \
  -d '{"timeout_ms":10000}' | python3 -m json.tool

echo "### 多步寻槽撤单/改选规范矩阵 (5 起步 / 寻 3 / 单步 250 / 80ms 撤单)"
curl -s "$BASE/api/v1/seek/acceptance" | python3 -c '
import json,sys
r=json.load(sys.stdin)
print("verdict:", r["verdict"])
for x in r["results"]:
    print("  %-28s lock=%2s(%s) final=%s recv=%s comp=%s threads=%s->%s pids=%s/%s passed=%s" % (
        x["case"], x["lock_result"], x["lock_result_name"], x["final_slot"],
        x["bench_received"], x["bench_completed"], x["threads_before"],
        x["threads_after"], x["bench_pid"], x["controller_pid"], x["passed"]))'

echo "### 单场景: 80ms 直撤 (EBUSY / 停 5 / 收 1 完 0 / 线程 2->1)"
curl -s -X POST "$BASE/api/v1/seek" -H 'Content-Type: application/json' \
  -d '{"start_slot":5,"target_slot":3,"step_ms":250,"cancel_at_ms":80,"cancel_mode":"direct"}' \
  | python3 -m json.tool

echo "### 单场景: 80ms 护航改选 2 (从落点 0 向前 2 步 -> 停 2 / 收 3 完 3)"
curl -s -X POST "$BASE/api/v1/seek-cancel" -H 'Content-Type: application/json' \
  -d '{"start_slot":5,"target_slot":3,"step_ms":250,"cancel_at_ms":80,
       "cancel_mode":"escort","reselect_slot":2}' | python3 -m json.tool

echo "### 单场景: 80ms 护航改选 0 (同落点不补发 -> 停 0 / 收 1 完 1)"
curl -s -X POST "$BASE/api/v1/seek" -H 'Content-Type: application/json' \
  -d '{"cancel_at_ms":80,"cancel_mode":"escort","reselect_slot":0}' \
  | python3 -m json.tool

echo "### 同槽不发令 (5 -> 5)"
curl -s -X POST "$BASE/api/v1/seek" -H 'Content-Type: application/json' \
  -d '{"start_slot":5,"target_slot":5,"step_ms":250}' \
  | python3 -c 'import json,sys; r=json.load(sys.stdin)["seek"]; print("final=",r["final_slot"],"recv=",r["bench_received"],"comp=",r["bench_completed"],"passed=",r["passed"])'
