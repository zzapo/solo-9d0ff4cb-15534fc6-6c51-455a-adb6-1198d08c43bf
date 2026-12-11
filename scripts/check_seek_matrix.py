#!/usr/bin/env python3
"""多步寻槽 · 撤单（直撤/护航）· 改选规范矩阵自检 (不启动 HTTP)。

默认参数与任务验收数字逐字对应:
    起始槽 5、目标槽 3、单步 250ms、撤单时刻 80ms、六槽循环。

期望矩阵:
    不撤单寻 3                 -> 终槽 3, 收 4 完 4, 锁 0
    80ms 直撤                  -> EBUSY(16), 停 5, 收 1 完 0, 线程数回落
    80ms 护航                   -> 停 0, 收 1 完 1, 锁 0
    80ms 护航改选 0 (同落点)    -> 停 0, 收 1 完 1
    80ms 护航改选 2 (落点+2)    -> 停 2, 收 3 完 3
    同槽 5->5                   -> 不发令, 停 5, 收 0 完 0

用法:
    python3 scripts/check_seek_matrix.py [--json-out report.json]
退出码 0 = 全部判定通过; 否则 1。
"""
from __future__ import annotations

import argparse
import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from fwdiag.seek import run_seek_matrix  # noqa: E402


def main() -> int:
    ap = argparse.ArgumentParser(
        description="FW 多步寻槽撤单/改选矩阵自检 (真实拉起 bench + ctrl ELF)"
    )
    ap.add_argument("--start-slot", type=int, default=5)
    ap.add_argument("--target-slot", type=int, default=3)
    ap.add_argument("--slots", type=int, default=6)
    ap.add_argument("--step-ms", type=int, default=250)
    ap.add_argument("--cancel-at-ms", type=int, default=80)
    ap.add_argument("--no-same-slot", action="store_true",
                    help="不跑同槽不发令附加用例")
    ap.add_argument("--json-out", default=None, help="把完整报告写入该 JSON 文件")
    args = ap.parse_args()

    print(
        f"== FW 多步寻槽撤单/改选矩阵: start={args.start_slot} "
        f"target={args.target_slot} slots={args.slots} "
        f"step_ms={args.step_ms} cancel_at={args.cancel_at_ms}ms =="
    )
    report = run_seek_matrix(
        start_slot=args.start_slot,
        target_slot=args.target_slot,
        slots=args.slots,
        step_ms=args.step_ms,
        cancel_at_ms=args.cancel_at_ms,
        include_same_slot=not args.no_same_slot,
    )

    print()
    header = (
        f"{'场景':<34}{'bench/ctrl PID':>17}{'撤单相位/槽':>14}"
        f"{'线程前→后':>12}{'锁':>12}{'终槽':>5}{'实收':>5}{'完成':>5}  判定"
    )
    print(header)
    print("-" * 118)
    for row in report["acceptance"]["rows"]:
        pids = f"{row['bench_pid']}/{row['controller_pid']}"
        if row["cancel_phase"]:
            phase_slot = f"{row['cancel_phase']}/{row['cancel_slot']}"
            if row["threads_before"] is not None:
                threads = f"{row['threads_before']}→{row['threads_after']}"
            else:
                threads = str(row["thread_count"])
        else:
            phase_slot = "-"
            threads = "-"
        lock = f"{row['lock_result']}({row['lock_result_name']})"
        print(
            f"{row['title_zh']:<32}{pids:>17}{phase_slot:>14}{threads:>12}"
            f"{lock:>14}{row['final_slot']:>5}{row['bench_received']:>5}"
            f"{row['bench_completed']:>5}  "
            f"{'PASS' if row['passed'] else 'FAIL'}"
        )
        if not row["passed"]:
            failed = [k for k, v in row["checks"].items() if not v]
            print(f"    └─ 未通过检查: {failed}")
    print("-" * 118)
    s = report["summary"]
    print(f"canonical_measured = {json.dumps(s['canonical_measured'], ensure_ascii=False)}")
    print(f"canonical_expected = {json.dumps(s['canonical_expected'], ensure_ascii=False)}")
    print(f"canonical_exact_match = {s['canonical_exact_match']}")
    print(f"all_passed = {s['all_passed']} ({s['passed_cases']}/{s['total_cases']} 用例通过)")
    print(f"verdict = {report['acceptance']['verdict']}")

    if args.json_out:
        out = Path(args.json_out)
        out.parent.mkdir(parents=True, exist_ok=True)
        out.write_text(
            json.dumps(report, ensure_ascii=False, indent=2), encoding="utf-8"
        )
        print(f"完整报告已写入 {out}")

    return 0 if report["acceptance"]["all_passed"] else 1


if __name__ == "__main__":
    raise SystemExit(main())
