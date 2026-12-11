"""多步寻槽撤单/改选集成测试: 真实拉起 bench + 常驻 ctrl 两个 ELF 进程。

规范参数 (与任务验收逐字对应): 起 5 / 目标 3 / 单步 250ms / 撤单 80ms / 六槽。

运行: PYTHONPATH=src python3 -m unittest tests.test_seek -v
      或 make test (discover 全部测试)
"""
from __future__ import annotations

import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from fwdiag.seek import (  # noqa: E402
    EBUSY,
    run_seek_case,
    run_seek_matrix,
)

STEP_MS = 250
CANCEL_AT = 80


class SeekCanonicalMatrixTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls) -> None:
        cls.report = run_seek_matrix(
            start_slot=5, target_slot=3, slots=6,
            step_ms=STEP_MS, cancel_at_ms=CANCEL_AT,
        )
        cls.cases = {c["case_id"]: c for c in cls.report["cases"]}

    def test_matrix_all_passed_and_canonical_exact(self) -> None:
        self.assertTrue(self.report["acceptance"]["all_passed"],
                        msg=[(r["case"], [k for k, v in r["checks"].items() if not v])
                             for r in self.report["acceptance"]["rows"]
                             if not r["passed"]])
        self.assertTrue(self.report["summary"]["canonical_exact_match"])
        self.assertEqual(
            self.report["summary"]["canonical_measured"],
            {
                "seek-no-cancel": {"final_slot": 3, "received": 4,
                                    "completed": 4, "lock_result": 0},
                "cancel-direct": {"final_slot": 5, "received": 1,
                                  "completed": 0, "lock_result": EBUSY},
                "cancel-escort": {"final_slot": 0, "received": 1,
                                  "completed": 1, "lock_result": 0},
                "escort-reselect-same": {"final_slot": 0, "received": 1,
                                         "completed": 1, "lock_result": 0},
                "escort-reselect-change": {"final_slot": 2, "received": 3,
                                           "completed": 3, "lock_result": 0},
            },
        )

    def test_no_cancel_four_forward_steps_5_to_3(self) -> None:
        c = self.cases["seek-no-cancel"]
        self.assertTrue(c["passed"], c["checks"])
        self.assertEqual((c["final_slot"], c["bench_received"],
                          c["bench_completed"]), (3, 4, 4))
        self.assertEqual(c["lock_result"], 0)
        self.assertEqual(
            [(x["from_slot"], x["to_slot"], x["state"]) for x in c["command_log"]],
            [(5, 0, "done"), (0, 1, "done"), (1, 2, "done"), (2, 3, "done")],
        )
        self.assertIsNotNone(c["bench_pid"])
        self.assertIsNotNone(c["controller_pid"])
        self.assertNotEqual(c["bench_pid"], c["controller_pid"])
        self.assertTrue(c["both_processes_alive"])

    def test_direct_cancel_ebusy_thread_drop_stays_at_5(self) -> None:
        c = self.cases["cancel-direct"]
        self.assertTrue(c["passed"], c["checks"])
        # 任务硬指标: EBUSY / 停 5 / 收 1 完 0
        self.assertEqual(c["lock_result"], EBUSY)
        self.assertEqual(c["lock_result_name"], "EBUSY")
        self.assertEqual((c["final_slot"], c["bench_received"],
                          c["bench_completed"]), (5, 1, 0))
        self.assertEqual(c["cancel_phase"], "moving")
        self.assertEqual(c["cancel_slot"], 5)
        # 撤单时控轮线程数回落 2 -> 1, 且 Python 独立读 /proc 印证
        cancel = c["cancel"]
        self.assertEqual((cancel["threads_before"], cancel["threads_after"]), (2, 1))
        self.assertEqual(cancel["thread_count_observed"], 1)
        # 控制器内 trylock 与独立 probe 进程都看到 EBUSY
        self.assertEqual(cancel["lock_result"], EBUSY)
        self.assertEqual(c["lock_trylock_return"], EBUSY)
        self.assertEqual(c["probe_lock_result"], "EBUSY")
        # 直撤后两进程存活 (取证时刻), 在途指令停在 received
        self.assertTrue(c["processes_alive"]["bench"])
        self.assertTrue(c["processes_alive"]["controller"])
        self.assertEqual(
            [(x["from_slot"], x["to_slot"], x["state"]) for x in c["command_log"]],
            [(5, 0, "received")],
        )
        # worker 被取消, 没有 seek-finished
        self.assertEqual(c["seek_finished"], {})

    def test_escort_cancel_completes_inflight_and_stops_at_0(self) -> None:
        c = self.cases["cancel-escort"]
        self.assertTrue(c["passed"], c["checks"])
        self.assertEqual((c["final_slot"], c["bench_received"],
                          c["bench_completed"]), (0, 1, 1))
        self.assertEqual(c["lock_result"], 0)
        self.assertEqual(c["cancel"]["lock_result_name"], "OK")
        self.assertEqual(c["cancel"]["phase"], "moving")
        self.assertEqual(c["cancel"]["slot"], 5)
        # 撤单响应在在途步 (250ms) 到位前返回
        self.assertLess(c["cancel"]["actual_at_ms"], STEP_MS)
        # 撤单瞬间 worker 仍在 (线程数 2); 收尾回收后回落 1
        self.assertEqual(c["cancel"]["thread_count"], 2)
        self.assertEqual(c["controller_thread_count"], 1)
        self.assertEqual(c["seek_finished"]["reason"],
                         "escort_stop_after_inflight")

    def test_escort_reselect_same_landing_no_resend(self) -> None:
        c = self.cases["escort-reselect-same"]
        self.assertTrue(c["passed"], c["checks"])
        self.assertEqual((c["final_slot"], c["bench_received"],
                          c["bench_completed"]), (0, 1, 1))
        self.assertEqual(len(c["command_log"]), 1)
        self.assertEqual(c["reselect_event"]["same_landing"], True)
        self.assertEqual(c["reselect_event"]["extra_steps"], 0)
        self.assertEqual(c["seek_finished"]["reason"],
                         "reselect_same_landing_no_resend")

    def test_escort_reselect_change_counts_from_landing(self) -> None:
        c = self.cases["escort-reselect-change"]
        self.assertTrue(c["passed"], c["checks"])
        self.assertEqual((c["final_slot"], c["bench_received"],
                          c["bench_completed"]), (2, 3, 3))
        self.assertEqual(c["reselect_event"]["from_landing_slot"], 0)
        self.assertEqual(c["reselect_event"]["extra_steps"], 2)
        self.assertEqual(
            [(x["from_slot"], x["to_slot"], x["state"]) for x in c["command_log"]],
            [(5, 0, "done"), (0, 1, "done"), (1, 2, "done")],
        )
        self.assertEqual(c["seek_finished"]["reason"],
                         "reselect_completed_from_landing")

    def test_same_slot_sends_no_command(self) -> None:
        c = self.cases["seek-same-slot-no-command"]
        self.assertTrue(c["passed"], c["checks"])
        self.assertEqual((c["final_slot"], c["bench_received"],
                          c["bench_completed"]), (5, 0, 0))
        self.assertEqual(c["bench_issued"], 0)
        self.assertEqual(c["command_log"], [])
        self.assertEqual(c["seek_finished"]["reason"],
                         "same_slot_no_command")


class SeekAliasAndParamTests(unittest.TestCase):
    def test_chinese_direct_alias_single_case(self) -> None:
        result = run_seek_case(
            start_slot=5, target_slot=3, step_ms=STEP_MS,
            cancel_at_ms=CANCEL_AT, cancel_mode="直撤",
            case_id="alias-direct",
        )
        self.assertTrue(result["passed"], result["checks"])
        self.assertEqual(result["parameters"]["cancel_mode"], "direct")
        self.assertEqual(result["lock_result"], EBUSY)
        self.assertEqual((result["final_slot"], result["bench_received"],
                          result["bench_completed"]), (5, 1, 0))

    def test_escort_reselect_via_alias_names(self) -> None:
        result = run_seek_case(
            start_slot=5, target_slot=3, step_ms=STEP_MS,
            cancel_at_ms=CANCEL_AT, cancel_mode="护航",
            reselect_slot=2, case_id="alias-escort-rs2",
        )
        self.assertTrue(result["passed"], result["checks"])
        self.assertEqual(result["parameters"]["cancel_mode"], "escort")
        self.assertEqual((result["final_slot"], result["bench_received"],
                          result["bench_completed"]), (2, 3, 3))


if __name__ == "__main__":
    unittest.main(verbosity=2)
