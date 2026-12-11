"""多步寻槽 · 撤单（直撤/护航）· 改选 编排器 (v2 新增 API)。

与原 ``runner.py`` 的“两任驱动交班”接口并存, 互不影响:

每一轮 (每个场景) 都真实拉起两个长期存活的 Linux ELF 进程
(``bin/fwdiag`` 的两个子命令):

  1. ``bench``  —— 六槽滤片轮台架: 收令 -> 走单步时长 -> 到位提交编码器;
  2. ``ctrl``   —— 常驻控轮进程: stdin JSON 控制通道, 内部一个控轮线程
                  逐槽向前 (mod slots) 连进, 每步等共享到位条件 done_cv。

场景时序 (规范矩阵: 起 5 / 目标 3 / 单步 250ms / 撤单 80ms):

  * 不撤单寻 3 : 5->0->1->2->3 共 4 步, 收 4 完 4, 终槽 3;
  * 80ms 直撤  : pthread_cancel 打断等在 done_cv 上的控轮线程; 取消清理
                 重新取得 state 锁后线程退出、锁仍被持有 -> 撤单后 trylock
                 报 EBUSY(16), 控轮线程数 2->1, 两进程存活; 台架走完在途
                 运动却无法提交到位 -> 过一个单步时长仍停 5, 收 1 完 0;
  * 80ms 护航  : 不杀线程, 撤单响应在在途步到位前返回且 trylock 报 0;
                 worker 走完已收单步 (5->0) 即停 -> 停 0, 收 1 完 1;
  * 护航改选 0 : 改选槽恰为该步落点 0 -> 同落点不补发 -> 仍停 0, 收 1 完 1;
  * 护航改选 2 : 从落点 0 向前算 2 步 (0->1->2) -> 停 2, 收 3 完 3。

同槽 (start==target) 计划 0 步, 控轮进程不发任何指令。

返回结果同时给出: 两个 PID、撤单时相位/槽号、线程数、共享锁 trylock 结果、
终槽、台架实收/完成数以及逐项 checks / passed。
"""
from __future__ import annotations

import os
import time
import uuid
from pathlib import Path
from typing import Any

from . import SLOTS
from .runner import (
    DEFAULT_BIN,
    TRIAL_GATE,
    FwdiagError,
    JsonLineProcess,
    run_json_cmd,
    utc_now_iso,
)

EBUSY = 16  # Linux x86_64 / glibc errno.EBUSY 的实际值

CANCEL_DIRECT = "direct"
CANCEL_ESCORT = "escort"

CANCEL_MODE_ALIASES: dict[str, str] = {
    "direct": CANCEL_DIRECT,
    "hard": CANCEL_DIRECT,
    "force": CANCEL_DIRECT,
    "immediate": CANCEL_DIRECT,
    "直撤": CANCEL_DIRECT,
    "直接取消": CANCEL_DIRECT,
    "强制取消": CANCEL_DIRECT,
    "escort": CANCEL_ESCORT,
    "coast": CANCEL_ESCORT,
    "graceful": CANCEL_ESCORT,
    "guard": CANCEL_ESCORT,
    "护航": CANCEL_ESCORT,
    "护航撤单": CANCEL_ESCORT,
    "伴送": CANCEL_ESCORT,
}

# 控轮事件终因 -> 期望的 seek-finished reason
FINISH_REASON_BY_MODE: dict[tuple[str, int | None, int], str] = {
    (CANCEL_ESCORT, None, 0): "escort_stop_after_inflight",
}


def normalize_cancel_mode(value: str | None) -> str | None:
    """把撤单模式别名归一为 direct / escort; 空值表示不撤单。"""
    if value is None:
        return None
    key = str(value).strip()
    if key == "" or key.lower() in ("none", "null", "off", "no-cancel"):
        return None
    low = key.lower()
    if low in CANCEL_MODE_ALIASES:
        return CANCEL_MODE_ALIASES[low]
    if key in CANCEL_MODE_ALIASES:  # 中文键
        return CANCEL_MODE_ALIASES[key]
    raise ValueError(
        f"未知撤单模式: {value!r}; 可选 direct(直撤) / escort(护航)"
    )


def read_thread_count(pid: int | None) -> int | None:
    """读 /proc/<pid>/status 的 Threads 计数 (控轮进程线程数)。"""
    if not pid:
        return None
    try:
        text = Path(f"/proc/{int(pid)}/status").read_text(encoding="utf-8")
    except OSError:
        return None
    for line in text.splitlines():
        if line.startswith("Threads:"):
            try:
                return int(line.split()[1])
            except (IndexError, ValueError):
                return None
    return None


def forward_steps(start: int, target: int, slots: int) -> int:
    """从 start 向前 (槽号 +1 mod slots) 到 target 的步数; 同槽为 0。"""
    return (int(target) - int(start)) % int(slots)


def predict_expectation(
    start_slot: int,
    target_slot: int,
    slots: int,
    step_ms: int,
    cancel_at_ms: int | None,
    cancel_mode: str | None,
    reselect_slot: int | None,
) -> dict[str, Any]:
    """按规范时序推导一个场景的期望结果 (判定预言机)。

    撤单语义针对“第一个在途步 (时长 step_ms) 尚未到位”的窗口,
    即 0 < cancel_at_ms < step_ms。
    """
    n = forward_steps(start_slot, target_slot, slots)
    if not cancel_mode or cancel_at_ms is None:
        path = _full_path(start_slot, target_slot, slots)
        return {
            "final_slot": int(target_slot) if n > 0 else int(start_slot),
            "received": n,
            "completed": n,
            "lock_result": 0,
            "lock_name": "OK",
            "cancel": None,
            "command_path": path,
            "command_states": ["done"] * len(path),
        }

    landing1 = (int(start_slot) + 1) % int(slots)
    if cancel_mode == CANCEL_DIRECT:
        return {
            "final_slot": int(start_slot),
            "received": 1,
            "completed": 0,
            "lock_result": EBUSY,
            "lock_name": "EBUSY",
            "cancel_phase": "moving",
            "cancel_slot": int(start_slot),
            "thread_drop": True,
            "both_alive": True,
            # 首步已被台架实收, 但到位提交被 EBUSY 锁挡住 -> 台账停在 received
            "command_path": [(int(start_slot), landing1)],
            "command_states": ["received"],
        }

    # escort
    if reselect_slot is None:
        return {
            "final_slot": landing1,
            "received": 1,
            "completed": 1,
            "lock_result": 0,
            "lock_name": "OK",
            "cancel_phase": "moving",
            "cancel_slot": int(start_slot),
            "finish_reason": "escort_stop_after_inflight",
            "command_path": [(int(start_slot), landing1)],
            "command_states": ["done"],
        }

    extra = forward_steps(landing1, reselect_slot, slots)
    path = [(int(start_slot), landing1)]
    cur = landing1
    for _ in range(extra):
        nxt = (cur + 1) % slots
        path.append((cur, nxt))
        cur = nxt
    return {
        "final_slot": int(reselect_slot),
        "received": 1 + extra,
        "completed": 1 + extra,
        "lock_result": 0,
        "lock_name": "OK",
        "cancel_phase": "moving",
        "cancel_slot": int(start_slot),
        "reselect_extra": extra,
        "same_landing": extra == 0,
        "finish_reason": (
            "reselect_same_landing_no_resend" if extra == 0
            else "reselect_completed_from_landing"
        ),
        "command_path": path,
        "command_states": ["done"] * len(path),
    }


def _full_path(start: int, target: int, slots: int) -> list[tuple[int, int]]:
    path: list[tuple[int, int]] = []
    cur = int(start)
    for _ in range(forward_steps(start, target, slots)):
        nxt = (cur + 1) % slots
        path.append((cur, nxt))
        cur = nxt
    return path


class SeekCaseRun:
    """单个多步寻槽撤单/改选轮次的完整生命周期。"""

    def __init__(
        self,
        case_id: str = "seek-case",
        label_zh: str | None = None,
        start_slot: int = 5,
        target_slot: int = 3,
        slots: int = SLOTS,
        step_ms: int = 250,
        cancel_at_ms: int | None = None,
        cancel_mode: str | None = None,
        reselect_slot: int | None = None,
        bin_path: str | Path | None = None,
        expect: dict[str, Any] | None = None,
        timing_retries: int = 1,
    ) -> None:
        self.case_id = case_id
        self.label_zh = label_zh or case_id
        self.start_slot = int(start_slot)
        self.target_slot = int(target_slot)
        self.slots = int(slots)
        self.step_ms = int(step_ms)
        self.cancel_at_ms: int | None = (
            int(cancel_at_ms) if cancel_at_ms is not None else None
        )
        self.cancel_mode = normalize_cancel_mode(cancel_mode)
        self.reselect_slot: int | None = (
            int(reselect_slot) if reselect_slot is not None else None
        )
        self.bin = Path(bin_path) if bin_path else DEFAULT_BIN
        self.expect_override = expect
        self.timing_retries = max(0, int(timing_retries))

        self.run_id = ""
        self.shm_name = ""
        self.started_at: str | None = None
        self.finished_at: str | None = None
        self.elapsed_ms: float | None = None
        self.attempts = 0

        self.init_json: dict[str, Any] = {}
        self.bench: JsonLineProcess | None = None
        self.ctrl: JsonLineProcess | None = None
        self.seek_started: dict[str, Any] = {}
        self.first_issue: dict[str, Any] = {}
        self.cancel_event: dict[str, Any] = {}
        self.seek_finished: dict[str, Any] = {}
        self.reselect_event: dict[str, Any] = {}
        self.probe: dict[str, Any] = {}
        self.threads_after_cancel: int | None = None
        self.threads_final: int | None = None
        self.alive: dict[str, bool] = {"bench": False, "controller": False}
        self._t0 = 0.0
        self._seek_send_mono = 0.0
        self._cleaned = False

    # ---------- 生命周期 ----------

    def _fresh_identity(self) -> None:
        self.run_id = "seek-" + uuid.uuid4().hex[:12]
        self.shm_name = f"/fwdiag-{self.run_id}"

    def _cmd(self, *args: str) -> list[str]:
        return [str(self.bin), *[str(a) for a in args]]

    def setup(self) -> None:
        self._t0 = time.monotonic()
        self.started_at = utc_now_iso()
        if not self.bin.exists():
            raise FwdiagError(
                f"ELF 台架不存在: {self.bin}; 请在仓库根目录执行 `make build`。"
            )
        run_json_cmd(self._cmd("unlink", "--shm", self.shm_name), timeout=5)
        self.init_json = run_json_cmd(
            self._cmd(
                "init", "--shm", self.shm_name,
                "--start-slot", str(self.start_slot),
                "--slots", str(self.slots),
            ),
            timeout=5,
        )
        # 台架: 每个轮次一个常驻 ELF 进程
        self.bench = JsonLineProcess(
            self._cmd("bench", "--shm", self.shm_name,
                      "--move-ms", str(self.step_ms)),
            role="seek-bench",
        ).start()
        self.bench.wait_event("bench-started", timeout=6)

        # 常驻控轮进程: 同一进程承载寻槽 worker 与撤单/改选接管
        self.ctrl = JsonLineProcess(
            self._cmd("ctrl", "--shm", self.shm_name),
            role="seek-ctrl",
            stdin_pipe=True,
        ).start()
        self.ctrl.wait_event("ctrl-started", timeout=6)

    def _wait_timeline(self) -> None:
        """发送 seek / 可选 cancel, 收集撤单遥测与终态/快照。"""
        assert self.ctrl is not None
        seek_cmd = {
            "op": "seek",
            "start_slot": self.start_slot,
            "target_slot": self.target_slot,
            "step_ms": self.step_ms,
        }
        self._seek_send_mono = time.monotonic()
        self.ctrl.send_json(seek_cmd)
        self.seek_started = self.ctrl.wait_event("seek-started", timeout=8)

        # 计划有步时, 等第一条步令已入队 (随后台架毫秒级实收), 再锚定撤单时刻;
        # 同槽计划 0 步, 不会有 seek-step-issued, 直接跳过。
        plan_n = forward_steps(self.start_slot, self.target_slot, self.slots)
        if plan_n > 0:
            try:
                self.first_issue = self.ctrl.wait_event("seek-step-issued", timeout=5)
            except FwdiagError:
                self.first_issue = {}

        if self.cancel_mode is not None and self.cancel_at_ms is not None:
            delay = self.cancel_at_ms / 1000.0 - (
                time.monotonic() - self._seek_send_mono
            )
            if delay > 0:
                time.sleep(delay)
            cancel_cmd: dict[str, Any] = {
                "op": "cancel",
                "mode": self.cancel_mode,
            }
            if self.reselect_slot is not None:
                cancel_cmd["reselect_slot"] = self.reselect_slot
            self.ctrl.send_json(cancel_cmd)
            self.cancel_event = self.ctrl.wait_event("cancel-result", timeout=10)
            if not self.cancel_event.get("ok", False):
                raise FwdiagError(
                    f"控轮进程拒绝撤单: {self.cancel_event}; "
                    f"stderr={self.ctrl.stderr_text[-300:]!r}"
                )
            self.threads_after_cancel = read_thread_count(self.ctrl.pid)

            if self.cancel_mode == CANCEL_DIRECT:
                # 直撤后越过“一个单步时长”再取证: 台架运动走完也无法提交编码器
                elapsed = time.monotonic() - self._seek_send_mono
                wait_s = max(0.0, (self.step_ms + 160) / 1000.0 - elapsed)
                time.sleep(wait_s)
            else:
                # 护航: 等 worker 走完在途步 (及可能的改选续步) 后自行收尾
                timeout_s = max(6.0, self.step_ms / 1000.0 * 8 + 8.0)
                self.seek_finished = self.ctrl.wait_event(
                    "seek-finished", timeout=timeout_s
                )
                # reselect 事件在 worker 收尾前已发出, 直接从缓冲事件中取
                for ev in self.ctrl.events():
                    if ev.get("event") == "reselect":
                        self.reselect_event = ev
                time.sleep(0.08)
        else:
            plan_n = forward_steps(self.start_slot, self.target_slot, self.slots)
            timeout_s = max(6.0, self.step_ms / 1000.0 * max(1, plan_n) + 8.0)
            self.seek_finished = self.ctrl.wait_event(
                "seek-finished", timeout=timeout_s
            )
            time.sleep(0.08)

        # 独立 ELF 进程以 trylock 取共享状态快照 (直撤时不会阻塞)
        self.probe = run_json_cmd(
            self._cmd("probe", "--shm", self.shm_name), timeout=8
        )
        self.threads_final = read_thread_count(self.ctrl.pid)

        # 回收资源前记录两进程存活状态
        self.alive = {
            "bench": self.bench.poll() is None if self.bench else False,
            "controller": self.ctrl.poll() is None if self.ctrl else False,
        }

    def cleanup(self) -> None:
        if self._cleaned:
            return
        self._cleaned = True
        # 先优雅通知控轮退出 (可选), 再整组回收两个 ELF
        if self.ctrl is not None and self.ctrl.proc is not None \
                and self.ctrl.proc.poll() is None:
            try:
                self.ctrl.send_json({"op": "shutdown"})
            except Exception:
                pass
        for proc in (self.ctrl, self.bench):
            if proc is not None:
                proc.terminate(grace=0.8)
                proc.close_pipes()
        try:
            run_json_cmd(self._cmd("unlink", "--shm", self.shm_name), timeout=5)
        except FwdiagError:
            pass

    # ---------- 结果与判定 ----------

    def _timing_sound(self, result: dict[str, Any]) -> bool:
        """撤单必须真的发生在第一个在途步到位之前; 否则换全新一轮重试。"""
        if self.cancel_mode is None:
            return True
        cancel = result.get("cancel") or {}
        actual = cancel.get("actual_at_ms")
        if actual is None or actual >= self.step_ms:
            return False
        if cancel.get("phase") != "moving" or cancel.get("slot") != self.start_slot:
            return False
        return True

    def build_result(self) -> dict[str, Any]:
        p = self.probe or {}
        cr = self.cancel_event or {}
        sf = self.seek_finished or {}
        commands = p.get("commands", []) or []

        cancel_block: dict[str, Any] | None = None
        if self.cancel_mode is not None:
            lock_ret = int(cr.get("lock_result", -1))
            cancel_block = {
                "mode": self.cancel_mode,
                "mode_zh": "直撤" if self.cancel_mode == CANCEL_DIRECT else "护航",
                "requested_at_ms": self.cancel_at_ms,
                "actual_at_ms": cr.get("cancel_elapsed_ms"),
                "cancel_elapsed_ms": cr.get("cancel_elapsed_ms"),
                "inflight_seq": cr.get("inflight_seq"),
                "phase": cr.get("phase"),
                "phase_at_cancel": cr.get("phase_at_cancel", cr.get("phase")),
                "slot": cr.get("slot"),
                "slot_at_cancel": cr.get("slot_at_cancel", cr.get("slot")),
                "encoder_slot_at_cancel": cr.get("slot"),
                "threads_before": cr.get("threads_before"),
                "thread_count": cr.get("thread_count"),
                "threads_after": cr.get("threads_after"),
                "controller_threads": cr.get("controller_threads"),
                "thread_count_observed": self.threads_after_cancel,
                "lock_result": lock_ret,
                "lock_trylock_return": cr.get("lock_trylock_return", lock_ret),
                "lock_result_name": cr.get("lock_result_name"),
                "lock_errno": cr.get("lock_errno", lock_ret),
                "reselect_slot": self.reselect_slot,
                "event": cr,
            }

        top_lock = (
            int(cr.get("lock_result", -1))
            if self.cancel_mode is not None and cr
            else int(p.get("state_lock_trylock_return", 0))
        )
        top_lock_name = (
            cr.get("lock_result_name")
            if self.cancel_mode is not None and cr
            else p.get("state_lock_result", "OK")
        )

        result: dict[str, Any] = {
            # —— 场景标识与参数 ——
            "case_id": self.case_id,
            "case": self.case_id,
            "title_zh": self.label_zh,
            "service": "fw-multistep-seek-cancel",
            "started_at": self.started_at,
            "finished_at": self.finished_at,
            "elapsed_ms": self.elapsed_ms,
            "attempts": self.attempts,
            "run_id": self.run_id,
            "shm": self.shm_name,
            "parameters": {
                "start_slot": self.start_slot,
                "target_slot": self.target_slot,
                "slots": self.slots,
                "step_ms": self.step_ms,
                "cancel_at_ms": self.cancel_at_ms,
                "cancel_mode": self.cancel_mode,
                "reselect_slot": self.reselect_slot,
            },
            # —— 两个 PID (台架 + 常驻控轮) ——
            "pids": {
                "bench": self.bench.pid if self.bench else None,
                "controller": self.ctrl.pid if self.ctrl else None,
            },
            "bench_pid": self.bench.pid if self.bench else None,
            "controller_pid": self.ctrl.pid if self.ctrl else None,
            "ctrl_pid": self.ctrl.pid if self.ctrl else None,
            "wheel_bench_pid": self.bench.pid if self.bench else None,
            "processes_alive": dict(self.alive),
            "bench_alive": bool(self.alive.get("bench")),
            "controller_alive": bool(self.alive.get("controller")),
            "both_processes_alive": bool(
                self.alive.get("bench") and self.alive.get("controller")
            ),
            # —— 撤单时相位/槽号/线程数/锁结果 ——
            "cancel": cancel_block,
            "cancel_phase": (cancel_block or {}).get("phase"),
            "cancel_slot": (cancel_block or {}).get("slot"),
            "thread_count": (
                (cancel_block or {}).get("thread_count")
                if cancel_block is not None
                else self.threads_final
            ),
            "controller_thread_count": self.threads_final,
            "controller_thread_count_at_cancel": self.threads_after_cancel,
            "lock_result": top_lock,
            "lock_result_name": top_lock_name,
            "lock_trylock_return": int(p.get("state_lock_trylock_return", top_lock)),
            "probe_lock_result": p.get("state_lock_result"),
            # —— 终槽 / 实收 / 完成 ——
            "final_slot": int(p.get("encoder_slot", -1)),
            "encoder_final_slot": int(p.get("encoder_slot", -1)),
            "encoder_slot": int(p.get("encoder_slot", -1)),
            "phase": p.get("phase"),
            "bench_received": int(p.get("bench_received", -1)),
            "received": int(p.get("bench_received", -1)),
            "commands_received": int(p.get("bench_received", -1)),
            "received_command_count": int(p.get("bench_received", -1)),
            "bench_completed": int(p.get("bench_completed", -1)),
            "completed": int(p.get("bench_completed", -1)),
            "completed_count": int(p.get("bench_completed", -1)),
            "bench_issued": int(p.get("cmd_issued", -1)),
            "command_issued": int(p.get("cmd_issued", -1)),
            # —— 过程证据 ——
            "seek_started": self.seek_started,
            "first_step_issued": self.first_issue,
            "seek_finished": sf,
            "reselect_event": self.reselect_event,
            "command_log": commands,
            "probe": p,
            "controller_events": [
                e for e in (self.ctrl.all_json() if self.ctrl else [])
                if e.get("event")
            ],
            "bench_events": [
                e for e in (self.bench.events() if self.bench else [])
            ],
            "controller_stderr": (self.ctrl.stderr_text[-400:] if self.ctrl else ""),
            "bench_stderr": (self.bench.stderr_text[-400:] if self.bench else ""),
        }

        expectation = self.expect_override or predict_expectation(
            self.start_slot,
            self.target_slot,
            self.slots,
            self.step_ms,
            self.cancel_at_ms,
            self.cancel_mode,
            self.reselect_slot,
        )
        result["expectation"] = expectation
        result["checks"] = evaluate_seek_result(result, expectation)
        result["passed"] = all(bool(v) for v in result["checks"].values())
        result["ok"] = result["passed"]
        return result

    def execute(self) -> dict[str, Any]:
        with TRIAL_GATE:
            last_result: dict[str, Any] | None = None
            for attempt in range(self.timing_retries + 1):
                self.attempts = attempt + 1
                self._fresh_identity()
                self._cleaned = False
                try:
                    self.setup()
                    self._wait_timeline()
                    self.finished_at = utc_now_iso()
                    self.elapsed_ms = round(
                        (time.monotonic() - self._t0) * 1000, 1
                    )
                    last_result = self.build_result()
                finally:
                    self.cleanup()
                if self._timing_sound(last_result):
                    return last_result
                # 撤单时序落在在途步到位之后 (高负载): 全新一轮重试
            assert last_result is not None
            last_result["timing_retry_exhausted"] = True
            return last_result


def evaluate_seek_result(r: dict[str, Any], exp: dict[str, Any]) -> dict[str, Any]:
    """把实测结果与期望预言机逐项比对, 返回 checks (全部为 True 才算通过)。"""
    params = r.get("parameters", {})
    checks: dict[str, Any] = {}

    bench_pid = r.get("bench_pid")
    ctrl_pid = r.get("controller_pid")
    checks["two_distinct_pids_returned"] = (
        isinstance(bench_pid, int) and isinstance(ctrl_pid, int)
        and bench_pid > 0 and ctrl_pid > 0 and bench_pid != ctrl_pid
    )
    checks["both_processes_alive_at_evidence"] = bool(r.get("both_processes_alive"))

    checks["final_slot_matches"] = r.get("final_slot") == exp.get("final_slot")
    checks["bench_received_matches"] = r.get("bench_received") == exp.get("received")
    checks["bench_completed_matches"] = r.get("bench_completed") == exp.get(
        "completed"
    )
    checks["shared_lock_result_matches"] = (
        r.get("lock_result") == exp.get("lock_result")
        and r.get("lock_result_name") == exp.get("lock_name")
    )

    log = r.get("command_log") or []
    path = exp.get("command_path") or []
    states = exp.get("command_states")
    if states is None:
        states = ["done"] * len(path)
    actual_path = [
        (int(c.get("from_slot", -99)), int(c.get("to_slot", -99)),
         c.get("state"))
        for c in log
    ]
    expected_path_states = [
        (int(f), int(t), str(st)) for (f, t), st in zip(path, states)
    ]
    checks["command_path_and_states_match"] = actual_path == expected_path_states

    cancel = r.get("cancel")
    mode = params.get("cancel_mode")

    if mode is None:
        if params.get("start_slot") == params.get("target_slot"):
            # 同槽: 计划 0 步, 不发令, worker 以 same_slot_no_command 收尾
            checks["same_slot_no_command_issued"] = (
                r.get("bench_issued") == 0 and len(log) == 0
                and (r.get("seek_finished") or {}).get("reason")
                == "same_slot_no_command"
            )
        else:
            # 不撤单: worker 正常走完计划, 有 seek-finished 终因
            checks["seek_finished_plan"] = (
                (r.get("seek_finished") or {}).get("reason") == "plan_completed"
            )
        return checks

    # 撤单场景通用: 撤单时相位 moving、槽号仍是起始槽, 且时刻早于单步时长
    checks["cancel_phase_and_slot"] = (
        bool(cancel)
        and cancel.get("phase") == exp.get("cancel_phase", "moving")
        and cancel.get("slot") == exp.get("cancel_slot", params.get("start_slot"))
    )
    actual_at = (cancel or {}).get("actual_at_ms")
    checks["cancel_before_inflight_arrival"] = (
        isinstance(actual_at, (int, float))
        and 0 <= actual_at < int(params.get("step_ms", 250))
    )

    if mode == CANCEL_DIRECT:
        checks["direct_cancel_lock_ebusy_in_controller"] = (
            bool(cancel) and cancel.get("lock_result") == EBUSY
            and cancel.get("lock_result_name") == "EBUSY"
        )
        checks["independent_probe_reports_ebusy"] = (
            r.get("lock_trylock_return") == EBUSY
            and r.get("probe_lock_result") == "EBUSY"
        )
        checks["controller_thread_count_fell"] = (
            bool(cancel)
            and isinstance(cancel.get("threads_before"), int)
            and isinstance(cancel.get("threads_after"), int)
            and cancel["threads_before"] >= 2
            and cancel["threads_after"] == 1
            and cancel["threads_after"] < cancel["threads_before"]
            and r.get("controller_thread_count_at_cancel") == 1
        )
        checks["direct_cancel_worker_never_finished"] = (
            not r.get("seek_finished")
        )
    else:  # escort
        checks["escort_cancel_lock_ok"] = (
            bool(cancel) and cancel.get("lock_result") == 0
            and cancel.get("lock_result_name") == "OK"
        )
        checks["escort_cancel_returns_with_worker_alive"] = (
            bool(cancel) and (cancel.get("threads_before") or 0) >= 2
            and (cancel.get("thread_count") or 0) >= 2
        )
        reason = (r.get("seek_finished") or {}).get("reason")
        checks["escort_worker_finish_reason"] = reason == exp.get("finish_reason")
        if exp.get("same_landing"):
            checks["reselect_same_landing_no_resend"] = (
                r.get("bench_received") == 1 and len(log) == 1
                and (r.get("reselect_event") or {}).get("same_landing") is True
                and int((r.get("reselect_event") or {}).get("extra_steps", -1)) == 0
            )
        if exp.get("reselect_extra", 0) and exp["reselect_extra"] > 0:
            checks["reselect_steps_counted_from_landing"] = (
                int((r.get("reselect_event") or {}).get("extra_steps", -1))
                == exp["reselect_extra"]
            )

    return checks


def run_seek_case(
    start_slot: int = 5,
    target_slot: int = 3,
    slots: int = SLOTS,
    step_ms: int = 250,
    cancel_at_ms: int | None = None,
    cancel_mode: str | None = None,
    reselect_slot: int | None = None,
    bin_path: str | Path | None = None,
    case_id: str = "seek-case",
    label_zh: str | None = None,
    expect: dict[str, Any] | None = None,
) -> dict[str, Any]:
    """跑单个多步寻槽撤单/改选轮次并返回完整结果。"""
    return SeekCaseRun(
        case_id=case_id,
        label_zh=label_zh,
        start_slot=start_slot,
        target_slot=target_slot,
        slots=slots,
        step_ms=step_ms,
        cancel_at_ms=cancel_at_ms,
        cancel_mode=cancel_mode,
        reselect_slot=reselect_slot,
        bin_path=bin_path,
        expect=expect,
    ).execute()


# 别名: 面向“撤单 API”的命名
run_cancel_case = run_seek_case


def build_seek_matrix_specs(
    start_slot: int = 5,
    target_slot: int = 3,
    slots: int = SLOTS,
    step_ms: int = 250,
    cancel_at_ms: int = 80,
    reselect_same_slot: int | None = None,
    reselect_change_slot: int | None = None,
    include_same_slot: bool = True,
) -> list[dict[str, Any]]:
    """构造规范五场景 (+同槽) 的参数规格。默认值与任务验收数字逐字对应。"""
    landing1 = (int(start_slot) + 1) % int(slots)
    if reselect_same_slot is None:
        # 规范矩阵: 起 5 -> 在途首步落点 0, 改选 0 即同落点
        reselect_same_slot = landing1
    if reselect_change_slot is None:
        # 规范矩阵: 自落点 0 再向前 2 步 -> 2
        reselect_change_slot = (landing1 + 2) % int(slots)

    base = {
        "start_slot": start_slot,
        "target_slot": target_slot,
        "slots": slots,
        "step_ms": step_ms,
    }
    specs: list[dict[str, Any]] = [
        {
            "id": "seek-no-cancel",
            "label_zh": f"{start_slot} 起步、寻 {target_slot}、不撤单",
            "params": dict(base),
        },
        {
            "id": "cancel-direct",
            "label_zh": f"{cancel_at_ms}ms 直撤（线程取消 / EBUSY）",
            "params": {
                **base,
                "cancel_at_ms": cancel_at_ms,
                "cancel_mode": CANCEL_DIRECT,
            },
        },
        {
            "id": "cancel-escort",
            "label_zh": f"{cancel_at_ms}ms 护航撤单（走完在途单步即停）",
            "params": {
                **base,
                "cancel_at_ms": cancel_at_ms,
                "cancel_mode": CANCEL_ESCORT,
            },
        },
        {
            "id": "escort-reselect-same",
            "label_zh": f"{cancel_at_ms}ms 护航改选 {reselect_same_slot}（同落点不补发）",
            "params": {
                **base,
                "cancel_at_ms": cancel_at_ms,
                "cancel_mode": CANCEL_ESCORT,
                "reselect_slot": reselect_same_slot,
            },
        },
        {
            "id": "escort-reselect-change",
            "label_zh": f"{cancel_at_ms}ms 护航改选 {reselect_change_slot}"
                        f"（自落点向前算步）",
            "params": {
                **base,
                "cancel_at_ms": cancel_at_ms,
                "cancel_mode": CANCEL_ESCORT,
                "reselect_slot": reselect_change_slot,
            },
        },
    ]
    if include_same_slot:
        specs.append({
            "id": "seek-same-slot-no-command",
            "label_zh": f"同槽 {start_slot}->{start_slot}（不发令）",
            "params": {
                "start_slot": start_slot,
                "target_slot": start_slot,
                "slots": slots,
                "step_ms": step_ms,
            },
        })
    return specs


def run_seek_matrix(
    start_slot: int = 5,
    target_slot: int = 3,
    slots: int = SLOTS,
    step_ms: int = 250,
    cancel_at_ms: int = 80,
    include_same_slot: bool = True,
    bin_path: str | Path | None = None,
) -> dict[str, Any]:
    """顺序运行规范多步寻槽撤单/改选矩阵并汇总验收结论。"""
    specs = build_seek_matrix_specs(
        start_slot=start_slot,
        target_slot=target_slot,
        slots=slots,
        step_ms=step_ms,
        cancel_at_ms=cancel_at_ms,
        include_same_slot=include_same_slot,
    )
    cases: list[dict[str, Any]] = []
    rows: list[dict[str, Any]] = []
    for spec in specs:
        result = run_seek_case(
            case_id=spec["id"],
            label_zh=spec["label_zh"],
            bin_path=bin_path,
            **spec["params"],
        )
        cases.append(result)
        exp = result["expectation"]
        cancel = result.get("cancel") or {}
        rows.append({
            "case": spec["id"],
            "title_zh": spec["label_zh"],
            "start_slot": result["parameters"]["start_slot"],
            "target_slot": result["parameters"]["target_slot"],
            "cancel_at_ms": result["parameters"]["cancel_at_ms"],
            "cancel_mode": result["parameters"]["cancel_mode"],
            "reselect_slot": result["parameters"]["reselect_slot"],
            "bench_pid": result["bench_pid"],
            "controller_pid": result["controller_pid"],
            "processes_alive": result["processes_alive"],
            "cancel_phase": result.get("cancel_phase"),
            "cancel_slot": result.get("cancel_slot"),
            "thread_count": result.get("thread_count"),
            "threads_before": cancel.get("threads_before"),
            "threads_after": cancel.get("threads_after"),
            "lock_result": result["lock_result"],
            "lock_result_name": result["lock_result_name"],
            "expected_lock_result": exp.get("lock_result"),
            "final_slot": result["final_slot"],
            "expected_final_slot": exp.get("final_slot"),
            "bench_received": result["bench_received"],
            "expected_received": exp.get("received"),
            "bench_completed": result["bench_completed"],
            "expected_completed": exp.get("completed"),
            "passed": result["passed"],
            "checks": result["checks"],
            "attempts": result.get("attempts", 1),
            "elapsed_ms": result.get("elapsed_ms"),
        })

    all_passed = all(c["passed"] for c in cases)
    canonical = {c["case_id"]: c for c in cases}

    def _tuple(cid: str) -> tuple[int, int, int, int]:
        c = canonical[cid]
        return (
            c["final_slot"], c["bench_received"], c["bench_completed"],
            c["lock_result"],
        )

    canonical_table = {
        "seek-no-cancel": {"final_slot": 3, "received": 4, "completed": 4,
                           "lock_result": 0},
        "cancel-direct": {"final_slot": 5, "received": 1, "completed": 0,
                          "lock_result": EBUSY},
        "cancel-escort": {"final_slot": 0, "received": 1, "completed": 1,
                          "lock_result": 0},
        "escort-reselect-same": {"final_slot": 0, "received": 1,
                                 "completed": 1, "lock_result": 0},
        "escort-reselect-change": {"final_slot": 2, "received": 3,
                                   "completed": 3, "lock_result": 0},
    }
    measured_table = {
        cid: {
            "final_slot": c["final_slot"],
            "received": c["bench_received"],
            "completed": c["bench_completed"],
            "lock_result": c["lock_result"],
        }
        for cid, c in canonical.items()
        if cid in canonical_table
    }

    return {
        "service": "fw-multistep-seek-cancel",
        "generated_at": utc_now_iso(),
        "parameters": {
            "start_slot": start_slot,
            "target_slot": target_slot,
            "slots": slots,
            "step_ms": step_ms,
            "cancel_at_ms": cancel_at_ms,
            "include_same_slot": include_same_slot,
        },
        "spec": {
            "description_zh": (
                "六槽轮逐槽向前连进 (mod 6); 多步寻槽撤单与改选: "
                "直撤取消等待共享到位条件的控轮线程 -> 共享 state 锁 EBUSY; "
                "护航走完在途单步后停, 改选自落点向前算步, 同落点不补发。"
            ),
            "canonical_matrix": canonical_table,
            "ebusy": EBUSY,
            "ebusy_name": "EBUSY",
            "same_slot_no_command": True,
        },
        "acceptance": {
            "rows": rows,
            "all_passed": all_passed,
            "verdict": "PASS" if all_passed else "FAIL",
        },
        "cases": cases,
        "summary": {
            "total_cases": len(cases),
            "passed_cases": sum(1 for c in cases if c["passed"]),
            "failed_cases": sum(1 for c in cases if not c["passed"]),
            "all_passed": all_passed,
            "canonical_measured": measured_table,
            "canonical_expected": canonical_table,
            "canonical_exact_match": measured_table == canonical_table,
        },
    }


# 别名
run_cancel_matrix = run_seek_matrix
