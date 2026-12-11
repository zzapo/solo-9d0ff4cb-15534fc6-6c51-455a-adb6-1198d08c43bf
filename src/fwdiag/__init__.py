"""FW 六槽滤光轮换片诊断包。

v1: 两任驱动 POSIX 健壮锁交班诊断 (runner/server/jobs)。
v2: 新增多步寻槽撤单 (直撤/护航) 与改选 API (seek)。

原交班接口 (run_single_trial / run_matrix / /api/v1/trials /
/api/v1/acceptance / /api/v1/jobs) 全部保留不变。
"""

__version__ = "2.0.0"

EOWNERDEAD = 130  # Linux x86_64 / glibc 下 errno.EOWNERDEAD 的实际值
EBUSY = 16        # Linux x86_64 / glibc 下 errno.EBUSY 的实际值
SLOTS = 6
START_SLOT = 5
TARGET_SLOT = (START_SLOT + 1) % SLOTS  # 5 -> 0 (六槽循环进位)

# 多步寻槽撤单/改选 API 的便捷导出 (实现见 fwdiag.seek)
from .seek import (  # noqa: E402
    CANCEL_DIRECT,
    CANCEL_ESCORT,
    SeekCaseRun,
    build_seek_matrix_specs,
    normalize_cancel_mode,
    run_cancel_case,
    run_cancel_matrix,
    run_seek_case,
    run_seek_matrix,
)

__all__ = [
    "__version__",
    "EOWNERDEAD",
    "EBUSY",
    "SLOTS",
    "START_SLOT",
    "TARGET_SLOT",
    "CANCEL_DIRECT",
    "CANCEL_ESCORT",
    "SeekCaseRun",
    "build_seek_matrix_specs",
    "normalize_cancel_mode",
    "run_seek_case",
    "run_cancel_case",
    "run_seek_matrix",
    "run_cancel_matrix",
]
