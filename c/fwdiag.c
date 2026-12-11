/*
 * fwdiag.c — 六槽滤光轮换片 / 接班诊断 Linux ELF 台架样例
 *
 * 一个可执行文件, 子命令:
 *
 *   fwdiag init    --shm /fwdiag-<id> [--start-slot 5] [--slots 6]
 *                    创建并初始化 POSIX 共享状态 (含进程共享健壮互斥锁)。
 *   fwdiag bench   --shm /fwdiag-<id> [--move-ms 700]
 *                    滤片轮台架: 收令 -> 运动 -> 到位更新编码器; 走完所有已收指令。
 *   fwdiag old     --shm /fwdiag-<id> --scenario <normal|exit-before-command|
 *                                                  exit-after-receive>
 *                    前任驱动: 持有 handover 健壮锁交班; 异常场景下持锁 _exit。
 *   fwdiag new     --shm /fwdiag-<id> --mode <wait|poll> [--wait-timeout-ms N]
 *                    接班驱动: 取锁并如实记录 pthread_mutex_lock 返回值;
 *                    EOWNERDEAD 后 pthread_mutex_consistent, 依据指令台账决定
 *                    补发一条或跟随在途指令; wait 等到位 / poll 先报转动中。
 *   fwdiag status  --shm /fwdiag-<id>
 *                    读取台架终态快照 (单行 JSON, 阻塞取 state 锁)。
 *   fwdiag probe   --shm /fwdiag-<id>
 *                    多步寻槽诊断: pthread_mutex_trylock(state) 非阻塞快照;
 *                    直撤把 state 锁留在已取消线程手中时如实返回 EBUSY(16),
 *                    同时输出编码器/实收/完成与控轮进程线程数。
 *   fwdiag ctrl    --shm /fwdiag-<id>
 *                    常驻控轮进程 (每轮试验一个, 全程存活): 从 stdin 读单行
 *                    JSON 控制指令并在 stdout 吐 JSON 事件:
 *                      {"op":"seek","start_slot":5,"target_slot":3,"step_ms":250}
 *                        起一个控轮线程, 逐槽向前 (mod slots) 连发多步; 同槽 0 步不发令。
 *                      {"op":"cancel","mode":"direct"}
 *                        直撤: pthread_cancel 等待在途到位条件的控轮线程并 join;
 *                        cond_wait 取消清理会重新取得 state 锁, 线程退出后锁仍被
 *                        持有 -> 随后 trylock 报 EBUSY, 线程数回落。
 *                      {"op":"cancel","mode":"escort"[,"reselect_slot":2]}
 *                        护航: 不杀线程, 置撤单标志; 撤单响应在在途步到位前返回且
 *                        trylock 报 0; worker 走完已收单步后停; 若带改选槽, 从该步
 *                        落点向前算步, 同落点步数为 0 则不补发。
 *                      {"op":"shutdown"}
 *   fwdiag unlink  --shm /fwdiag-<id>
 *                    删除共享内存对象。
 *
 * 编译: make
 * 链接: gcc -std=c11 -O2 -Wall -Wextra -Wpedantic -pthread c/fwdiag.c -o bin/fwdiag
 *
 * 约定: 每次试验使用全新的 shm 名, 因此各场景互不污染。
 */
#define _GNU_SOURCE
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdarg.h>
#include <errno.h>
#include <unistd.h>
#include <fcntl.h>
#include <time.h>
#include <signal.h>
#include <pthread.h>
#include <poll.h>
#include <sys/mman.h>
#include <sys/stat.h>
#include <sys/types.h>

#define FW_SLOTS_DEFAULT   6
#define FW_MAX_CMDS        16
#define FW_MAGIC           0x46574431u  /* "FWD1" */
#define FW_VERSION         2u

/* 指令生命周期 */
enum { CMD_QUEUED = 1, CMD_RECEIVED = 2, CMD_DONE = 3 };
/* 轮体相位 */
enum { PHASE_IDLE = 0, PHASE_MOVING = 1, PHASE_SETTLED = 2 };

/* 多步寻槽 worker 终因 */
enum {
    SEEK_FINISHED_PLAN = 0,          /* 全部计划步走完 */
    SEEK_FINISHED_SAME_SLOT = 1,      /* 起==目, 0 步不发令 */
    SEEK_FINISHED_ESCORT_STOP = 2,    /* 护航: 走完在途单步即停 */
    SEEK_FINISHED_RESELECT_SAME = 3,  /* 改选槽==在途落点, 同落点不补发 */
    SEEK_FINISHED_RESELECT_CONT = 4   /* 改选后从落点继续算步走完 */
};

#define CANCEL_NONE        0
#define CANCEL_DIRECT      1
#define CANCEL_ESCORT      2

#define OLD_EXIT_BEFORE_SEND   30   /* 模拟前任在发令前持锁崩溃 */
#define OLD_EXIT_AFTER_RECV    31   /* 模拟前任在台架收令后、到位前持锁崩溃 */
#define NEW_EXIT_TIMEOUT       6
#define USAGE_EXIT             2

typedef struct {
    uint32_t seq;
    int      from_slot;
    int      to_slot;
    int      state;                 /* CMD_* */
    uint64_t issued_ms;
    uint64_t recv_ms;
    uint64_t done_ms;
} fw_cmd_t;

/*
 * 全部进程共享的状态, 放在 shm_open + mmap 的共享页里。
 *
 * handover : 两任驱动之间的交班锁 —— PTHREAD_PROCESS_SHARED +
 *            PTHREAD_MUTEX_ROBUST, 正是被测对象 (取锁返回 0 / EOWNERDEAD)。
 * state    : 普通进程共享互斥锁, 保护轮体状态与指令台账 (数据面)。
 * cmd_cv   : 驱动 -> 台架, 有新指令入队。
 * recv_cv  : 台架 -> 前任, 台架已实收。
 * done_cv  : 台架 -> 接班, 某条指令已走完、编码器更新。
 */
typedef struct {
    uint32_t magic;
    uint32_t version;
    int      slots;
    int      start_slot;
    int      encoder_slot;          /* 编码器最近一次到位读数 */
    int      target_slot;           /* 当前/最近目标槽 */
    int      phase;                 /* PHASE_* */

    uint32_t next_seq;
    uint32_t cmd_issued;            /* 驱动入队条数 */
    uint32_t bench_received;        /* 台架实收条数 */
    uint32_t bench_completed;       /* 台架走完条数 */

    uint32_t old_pid;
    uint32_t new_pid;
    int      old_lock_ret;          /* 前任 pthread_mutex_lock 实际返回 */
    int      new_lock_ret;          /* 接班 pthread_mutex_lock 实际返回 */
    int      new_consistent_called; /* 是否调用 pthread_mutex_consistent */
    int      new_consistent_ret;

    int      bench_stop;
    uint64_t created_ms;

    pthread_mutex_t handover;
    pthread_mutex_t state;
    pthread_cond_t  cmd_cv;
    pthread_cond_t  recv_cv;
    pthread_cond_t  done_cv;

    fw_cmd_t cmds[FW_MAX_CMDS];

    /* ---- 多步寻槽 / 撤单 / 改选 (v2 新增; 不改变原交班字段布局) ---- */
    uint32_t ctrl_pid;              /* 常驻控轮进程 PID */
    int      seek_active;           /* 寻槽 worker 线程是否在跑 */
    int      seek_start_slot;        /* 本轮请求起始槽 */
    int      seek_target_slot;       /* 本轮请求目标槽 */
    int      seek_step_ms;           /* 单步运动毫秒数 */
    uint32_t seek_plan_steps;        /* 原计划向前步数 (mod slots) */
    uint32_t seek_steps_issued;      /* 本轮已入队步数 */
    uint64_t seek_started_ms;        /* 寻槽启动 (CLOCK_MONOTONIC) */
    int      seek_cancel_req;        /* 护航撤单请求: 在途步到位后停止 */
    int      cancel_mode;            /* CANCEL_* */
    uint32_t cancel_inflight_seq;   /* 撤单瞬间在途指令 seq */
    uint64_t cancel_at_ms;           /* 撤单时刻相对 seek_started */
    int      cancel_phase;           /* 撤单时轮体相位 */
    int      cancel_slot;            /* 撤单时编码器槽号 */
    int      cancel_threads_before;  /* 撤单处理前控轮进程线程数 */
    int      cancel_threads_after;   /* 撤单处理后控轮进程线程数 */
    int      cancel_lock_ret;        /* 撤单处理后 pthread_mutex_trylock(state) */
    int      reselect_pending;       /* 护航撤单携带改选槽 */
    int      reselect_target;        /* 改选目标槽 */
    uint32_t reselect_extra_steps;   /* 从在途落点到改选槽的向前步数 */
    int      seek_finish_reason;     /* SEEK_FINISHED_* */
    uint64_t seek_finished_ms;
} fw_shm_t;

/* ---------------- 小工具 ---------------- */

static uint64_t now_ms(void)
{
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    return (uint64_t)ts.tv_sec * 1000u + (uint64_t)(ts.tv_nsec / 1000000L);
}

static void emit_json(const char *s)
{
    fputs(s, stdout);
    fputc('\n', stdout);
    fflush(stdout);
}

typedef struct {
    char *p;
    size_t left;
} jb_t;

static void jb_init(jb_t *b, char *buf, size_t n)
{
    b->p = buf;
    b->left = n;
    if (n) buf[0] = '\0';
}

static void jb_add(jb_t *b, const char *fmt, ...)
{
    if (b->left == 0) return;
    va_list ap;
    va_start(ap, fmt);
    int n = vsnprintf(b->p, b->left, fmt, ap);
    va_end(ap);
    if (n < 0) return;
    if ((size_t)n >= b->left) {
        b->p += b->left;
        b->left = 0;
    } else {
        b->p += n;
        b->left -= (size_t)n;
    }
}

static const char *arg_value(int argc, char **argv, const char *key,
                             const char *def)
{
    for (int i = 1; i < argc; i++) {
        if (strcmp(argv[i], key) == 0) {
            if (i + 1 < argc) return argv[i + 1];
            return def;
        }
    }
    return def;
}

static int arg_has(int argc, char **argv, const char *key)
{
    for (int i = 1; i < argc; i++)
        if (strcmp(argv[i], key) == 0) return 1;
    return 0;
}

static const char *state_name(int st)
{
    switch (st) {
    case CMD_QUEUED:   return "queued";
    case CMD_RECEIVED:  return "received";
    case CMD_DONE:      return "done";
    default:            return "free";
    }
}

static const char *phase_name(int ph)
{
    switch (ph) {
    case PHASE_MOVING:   return "moving";
    case PHASE_SETTLED:  return "settled";
    default:             return "idle";
    }
}

static const char *errno_name(int e)
{
    if (e == 0) return "OK";
    if (e == EOWNERDEAD) return "EOWNERDEAD";
    if (e == ENOTRECOVERABLE) return "ENOTRECOVERABLE";
    if (e == EBUSY) return "EBUSY";
    if (e == ETIMEDOUT) return "ETIMEDOUT";
    return strerror(e);
}

/* 读取 /proc/<pid>/status 中的 Threads 计数; 失败返回 -1 */
static int read_thread_count_pid(pid_t pid)
{
    char path[64];
    snprintf(path, sizeof(path), "/proc/%d/status", (int)pid);
    FILE *f = fopen(path, "r");
    if (!f) return -1;
    char line[256];
    int count = -1;
    while (fgets(line, (int)sizeof(line), f)) {
        if (strncmp(line, "Threads:", 8) == 0) {
            count = atoi(line + 8);
            break;
        }
    }
    fclose(f);
    return count;
}

/* 控轮进程多线程事件输出串行化 (worker 与主控制线程都会发 JSON) */
static pthread_mutex_t g_emit_mu = PTHREAD_MUTEX_INITIALIZER;
static void emit_event(const char *s)
{
    pthread_mutex_lock(&g_emit_mu);
    emit_json(s);
    pthread_mutex_unlock(&g_emit_mu);
}

/* 从单行 JSON 中取整数键; 键不存在返回 def (值为 0 也能正确取到) */
static int json_get_int(const char *line, const char *key, int def)
{
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(line, pat);
    if (!p) return def;
    p += strlen(pat);
    while (*p && (*p == ':' || *p == ' ' || *p == '\t' || *p == '\r' || *p == '\n'))
        p++;
    if (*p == '"') return def;
    return atoi(p);
}

/* 从单行 JSON 中取字符串键; 找到返回 1 */
static int json_get_string(const char *line, const char *key, char *out, size_t n)
{
    char pat[80];
    snprintf(pat, sizeof(pat), "\"%s\"", key);
    const char *p = strstr(line, pat);
    if (!p || n == 0) return 0;
    p += strlen(pat);
    while (*p && (*p == ':' || *p == ' ' || *p == '\t')) p++;
    if (*p != '"') return 0;
    p++;
    size_t i = 0;
    while (*p && *p != '"' && i + 1 < n) out[i++] = *p++;
    out[i] = '\0';
    return 1;
}

/* 撤单模式归一: direct/直撤/force -> 1; escort/护航/coast -> 2; 未知 -1 */
static int normalize_cancel_mode(const char *v)
{
    if (!v || !*v) return CANCEL_NONE;
    if (strcmp(v, "direct") == 0 || strcmp(v, "hard") == 0 ||
        strcmp(v, "force") == 0 || strcmp(v, "直撤") == 0 ||
        strcmp(v, "直接取消") == 0)
        return CANCEL_DIRECT;
    if (strcmp(v, "escort") == 0 || strcmp(v, "coast") == 0 ||
        strcmp(v, "graceful") == 0 || strcmp(v, "护航") == 0 ||
        strcmp(v, "护航撤单") == 0)
        return CANCEL_ESCORT;
    return -1;
}

static const char *cancel_mode_name(int kind)
{
    if (kind == CANCEL_DIRECT) return "direct";
    if (kind == CANCEL_ESCORT) return "escort";
    return "none";
}

static const char *seek_finish_name(int reason)
{
    switch (reason) {
    case SEEK_FINISHED_SAME_SLOT:        return "same_slot_no_command";
    case SEEK_FINISHED_ESCORT_STOP:      return "escort_stop_after_inflight";
    case SEEK_FINISHED_RESELECT_SAME:    return "reselect_same_landing_no_resend";
    case SEEK_FINISHED_RESELECT_CONT:    return "reselect_completed_from_landing";
    default:                             return "plan_completed";
    }
}

/* ---------------- 共享内存 ---------------- */

static fw_shm_t *map_shm(const char *name, int create)
{
    int flags = O_RDWR | (create ? O_CREAT : 0);
    int fd = shm_open(name, flags, 0666);
    if (fd < 0) {
        fprintf(stderr, "fwdiag: shm_open(%s): %s\n", name, strerror(errno));
        return NULL;
    }
    if (create) {
        if (ftruncate(fd, (off_t)sizeof(fw_shm_t)) != 0) {
            fprintf(stderr, "fwdiag: ftruncate: %s\n", strerror(errno));
            close(fd);
            return NULL;
        }
    }
    void *mem = mmap(NULL, sizeof(fw_shm_t), PROT_READ | PROT_WRITE,
                     MAP_SHARED, fd, 0);
    int saved = errno;
    close(fd);
    if (mem == MAP_FAILED) {
        fprintf(stderr, "fwdiag: mmap(%s): %s\n", name, strerror(saved));
        return NULL;
    }
    return (fw_shm_t *)mem;
}

/* 在持有 s->state 锁时把指令台账写成 JSON 数组片段 */
static void append_commands_json(jb_t *jb, const fw_shm_t *s)
{
    jb_add(jb, "[");
    int first = 1;
    for (int i = 0; i < FW_MAX_CMDS; i++) {
        const fw_cmd_t *c = &s->cmds[i];
        if (c->seq == 0) continue;
        if (!first) jb_add(jb, ",");
        first = 0;
        jb_add(jb,
               "{\"seq\":%u,\"from_slot\":%d,\"to_slot\":%d,"
               "\"state\":\"%s\",\"issued_ms\":%llu,\"recv_ms\":%llu,"
               "\"done_ms\":%llu}",
               c->seq, c->from_slot, c->to_slot, state_name(c->state),
               (unsigned long long)c->issued_ms,
               (unsigned long long)c->recv_ms,
               (unsigned long long)c->done_ms);
    }
    jb_add(jb, "]");
}

/* ---------------- init / unlink / status / version ---------------- */

static int cmd_init(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag init: missing --shm NAME\n");
        return USAGE_EXIT;
    }
    int start_slot = atoi(arg_value(argc, argv, "--start-slot", "5"));
    int slots = atoi(arg_value(argc, argv, "--slots", "6"));
    if (slots < 2 || slots > 128) slots = FW_SLOTS_DEFAULT;
    if (start_slot < 0 || start_slot >= slots) start_slot = 0;

    fw_shm_t *s = map_shm(name, 1);
    if (!s) return 1;

    /* 全新一页 (ftruncate 本就清零, 这里显式保证) */
    memset(s, 0, sizeof(*s));

    pthread_mutexattr_t ma;
    pthread_mutexattr_init(&ma);
    pthread_mutexattr_setpshared(&ma, PTHREAD_PROCESS_SHARED);
    pthread_mutexattr_setrobust(&ma, PTHREAD_MUTEX_ROBUST);
    int rc = pthread_mutex_init(&s->handover, &ma);
    pthread_mutexattr_destroy(&ma);
    if (rc != 0) {
        fprintf(stderr, "fwdiag: handover mutex init: %s\n", strerror(rc));
        return 1;
    }

    pthread_mutexattr_t ms;
    pthread_mutexattr_init(&ms);
    pthread_mutexattr_setpshared(&ms, PTHREAD_PROCESS_SHARED);
    rc = pthread_mutex_init(&s->state, &ms);
    pthread_mutexattr_destroy(&ms);
    if (rc != 0) {
        fprintf(stderr, "fwdiag: state mutex init: %s\n", strerror(rc));
        return 1;
    }

    pthread_condattr_t ca;
    pthread_condattr_init(&ca);
    pthread_condattr_setpshared(&ca, PTHREAD_PROCESS_SHARED);
    pthread_cond_init(&s->cmd_cv, &ca);
    pthread_cond_init(&s->recv_cv, &ca);
    pthread_cond_init(&s->done_cv, &ca);
    pthread_condattr_destroy(&ca);

    s->magic = FW_MAGIC;
    s->version = FW_VERSION;
    s->slots = slots;
    s->start_slot = start_slot;
    s->encoder_slot = start_slot;   /* 中断后编码器仍指原槽 */
    s->target_slot = -1;
    s->phase = PHASE_IDLE;
    s->created_ms = now_ms();

    char buf[1024];
    jb_t jb;
    jb_init(&jb, buf, sizeof(buf));
    jb_add(&jb,
           "{\"ok\":true,\"command\":\"init\",\"shm\":\"%s\","
           "\"sizeof_shm\":%zu,\"slots\":%d,\"start_slot\":%d,"
           "\"encoder_slot\":%d,\"robust_mutex\":\"PTHREAD_PROCESS_SHARED+"
           "PTHREAD_MUTEX_ROBUST\"}",
           name, sizeof(fw_shm_t), slots, start_slot, start_slot);
    emit_json(buf);
    return 0;
}

static int cmd_unlink(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag unlink: missing --shm NAME\n");
        return USAGE_EXIT;
    }
    int rc = shm_unlink(name);
    char buf[256];
    jb_t jb;
    jb_init(&jb, buf, sizeof(buf));
    jb_add(&jb, "{\"ok\":true,\"command\":\"unlink\",\"shm\":\"%s\","
                "\"unlinked\":%s",
           name, rc == 0 ? "true" : "false");
    if (rc != 0 && errno != ENOENT)
        jb_add(&jb, ",\"error\":\"%s\"", strerror(errno));
    jb_add(&jb, "}");
    emit_json(buf);
    return 0;
}

static int cmd_status(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag status: missing --shm NAME\n");
        return USAGE_EXIT;
    }
    fw_shm_t *s = map_shm(name, 0);
    if (!s) return 1;
    if (s->magic != FW_MAGIC) {
        fprintf(stderr, "fwdiag status: bad magic (not initialized?)\n");
        return 1;
    }

    char buf[8192];
    jb_t jb;
    jb_init(&jb, buf, sizeof(buf));

    pthread_mutex_lock(&s->state);
    jb_add(&jb,
           "{\"ok\":true,\"command\":\"status\",\"slots\":%d,"
           "\"start_slot\":%d,\"encoder_slot\":%d,\"target_slot\":%d,"
           "\"phase\":\"%s\",\"cmd_issued\":%u,\"bench_received\":%u,"
           "\"bench_completed\":%u,\"handover\":{\"old_pid\":%u,"
           "\"new_pid\":%u,\"old_lock_return\":%d,\"old_lock_return_name\":"
           "\"%s\",\"new_lock_return\":%d,\"new_lock_return_name\":\"%s\","
           "\"new_consistent_called\":%d},\"commands\":",
           s->slots, s->start_slot, s->encoder_slot, s->target_slot,
           phase_name(s->phase), s->cmd_issued, s->bench_received,
           s->bench_completed, s->old_pid, s->new_pid,
           s->old_lock_ret, errno_name(s->old_lock_ret),
           s->new_lock_ret, errno_name(s->new_lock_ret),
           s->new_consistent_called);
    append_commands_json(&jb, s);
    jb_add(&jb, "}");
    pthread_mutex_unlock(&s->state);

    emit_json(buf);
    return 0;
}

/* ---------------- probe: 非阻塞共享状态快照 (多步寻槽诊断) ---------------- */

static int cmd_probe(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag probe: missing --shm NAME\n");
        return USAGE_EXIT;
    }
    fw_shm_t *s = map_shm(name, 0);
    if (!s) return 1;
    if (s->magic != FW_MAGIC) {
        fprintf(stderr, "fwdiag probe: bad magic (not initialized?)\n");
        return 1;
    }

    /*
     * 关键: 用 trylock 而非阻塞 lock。直撤把控轮线程取消在 cond_wait 取消点,
     * 取消清理重新取得 state 锁后线程死亡, 锁仍被持有 -> 这里如实得到 EBUSY。
     */
    int lock_ret = pthread_mutex_trylock(&s->state);
    int locked = (lock_ret == 0);

    char commands_json[8192];
    jb_t cjb;
    jb_init(&cjb, commands_json, sizeof(commands_json));
    append_commands_json(&cjb, s);

    int ctrl_pid = (int)s->ctrl_pid;
    int threads = read_thread_count_pid((pid_t)(ctrl_pid > 0 ? ctrl_pid : (int)getpid()));

    char buf[12288];
    jb_t jb;
    jb_init(&jb, buf, sizeof(buf));
    jb_add(&jb,
           "{\"ok\":true,\"command\":\"probe\",\"shm\":\"%s\",\"slots\":%d,"
           "\"start_slot\":%d,\"encoder_slot\":%d,\"target_slot\":%d,"
           "\"phase\":\"%s\",\"cmd_issued\":%u,\"bench_received\":%u,"
           "\"bench_completed\":%u,"
           "\"state_lock_trylock_return\":%d,\"state_lock_result\":\"%s\","
           "\"state_lock_held_by_probe\":%s,\"ctrl_pid\":%u,"
           "\"controller_threads\":%d,"
           "\"seek\":{\"active\":%s,\"start_slot\":%d,\"target_slot\":%d,"
           "\"step_ms\":%d,\"plan_steps\":%u,\"steps_issued\":%u,"
           "\"cancel_mode\":\"%s\",\"cancel_lock_ret\":%d,"
           "\"reselect_pending\":%s,\"reselect_target\":%d,"
           "\"reselect_extra_steps\":%u,\"finish_reason\":\"%s\"},"
           "\"handover\":{\"old_pid\":%u,\"new_pid\":%u,"
           "\"old_lock_return\":%d,\"new_lock_return\":%d},"
           "\"commands\":%s}",
           name, s->slots, s->start_slot, s->encoder_slot, s->target_slot,
           phase_name(s->phase), s->cmd_issued, s->bench_received,
           s->bench_completed,
           lock_ret, errno_name(lock_ret), locked ? "true" : "false",
           s->ctrl_pid, threads,
           s->seek_active ? "true" : "false",
           s->seek_start_slot, s->seek_target_slot, s->seek_step_ms,
           s->seek_plan_steps, s->seek_steps_issued,
           cancel_mode_name(s->cancel_mode), s->cancel_lock_ret,
           s->reselect_pending ? "true" : "false", s->reselect_target,
           s->reselect_extra_steps, seek_finish_name(s->seek_finish_reason),
           s->old_pid, s->new_pid, s->old_lock_ret, s->new_lock_ret,
           commands_json);

    if (locked) pthread_mutex_unlock(&s->state);
    emit_json(buf);
    return 0;
}

static int cmd_version(void)
{
    printf("fwdiag %u.%u (filter-wheel handover + multi-step seek/cancel/reselect "
           "diagnostic ELF sample)\n", FW_VERSION, 0u);
    printf("EOWNERDEAD=%d EBUSY=%d (Linux)\n", EOWNERDEAD, EBUSY);
    return 0;
}

static void usage(FILE *out)
{
    fprintf(out,
        "usage: fwdiag <init|bench|old|new|status|probe|ctrl|unlink|version>\n"
        "  init    --shm /fwdiag-<id> [--start-slot 5] [--slots 6]\n"
        "  bench   --shm /fwdiag-<id> [--move-ms 700]\n"
        "  old     --shm /fwdiag-<id> --scenario "
        "normal|exit-before-command|exit-after-receive [--dwell-ms 0]\n"
        "  new     --shm /fwdiag-<id> --mode wait|poll "
        "[--wait-timeout-ms 15000]\n"
        "  status  --shm /fwdiag-<id>\n"
        "  probe   --shm /fwdiag-<id>   (trylock 非阻塞快照 + 线程数)\n"
        "  ctrl    --shm /fwdiag-<id>   (常驻控轮; stdin JSON: seek/cancel/shutdown)\n"
        "  unlink  --shm /fwdiag-<id>\n"
        "\n"
        "ctrl stdin commands (one JSON object per line):\n"
        "  {\"op\":\"seek\",\"start_slot\":5,\"target_slot\":3,\"step_ms\":250}\n"
        "  {\"op\":\"cancel\",\"mode\":\"direct\"}\n"
        "  {\"op\":\"cancel\",\"mode\":\"escort\",\"reselect_slot\":2}\n"
        "  {\"op\":\"shutdown\"}\n");
}

/* ---------------- 台架 (bench) ---------------- */

static volatile sig_atomic_t g_bench_stop = 0;

static void bench_signal_handler(int sig)
{
    (void)sig;
    g_bench_stop = 1;
}

/* 调用者持有 s->state; 返回最老的 QUEUED 指令下标, 没有则 -1 */
static int find_queued_locked(const fw_shm_t *s)
{
    for (int i = 0; i < FW_MAX_CMDS; i++) {
        if (s->cmds[i].state == CMD_QUEUED) return i;
    }
    return -1;
}

static int cmd_bench(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag bench: missing --shm NAME\n");
        return USAGE_EXIT;
    }
    int move_ms = atoi(arg_value(argc, argv, "--move-ms", "700"));
    if (move_ms < 20) move_ms = 20;
    if (move_ms > 60000) move_ms = 60000;

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = bench_signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);

    fw_shm_t *s = map_shm(name, 0);
    if (!s) return 1;
    if (s->magic != FW_MAGIC) {
        fprintf(stderr, "fwdiag bench: bad magic\n");
        return 1;
    }

    {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"bench-started\",\"pid\":%u,"
                    "\"move_ms\":%d,\"slots\":%d,\"encoder_slot\":%d}",
               (unsigned)getpid(), move_ms, s->slots, s->encoder_slot);
        emit_json(buf);
    }

    for (;;) {
        pthread_mutex_lock(&s->state);
        int idx = find_queued_locked(s);
        /* 100ms 限时等待: 既及时响应新指令, 也让 SIGTERM 标志最迟
         * 100ms 后被重新检查 (不依赖信号打断 cond_wait 的语义)。 */
        while (idx < 0 && !g_bench_stop && !s->bench_stop) {
            struct timespec idle_ts;
            clock_gettime(CLOCK_REALTIME, &idle_ts);
            idle_ts.tv_nsec += 100L * 1000000L;
            if (idle_ts.tv_nsec >= 1000000000L) {
                idle_ts.tv_sec += 1;
                idle_ts.tv_nsec -= 1000000000L;
            }
            pthread_cond_timedwait(&s->cmd_cv, &s->state, &idle_ts);
            idx = find_queued_locked(s);
        }
        if (g_bench_stop || s->bench_stop) {
            pthread_mutex_unlock(&s->state);
            break;
        }

        fw_cmd_t *c = &s->cmds[idx];
        uint32_t seq = c->seq;
        int from = c->from_slot;
        int to = c->to_slot;

        /* 台架实收: 计数 + 台账状态 + 唤醒前任 */
        c->state = CMD_RECEIVED;
        c->recv_ms = now_ms();
        s->bench_received++;
        s->phase = PHASE_MOVING;
        s->target_slot = to;
        uint32_t received = s->bench_received;
        pthread_cond_broadcast(&s->recv_cv);
        pthread_mutex_unlock(&s->state);

        {
            char buf[512];
            jb_t jb;
            jb_init(&jb, buf, sizeof(buf));
            jb_add(&jb, "{\"event\":\"bench-received\",\"seq\":%u,"
                        "\"from_slot\":%d,\"to_slot\":%d,"
                        "\"bench_received\":%u,\"phase\":\"moving\"}",
                   seq, from, to, received);
            emit_json(buf);
        }

        /* 走完已收指令: 分段睡眠以便及时响应终止信号 */
        uint64_t t0 = now_ms();
        while ((int64_t)(now_ms() - t0) < move_ms) {
            if (g_bench_stop) break;
            usleep(20 * 1000);
        }
        if (g_bench_stop) break;

        /* 到位: 编码器更新到目标槽, 唤醒接班 */
        pthread_mutex_lock(&s->state);
        c->state = CMD_DONE;
        c->done_ms = now_ms();
        s->encoder_slot = to;
        s->target_slot = to;
        s->phase = PHASE_SETTLED;
        s->bench_completed++;
        uint32_t completed = s->bench_completed;
        int enc = s->encoder_slot;
        uint64_t actual = c->done_ms - c->recv_ms;
        pthread_cond_broadcast(&s->done_cv);
        pthread_mutex_unlock(&s->state);

        {
            char buf[512];
            jb_t jb;
            jb_init(&jb, buf, sizeof(buf));
            jb_add(&jb, "{\"event\":\"bench-completed\",\"seq\":%u,"
                        "\"from_slot\":%d,\"to_slot\":%d,"
                        "\"encoder_slot\":%d,\"bench_completed\":%u,"
                        "\"motion_ms\":%llu}",
                   seq, from, to, enc, completed,
                   (unsigned long long)actual);
            emit_json(buf);
        }
    }

    {
        char buf[256];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"bench-stopped\",\"pid\":%u,"
                    "\"bench_received\":%u,\"bench_completed\":%u}",
               (unsigned)getpid(), s->bench_received, s->bench_completed);
        emit_json(buf);
    }
    return 0;
}

/* ---------------- 驱动公共逻辑 ---------------- */

/* 调用者不持锁; 把一条 “从 encoder 当前槽 +1 模 slots” 的指令入队 */
static int issue_advance(fw_shm_t *s, uint32_t *out_seq,
                         int *out_from, int *out_to)
{
    pthread_mutex_lock(&s->state);
    int slot = s->encoder_slot;
    int slots = s->slots > 0 ? s->slots : FW_SLOTS_DEFAULT;
    int target = (slot + 1) % slots;

    int idx = -1;
    for (int i = 0; i < FW_MAX_CMDS; i++) {
        if (s->cmds[i].seq == 0) { idx = i; break; }
    }
    if (idx < 0) {
        pthread_mutex_unlock(&s->state);
        return -1;
    }

    uint32_t seq = s->next_seq + 1;
    s->next_seq = seq;
    fw_cmd_t *c = &s->cmds[idx];
    c->seq = seq;
    c->from_slot = slot;
    c->to_slot = target;
    c->state = CMD_QUEUED;
    c->issued_ms = now_ms();
    s->cmd_issued++;
    s->target_slot = target;

    pthread_cond_signal(&s->cmd_cv);
    pthread_mutex_unlock(&s->state);

    if (out_seq) *out_seq = seq;
    if (out_from) *out_from = slot;
    if (out_to) *out_to = target;
    return 0;
}

/* 等待台架实收至少一条; 返回实收总数, 超时返回 -1 */
static int wait_bench_received(fw_shm_t *s, int timeout_ms)
{
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += (time_t)(timeout_ms / 1000);
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec += 1;
        ts.tv_nsec -= 1000000000L;
    }

    pthread_mutex_lock(&s->state);
    int rc = 0;
    while (s->bench_received == 0) {
        int r = pthread_cond_timedwait(&s->recv_cv, &s->state, &ts);
        if (r == ETIMEDOUT) { rc = -1; break; }
    }
    uint32_t n = s->bench_received;
    pthread_mutex_unlock(&s->state);
    return rc == 0 ? (int)n : -1;
}

static int normalize_scenario(const char *v)
{
    if (!v) return 0;
    if (strcmp(v, "normal") == 0 || strcmp(v, "handover") == 0) return 0;
    if (strcmp(v, "exit-before-command") == 0 ||
        strcmp(v, "dead-before-send") == 0 ||
        strcmp(v, "before-send") == 0 ||
        strcmp(v, "exit_before_command") == 0) return 1;
    if (strcmp(v, "exit-after-receive") == 0 ||
        strcmp(v, "dead-after-recv") == 0 ||
        strcmp(v, "after-recv") == 0 ||
        strcmp(v, "exit_after_recv") == 0) return 2;
    return -1;
}

static const char *scenario_code_name(int kind)
{
    switch (kind) {
    case 1:  return "exit-before-command";
    case 2:  return "exit-after-receive";
    default: return "normal";
    }
}

/* ---------------- 前任驱动 (old) ---------------- */

static int cmd_old(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag old: missing --shm NAME\n");
        return USAGE_EXIT;
    }
    int scenario = normalize_scenario(arg_value(argc, argv, "--scenario",
                                               "normal"));
    if (scenario < 0) {
        fprintf(stderr, "fwdiag old: unknown --scenario\n");
        return USAGE_EXIT;
    }
    int dwell_ms = atoi(arg_value(argc, argv, "--dwell-ms", "0"));
    if (dwell_ms < 0) dwell_ms = 0;

    fw_shm_t *s = map_shm(name, 0);
    if (!s) return 1;
    if (s->magic != FW_MAGIC) {
        fprintf(stderr, "fwdiag old: bad magic\n");
        return 1;
    }

    /* 关键动作 1: 取交班健壮锁。前任正常情况下应得到 0。 */
    int lock_ret = pthread_mutex_lock(&s->handover);
    s->old_lock_ret = lock_ret;
    s->old_pid = (uint32_t)getpid();

    {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"old-locked\",\"role\":\"old\",\"pid\":%u,"
                    "\"scenario\":\"%s\",\"lock_return\":%d,"
                    "\"lock_return_name\":\"%s\"}",
               (unsigned)getpid(), scenario_code_name(scenario),
               lock_ret, errno_name(lock_ret));
        emit_json(buf);
    }

    if (lock_ret != 0) {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"role\":\"old\",\"ok\":false,\"lock_return\":%d,"
                    "\"error\":\"predecessor could not acquire handover\"}",
               lock_ret);
        emit_json(buf);
        return 2;
    }

    if (dwell_ms > 0) usleep((useconds_t)dwell_ms * 1000);

    /* 异常 A: 发令前持锁退出 (模拟驱动崩溃, 不解锁) */
    if (scenario == 1) {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"old-exit\",\"role\":\"old\","
                    "\"timing\":\"before-command\",\"exit_code\":%d,"
                    "\"holding_handover_lock\":true,"
                    "\"commands_issued\":%u}",
               OLD_EXIT_BEFORE_SEND, s->cmd_issued);
        emit_json(buf);
        /* _exit: 不执行 atexit/析构; 内核经 robust list 标记锁主死亡 */
        _exit(OLD_EXIT_BEFORE_SEND);
    }

    /* 正常交班与异常 B 都由前任发出唯一一条 “前进一步” 指令 */
    uint32_t seq = 0;
    int from = -1, to = -1;
    if (issue_advance(s, &seq, &from, &to) != 0) {
        fprintf(stderr, "fwdiag old: command ledger full\n");
        pthread_mutex_unlock(&s->handover);
        return 3;
    }

    {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"command-issued\",\"role\":\"old\","
                    "\"seq\":%u,\"from_slot\":%d,\"to_slot\":%d,"
                    "\"advance\":1,\"slots\":%d}",
               seq, from, to, s->slots);
        emit_json(buf);
    }

    int recv = wait_bench_received(s, 8000);
    if (recv < 0) {
        fprintf(stderr, "fwdiag old: timed out waiting for bench receipt\n");
        pthread_mutex_unlock(&s->handover);
        return 4;
    }

    {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"bench-received-by-old\",\"seq\":%u,"
                    "\"bench_received\":%d}", seq, recv);
        emit_json(buf);
    }

    /* 异常 B: 台架已收令、轮尚未到位, 持锁退出 */
    if (scenario == 2) {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"old-exit\",\"role\":\"old\","
                    "\"timing\":\"after-receive-before-arrival\","
                    "\"exit_code\":%d,\"holding_handover_lock\":true,"
                    "\"seq\":%u,\"from_slot\":%d,\"to_slot\":%d,"
                    "\"bench_received\":%d}",
               OLD_EXIT_AFTER_RECV, seq, from, to, recv);
        emit_json(buf);
        _exit(OLD_EXIT_AFTER_RECV);
    }

    /* 正常交班: 指令已被台架实收, 干净释放交班锁后退出 */
    pthread_mutex_unlock(&s->handover);
    {
        char buf[1024];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"role\":\"old\",\"ok\":true,\"scenario\":\"normal\","
                    "\"pid\":%u,\"lock_return\":0,\"lock_return_name\":\"OK\","
                    "\"action\":\"clean-handover-unlocked\","
                    "\"command_seq\":%u,\"from_slot\":%d,\"to_slot\":%d,"
                    "\"bench_received_at_exit\":%d,\"exit_code\":0}",
               (unsigned)getpid(), seq, from, to, recv);
        emit_json(buf);
    }
    return 0;
}

/* ---------------- 接班驱动 (new) ---------------- */

static int cmd_state_by_seq_locked(const fw_shm_t *s, uint32_t seq)
{
    for (int i = 0; i < FW_MAX_CMDS; i++) {
        if (s->cmds[i].seq == seq) return s->cmds[i].state;
    }
    return -1;
}

static int cmd_new(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag new: missing --shm NAME\n");
        return USAGE_EXIT;
    }
    const char *mode = arg_value(argc, argv, "--mode", "wait");
    int timeout_ms = atoi(arg_value(argc, argv, "--wait-timeout-ms", "15000"));
    if (timeout_ms < 100) timeout_ms = 100;

    fw_shm_t *s = map_shm(name, 0);
    if (!s) return 1;
    if (s->magic != FW_MAGIC) {
        fprintf(stderr, "fwdiag new: bad magic\n");
        return 1;
    }

    /* 关键动作 2: 接班实际取锁。返回值原样记录: 0 或 EOWNERDEAD(130)。 */
    int lock_ret = pthread_mutex_lock(&s->handover);
    s->new_lock_ret = lock_ret;
    s->new_pid = (uint32_t)getpid();

    int consistent_called = 0;
    int consistent_ret = 0;
    if (lock_ret == EOWNERDEAD) {
        /* 锁已由本线程持有; 必须先让健壮锁恢复一致再继续使用 */
        consistent_ret = pthread_mutex_consistent(&s->handover);
        consistent_called = 1;
        s->new_consistent_called = 1;
        s->new_consistent_ret = consistent_ret;
    } else if (lock_ret != 0) {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"role\":\"new\",\"ok\":false,\"mode\":\"%s\","
                    "\"lock_return\":%d,\"lock_return_name\":\"%s\","
                    "\"error\":\"unexpected lock failure\"}",
               mode, lock_ret, errno_name(lock_ret));
        emit_json(buf);
        return 5;
    }

    /*
     * 交班对账: 在台账里找尚未走完 (queued/received) 的最新指令。
     *  - 存在 => 指令已在台架流水线里, 绝不能补发 (否则 5->0 之后再 +1
     *    就会把目标 0 跳过到 1); 接班只跟踪/等待。
     *  - 不存在 => 前任死于发令前, 台架一条都没收到; 接班补发恰好一条。
     */
    pthread_mutex_lock(&s->state);
    int outstanding_idx = -1;
    for (int i = 0; i < FW_MAX_CMDS; i++) {
        int st = s->cmds[i].state;
        if (st == CMD_QUEUED || st == CMD_RECEIVED) outstanding_idx = i;
    }

    uint32_t seq = 0;
    int from = -1, to = -1;
    const char *decision;
    if (outstanding_idx >= 0) {
        const fw_cmd_t *c = &s->cmds[outstanding_idx];
        seq = c->seq;
        from = c->from_slot;
        to = c->to_slot;
        decision = "follow_existing_in_flight_command";
    } else {
        int slot = s->encoder_slot;
        int slots = s->slots > 0 ? s->slots : FW_SLOTS_DEFAULT;
        to = (slot + 1) % slots;
        int idx = -1;
        for (int i = 0; i < FW_MAX_CMDS; i++) {
            if (s->cmds[i].seq == 0) { idx = i; break; }
        }
        if (idx < 0) {
            pthread_mutex_unlock(&s->state);
            pthread_mutex_unlock(&s->handover);
            fprintf(stderr, "fwdiag new: ledger full\n");
            return 3;
        }
        seq = s->next_seq + 1;
        s->next_seq = seq;
        fw_cmd_t *c = &s->cmds[idx];
        c->seq = seq;
        c->from_slot = slot;
        c->to_slot = to;
        c->state = CMD_QUEUED;
        c->issued_ms = now_ms();
        s->cmd_issued++;
        s->target_slot = to;
        pthread_cond_signal(&s->cmd_cv);
        from = slot;
        decision = "recover_and_issue_single_advance";
    }

    int phase_now = s->phase;
    int enc_now = s->encoder_slot;
    uint32_t received_now = s->bench_received;
    uint32_t completed_now = s->bench_completed;
    pthread_mutex_unlock(&s->state);

    /* 回答风格 B: 先报 “转动中”, 立即交班释放锁, 终态由 status 查询 */
    if (strcmp(mode, "poll") == 0) {
        pthread_mutex_unlock(&s->handover);
        int rotating = (phase_now != PHASE_SETTLED);
        char buf[2048];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb,
               "{\"role\":\"new\",\"ok\":true,\"mode\":\"poll\","
               "\"response\":\"initial\",\"pid\":%u,"
               "\"lock_return\":%d,\"lock_return_name\":\"%s\","
               "\"eownerdead\":%s,\"consistent_called\":%s,"
               "\"consistent_ret\":%d,\"decision\":\"%s\","
               "\"command_seq\":%u,\"from_slot\":%d,\"target_slot\":%d,"
               "\"reported_phase\":\"%s\",\"encoder_slot\":%d,"
               "\"bench_received\":%u,\"bench_completed\":%u}",
               (unsigned)getpid(), lock_ret, errno_name(lock_ret),
               lock_ret == EOWNERDEAD ? "true" : "false",
               consistent_called ? "true" : "false", consistent_ret,
               decision, seq, from, to,
               rotating ? "rotating" : "settled", enc_now,
               received_now, completed_now);
        emit_json(buf);
        return 0;
    }

    /* 回答风格 A: 等这条指令到位再应答 */
    struct timespec ts;
    clock_gettime(CLOCK_REALTIME, &ts);
    ts.tv_sec += (time_t)(timeout_ms / 1000);
    ts.tv_nsec += (long)(timeout_ms % 1000) * 1000000L;
    if (ts.tv_nsec >= 1000000000L) {
        ts.tv_sec += 1;
        ts.tv_nsec -= 1000000000L;
    }

    int timed_out = 0;
    pthread_mutex_lock(&s->state);
    while (cmd_state_by_seq_locked(s, seq) != CMD_DONE) {
        int r = pthread_cond_timedwait(&s->done_cv, &s->state, &ts);
        if (r == ETIMEDOUT) { timed_out = 1; break; }
    }

    int final_enc = s->encoder_slot;
    int final_target = s->target_slot;
    uint32_t final_received = s->bench_received;
    uint32_t final_completed = s->bench_completed;
    int final_phase = s->phase;
    fw_cmd_t done_copy;
    memset(&done_copy, 0, sizeof(done_copy));
    for (int i = 0; i < FW_MAX_CMDS; i++) {
        if (s->cmds[i].seq == seq) { done_copy = s->cmds[i]; break; }
    }
    char commands_json[8192];
    jb_t cjb;
    jb_init(&cjb, commands_json, sizeof(commands_json));
    append_commands_json(&cjb, s);
    pthread_mutex_unlock(&s->state);

    pthread_mutex_unlock(&s->handover);

    {
        char buf[12288];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb,
               "{\"role\":\"new\",\"ok\":%s,\"mode\":\"wait\","
               "\"response\":\"final\",\"pid\":%u,"
               "\"lock_return\":%d,\"lock_return_name\":\"%s\","
               "\"eownerdead\":%s,\"consistent_called\":%s,"
               "\"consistent_ret\":%d,\"decision\":\"%s\","
               "\"command_seq\":%u,\"from_slot\":%d,\"target_slot\":%d,"
               "\"reported_phase\":\"%s\",\"encoder_slot\":%d,"
               "\"final_encoder_slot\":%d,\"final_target_slot\":%d,"
               "\"bench_received\":%u,\"bench_completed\":%u,"
               "\"timed_out\":%s,\"command\":{\"seq\":%u,\"from_slot\":%d,"
               "\"to_slot\":%d,\"state\":\"%s\"},\"commands\":%s}",
               timed_out ? "false" : "true",
               (unsigned)getpid(), lock_ret, errno_name(lock_ret),
               lock_ret == EOWNERDEAD ? "true" : "false",
               consistent_called ? "true" : "false", consistent_ret,
               decision, seq, from, to,
               timed_out ? "timeout" : phase_name(final_phase),
               enc_now, final_enc, final_target,
               final_received, final_completed,
               timed_out ? "true" : "false",
               done_copy.seq, done_copy.from_slot, done_copy.to_slot,
               state_name(done_copy.state), commands_json);
        emit_json(buf);
    }

    return timed_out ? NEW_EXIT_TIMEOUT : 0;
}

/* ---------------- 常驻控轮进程 (ctrl): 多步寻槽 / 撤单 / 改选 ---------------- */

static volatile sig_atomic_t g_ctrl_stop = 0;

static void ctrl_signal_handler(int sig)
{
    (void)sig;
    g_ctrl_stop = 1;
}

/* 本轮 seek 请求 (主控制线程写入, worker 启动时拷贝) */
typedef struct {
    int start_slot;
    int target_slot;
    int step_ms;
} seek_req_t;

static fw_shm_t      *g_ctrl_s = NULL;
static pthread_t      g_worker;
static int            g_worker_alive = 0;   /* 已创建且尚未 join/reap */
static seek_req_t     g_seek_req;

/* 输出一条 seek-finished 终态事件 (调用者为 worker) */
static void emit_seek_finished(int reason, int final_slot)
{
    fw_shm_t *s = g_ctrl_s;
    uint32_t recv, comp, issued;
    pthread_mutex_lock(&s->state);
    recv = s->bench_received;
    comp = s->bench_completed;
    issued = s->cmd_issued;
    s->seek_active = 0;
    s->seek_finish_reason = reason;
    s->seek_finished_ms = now_ms();
    pthread_mutex_unlock(&s->state);

    char buf[2048];
    jb_t jb;
    jb_init(&jb, buf, sizeof(buf));
    jb_add(&jb,
           "{\"event\":\"seek-finished\",\"role\":\"ctrl\",\"pid\":%u,"
           "\"reason\":\"%s\",\"reason_code\":%d,\"final_slot\":%d,"
           "\"start_slot\":%d,\"target_slot\":%d,\"steps_issued\":%u,"
           "\"bench_received\":%u,\"bench_completed\":%u}",
           (unsigned)getpid(), seek_finish_name(reason), reason, final_slot,
           s->seek_start_slot, s->seek_target_slot, issued, recv, comp);
    emit_event(buf);
}

/*
 * 寻槽 worker: 逐槽向前 (from encoder +1 mod slots) 连发多步。
 * 每发一条 -> 等该指令 DONE (done_cv, 取消点) -> 再发下一条。
 * 撤单语义由主控制线程通过 s->seek_cancel_req / pthread_cancel 实施。
 */
static void *seek_worker_main(void *arg)
{
    (void)arg;
    fw_shm_t *s = g_ctrl_s;
    seek_req_t req = g_seek_req;
    int slots = s->slots > 0 ? s->slots : FW_SLOTS_DEFAULT;
    int n = (req.target_slot - req.start_slot + slots) % slots;

    {
        char buf[1024];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb,
               "{\"event\":\"seek-started\",\"role\":\"ctrl\",\"pid\":%u,"
               "\"start_slot\":%d,\"target_slot\":%d,\"step_ms\":%d,"
               "\"plan_steps\":%d,\"slots\":%d,\"encoder_slot\":%d,"
               "\"threads\":%d}",
               (unsigned)getpid(), req.start_slot, req.target_slot,
               req.step_ms, n, slots, s->encoder_slot,
               read_thread_count_pid(getpid()));
        emit_event(buf);
    }

    /* 同槽: 计划 0 步, 不发任何指令 */
    if (n == 0) {
        emit_seek_finished(SEEK_FINISHED_SAME_SLOT, req.start_slot);
        return NULL;
    }

    int remaining = n;
    int reselect_continued = 0;
    while (remaining > 0) {
        /* 发一条 “当前编码器槽 +1” 的前进指令 */
        pthread_mutex_lock(&s->state);
        int cur = s->encoder_slot;
        int to = (cur + 1) % slots;

        int idx = -1;
        for (int i = 0; i < FW_MAX_CMDS; i++) {
            if (s->cmds[i].seq == 0) { idx = i; break; }
        }
        if (idx < 0) {
            pthread_mutex_unlock(&s->state);
            emit_seek_finished(SEEK_FINISHED_PLAN, cur);
            return NULL;
        }
        uint32_t seq = s->next_seq + 1;
        s->next_seq = seq;
        fw_cmd_t *c = &s->cmds[idx];
        c->seq = seq;
        c->from_slot = cur;
        c->to_slot = to;
        c->state = CMD_QUEUED;
        c->issued_ms = now_ms();
        s->cmd_issued++;
        s->seek_steps_issued++;
        s->target_slot = to;
        pthread_cond_signal(&s->cmd_cv);
        pthread_mutex_unlock(&s->state);

        {
            char buf[768];
            jb_t jb;
            jb_init(&jb, buf, sizeof(buf));
            jb_add(&jb,
                   "{\"event\":\"seek-step-issued\",\"role\":\"ctrl\","
                   "\"seq\":%u,\"step_index\":%u,\"from_slot\":%d,"
                   "\"to_slot\":%d,\"plan_remaining\":%d}",
                   seq, s->seek_steps_issued, cur, to, remaining - 1);
            emit_event(buf);
        }

        /*
         * 等该步到位。pthread_cond_wait 是取消点: 直撤的 pthread_cancel
         * 会在此生效, 取消清理重新取得 s->state 后线程退出 -> 锁留在
         * 已取消线程手中 (trylock 报 EBUSY), 台架到位提交时阻塞在 state。
         */
        pthread_mutex_lock(&s->state);
        while (cmd_state_by_seq_locked(s, seq) != CMD_DONE) {
            pthread_cond_wait(&s->done_cv, &s->state);
        }
        int landed = s->encoder_slot;
        uint32_t recv = s->bench_received;
        uint32_t comp = s->bench_completed;
        pthread_mutex_unlock(&s->state);

        {
            char buf[768];
            jb_t jb;
            jb_init(&jb, buf, sizeof(buf));
            jb_add(&jb,
                   "{\"event\":\"seek-step-done\",\"role\":\"ctrl\","
                   "\"seq\":%u,\"from_slot\":%d,\"to_slot\":%d,"
                   "\"landed_slot\":%d,\"bench_received\":%u,"
                   "\"bench_completed\":%u}",
                   seq, cur, to, landed, recv, comp);
            emit_event(buf);
        }

        remaining--;

        /* 护航撤单: 已收在途步走完后, 按标志停止或改选 */
        int cancel_req = 0, reselect_pending = 0, reselect_target = -1;
        pthread_mutex_lock(&s->state);
        cancel_req = s->seek_cancel_req;
        reselect_pending = s->reselect_pending;
        reselect_target = s->reselect_target;
        if (cancel_req) s->seek_cancel_req = 0;
        pthread_mutex_unlock(&s->state);

        if (!cancel_req) continue;

        if (reselect_pending) {
            int extra = (reselect_target - landed + slots) % slots;
            pthread_mutex_lock(&s->state);
            s->reselect_pending = 0;
            s->reselect_target = -1;
            s->reselect_extra_steps = (uint32_t)extra;
            pthread_mutex_unlock(&s->state);

            {
                char buf[768];
                jb_t jb;
                jb_init(&jb, buf, sizeof(buf));
                jb_add(&jb,
                       "{\"event\":\"reselect\",\"role\":\"ctrl\","
                       "\"from_landing_slot\":%d,\"target_slot\":%d,"
                       "\"extra_steps\":%d,\"same_landing\":%s}",
                       landed, reselect_target, extra,
                       extra == 0 ? "true" : "false");
                emit_event(buf);
            }

            if (extra == 0) {
                /* 改选槽就是该步落点: 同落点不补发 */
                emit_seek_finished(SEEK_FINISHED_RESELECT_SAME, landed);
                return NULL;
            }
            /* 在途改选从该步落点向前算步, 用新计划替换剩余原计划 */
            remaining = extra;
            reselect_continued = 1;
            continue;
        }

        /* 护航且无改选: 走完已收单步即停 */
        emit_seek_finished(SEEK_FINISHED_ESCORT_STOP, landed);
        return NULL;
    }

    emit_seek_finished(reselect_continued ? SEEK_FINISHED_RESELECT_CONT
                                           : SEEK_FINISHED_PLAN,
                       s->encoder_slot);
    return NULL;
}

/* 处理一行控制 JSON; 返回 1 表示请求进程退出 */
static int handle_ctrl_line(char *line)
{
    fw_shm_t *s = g_ctrl_s;
    char op[32] = {0};
    json_get_string(line, "op", op, sizeof(op));

    if (strcmp(op, "ping") == 0) {
        char buf[256];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"ctrl-pong\",\"pid\":%u,\"threads\":%d}",
               (unsigned)getpid(), read_thread_count_pid(getpid()));
        emit_event(buf);
        return 0;
    }

    if (strcmp(op, "shutdown") == 0 || strcmp(op, "quit") == 0 ||
        strcmp(op, "exit") == 0) {
        emit_event("{\"event\":\"ctrl-shutting-down\"}");
        g_ctrl_stop = 1;
        return 1;
    }

    if (strcmp(op, "seek") == 0) {
        if (g_worker_alive) {
            emit_event("{\"event\":\"seek-rejected\",\"ok\":false,"
                       "\"error\":\"another seek worker is active\"}");
            return 0;
        }
        int start_slot = json_get_int(line, "start_slot", s->start_slot);
        int target_slot = json_get_int(line, "target_slot", start_slot);
        int step_ms = json_get_int(line, "step_ms", 250);
        int slots = s->slots > 0 ? s->slots : FW_SLOTS_DEFAULT;
        if (step_ms < 20) step_ms = 20;
        if (step_ms > 60000) step_ms = 60000;
        if (start_slot < 0 || start_slot >= slots) start_slot = 0;
        if (target_slot < 0 || target_slot >= slots) target_slot = start_slot;

        g_seek_req.start_slot = start_slot;
        g_seek_req.target_slot = target_slot;
        g_seek_req.step_ms = step_ms;

        pthread_mutex_lock(&s->state);
        s->seek_active = 1;
        s->seek_start_slot = start_slot;
        s->seek_target_slot = target_slot;
        s->seek_step_ms = step_ms;
        s->seek_plan_steps = (uint32_t)((target_slot - start_slot + slots) % slots);
        s->seek_steps_issued = 0;
        s->seek_started_ms = now_ms();
        s->seek_cancel_req = 0;
        s->cancel_mode = CANCEL_NONE;
        s->cancel_inflight_seq = 0;
        s->cancel_at_ms = 0;
        s->cancel_lock_ret = 0;
        s->reselect_pending = 0;
        s->reselect_target = -1;
        s->reselect_extra_steps = 0;
        s->seek_finish_reason = SEEK_FINISHED_PLAN;
        s->seek_finished_ms = 0;
        pthread_mutex_unlock(&s->state);

        int rc = pthread_create(&g_worker, NULL, seek_worker_main, NULL);
        if (rc != 0) {
            pthread_mutex_lock(&s->state);
            s->seek_active = 0;
            pthread_mutex_unlock(&s->state);
            char buf[256];
            jb_t jb;
            jb_init(&jb, buf, sizeof(buf));
            jb_add(&jb, "{\"event\":\"seek-rejected\",\"ok\":false,"
                        "\"error\":\"pthread_create: %s\"}", strerror(rc));
            emit_event(buf);
            return 0;
        }
        g_worker_alive = 1;
        return 0;
    }

    if (strcmp(op, "cancel") == 0) {
        char mode_s[32] = {0};
        json_get_string(line, "mode", mode_s, sizeof(mode_s));
        int mode = normalize_cancel_mode(mode_s);
        if (mode < 0) mode = CANCEL_DIRECT;  /* 缺省按直撤处理 */
        int reselect = json_get_int(line, "reselect_slot", -1);
        int slots = s->slots > 0 ? s->slots : FW_SLOTS_DEFAULT;
        if (reselect >= slots) reselect = -1;

        if (!g_worker_alive) {
            emit_event("{\"event\":\"cancel-result\",\"ok\":false,"
                       "\"error\":\"no active seek worker\"}");
            return 0;
        }

        /* 撤单时刻遥测: 此刻 worker 正 cond_wait, state 锁已被它释放 */
        pthread_mutex_lock(&s->state);
        int phase_at = s->phase;
        int slot_at = s->encoder_slot;
        uint32_t inflight = 0;
        for (int i = 0; i < FW_MAX_CMDS; i++) {
            int st = s->cmds[i].state;
            if (st == CMD_QUEUED || st == CMD_RECEIVED) inflight = s->cmds[i].seq;
        }
        uint64_t elapsed = now_ms() - s->seek_started_ms;
        pthread_mutex_unlock(&s->state);

        int threads_before = read_thread_count_pid(getpid());

        int lock_ret = 0;
        int threads_after = threads_before;
        int reselect_out = reselect;
        if (mode == CANCEL_DIRECT) {
            /* 直撤: 取消等待共享到位条件的控轮线程并收尸 */
            pthread_cancel(g_worker);
            pthread_join(g_worker, NULL);
            g_worker_alive = 0;
            /*
             * worker 在 cond_wait 取消点被取消, 取消清理已重新取得 state
             * 锁且线程退出 -> 这里 trylock 必为 EBUSY (若时序异常锁已释放则
             * 返回 0, 编排器会按撤单时序不成立重新开一轮)。
             * 注意: 绝不能再对 state 做阻塞 lock, 否则控制线程会随锁一起卡死。
             */
            lock_ret = pthread_mutex_trylock(&s->state);
            threads_after = read_thread_count_pid(getpid());
        } else {
            /* 护航: 置标志让 worker 走完在途步; 可选携带改选槽 */
            pthread_mutex_lock(&s->state);
            s->seek_cancel_req = 1;
            if (reselect >= 0) {
                s->reselect_pending = 1;
                s->reselect_target = reselect;
            }
            pthread_mutex_unlock(&s->state);

            /* 撤单响应必须在在途步到位前返回; 此刻 state 空闲, trylock 报 0 */
            lock_ret = pthread_mutex_trylock(&s->state);
            if (lock_ret == 0) pthread_mutex_unlock(&s->state);
            threads_after = read_thread_count_pid(getpid());
        }

        /* 记录撤单证据到共享状态 (诊断字段, 不与锁竞争关键路径) */
        s->cancel_mode = mode;
        s->cancel_inflight_seq = inflight;
        s->cancel_at_ms = elapsed;
        s->cancel_phase = phase_at;
        s->cancel_slot = slot_at;
        s->cancel_threads_before = threads_before;
        s->cancel_threads_after = threads_after;
        s->cancel_lock_ret = lock_ret;

        char buf[2048];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb,
               "{\"event\":\"cancel-result\",\"role\":\"ctrl\",\"ok\":true,"
               "\"pid\":%u,\"mode\":\"%s\",\"mode_code\":%d,"
               "\"cancel_elapsed_ms\":%llu,\"inflight_seq\":%u,"
               "\"phase\":\"%s\",\"phase_code\":%d,\"slot\":%d,"
               "\"phase_at_cancel\":\"%s\",\"slot_at_cancel\":%d,"
               "\"threads_before\":%d,\"thread_count\":%d,"
               "\"threads_after\":%d,\"controller_threads\":%d,"
               "\"lock_trylock_return\":%d,\"lock_result\":%d,"
               "\"lock_result_name\":\"%s\",\"lock_errno\":%d,"
               "\"reselect_slot\":%d}",
               (unsigned)getpid(), cancel_mode_name(mode), mode,
               (unsigned long long)elapsed, inflight,
               phase_name(phase_at), phase_at, slot_at,
               phase_name(phase_at), slot_at,
               threads_before, threads_after, threads_after, threads_after,
               lock_ret, lock_ret, errno_name(lock_ret), lock_ret,
               reselect_out);
        emit_event(buf);
        return 0;
    }

    char buf[256];
    jb_t jb;
    jb_init(&jb, buf, sizeof(buf));
    jb_add(&jb, "{\"event\":\"ctrl-error\",\"ok\":false,\"error\":\"unknown op: "
                "%s\"}", op);
    emit_event(buf);
    return 0;
}

static int cmd_ctrl(int argc, char **argv)
{
    const char *name = arg_value(argc, argv, "--shm", NULL);
    if (!name) {
        fprintf(stderr, "fwdiag ctrl: missing --shm NAME\n");
        return USAGE_EXIT;
    }

    struct sigaction sa;
    memset(&sa, 0, sizeof(sa));
    sa.sa_handler = ctrl_signal_handler;
    sigemptyset(&sa.sa_mask);
    sa.sa_flags = 0;
    sigaction(SIGTERM, &sa, NULL);
    sigaction(SIGINT, &sa, NULL);
    signal(SIGPIPE, SIG_IGN);

    fw_shm_t *s = map_shm(name, 0);
    if (!s) return 1;
    if (s->magic != FW_MAGIC) {
        fprintf(stderr, "fwdiag ctrl: bad magic\n");
        return 1;
    }
    g_ctrl_s = s;
    s->ctrl_pid = (uint32_t)getpid();

    {
        char buf[512];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"ctrl-started\",\"role\":\"ctrl\",\"pid\":%u,"
                    "\"slots\":%d,\"encoder_slot\":%d,\"threads\":%d,"
                    "\"control\":\"stdin-json-lines\"}",
               (unsigned)getpid(), s->slots, s->encoder_slot,
               read_thread_count_pid(getpid()));
        emit_event(buf);
    }

    /* 逐字节读 stdin, 按行切 JSON 控制命令; poll 10ms 便于回收退出 worker */
    char line[8192];
    size_t fill = 0;
    char rbuf[2048];
    for (;;) {
        struct pollfd pfd;
        pfd.fd = STDIN_FILENO;
        pfd.events = POLLIN;
        pfd.revents = 0;
        int pr = poll(&pfd, 1, 10);
        if (pr < 0 && errno == EINTR) {
            if (g_ctrl_stop) break;
            continue;
        }
        if (pr > 0 && (pfd.revents & (POLLIN | POLLHUP | POLLERR))) {
            ssize_t n = read(STDIN_FILENO, rbuf, sizeof(rbuf));
            if (n > 0) {
                for (ssize_t i = 0; i < n; i++) {
                    char ch = rbuf[i];
                    if (ch == '\n' || ch == '\r') {
                        if (fill > 0) {
                            line[fill] = '\0';
                            int quit = handle_ctrl_line(line);
                            fill = 0;
                            if (quit) goto out;
                        }
                    } else if (fill + 1 < sizeof(line)) {
                        line[fill++] = ch;
                    } else {
                        fill = 0;  /* 超长行丢弃, 防止溢出 */
                    }
                }
            } else if (n == 0) {
                break;  /* stdin 关闭 (编排器结束) */
            } else if (errno != EINTR) {
                break;
            }
        }

        /* 回收自然结束的 joinable worker, 使 /proc Threads 回落 */
        if (g_worker_alive) {
            int rc = 0;
            int jr = pthread_tryjoin_np(g_worker, (void **)&rc);
            if (jr == 0) g_worker_alive = 0;
        }
        if (g_ctrl_stop) break;
    }

out:
    /* 退出前兜底回收仍在跑的 worker (进程随后结束, 共享状态由编排器 unlink) */
    if (g_worker_alive) {
        pthread_cancel(g_worker);
        pthread_join(g_worker, NULL);
        g_worker_alive = 0;
    }
    {
        char buf[256];
        jb_t jb;
        jb_init(&jb, buf, sizeof(buf));
        jb_add(&jb, "{\"event\":\"ctrl-stopped\",\"pid\":%u,"
                    "\"threads\":%d}",
               (unsigned)getpid(), read_thread_count_pid(getpid()));
        emit_event(buf);
    }
    return 0;
}

/* ---------------- 入口 ---------------- */

int main(int argc, char **argv)
{
    if (argc < 2 || arg_has(argc, argv, "--help") ||
        arg_has(argc, argv, "-h")) {
        usage(stdout);
        return argc < 2 ? USAGE_EXIT : 0;
    }
    if (strcmp(argv[1], "version") == 0) return cmd_version();
    if (strcmp(argv[1], "init") == 0) return cmd_init(argc, argv);
    if (strcmp(argv[1], "bench") == 0) return cmd_bench(argc, argv);
    if (strcmp(argv[1], "old") == 0) return cmd_old(argc, argv);
    if (strcmp(argv[1], "new") == 0) return cmd_new(argc, argv);
    if (strcmp(argv[1], "status") == 0) return cmd_status(argc, argv);
    if (strcmp(argv[1], "probe") == 0) return cmd_probe(argc, argv);
    if (strcmp(argv[1], "ctrl") == 0 || strcmp(argv[1], "controller") == 0)
        return cmd_ctrl(argc, argv);
    if (strcmp(argv[1], "unlink") == 0) return cmd_unlink(argc, argv);

    fprintf(stderr, "fwdiag: unknown subcommand '%s'\n", argv[1]);
    usage(stderr);
    return USAGE_EXIT;
}
