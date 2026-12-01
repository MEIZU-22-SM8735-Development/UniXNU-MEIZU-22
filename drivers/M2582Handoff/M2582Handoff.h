/* SPDX-License-Identifier: MIT
 *
 * M2582 固件 → 内核的只读共享页。
 *
 * 分工（与 USB 控制台一致）：固件持有硬件（SPI4 触摸、PMIC GLINK 电量），把采样结果写进这一页；
 * 内核只读消费，绝不写回、绝不直接碰那些外设。原因：XNU 侧没有 Apple SPI/charger 栈，而 ADSP GLINK
 * 上下文已经活在固件里（UEFI 冷启动时就在操作 PMK8550/PMIH010X）。参照 hakios-arm64e-dada 对
 * 小米 15 的做法（见 research/hakios-dada-reference/）。
 *
 * 约定：
 *   - 一页 4 KiB，物理地址由 ADT 的 /chosen 节点给出（`m2582,handoff-region`），两侧按 64 位对齐映射；
 *   - 写入方（固件）每次更新先写 seq 的奇数值，写完内容后写 seq 的偶数值并更新 crc32；
 *   - 读取方（内核）要求 magic、version、crc32 全对，seq 为偶数，否则**整页丢弃**，不猜测半页数据；
 *   - 任一计数超过容量即视为"生产者不健康"，消费者按 seq 归零重新同步，绝不越界读。
 *
 * 这一页同时承载触摸、电池与温度，因此两侧共用一个版本号：任何布局改动都要同时改 UEFI 与内核，
 * 并提升 M2582_HANDOFF_VERSION（v2 增加了 thermal 块，v1 的写入方会被内核当作"版本不符"整页丢弃，
 * 这是有意的：半页布局绝不能混用）。
 */
#ifndef M2582_HANDOFF_H
#define M2582_HANDOFF_H

#include <stddef.h>
#include <stdint.h>

/* The eight bytes the producer writes are the ASCII string "M2582HO1"
 * (4D 32 35 38 32 48 4F 31), which a little-endian read of that byte sequence turns into the value
 * below. Writing the constant from the ASCII side is therefore the safe direction: 0x4D32... would
 * store "1OH2852M" and never match. */
#define M2582_HANDOFF_MAGIC 0x314F48323835324Dull
#define M2582_HANDOFF_VERSION 2u
#define M2582_HANDOFF_PAGE_BYTES 4096u

/* 触摸环：32 条样本（120 Hz 下约 270 ms 历史），每条最多 10 个触点。 */
#define M2582_TOUCH_POINTS 10u
#define M2582_TOUCH_RING 32u

struct m2582_touch_point {
    int16_t x;
    int16_t y;
    uint16_t pressure;
    uint8_t contact_id;
    uint8_t flags;        /* bit0: down, bit1: 报点类型为 TCM report */
};

struct m2582_touch_sample {
    /* The consumer de-duplicates on this value, so a producer must fill it (0 is treated as "no
     * sample"): a snapshot page that never advances it only ever publishes its first sample. */
    uint32_t timestamp_us;
    uint8_t points;
    uint8_t buttons;      /* bit0: 主键（若有） */
    uint16_t reserved;
    struct m2582_touch_point point[M2582_TOUCH_POINTS];
};

/* 电量块：只读快照，固件负责 JEITA 与限流，内核只展示。 */
struct m2582_battery_block {
    int32_t voltage_uv;
    int32_t current_ua;      /* 放电为正 */
    int32_t soc_pct;         /* 0..100 */
    int32_t temp_deci_c;     /* 摄氏度 * 10 */
    uint32_t charger_online; /* 0/1 */
    uint32_t status;         /* 0 unknown, 1 charging, 2 discharging, 3 full, 4 not charging */
    uint32_t present;        /* 0/1 */
    uint32_t reserved;
};

/* 温度块（v2）：摄氏度 ×10，valid_mask 的位标记哪一路是真实读数。
 * 固件侧的来源：CPU/GPU 走 PMIC ADC 与 ADSP 的 thermal 通道，电池/充电器走 PMIC 电量计；
 * 内核只读，不参与降频决策（iOS 的 thermal 管理归用户态与 AppleSMC 语义，见 docs/FEATURES.md）。 */
#define M2582_THERMAL_CPU     0x1u
#define M2582_THERMAL_GPU     0x2u
#define M2582_THERMAL_BATTERY 0x4u
#define M2582_THERMAL_CHARGER 0x8u

struct m2582_thermal_block {
    int32_t cpu_deci_c;
    int32_t gpu_deci_c;
    int32_t battery_deci_c;
    int32_t charger_deci_c;
    uint32_t valid_mask;
    uint32_t reserved[3];
};

struct m2582_handoff_page {
    uint64_t magic;
    uint32_t version;
    uint32_t seq;                 /* 奇数 = 正在写，偶数 = 稳定 */
    uint32_t crc32;               /* 覆盖 seq 之后到 battery 结束 */
    uint32_t touch_head;          /* 生产者下一个写入位置 */
    uint32_t touch_tail;          /* 消费者最后读到的位置（仅诊断用） */
    uint32_t touch_dropped;       /* 环满导致的丢样本数 */
    uint32_t reserved0;
    struct m2582_touch_sample touch[M2582_TOUCH_RING];
    struct m2582_battery_block battery;
    struct m2582_thermal_block thermal;
};

static inline uint32_t m2582_handoff_crc32(const void *bytes, size_t count)
{
    const uint8_t *p = (const uint8_t *)bytes;
    uint32_t crc = 0xffffffffu;
    for (size_t i = 0; i < count; i++) {
        crc ^= p[i];
        for (unsigned bit = 0; bit < 8; bit++) {
            crc = (crc >> 1) ^ (0xedb88320u & (uint32_t)(-(int32_t)(crc & 1u)));
        }
    }
    return ~crc;
}

/* CRC 覆盖范围：seq 之后直到 battery 末尾，**不含**结构体尾部对齐填充
 * （填充随编译器变化，不能进摘要，否则两侧会对不上）。 */
static inline size_t m2582_handoff_crc_bytes(void)
{
    return offsetof(struct m2582_handoff_page, thermal) + sizeof(struct m2582_thermal_block) -
           offsetof(struct m2582_handoff_page, touch_head);
}

_Static_assert(sizeof(struct m2582_handoff_page) <= M2582_HANDOFF_PAGE_BYTES,
               "handoff page must fit one firmware allocation");

static inline void m2582_handoff_barrier(void)
{
#if defined(__aarch64__) || defined(__arm64__)
    __asm__ volatile("dmb ish" ::: "memory");
#else
    __atomic_thread_fence(__ATOMIC_SEQ_CST);
#endif
}

/* 生产者开始写：seq 变奇数，消费者据此丢弃整页。写完内容后必须调用 seal。 */
static inline void m2582_handoff_begin(struct m2582_handoff_page *page)
{
    m2582_handoff_barrier();
    page->seq += 1u;                 /* 偶数 -> 奇数 */
    m2582_handoff_barrier();
}

/* 消费者侧校验：返回 1 表示整页可用。任何一项不对都返回 0，调用方必须丢弃整页。 */
static inline int m2582_handoff_validate(const struct m2582_handoff_page *page)
{
    if (!page) return 0;
    if (page->magic != M2582_HANDOFF_MAGIC) return 0;
    if (page->version != M2582_HANDOFF_VERSION) return 0;
    const uint32_t seq = page->seq;   /* seqlock：取摘要前先记住序号…… */
    if (seq & 1u) return 0;
    if (page->touch_head >= M2582_TOUCH_RING) return 0;
    for (unsigned i = 0; i < M2582_TOUCH_RING; i++) {
        if (page->touch[i].points > M2582_TOUCH_POINTS) return 0;
    }
    const uint32_t crc = m2582_handoff_crc32(
        (const uint8_t *)page + offsetof(struct m2582_handoff_page, touch_head),
        m2582_handoff_crc_bytes());
    m2582_handoff_barrier();
    if (page->seq != seq) return 0;   /* ……写完摘要后再比一次：期间被改写就整页作废 */
    return crc == page->crc32;
}

/* 生产者侧收尾：填完内容后调用，写入稳定的 seq 与 crc。 */
static inline void m2582_handoff_seal(struct m2582_handoff_page *page)
{
    page->magic = M2582_HANDOFF_MAGIC;
    page->version = M2582_HANDOFF_VERSION;
    page->crc32 = m2582_handoff_crc32(
        (const uint8_t *)page + offsetof(struct m2582_handoff_page, touch_head),
        m2582_handoff_crc_bytes());
    m2582_handoff_barrier();
    page->seq += 1u;                 /* 奇数 -> 偶数：这一页从此稳定 */
    m2582_handoff_barrier();
}

#endif
