// 双线性 + 可分离双三次插值 (Separable Catmull-Rom Bicubic LUT 优化版)
// 源数据 30x28 (来自 32x32 探头)，目标 240x224 (8x 放大)

#ifndef BIO_LINEAR_INTERPOLATION_H
#define BIO_LINEAR_INTERPOLATION_H

#include <Arduino.h>
#include <stdint.h>

// ================= 配置区域 =================
#define SRC_W 30           // 源数据宽度
#define SRC_H 32           // 源数据高度
#define SCALE 8            // 放大倍数
#define SCALE_SHIFT 3      // log2(8)

// ================= 1. 双线性查找表结构 =================
struct InterpLUT {
    int8_t idx0;    // 左/上索引
    int8_t idx1;    // 右/下索引
    uint8_t w0;     // 权重0 (255 - frac)
    uint8_t w1;     // 权重1 (frac)
};

static InterpLUT lut_x[SRC_W * SCALE];  // 240 entries
static InterpLUT lut_y[SRC_H * SCALE];  // 256 entries

// ================= 2. 双三次查找表结构 (Q8 定点数, 4-tap Catmull-Rom) =================
struct BicubicLUT {
    int8_t i0, i1, i2, i3;   // 4 个采样索引 (已做边界钳位)
    int16_t w0, w1, w2, w3;  // Q8 定点权重 (总和 = 256)
};

static BicubicLUT bicubic_lut_x[SRC_W * SCALE];  // 240 entries
static BicubicLUT bicubic_lut_y[SRC_H * SCALE];  // 256 entries
static int16_t bicubic_tmp[SRC_W * SCALE][SRC_H]; // 中间缓冲 240x32 (~15KB)

static bool _lut_initialized = false;

static inline int8_t clamp_idx(int v, int max_v) {
    if (v < 0) return 0;
    if (v > max_v) return (int8_t)max_v;
    return (int8_t)v;
}

// Catmull-Rom 核函数 (a = -0.5), t in [0, 1]
static inline void calc_catmull_rom_q8(float t, int16_t &w0, int16_t &w1, int16_t &w2, int16_t &w3) {
    float t2 = t * t;
    float t3 = t2 * t;
    float f0 = 0.5f * (-t + 2.0f * t2 - t3);
    float f1 = 0.5f * (2.0f - 5.0f * t2 + 3.0f * t3);
    float f2 = 0.5f * (t + 4.0f * t2 - 3.0f * t3);
    float f3 = 0.5f * (-t2 + t3);

    w0 = (int16_t)lroundf(f0 * 256.0f);
    w1 = (int16_t)lroundf(f1 * 256.0f);
    w2 = (int16_t)lroundf(f2 * 256.0f);
    w3 = 256 - (w0 + w1 + w2); // 保证权重和严格等于 256，防止亮度漂移
}

// ================= 初始化函数 =================
inline void bilinear_init() {
    if (_lut_initialized) return;

    // 1. 预计算 X 轴映射表 (0..239 -> 0..29)
    for (int x = 0; x < SRC_W * SCALE; x++) {
        // --- 双线性 LUT ---
        int32_t src_pos_256 = ((x << 8) + 128) >> SCALE_SHIFT;
        src_pos_256 -= 128;

        int8_t idx = src_pos_256 >> 8;
        uint8_t frac = src_pos_256 & 0xFF;

        if (idx < 0) {
            lut_x[x].idx0 = 0; lut_x[x].idx1 = 0;
            lut_x[x].w0 = 255; lut_x[x].w1 = 0;
        } else if (idx >= SRC_W - 1) {
            lut_x[x].idx0 = SRC_W - 1; lut_x[x].idx1 = SRC_W - 1;
            lut_x[x].w0 = 255; lut_x[x].w1 = 0;
        } else {
            lut_x[x].idx0 = idx; lut_x[x].idx1 = idx + 1;
            lut_x[x].w1 = frac; lut_x[x].w0 = 255 - frac;
        }

        // --- 双三次 LUT (中心对齐) ---
        float fpos = (x + 0.5f) / (float)SCALE - 0.5f;
        int base = (int)floorf(fpos);
        float t = fpos - base;
        if (fpos < 0.0f) { base = 0; t = 0.0f; }
        else if (base >= SRC_W - 1) { base = SRC_W - 1; t = 0.0f; }

        bicubic_lut_x[x].i0 = clamp_idx(base - 1, SRC_W - 1);
        bicubic_lut_x[x].i1 = clamp_idx(base,     SRC_W - 1);
        bicubic_lut_x[x].i2 = clamp_idx(base + 1, SRC_W - 1);
        bicubic_lut_x[x].i3 = clamp_idx(base + 2, SRC_W - 1);
        calc_catmull_rom_q8(t,
            bicubic_lut_x[x].w0, bicubic_lut_x[x].w1,
            bicubic_lut_x[x].w2, bicubic_lut_x[x].w3);
    }

    // 2. 预计算 Y 轴映射表 (0..255 -> 0..31)
    for (int y = 0; y < SRC_H * SCALE; y++) {
        // --- 双线性 LUT ---
        int32_t src_pos_256 = ((y << 8) + 128) >> SCALE_SHIFT;
        src_pos_256 -= 128;

        int8_t idx = src_pos_256 >> 8;
        uint8_t frac = src_pos_256 & 0xFF;

        if (idx < 0) {
            lut_y[y].idx0 = 0; lut_y[y].idx1 = 0;
            lut_y[y].w0 = 255; lut_y[y].w1 = 0;
        } else if (idx >= SRC_H - 1) {
            lut_y[y].idx0 = SRC_H - 1; lut_y[y].idx1 = SRC_H - 1;
            lut_y[y].w0 = 255; lut_y[y].w1 = 0;
        } else {
            lut_y[y].idx0 = idx; lut_y[y].idx1 = idx + 1;
            lut_y[y].w1 = frac; lut_y[y].w0 = 255 - frac;
        }

        // --- 双三次 LUT (针对有效高度 28 行钳位，防止越界采样无效边行) ---
        const int eff_h = 28;
        float fpos = (y + 0.5f) / (float)SCALE - 0.5f;
        int base = (int)floorf(fpos);
        float t = fpos - base;
        if (fpos < 0.0f) { base = 0; t = 0.0f; }
        else if (base >= eff_h - 1) { base = eff_h - 1; t = 0.0f; }

        bicubic_lut_y[y].i0 = clamp_idx(base - 1, eff_h - 1);
        bicubic_lut_y[y].i1 = clamp_idx(base,     eff_h - 1);
        bicubic_lut_y[y].i2 = clamp_idx(base + 1, eff_h - 1);
        bicubic_lut_y[y].i3 = clamp_idx(base + 2, eff_h - 1);
        calc_catmull_rom_q8(t,
            bicubic_lut_y[y].w0, bicubic_lut_y[y].w1,
            bicubic_lut_y[y].w2, bicubic_lut_y[y].w3);
    }

    _lut_initialized = true;
}

// ================= 核心双线性插值函数 (保留对比用) =================
inline int bio_linear_interpolation(int dst_x, int dst_y, unsigned short src_data[32][32]) {
    const InterpLUT* lx = &lut_x[dst_x];
    const InterpLUT* ly = &lut_y[dst_y];

    uint16_t v00 = src_data[lx->idx0][ly->idx0];
    uint16_t v01 = src_data[lx->idx0][ly->idx1];
    uint16_t v10 = src_data[lx->idx1][ly->idx0];
    uint16_t v11 = src_data[lx->idx1][ly->idx1];

    uint32_t result = (uint32_t)v00 * lx->w0 * ly->w0
                    + (uint32_t)v10 * lx->w1 * ly->w0
                    + (uint32_t)v01 * lx->w0 * ly->w1
                    + (uint32_t)v11 * lx->w1 * ly->w1;

    return result >> 16;
}

// ================= 可分离双三次插值: Pass 1 (X 轴 30x28 -> 240x28) =================
// 先在每帧调用一次，把水平方向预插值到 bicubic_tmp[240][32]
inline void bicubic_prepare_x(unsigned short src_data[32][32]) {
    for (int x = 0; x < SRC_W * SCALE; x++) {
        const BicubicLUT* lx = &bicubic_lut_x[x];
        const int8_t i0 = lx->i0, i1 = lx->i1, i2 = lx->i2, i3 = lx->i3;
        const int32_t w0 = lx->w0, w1 = lx->w1, w2 = lx->w2, w3 = lx->w3;
        int16_t* dst_col = bicubic_tmp[x];

        for (int sy = 0; sy < 28; sy++) {
            int32_t acc = (int32_t)src_data[i0][sy] * w0
                        + (int32_t)src_data[i1][sy] * w1
                        + (int32_t)src_data[i2][sy] * w2
                        + (int32_t)src_data[i3][sy] * w3;
            int32_t val = (acc + 128) >> 8;
            if (val < 0) val = 0;
            else if (val > 179) val = 179;
            dst_col[sy] = (int16_t)val;
        }
    }
}

// ================= 可分离双三次插值: Pass 2 (Y 轴查表) =================
inline int bicubic_sample_y(int dst_x, int dst_y) {
    const BicubicLUT* ly = &bicubic_lut_y[dst_y];
    const int16_t* col = bicubic_tmp[dst_x];

    int32_t acc = (int32_t)col[ly->i0] * ly->w0
                + (int32_t)col[ly->i1] * ly->w1
                + (int32_t)col[ly->i2] * ly->w2
                + (int32_t)col[ly->i3] * ly->w3;
    int32_t val = (acc + 128) >> 8;
    if (val < 0) val = 0;
    else if (val > 179) val = 179;
    return (int)val;
}

#endif
