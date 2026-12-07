#pragma once

#include <Arduino.h>
#include <TFT_eSPI.h>
#include "shared_val.hpp"
#include "screen.hpp"
#include "BilinearInterpolation.h"
#include "color_map.hpp"
#include "din_fonts.hpp"
#include <math.h>

// ================= 融合配置参数 =================
// 融合区域尺寸（224x224，与底部 224x16 状态栏、右侧 96x240 仪表栏完全互不重叠，0 闪烁）
#define FUSION_W 224
#define FUSION_H 224

// 摄像头源分辨率
#define CAM_SRC_W 320
#define CAM_SRC_H 240

// 融合区域在屏幕上的位置 (横屏 rotation 1 下 x=0..223, y=0..239)
#define FUSION_X 0
#define FUSION_Y 0

// ================= 融合状态 =================
extern bool enable_fusion;       // 是否启用融合（定义在 shared_val.hpp）
bool fusion_initialized = false; // 是否已初始化

// 热成像缓冲区（用于融合）
uint16_t *thermal_buffer = nullptr;

// 融合用 Sprite (240x224)
TFT_eSprite fusion_spr = TFT_eSprite(&tft);

// ================= RGB565 混合算法 =================
// alpha: 0-255, 0=全背景, 255=全前景
inline uint16_t alpha_blend(uint16_t fg, uint16_t bg, uint8_t alpha) {
    // 1. 还原大小端
    fg = (fg << 8) | (fg >> 8);
    bg = (bg << 8) | (bg >> 8);

    // 2. 提取分量
    uint16_t fg_r = (fg >> 11) & 0x1F;
    uint16_t fg_g = (fg >> 5) & 0x3F;
    uint16_t fg_b = fg & 0x1F;

    uint16_t bg_r = (bg >> 11) & 0x1F;
    uint16_t bg_g = (bg >> 5) & 0x3F;
    uint16_t bg_b = bg & 0x1F;

    // 3. 混合
    uint8_t inv_alpha = 255 - alpha;
    uint16_t r = (fg_r * alpha + bg_r * inv_alpha) >> 8;
    uint16_t g = (fg_g * alpha + bg_g * inv_alpha) >> 8;
    uint16_t b = (fg_b * alpha + bg_b * inv_alpha) >> 8;

    // 4. 组合并再次交换
    uint16_t result = (r << 11) | (g << 5) | b;
    return (result << 8) | (result >> 8);
}

// ================= 初始化融合功能 =================
void fusion_init() {
    if (fusion_initialized) return;

    // 确保在默认旋转状态下创建 Sprite
    tft.setRotation(0);
    
    Serial.printf("[Fusion] Initializing... PSRAM found: %d\n", psramFound());

    // 检查 PSRAM 是否可用
    if (psramFound()) {
        thermal_buffer = (uint16_t *)heap_caps_malloc(FUSION_W * FUSION_H * sizeof(uint16_t), MALLOC_CAP_SPIRAM);
    } else {
        thermal_buffer = (uint16_t *)malloc(FUSION_W * FUSION_H * sizeof(uint16_t));
    }

    if (thermal_buffer == nullptr) {
        Serial.println("[Fusion] Failed to allocate thermal buffer!");
        enable_fusion = false;
        fusion_initialized = false;
        return;
    }
    Serial.printf("[Fusion] Thermal buffer allocated: %d bytes (%dx%d)\n", 
                  FUSION_W * FUSION_H * sizeof(uint16_t), FUSION_W, FUSION_H);

    // 创建融合 Sprite (224x224) 并预加载 DIN 15px 抗锯齿字体
    fusion_spr.setColorDepth(16);
    fusion_spr.createSprite(FUSION_W, FUSION_H);
    fusion_spr.loadFont(font_din_15);
    if (fusion_spr.getPointer() == nullptr) {
        Serial.println("[Fusion] Failed to create sprite!");
        enable_fusion = false;
        fusion_initialized = false;
        return;
    }
    Serial.println("[Fusion] Sprite created successfully");

    // 默认开启融合（如果有 PSRAM）
    if (psramFound()) {
        enable_fusion = true;
        Serial.println("[Fusion] Enabled (PSRAM available)");
    } else {
        enable_fusion = false;
        Serial.println("[Fusion] Disabled (no PSRAM)");
    }

    fusion_initialized = true;
    Serial.println("[Fusion] Initialization complete");
}

// ================= 释放融合资源 =================
void fusion_deinit() {
    if (thermal_buffer != nullptr) {
        free(thermal_buffer);
        thermal_buffer = nullptr;
    }
    fusion_spr.deleteSprite();
    fusion_initialized = false;
    enable_fusion = false;
}

// ================= 将热成像数据渲染到缓冲区 =================
// 注意：sprite 是 224x240 (rotation 0)，推送到 (16, 0) 后对应横屏 rotation 1 的 (0..239, 0..223)
void render_thermal_to_buffer() {
    if (thermal_buffer == nullptr) return;

    int value = 0;
    uint16_t color = 0;
    uint16_t* pBuf = thermal_buffer;

    // 若启用双三次插值，先做 X 轴 Pass 1 (30x28 -> 240x28)
    if (use_bicubic) {
        bicubic_prepare_x(draw_pixel);
    }

    // sprite 是 224x224，居中截取 240 中的 224 (偏移 +8)
    for (int sprite_y = 0; sprite_y < FUSION_H; sprite_y++) {
        int therm_x = sprite_y + 8;
        for (int sprite_x = 0; sprite_x < FUSION_W; sprite_x++) {
            int therm_y = 223 - sprite_x;

            if (use_bicubic) {
                value = bicubic_sample_y(therm_x, therm_y);
            } else {
                value = bio_linear_interpolation(therm_x, therm_y, draw_pixel);
            }

            if (value < 0) value = 0;
            if (value > 179) value = 179;

            color = colormap[value];
            color = (color >> 8) | (color << 8);
            *pBuf++ = color;
        }
    }
}

// ================= 仿射变换融合函数 =================
// 使用全局参数: align_tx, align_ty, align_sx, align_sy, align_ang
void apply_affine_fusion(uint16_t* cam_data) {
    if (!enable_fusion || cam_data == nullptr) return;
    if (thermal_buffer == nullptr) return;

    uint16_t* pSpriteBuffer = (uint16_t*)fusion_spr.getPointer();
    if (!pSpriteBuffer) return;

    // --- 1. 预计算逆变换矩阵 ---
    float rad = -align_ang * PI / 180.0f;
    float cos_a = cos(rad);
    float sin_a = sin(rad);
    
    float inv_sx = (align_sx != 0) ? (1.0f / align_sx) : 1.0f;
    float inv_sy = (align_sy != 0) ? (1.0f / align_sy) : 1.0f;

    // sprite 中心 (224x240)
    float dst_cx = FUSION_W / 2.0f;  // 112
    float dst_cy = FUSION_H / 2.0f;  // 120
    
    // 摄像头中心 (320x240)
    float src_cx = CAM_SRC_W / 2.0f;  // 160
    float src_cy = CAM_SRC_H / 2.0f;  // 120

    float m00 = cos_a * inv_sx;
    float m01 = sin_a * inv_sx;
    float m10 = -sin_a * inv_sy;
    float m11 = cos_a * inv_sy;

    float dx0 = 0.0f - dst_cx - align_tx;
    float dy0 = 0.0f - dst_cy - align_ty;
    
    float start_u = dx0 * m00 + dy0 * m01 + src_cx;
    float start_v = dx0 * m10 + dy0 * m11 + src_cy;

    // --- 2. 逐行扫描渲染 (Q16 定点数增量，零 floorf() 开销，带 8px 边界羽化) ---
    const int32_t m00_fp = (int32_t)(m00 * 65536.0f);
    const int32_t m01_fp = (int32_t)(m01 * 65536.0f);
    const int32_t m10_fp = (int32_t)(m10 * 65536.0f);
    const int32_t m11_fp = (int32_t)(m11 * 65536.0f);
    int32_t row_u_fp = (int32_t)(start_u * 65536.0f);
    int32_t row_v_fp = (int32_t)(start_v * 65536.0f);

    for (int y = 0; y < FUSION_H; y++) {
        int32_t u_fp = row_u_fp;
        int32_t v_fp = row_v_fp;
        
        uint16_t* pSpriteLine = pSpriteBuffer + y * FUSION_W;
        uint16_t* pThermLine = thermal_buffer + y * FUSION_W;

        for (int x = 0; x < FUSION_W; x++) {
            int u = u_fp >> 16;
            int v = v_fp >> 16;

            if ((unsigned)u < CAM_SRC_W && (unsigned)v < CAM_SRC_H) {
                uint16_t cam_pixel = cam_data[v * CAM_SRC_W + u];
                uint16_t therm_pixel = *pThermLine;

                int edge_u = (u < (CAM_SRC_W - 1 - u)) ? u : (CAM_SRC_W - 1 - u);
                int edge_v = (v < (CAM_SRC_H - 1 - v)) ? v : (CAM_SRC_H - 1 - v);
                int edge_min = (edge_u < edge_v) ? edge_u : edge_v;
                uint8_t eff_alpha = fusion_alpha;
                if (edge_min < 8) {
                    eff_alpha = (uint8_t)(((uint16_t)fusion_alpha * (edge_min + 1)) >> 3);
                }

                *pSpriteLine = alpha_blend(cam_pixel, therm_pixel, eff_alpha);
            } else {
                *pSpriteLine = *pThermLine;
            }

            u_fp += m00_fp;
            v_fp += m10_fp;
            pSpriteLine++;
            pThermLine++;
        }
        row_u_fp += m01_fp;
        row_v_fp += m11_fp;
    }
}

// 从大端 RGB565 提取快速亮度 (0..125)
static inline int rgb565_be_luma(uint16_t raw_be) {
    uint16_t p = (raw_be << 8) | (raw_be >> 8);
    return ((p >> 11) & 0x1F) + ((p >> 5) & 0x3F) + (p & 0x1F);
}

// 类 FLIR MSX 边缘浮雕叠加：在纯热成像色彩上叠加可见光高频明暗轮廓
static inline uint16_t msx_emboss_pixel(uint16_t therm_be, int delta) {
    uint16_t t = (therm_be << 8) | (therm_be >> 8);
    int r = (t >> 11) & 0x1F;
    int g = (t >> 5) & 0x3F;
    int b = t & 0x1F;

    int dr = delta >> 1;
    int dg = delta;
    int db = delta >> 1;

    r += dr; if (r < 0) r = 0; else if (r > 31) r = 31;
    g += dg; if (g < 0) g = 0; else if (g > 63) g = 63;
    b += db; if (b < 0) b = 0; else if (b > 31) b = 31;

    uint16_t res = (uint16_t)((r << 11) | (g << 5) | b);
    return (res << 8) | (res >> 8);
}

// ================= 类 FLIR MSX 边缘浮雕融合函数 =================
void apply_msx_fusion(uint16_t* cam_data) {
    if (cam_data == nullptr || thermal_buffer == nullptr) return;

    uint16_t* pSpriteBuffer = (uint16_t*)fusion_spr.getPointer();
    if (!pSpriteBuffer) return;

    float rad = -align_ang * PI / 180.0f;
    float cos_a = cos(rad);
    float sin_a = sin(rad);
    float inv_sx = (align_sx != 0) ? (1.0f / align_sx) : 1.0f;
    float inv_sy = (align_sy != 0) ? (1.0f / align_sy) : 1.0f;

    float dst_cx = FUSION_W / 2.0f;
    float dst_cy = FUSION_H / 2.0f;
    float src_cx = CAM_SRC_W / 2.0f;
    float src_cy = CAM_SRC_H / 2.0f;

    float m00 = cos_a * inv_sx;
    float m01 = sin_a * inv_sx;
    float m10 = -sin_a * inv_sy;
    float m11 = cos_a * inv_sy;

    float dx0 = 0.0f - dst_cx - align_tx;
    float dy0 = 0.0f - dst_cy - align_ty;
    float start_u = dx0 * m00 + dy0 * m01 + src_cx;
    float start_v = dx0 * m10 + dy0 * m11 + src_cy;

    const int32_t m00_fp = (int32_t)(m00 * 65536.0f);
    const int32_t m01_fp = (int32_t)(m01 * 65536.0f);
    const int32_t m10_fp = (int32_t)(m10 * 65536.0f);
    const int32_t m11_fp = (int32_t)(m11 * 65536.0f);
    int32_t row_u_fp = (int32_t)(start_u * 65536.0f);
    int32_t row_v_fp = (int32_t)(start_v * 65536.0f);

    const int gain = (int)msx_gain;
    const int deadzone = 14; // 抬高死区 + 对称差分，彻底滤除 OV7670 暗部单像素雪花噪点

    for (int y = 0; y < FUSION_H; y++) {
        int32_t u_fp = row_u_fp;
        int32_t v_fp = row_v_fp;

        uint16_t* pSpriteLine = pSpriteBuffer + y * FUSION_W;
        uint16_t* pThermLine  = thermal_buffer + y * FUSION_W;

        for (int x = 0; x < FUSION_W; x++) {
            int u = u_fp >> 16;
            int v = v_fp >> 16;

            uint16_t therm_pixel = *pThermLine;
            if ((unsigned)(u - 1) < (CAM_SRC_W - 2) && (unsigned)(v - 1) < (CAM_SRC_H - 2)) {
                int idx = v * CAM_SRC_W + u;
                // 对称中心差分 (L_left - L_right) + (L_up - L_down)：不引入中心单点噪点，天然去雪花
                int gx = rgb565_be_luma(cam_data[idx - 1]) - rgb565_be_luma(cam_data[idx + 1]);
                int gy = rgb565_be_luma(cam_data[idx - CAM_SRC_W]) - rgb565_be_luma(cam_data[idx + CAM_SRC_W]);
                int edge = gx + gy;

                if (edge > deadzone) {
                    int delta = ((edge - deadzone) * gain) >> 2;
                    if (delta > 26) delta = 26;
                    *pSpriteLine = msx_emboss_pixel(therm_pixel, delta);
                } else if (edge < -deadzone) {
                    int delta = ((edge + deadzone) * gain) >> 2;
                    if (delta < -26) delta = -26;
                    *pSpriteLine = msx_emboss_pixel(therm_pixel, delta);
                } else {
                    *pSpriteLine = therm_pixel;
                }
            } else {
                *pSpriteLine = therm_pixel;
            }

            u_fp += m00_fp;
            v_fp += m10_fp;
            pSpriteLine++;
            pThermLine++;
        }
        row_u_fp += m01_fp;
        row_v_fp += m11_fp;
    }
}

// 在 fusion_spr (rotation 1 下推送到 0,0) 上直接绘制无闪烁准星、中心温度标签与最高温标记
inline void draw_reticles_on_fusion_sprite(int cen_lx, int cen_ly, float cen_temp, int max_lx, int max_ly, bool show_cursor, bool show_max_marker) {
    if (!show_cursor) return;

    // 1. 中空中心十字准星 (rotation 1 下 1:1 坐标)
    int csx = cen_lx;
    int csy = cen_ly;
    if (csx >= 10 && csx < FUSION_W - 10 && csy >= 10 && csy < FUSION_H - 10) {
        // 黑色描边防亮底看不清
        fusion_spr.drawFastVLine(csx, csy - 8, 5, TFT_BLACK);
        fusion_spr.drawFastVLine(csx, csy + 4, 5, TFT_BLACK);
        fusion_spr.drawFastHLine(csx - 8, csy, 5, TFT_BLACK);
        fusion_spr.drawFastHLine(csx + 4, csy, 5, TFT_BLACK);

        fusion_spr.drawFastVLine(csx - 1, csy - 8, 5, TFT_BLACK);
        fusion_spr.drawFastVLine(csx + 1, csy - 8, 5, TFT_BLACK);
        fusion_spr.drawFastVLine(csx - 1, csy + 4, 5, TFT_BLACK);
        fusion_spr.drawFastVLine(csx + 1, csy + 4, 5, TFT_BLACK);
        fusion_spr.drawFastHLine(csx - 8, csy - 1, 5, TFT_BLACK);
        fusion_spr.drawFastHLine(csx - 8, csy + 1, 5, TFT_BLACK);
        fusion_spr.drawFastHLine(csx + 4, csy - 1, 5, TFT_BLACK);
        fusion_spr.drawFastHLine(csx + 4, csy + 1, 5, TFT_BLACK);

        // 白色主体
        fusion_spr.drawFastVLine(csx, csy - 7, 4, TFT_WHITE);
        fusion_spr.drawFastVLine(csx, csy + 4, 4, TFT_WHITE);
        fusion_spr.drawFastHLine(csx - 7, csy, 4, TFT_WHITE);
        fusion_spr.drawFastHLine(csx + 4, csy, 4, TFT_WHITE);

        // 在中心十字右上方常驻显示 DIN 15px 抗锯齿中心点温度（带真 ° 符号，户外清晰）
        char tbuf[16];
        snprintf(tbuf, sizeof(tbuf), "%.1f\xC2\xB0", cen_temp);
        int tw = fusion_spr.textWidth(tbuf) + 10;
        int th = 19;
        int tx = csx + 10;
        int ty = csy - th - 2;
        if (tx + tw > FUSION_W - 2) tx = csx - tw - 10;
        if (ty < 2) ty = csy + 8;
        fusion_spr.fillRoundRect(tx, ty, tw, th, 3, tft.color565(12, 18, 32));
        fusion_spr.drawRoundRect(tx, ty, tw, th, 3, tft.color565(250, 204, 21));
        fusion_spr.setTextDatum(MC_DATUM);
        fusion_spr.setTextColor(TFT_WHITE, tft.color565(12, 18, 32), true);
        fusion_spr.drawString(tbuf, tx + tw / 2, ty + th / 2 + 1);
    }

    // 2. 最高温点红白圆环标记（仅在存在明显热点时显示）
    if (show_max_marker) {
        int msx = max_lx;
        int msy = max_ly;
        if (msx >= 6 && msx < FUSION_W - 6 && msy >= 6 && msy < FUSION_H - 6) {
            fusion_spr.drawCircle(msx, msy, 5, TFT_WHITE);
            fusion_spr.drawCircle(msx, msy, 4, TFT_RED);
            fusion_spr.drawPixel(msx, msy, TFT_WHITE);
        }
    }
}

// ================= 合成并推送到屏幕 =================
// 无论是否开启双光融合，都统一走 fusion_spr 在 rotation(1) 下推送，保持与原版方向一致
void composite_and_push_fusion(uint16_t* cam_rgb_data, uint8_t cur_mode, int cen_lx, int cen_ly, float cen_temp, int max_lx, int max_ly, bool show_cursor, bool show_max_marker) {
    if (!fusion_initialized) {
        return;
    }

    // 1. 将热成像渲染到缓冲区（支持双三次/双线性）
    render_thermal_to_buffer();

    // 2. 按单帧快照 cur_mode 选择融合算法 (0=Alpha融合, 1=MSX边缘浮雕, 2=纯热成像)
    if (cam_rgb_data != nullptr && cur_mode == 1) {
        apply_msx_fusion(cam_rgb_data);
    } else if (cam_rgb_data != nullptr && cur_mode == 0) {
        apply_affine_fusion(cam_rgb_data);
    } else {
        fusion_spr.pushImage(0, 0, FUSION_W, FUSION_H, thermal_buffer);
    }

    // 4. 在 Sprite 内直接绘制无闪烁准星与中心温度
    draw_reticles_on_fusion_sprite(cen_lx, cen_ly, cen_temp, max_lx, max_ly, show_cursor, show_max_marker);

    // 5. 在横屏 rotation(1) 下推送到 (0, 0)，占据 x=0..223, y=0..223
    tft.setRotation(1);
    fusion_spr.pushSprite(FUSION_X, FUSION_Y);
}

// ================= 简单的融合开关 =================
void fusion_set_enabled(bool enabled) {
    enable_fusion = enabled;
    Serial.printf("Fusion %s\n", enabled ? "enabled" : "disabled");
}

bool fusion_is_enabled() {
    return enable_fusion;
}

// ================= 切换融合状态 =================
void fusion_toggle() {
    fusion_set_enabled(!enable_fusion);
}
