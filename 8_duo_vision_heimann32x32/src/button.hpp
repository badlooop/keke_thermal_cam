#pragma once

#include <Arduino.h>
#include "shared_val.hpp"
#include "color_map.hpp"

#define BUTTON_PIN 0
#define BTN_LONG_PUSH_T 800
#define BTN_MULTI_CLICK_GAP 420
#define BTN_DEBOUNCE_MS 20
#define BUTTON_TRIG_LEVEL LOW

// 短按 1 次：定格 / 恢复画面 (HOLD)
void func_button_single_click() {
    flag_in_photo_mode = !flag_in_photo_mode;
    Serial.printf("[Button] 1x Click -> HOLD: %s\n", flag_in_photo_mode ? "ON (Paused)" : "OFF (Running)");
}

// 双击 2 次：循环切换 MSX 边缘融合 -> IR ONLY 纯热成像 -> FUSION 半透明融合
void func_button_double_click() {
    display_mode = (display_mode + 1) % 3;
    enable_fusion = (display_mode != 2);
    const char* names[] = {"FUSION", "MSX", "IR ONLY"};
    Serial.printf("[Button] 2x Click -> Mode: %s (%d)\n", names[display_mode], display_mode);
}

// 三击 3 次：切换伪彩色盘 (B-R / IRON / WHOT)
void func_button_triple_click() {
    next_palette();
    Serial.printf("[Button] 3x Click -> Palette: %s\n", get_palette_name());
}

// 长按 (>= 0.8s)：切换 双三次插值 / 双线性插值
void func_button_long_pushed() {
    use_bicubic = !use_bicubic;
    Serial.printf("[Button] Long Press -> Interp: %s\n", use_bicubic ? "BICUBIC" : "BILINEAR");
}

void button_poll_once() {
    static bool last_raw = false;
    static bool pressed = false;
    static unsigned long last_change_ms = 0;
    static unsigned long press_start_ms = 0;
    static unsigned long last_release_ms = 0;
    static bool long_fired = false;
    static uint8_t click_count = 0;

    unsigned long now = millis();
    bool raw = (digitalRead(BUTTON_PIN) == BUTTON_TRIG_LEVEL);

    if (raw != last_raw) {
        last_raw = raw;
        last_change_ms = now;
    }

    if ((now - last_change_ms) >= BTN_DEBOUNCE_MS) {
        if (raw && !pressed) {
            pressed = true;
            press_start_ms = now;
            long_fired = false;
        } else if (raw && pressed) {
            if (!long_fired && (now - press_start_ms >= BTN_LONG_PUSH_T)) {
                long_fired = true;
                click_count = 0;
                func_button_long_pushed();
            }
        } else if (!raw && pressed) {
            pressed = false;
            if (!long_fired) {
                click_count++;
                last_release_ms = now;
            }
        }
    }

    if (!pressed && click_count > 0 && (now - last_release_ms >= BTN_MULTI_CLICK_GAP)) {
        uint8_t n = click_count;
        click_count = 0;
        if (n == 1) {
            func_button_single_click();
        } else if (n == 2) {
            func_button_double_click();
        } else {
            func_button_triple_click();
        }
    }
}

// 独立 100Hz (10ms) FreeRTOS 按键采样任务，彻底不受屏幕渲染耗时阻塞
static void button_task(void* pvParameters) {
    for (;;) {
        button_poll_once();
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

void button_init() {
    pinMode(BUTTON_PIN, INPUT_PULLUP);
    static bool task_started = false;
    if (!task_started) {
        task_started = true;
        xTaskCreatePinnedToCore(button_task, "btn_task", 2048, NULL, 2, NULL, 1);
    }
}

// 保持兼容空壳（实际采样已由 100Hz 后台任务完成）
void button_loop() {}
