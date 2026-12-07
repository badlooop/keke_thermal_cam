#ifndef BAT_H
#define BAT_H

#include <Arduino.h>
#include "shared_val.hpp"

#define BAT_ADC 32
float bat_v = 0.0f;

// 实测硬件分压: BAT --[680K]-- ADC(IO32) --[300K]-- GND (实测 mV=1263 -> 4.13V)
static float bat_div_coef = (680.0f + 300.0f) / 300.0f;

inline int map_float_to_int(float value, float in_min, float in_max, int out_min, int out_max) {
    return (int)((value - in_min) * (out_max - out_min) / (in_max - in_min) + out_min);
}

inline int map_voltage_to_percentage(float voltage) {
    int pct = map_float_to_int(voltage, 3.40f, 4.18f, 0, 100);
    return constrain(pct, 0, 100);
}

float get_bat_v() {
    uint32_t mv_sum = 0;
    for (int i = 0; i < 8; i++) {
        mv_sum += analogReadMilliVolts(BAT_ADC);
    }
    float mv = (float)mv_sum / 8.0f;
    bat_v = (mv / 1000.0f) * bat_div_coef;
    return bat_v;
}

int get_bat_percent() {
    float voltage = get_bat_v();
    return map_voltage_to_percentage(voltage);
}

void bat_print_debug() {
    int raw = analogRead(BAT_ADC);
    uint32_t mv = analogReadMilliVolts(BAT_ADC);
    float v_300_680 = (mv / 1000.0f) * ((300.0f + 680.0f) / 680.0f);
    float v_680_300 = (mv / 1000.0f) * ((680.0f + 300.0f) / 300.0f);
    Serial.printf("[BAT] GPIO%d raw=%d, mV=%u, V(300K/680K)=%.2fV, V(680K/300K)=%.2fV, pct=%d%%\n",
                  BAT_ADC, raw, (unsigned int)mv, v_300_680, v_680_300, vbat_percent);
}

void bat_init() {
    pinMode(BAT_ADC, INPUT);
    analogSetPinAttenuation(BAT_ADC, ADC_11db);
    vbat_percent = get_bat_percent();
    bat_print_debug();
}

void bat_loop() {
    static unsigned long lastMillis = 0;
    static const long xWait = 3000;
    if (millis() - lastMillis >= xWait) {
        vbat_percent = get_bat_percent();
        lastMillis = millis();
    }
}

#endif
