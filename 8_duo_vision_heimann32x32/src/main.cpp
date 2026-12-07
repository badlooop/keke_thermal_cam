#include <Arduino.h>
#include <EEPROM.h>
#include <MD5Builder.h>
#include "communicate.hpp"
#include "screen.hpp"
#include "shared_val.hpp"
#include "draw.hpp"
#include "bat.hpp"
#include "button.hpp"
#include "cal.h"
#include "probe/heimann_driver.hpp"
#include "camera.hpp"
#include "file_system.hpp"
#include "fusion.hpp"

void setup1(){
  while (config_loaded == false){delay(10);}
  sensor_power_on();
  sensor_init();
  prob_status = PROB_READY;
  flag_sensor_ok = true;
}

void loop1(){
  sensor_loop();
}

// 定义任务句柄
TaskHandle_t Task1;
void vTaskCore0(void * pvParameters){
  setup1();
  for(;;){
    loop1();
  }
}

void setup() {
  serial_start();

  EEPROM.begin(512);  // 初始化 EEPROM
  color_reverse = EEPROM.read(0) != 0; // 非零值转换为 true，零值转换为 false
  
  // 初始化双线性 + 双三次插值查找表与默认色盘
  bilinear_init();
  build_palette(0);

  // 在 Core 0 上创建任务
  xTaskCreatePinnedToCore(
                    vTaskCore0,   /* 任务函数 */
                    "vTaskCore0",     /* 任务名称 */
                    20000,       /* 堆栈大小 - 增加到 20KB 防止栈溢出 */
                    NULL,        /* 参数 */
                    1,           /* 优先级 */
                    &Task1,      /* 任务句柄 */
                    0);          /* 指定核心: 0 */
  bat_init();
  button_init();
  sensor_power_on();
  screen_init();
  camera_init();
  fsInit();
  readCalFile();
  load_align_params();
  camera_apply_flip();
  // 初始化双光融合功能（需要在 load_align_params 之后，以 PSRAM 检测为准）
  fusion_init();
  // 预初始化摄像头缓冲区，确保融合功能可以正常工作
  if (camera_ok) {
    init_rgb_buffer();
    // 调用一次 camera_loop 来确保缓冲区准备好
    camera_loop();
  }
  config_loaded = true;
  camera_calibrate(); // 直接标记就绪，跳过原版第二张开机图和 2 秒死等
  while (flag_sensor_ok==false) {preparing_loop();delay(5);}
  tft.fillScreen(TFT_BLACK);
  screen_loop();
}

void loop() {
  serial_loop();
  bat_loop();
  screen_loop();      // 渲染屏幕
  button_loop();
}