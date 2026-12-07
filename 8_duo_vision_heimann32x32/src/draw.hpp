#ifndef DWAR_H
#define DWAR_H

#include <Arduino.h>
#include "screen.hpp"
#include "shared_val.hpp"
#include "probe/heimann_driver.hpp"
#include "BilinearInterpolation.h"
#include "color_map.hpp"
#include "kalman_filter.h"
#include "camera.hpp"
#include "fusion.hpp"


#define PROB_SCALE 8
// Note: draw_pixel is defined in shared_val.hpp
// extern unsigned short draw_pixel[PIXEL_PER_COLUMN][PIXEL_PER_ROW];
int R_colour, G_colour, B_colour; 
float ft_point; // 屏幕光标点的温度值
const int biox = 30;
const int bioy = 28;
const int lines = 3;  // 一次渲染多少行的像素
uint16_t  lineBuffer[biox * PROB_SCALE * lines]; // Toggle buffer for lines
uint16_t  dmaBuffer1[biox * PROB_SCALE * lines]; // Toggle buffer for lines
uint16_t  dmaBuffer2[biox * PROB_SCALE * lines]; // Toggle buffer for lines
uint16_t* dmaBufferPtr = dmaBuffer1;
bool dmaBufferSel = 0;
unsigned short max_posx = 0;
unsigned short max_posy = 0;
KalmanDK kalman_matrix[32][32];  // 1024 个滤波器
KalmanDK kfp_diff;              // 用于过滤温度差的卡尔曼滤波器
bool kalman_matrix_inited = false;
inline float temp_cal(float input){
   if (input > calibrate0_start && input < calibrate0_end){
      return calibrate0_weight * input + calibrate0_bias;
   }else if (input > calibrate1_start && input < calibrate1_end){
      return calibrate1_weight * input + calibrate1_bias;
   }else{
      return input;
   }
}

// 绘制十字
inline void draw_cross(int x, int y, int len, bool widther = false){
   
   tft.drawLine(x - len/2, y, x + len/2, y, tft.color565(255, 255, 255));
   tft.drawLine(x, y-len/2, x, y+len/2,  tft.color565(255, 255, 255));
   if (widther){
      tft.drawLine(x - len/2, y+1, x + len/2, y+1, tft.color565(255, 255, 255));
      tft.drawLine(x+1, y-len/2, x+1, y+len/2,  tft.color565(255, 255, 255));
      tft.drawLine(x - len/2, y-1, x + len/2, y-1, tft.color565(255, 255, 255));
      tft.drawLine(x-1, y-len/2, x-1, y+len/2,  tft.color565(255, 255, 255));

      tft.drawLine(x - len/4, y+1, x + len/4, y-1, tft.color565(255, 0, 0));
      tft.drawLine(x+1, y-len/4, x+1, y+len/4,  tft.color565(255, 0, 0));
      tft.drawLine(x - len/4, y-1, x + len/4, y-1, tft.color565(255, 0, 0));
      tft.drawLine(x-1, y-len/4, x-1, y+len/4,  tft.color565(255, 0, 0));
   }

   tft.drawLine(x - len/4, y, x + len/4, y, tft.color565(0, 0, 0));
   tft.drawLine(x, y-len/4, x, y+len/4,  tft.color565(0, 0, 0));
}


// 点测温功能
inline void show_local_temp(float num, int x, int y, int cursor_size){
   tft.setRotation(1);
   draw_cross(x, y, 8);
   static short temp_xy;
   static int shift_x, shift_y;
   if (x<140){shift_x=10;} else {shift_x=-60;}
   if (y<120){shift_y=10;} else {shift_y=-20;}
   tft.setTextSize(cursor_size);
   tft.setCursor(x+shift_x, y+shift_y);
   tft.printf("%.2f", num);
}  

// 点测温功能
inline void show_local_temp(float num, int x, int y){
   show_local_temp(num, x, y, 2);
}  

// 判断应该在什么时候渲染光标（光标位置在当前渲染行数-40行的时候）
// 这么做是为了让光标别闪
inline void insert_temp_cursor(int y){
   static int trig_line;
   tft.setRotation(1);
   trig_line = test_point[0] + 80;
   if (trig_line>215){trig_line = 215;}
   if (y==trig_line){
      if (flag_show_cursor==true) {show_local_temp(ft_point, test_point[0], test_point[1]);}
   }
   tft.setRotation(2);
}


// 判断应该在什么时候渲染光标（光标位置在当前渲染行数-40行的时候）
// 这么做是为了让光标别闪
inline void insert_max_cursor(int y){
   static short trig_line;
   tft.setRotation(1);
   trig_line = (256 - max_posx) + 30;
   if (trig_line>255){trig_line = 255;}
   else if (trig_line<0){trig_line = 0;}
   if (y==trig_line){
      if (flag_show_cursor==true) {
         draw_cross(max_posx, max_posy, 10, true);
      }
   }
   tft.setRotation(2);
}

inline void draw_float_num(int x, int y, float num){
      // 定义两个字符串来存储小数点前后的部分
  char integerPart[5];
  char fractionalPart[5];
    // 使用 sprintf 格式化字符串
  sprintf(integerPart, "%d", (int)num); // 获取整数部分
  sprintf(fractionalPart, "%02d", (int)((num - (int)num) * 100)); // 获取小数部分
    tft.setCursor(x, y);
    tft.printf("%s.", integerPart);
    tft.setCursor(x+10, y+15);
    tft.printf("%s", fractionalPart);
}

inline void draw_percent_num(int x, int y, uint8_t num){
      // 定义两个字符串来存储小数点前后的部分
    tft.setCursor(x, y);
    tft.printf("%d%% ", num);

}


void draw(){
      static int value;
      static int now_y = 0;

      if(use_upsample){
      tft.setRotation(2);
      // 只渲染 240x224 区域 (30*8 x 28*8)
      for(int y=0; y<28 * PROB_SCALE; y++){ 
         for(int x=0; x<30 * PROB_SCALE; x++){
            value = bio_linear_interpolation(x, y, draw_pixel);
            lineBuffer[x] = colormap[value];
         }
         // 使用普通的 pushImage 代替 DMA
         tft.pushImage(0, y, biox*PROB_SCALE, 1, lineBuffer);
         insert_temp_cursor(y);
         insert_max_cursor(y);
      }
      tft.setRotation(0);
   }else{
    static uint16_t c565;
    tft.setRotation(2);
    // 只渲染 30x28 区域
    for (int i = 0 ; i < 30 ; i++){
    for (int j = 0; j < 28; j++){
         c565 = colormap[(int)draw_pixel[i][j]];
         tft.fillRect(i*PROB_SCALE, j*PROB_SCALE, PROB_SCALE, PROB_SCALE, c565);  
    }
    }
   }
   tft.setRotation(0);
}

// ================= 无闪烁 UI Sprite (右侧 96x240 + 底部 224x16) =================
TFT_eSprite sidebar_spr = TFT_eSprite(&tft);
TFT_eSprite bottom_spr  = TFT_eSprite(&tft);
bool ui_sprites_inited  = false;
float ui_fps            = 0.0f;
float ui_last_tmax      = 0.0f;
float ui_last_tmin      = 0.0f;

inline void init_ui_sprites() {
   if (ui_sprites_inited) return;
   sidebar_spr.setColorDepth(16);
   sidebar_spr.createSprite(96, 240);
   bottom_spr.setColorDepth(16);
   bottom_spr.createSprite(224, 16);
   ui_sprites_inited = true;
}

// 绘制右侧 96x240 户外大字仪表栏（Bahnschrift DIN 抗锯齿平滑字体 + 真 ° 符号）
inline void draw_ui_sidebar(float t_max, float t_min, int bat_pct, bool fusion_on, uint8_t cur_mode, bool paused) {
   init_ui_sprites();
   const uint16_t BG_DARK   = tft.color565(12, 18, 32);
   const uint16_t BORDER_C  = tft.color565(51, 65, 85);
   const uint16_t PILL_BG   = tft.color565(30, 41, 59);
   const uint16_t TXT_MUTED = tft.color565(148, 163, 184);
   const uint16_t RED_HOT   = tft.color565(255, 90, 90);
   const uint16_t BLUE_COLD = tft.color565(96, 175, 255);
   const uint16_t CYAN_ACC  = tft.color565(56, 189, 248);
   const uint16_t GREEN_BAT = (bat_pct > 25) ? tft.color565(34, 197, 94) : tft.color565(239, 68, 68);
   const uint16_t AMBER_HLD = tft.color565(234, 179, 8);

   sidebar_spr.fillSprite(BG_DARK);
   sidebar_spr.drawFastVLine(0, 0, 240, BORDER_C);

   char buf[20];

   // 1. 顶部电池图标
   int pct = constrain(bat_pct, 0, 100);
   sidebar_spr.drawRect(8, 6, 26, 12, TXT_MUTED);
   sidebar_spr.fillRect(34, 9, 3, 6, TXT_MUTED);
   int fill_w = (22 * pct) / 100;
   if (fill_w > 0) sidebar_spr.fillRect(10, 8, fill_w, 8, GREEN_BAT);

   // 2. 加宽竖向动态色标尺 (22x94 px, y=86..180)
   const int bar_x = 10, bar_y = 86, bar_w = 22, bar_h = 94;
   for (int i = 0; i < bar_h; i++) {
      int idx = 179 - (i * 179) / (bar_h - 1);
      sidebar_spr.drawFastHLine(bar_x, bar_y + i, bar_w, colormap[idx]);
   }
   sidebar_spr.drawRect(bar_x - 1, bar_y - 1, bar_w + 2, bar_h + 2, BORDER_C);

   // === 加载 DIN 15px 抗锯齿字体：电量%、模式胶囊、色标刻度 ===
   sidebar_spr.loadFont(font_din_15);

   sidebar_spr.setTextDatum(TR_DATUM);
   sidebar_spr.setTextColor(TFT_WHITE, BG_DARK, true);
   snprintf(buf, sizeof(buf), "%d%%", pct);
   sidebar_spr.drawString(buf, 92, 5);

   if (paused) {
      sidebar_spr.fillRoundRect(6, 23, 84, 19, 4, AMBER_HLD);
      sidebar_spr.setTextColor(TFT_BLACK, AMBER_HLD, true);
      sidebar_spr.setTextDatum(MC_DATUM);
      sidebar_spr.drawString("HOLD", 48, 33);
   } else {
      sidebar_spr.fillRoundRect(6, 23, 84, 19, 4, PILL_BG);
      const char* mode_txt = "IR ONLY";
      uint16_t mode_col = CYAN_ACC;
      if (fusion_on && cur_mode != 2) {
         if (cur_mode == 1) { mode_txt = "MSX"; mode_col = tft.color565(250, 204, 21); }
         else { mode_txt = "FUSION"; mode_col = CYAN_ACC; }
      }
      sidebar_spr.setTextColor(mode_col, PILL_BG, true);
      sidebar_spr.setTextDatum(MC_DATUM);
      sidebar_spr.drawString(mode_txt, 48, 33);
   }

   float t_mid = (t_max + t_min) * 0.5f;
   sidebar_spr.setTextDatum(TR_DATUM);
   sidebar_spr.setTextColor(RED_HOT, BG_DARK, true);
   snprintf(buf, sizeof(buf), "%.0f\xC2\xB0", t_max);
   sidebar_spr.drawString(buf, 91, bar_y - 1);

   sidebar_spr.setTextColor(TFT_WHITE, BG_DARK, true);
   snprintf(buf, sizeof(buf), "%.0f\xC2\xB0", t_mid);
   sidebar_spr.drawString(buf, 91, bar_y + bar_h / 2 - 7);

   sidebar_spr.setTextColor(BLUE_COLD, BG_DARK, true);
   snprintf(buf, sizeof(buf), "%.0f\xC2\xB0", t_min);
   sidebar_spr.drawString(buf, 91, bar_y + bar_h - 14);

   // === 加载 DIN 28px 超大抗锯齿数字：MAX 与 MIN ===
   sidebar_spr.loadFont(font_din_28);

   sidebar_spr.setTextDatum(TC_DATUM);
   sidebar_spr.setTextColor(TFT_WHITE, BG_DARK, true);
   snprintf(buf, sizeof(buf), "%.1f\xC2\xB0", t_max);
   sidebar_spr.drawString(buf, 50, 54);

   snprintf(buf, sizeof(buf), "%.1f\xC2\xB0", t_min);
   sidebar_spr.drawString(buf, 50, 195);

   // === 卸载平滑字体，用极简点阵画小角标 MAX / MIN / 按键提示 ===
   sidebar_spr.unloadFont();
   sidebar_spr.setTextSize(1);
   sidebar_spr.setTextDatum(TL_DATUM);
   sidebar_spr.setTextColor(RED_HOT, BG_DARK);
   sidebar_spr.drawString("MAX", 8, 45, 1);

   sidebar_spr.setTextColor(BLUE_COLD, BG_DARK);
   sidebar_spr.drawString("MIN", 8, 186, 1);

   sidebar_spr.setTextDatum(MC_DATUM);
   sidebar_spr.setTextColor(TXT_MUTED, BG_DARK);
   sidebar_spr.drawString("1:H 2:M 3:P", 48, 233, 1);

   tft.setRotation(1);
   sidebar_spr.pushSprite(224, 0);
}

// 绘制底部 224x16 状态栏
inline void draw_ui_bottom_bar(float t_cen, float fps) {
   init_ui_sprites();
   const uint16_t BG_BAR   = tft.color565(17, 24, 39);
   const uint16_t LINE_TOP = tft.color565(51, 65, 85);
   const uint16_t YELLOW_C = tft.color565(250, 204, 21);
   const uint16_t MUTED_C  = tft.color565(156, 163, 175);
   const uint16_t GREEN_C  = tft.color565(52, 211, 153);

   bottom_spr.fillSprite(BG_BAR);
   bottom_spr.drawFastHLine(0, 0, 224, LINE_TOP);
   bottom_spr.setTextSize(1);

   char buf[24];
   // 左：中心点温度
   bottom_spr.setTextDatum(TL_DATUM);
   bottom_spr.setTextColor(YELLOW_C, BG_BAR);
   snprintf(buf, sizeof(buf), "CEN %.1fC", t_cen);
   bottom_spr.drawString(buf, 5, 5);

   // 中：插值算法 + 当前色盘
   bottom_spr.setTextDatum(TC_DATUM);
   bottom_spr.setTextColor(MUTED_C, BG_BAR);
   snprintf(buf, sizeof(buf), "%s %s", use_bicubic ? "BICUBIC" : "BILIN", get_palette_name());
   bottom_spr.drawString(buf, 126, 5);

   // 右：实时帧率
   bottom_spr.setTextDatum(TR_DATUM);
   bottom_spr.setTextColor(GREEN_C, BG_BAR);
   snprintf(buf, sizeof(buf), "%.0fFPS", fps);
   bottom_spr.drawString(buf, 219, 5);

   tft.setRotation(1);
   bottom_spr.pushSprite(0, 224);
}

bool ui_paused_drawn = false;

// 用来处理画面被暂停时的 UI 状态刷新
void freeze_handeler(){
   if (!ui_paused_drawn) {
      draw_ui_sidebar(ui_last_tmax, ui_last_tmin, vbat_percent, enable_fusion, display_mode, true);
      draw_ui_bottom_bar(ft_point, ui_fps);
      ui_paused_drawn = true;
   }
}


// 探头准备期间的渲染管线
void preparing_loop(){
   tft.setRotation(1);
   static uint8_t last_status = 0xFF;
   const int left_x = 5;
   const int bottom_y = 230;  // 最底部一行
   
   // 只清除底部一行（高度13像素）
   if (prob_status != last_status) {
      tft.fillRect(left_x, bottom_y - 2, 200, 13, TFT_BLACK);
      last_status = prob_status;
   }
   
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
   tft.setTextSize(1);
   tft.setCursor(left_x, bottom_y);
   
   static uint8_t spin = 0;
   const char* spinner = "|/-\\";
   
   if (prob_status == PROB_CONNECTING) {
      // 阶段1: 连接中
      tft.printf("[%c] Connecting...  [ ] [ ]", spinner[spin++ & 3]);
   } 
   else if (prob_status == PROB_INITIALIZING) {
      // 阶段2: 已连接
      tft.printf("[O] Connected(0x%02X) [%c] [ ]", SENSOR_ADDRESS, spinner[spin++ & 3]);
   }
   else if (prob_status == PROB_PREPARING) {
      // 阶段3: 就绪
      tft.printf("[O] Connected(0x%02X) [O] [%c]", SENSOR_ADDRESS, spinner[spin++ & 3]);
   }
   else if (prob_status == PROB_READY) {
      // 阶段4: 全部就绪 (移除 500ms 死等)
      tft.printf("[O] Connected(0x%02X) [O] [O] Ready!", SENSOR_ADDRESS);
   }
   delay(10);
}

// 探头准备期间的渲染管线
void refresh_status(){
   tft.setCursor(20, 200);
   tft.setTextColor(TFT_WHITE, TFT_BLACK, true);
   tft.setTextSize(1);
   tft.fillRect(20, 200, 240, 30, TFT_BLACK); 
   tft.printf("prepering touch panel...");
   delay(10);
}

// 处理tft_espi渲染管线
void screen_loop(){
   static uint8_t count_max_flash = 0;
   static unsigned short diff = 1;  // 初始值避免除零，实际值在锁保护下获取
   if (! kalman_matrix_inited){  // 卡尔曼矩阵初始化
      pix_cp_lock = true;
      KalmanMatrix_Init(kalman_matrix, data_pixel);
      Kalman_Init(&kfp_diff, T_max - T_min + 1, 20);
      pix_cp_lock = false; 
      kalman_matrix_inited = true;
   }
   if(!flag_in_photo_mode){
      unsigned short value;
      // 等待传感器释放锁，然后获取 pix_cp_lock 保护数据访问
      while (prob_lock == true) {delay(5);}
      pix_cp_lock = true;
      // 在锁保护下读取 T_max/T_min 和中心十字对应像素温度，并统一应用 temp_cal 补偿
      float ft_max = temp_cal(float(T_max) / 10.0f - 273.15f);
      float ft_min = temp_cal(float(T_min) / 10.0f - 273.15f);
      static unsigned short diff;
      diff = T_max - T_min + 1;
      int cen_m = constrain((test_point[1] + 8) / PROB_SCALE, 0, 31);
      int cen_n = constrain((223 - test_point[0]) / PROB_SCALE, 0, 31);
      ft_point = temp_cal((float)(data_pixel[cen_m][cen_n]) / 10.0f - 273.15f);
      for (int i = 0; i < 32; i++) {
      for (int j = 0; j < 32; j++) {
         if( flag_use_kalman ){
            value = Kalman_Update(&kalman_matrix[i][j], data_pixel[i][j]);
            diff = Kalman_Update(&kfp_diff, T_max - T_min);
         }else{
            value = data_pixel[i][j];
            diff = T_max - T_min + 1;
         }
         if (value < T_min){
            value = T_min;
         }
         value = (180 * (value - T_min) / (diff));
         if (value >= 180 ) {
            value=179;
         }
         draw_pixel[i][j] = value;
      }
      }
      pix_cp_lock = false;
      while (cmap_loading_lock == true) {delay(1);} // 拷贝温度信息, 并提前映射到色彩空间中
      
      // 计算最高温点坐标（精确轴向映射 + 滞回防抖 + 平滑跟随 + 温差显示阈值）
      static uint8_t lock_m = 15, lock_n = 15;
      static float smooth_mx = 112.0f, smooth_my = 112.0f;
      static bool show_max_marker = false;

      float ft_avg = temp_cal((float)T_avg / 10.0f - 273.15f);
      float hot_delta = ft_max - ft_avg;
      // 温差滞回：高于平均温 3.0C 时显示，低于 2.0C 时隐藏（避免均匀背景乱跳）
      if (!show_max_marker && hot_delta >= 3.0f) {
         show_max_marker = true;
         lock_m = y_max;
         lock_n = x_max;
      } else if (show_max_marker && hot_delta < 2.0f) {
         show_max_marker = false;
      }

      // 滞回防抖：只有新热点比当前锁定点高 0.5C (5 个 0.1K) 以上，或为相邻像素时才切换目标
      int dm = abs((int)y_max - (int)lock_m);
      int dn = abs((int)x_max - (int)lock_n);
      unsigned short locked_temp = data_pixel[lock_m][lock_n];
      if ((dm <= 1 && dn <= 1) || (T_max > locked_temp + 5)) {
         lock_m = y_max;
         lock_n = x_max;
      }

      // 精确映射 draw_pixel[lock_m][lock_n] 到 fusion_spr (224x224)
      int tgt_mx = 219 - ((int)lock_n * PROB_SCALE);
      int tgt_my = ((int)lock_m * PROB_SCALE) - 4;
      if (tgt_mx > 216) tgt_mx = 216; else if (tgt_mx < 8) tgt_mx = 8;
      if (tgt_my > 216) tgt_my = 216; else if (tgt_my < 8) tgt_my = 8;

      // EMA 平滑移动，彻底消除瞬移抖动
      smooth_mx = smooth_mx * 0.72f + (float)tgt_mx * 0.28f;
      smooth_my = smooth_my * 0.72f + (float)tgt_my * 0.28f;
      max_posx = (unsigned short)(smooth_mx + 0.5f);
      max_posy = (unsigned short)(smooth_my + 0.5f);

      // 单帧快照当前显示模式，防止 100Hz 按键任务在渲染中途切换导致状态胶囊闪错字
      uint8_t cur_mode = display_mode;
      bool cur_enable_fusion = (cur_mode != 2) && enable_fusion;

      // 如果启用了融合且有摄像头数据，使用融合渲染；否则同样走 fusion_spr 无闪烁推送纯热成像
      static bool last_fusion_state = false;
      bool fusion_ready = cur_enable_fusion && fusion_initialized && is_buf_init && 
                          rgb_buffer != nullptr && camera_ok && camera_calibrated;
      
      if (fusion_ready != last_fusion_state) {
         Serial.printf("[Fusion] State: enable=%d, mode=%d, init=%d, buf_init=%d, rgb_buf=%p, camera_ok=%d, calibrated=%d\n", 
                       cur_enable_fusion, cur_mode, fusion_initialized, is_buf_init, rgb_buffer, camera_ok, camera_calibrated);
         last_fusion_state = fusion_ready;
      }
      
      if (fusion_ready) {
         camera_loop();
         composite_and_push_fusion((uint16_t*)rgb_buffer, cur_mode, test_point[0], test_point[1], ft_point, max_posx, max_posy, flag_show_cursor, show_max_marker);
      } else if (fusion_initialized) {
         composite_and_push_fusion(nullptr, 2, test_point[0], test_point[1], ft_point, max_posx, max_posy, flag_show_cursor, show_max_marker);
      } else {
         draw();
      }

      // 计算平滑帧率
      static unsigned long last_fps_ms = 0;
      unsigned long now_ms = millis();
      if (last_fps_ms > 0 && now_ms > last_fps_ms) {
         float inst_fps = 1000.0f / (float)(now_ms - last_fps_ms);
         ui_fps = (ui_fps <= 0.1f) ? inst_fps : (ui_fps * 0.8f + inst_fps * 0.2f);
      }
      last_fps_ms = now_ms;
      ui_last_tmax = ft_max;
      ui_last_tmin = ft_min;

      // 侧边栏与底部状态栏按 5Hz (200ms) 或状态变更时立即刷新，大幅降低 SPI 占用、提升主画面帧率
      static unsigned long last_ui_ms = 0;
      static bool last_ui_fusion = false;
      static uint8_t last_ui_mode = 255;
      static uint8_t last_ui_pal = 255;
      static bool last_ui_bicubic = true;
      bool ui_dirty = ui_paused_drawn ||
                      (last_ui_ms == 0) ||
                      (now_ms - last_ui_ms >= 200) ||
                      (fusion_ready != last_ui_fusion) ||
                      (cur_mode != last_ui_mode) ||
                      (current_palette != last_ui_pal) ||
                      (use_bicubic != last_ui_bicubic);
      ui_paused_drawn = false;
      if (ui_dirty) {
         draw_ui_sidebar(ft_max, ft_min, vbat_percent, fusion_ready, cur_mode, false);
         draw_ui_bottom_bar(ft_point, ui_fps);
         last_ui_ms = now_ms;
         last_ui_fusion = fusion_ready;
         last_ui_mode = cur_mode;
         last_ui_pal = current_palette;
         last_ui_bicubic = use_bicubic;
      }
   }else{
      freeze_handeler();
   }

}



#endif