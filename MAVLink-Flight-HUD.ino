#include <MAVLink.h>
#include <TFT_eSPI.h>
#include <math.h>

// ========== 硬件与串口引脚配置 ==========
#define RX_PIN 16                 // MAVLink 接收引脚
#define TX_PIN 17                 // MAVLink 发送引脚
#define BAUD_RATE 57600           // 串口波特率

// ========== 屏幕分辨率定义 横屏320*240 ==========
#define SCREEN_W 320              // 屏幕宽度
#define SCREEN_H 240              // 屏幕高度

// ========== 上下左右边框高度/宽度定义 ==========
#define HEAD_BAR_H   30           // 顶部航向栏高度
#define BOT_BAR_H    28           // 底部信息栏高度
#define SIDE_BAR_W   35           // 左右侧边刻度栏宽度

// ========== 中间地平仪可视区域坐标 ==========
#define HUD_LEFT     SIDE_BAR_W                     // 地平仪左边界
#define HUD_RIGHT    (SCREEN_W - SIDE_BAR_W)        // 地平仪右边界
#define HUD_TOP      HEAD_BAR_H                     // 地平仪上边界
#define HUD_BOT      (SCREEN_H - BOT_BAR_H)         // 地平仪下边界
#define HUD_CX       ((HUD_LEFT + HUD_RIGHT) / 2)   // 地平仪中心X坐标
#define HUD_CY       ((HUD_TOP + HUD_BOT) / 2)       // 地平仪中心Y坐标

// ========== HUD 缩放比例系数 ==========
#define PITCH_SCALE 2.5           // 俯仰刻度缩放系数
#define VSPEED_SCALE 8            // 左侧垂直速度刻度缩放
#define ALT_SCALE 8               // 右侧高度刻度缩放

// ========== 全屏颜色自动反转系统 ==========
#define HUD_COLOR_REVERSE  0
#if HUD_COLOR_REVERSE == 0
  // 正常模式 
  #define SKY_COLOR     0x0660    // 原天空蓝色
  #define GROUND_COLOR  0x7DFF    // 原地面绿色
  #define BG_COLOR      TFT_BLACK  // 原背景黑色
  #define HUD_WHITE     TFT_WHITE  // 原白色刻度文字
  #define HUD_RED       TFT_RED    // 原红色指示三角/数值
#else
  // 反转模式 
  #define SKY_COLOR     0xD188   // 反转后天空粉紫色
  #define GROUND_COLOR  0xA140   // 反转后地面棕橙色
  #define BG_COLOR      TFT_WHITE  // 反转后背景白色
  #define HUD_WHITE     TFT_BLACK  // 反转后黑色刻度文字
  #define HUD_RED       0x07FF    // 反转后浅青色指示三角/数值
#endif

// ========== 初始化显示屏与MAVLink串口 ==========
TFT_eSPI tft;                     // 显示屏对象实例
HardwareSerial mavSerial(2);      // 硬件串口2 用于接收飞控MAVLink数据

// ========== MAVLink 消息解析结构体 ==========
mavlink_message_t msg;            // MAVLink 消息缓存
mavlink_status_t status;         // MAVLink 解析状态

// ========== 飞行器姿态与飞行数据全局变量 ==========
float roll = 0, pitch = 0, yaw = 0;                // 横滚角、俯仰角、偏航角
float airspeed = 0, groundspeed = 0, alt = 0, heading = 0; // 空速、地速、高度、航向
float climb = 0;                                    // 垂直升降速度
float gps_lat = 0, gps_lon = 0, gps_alt = 0;        // GPS 纬度、经度、海拔
uint8_t gps_sats = 0;                               // GPS 卫星数量
char flightMode[20] = "----";                       // 飞行模式字符串缓存

// ========== 防抖缓存变量 防止画面频繁刷新闪烁 ==========
float old_roll = -999, old_pitch = -999;
int old_heading_int = -1;
int old_airspeed_int = -1, old_alt_int = -1;
float old_groundspeed = -1, old_climb = -999;
float old_gps_lat = -999, old_gps_lon = -999;
uint8_t old_gps_sats = 255;
char old_flightMode[20] = "";

// ========== 系统初始化函数 只上电运行一次 ==========
void setup() {
  Serial.begin(115200);                          // 调试串口初始化
  mavSerial.begin(BAUD_RATE, SERIAL_8N1, RX_PIN, TX_PIN);  // 飞控MAVLink串口初始化

  tft.init();                                    // 显示屏初始化
  tft.setRotation(1);                            // 设置屏幕横屏旋转
  tft.writecommand(0x20);                        // 开启屏幕Gamma
  delay(10);                                     // 短暂延时稳定屏幕
  tft.fillScreen(BG_COLOR);                     // 全屏初始化为黑色
}

// ========== 主循环 一直运行 ==========
void loop() {
  // 循环读取飞控发来的MAVLink字节
  while (mavSerial.available() > 0) {
    uint8_t c = mavSerial.read();                // 读取单字节数据
    // 解析MAVLink完整数据包
    if (mavlink_parse_char(MAVLINK_COMM_0, c, &msg, &status)) {
      parseMavData(&msg);                        // 解析对应数据包内容
    }
  }

  // 控制刷新帧率 80ms刷新一次 防抖不卡顿
  static unsigned long lastTime = 0;
  if (millis() - lastTime >= 80) { 
    lastTime = millis();
    updateHUD();                                // 更新所有HUD画面
  }
}

// ================= MAVLink 数据包解析函数 解析各类飞控数据 =================
void parseMavData(mavlink_message_t *msg) {
  // 解析姿态角 横滚/俯仰/偏航
  switch (msg->msgid) {
    case MAVLINK_MSG_ID_ATTITUDE: {
      mavlink_attitude_t att;
      mavlink_msg_attitude_decode(msg, &att);    // 解码姿态数据包
      roll  = -att.roll * 180.0 / PI;            // 横滚角转角度 反向适配HUD
      pitch =  att.pitch * 180.0 / PI;           // 俯仰角转角度
      yaw   =  att.yaw   * 180.0 / PI;           // 偏航角转角度
      if (yaw < 0) yaw += 360;                   // 负角度转正0~360
      break;
    }
    // 解析空速、地速、高度、航向、升降速度
    case MAVLINK_MSG_ID_VFR_HUD: {
      mavlink_vfr_hud_t hud;
      mavlink_msg_vfr_hud_decode(msg, &hud);
      airspeed    = hud.airspeed;               // 真空速
      groundspeed = hud.groundspeed;             // 地面速度
      alt         = hud.alt;                     // 相对高度
      heading     = hud.heading;                 // 航向角度
      climb       = hud.climb;                   // 垂直升降速度
      break;
    }
    // 解析GPS原始数据 经纬度、卫星数
    case MAVLINK_MSG_ID_GPS_RAW_INT: {
      mavlink_gps_raw_int_t gps;
      mavlink_msg_gps_raw_int_decode(msg, &gps);
      gps_lat = gps.lat / 1e7;                   // 纬度换算真实值
      gps_lon = gps.lon / 1e7;                   // 经度换算真实值
      gps_alt = gps.alt / 1000.0;                // GPS海拔换算
      gps_sats = gps.satellites_visible;         // 可见卫星数量
      break;
    }
    // 解析心跳包 获取飞行模式
    case MAVLINK_MSG_ID_HEARTBEAT: {
      mavlink_heartbeat_t hb;
      mavlink_msg_heartbeat_decode(msg, &hb);
      // 匹配飞控自定义模式编号 赋值中文简写
      if (hb.custom_mode == 0)      strcpy(flightMode, "STAB");
      else if (hb.custom_mode == 1) strcpy(flightMode, "ACRO");
      else if (hb.custom_mode == 2) strcpy(flightMode, "ALTH");
      else if (hb.custom_mode == 3) strcpy(flightMode, "AUTO");
      else if (hb.custom_mode == 4) strcpy(flightMode, "GUID");
      else if (hb.custom_mode == 5) strcpy(flightMode, "LOIT");
      else if (hb.custom_mode == 6) strcpy(flightMode, "RTL");
      else if (hb.custom_mode == 9) strcpy(flightMode, "LAND");
      else if (hb.custom_mode == 16)strcpy(flightMode, "POSH");
      else                          snprintf(flightMode, 20, "M%d", hb.custom_mode);
      break;
    }
  }
}

// ================= 主画面更新函数 按需局部刷新 防闪烁 =================
void updateHUD() {
  // 姿态变化超过阈值 重绘地平仪
  if (fabs(roll - old_roll) > 0.6 || fabs(pitch - old_pitch) > 0.6) {
    drawHorizon();
    old_roll = roll;
    old_pitch = pitch;
  }

  // 航向变化 重绘顶部航向条
  int headingInt = (int)heading;
  if (headingInt != old_heading_int) {
    drawHeadBar();
    old_heading_int = headingInt;
  }

  // 速度/高度/升降速度变化 重绘左右侧边栏
  int spdInt = (int)airspeed;
  int altInt = (int)alt;
  if (spdInt != old_airspeed_int || altInt != old_alt_int || fabs(climb - old_climb) > 0.15) {
    drawLeftBar();
    drawRightBar();
    old_airspeed_int = spdInt;
    old_alt_int = altInt;
    old_climb = climb;
  }

  // 地面速度、飞行模式、GPS变化 重绘底部信息栏
  if (spdInt != old_airspeed_int 
      || fabs(groundspeed - old_groundspeed) > 0.2
      || strcmp(flightMode, old_flightMode) != 0
      || fabs(gps_lat - old_gps_lat) > 0.0001
      || fabs(gps_lon - old_gps_lon) > 0.0001
      || gps_sats != old_gps_sats) 
  {
    drawBotBar();
    old_groundspeed = groundspeed;
    strcpy(old_flightMode, flightMode);
    old_gps_lat = gps_lat;
    old_gps_lon = gps_lon;
    old_gps_sats = gps_sats;
  }

  // 固定绘制地面右下角GPS状态
  drawGpsStatus();
}

// ================= 中央地平仪绘制函数 天地分界线+横滚俯仰刻度 =================
void drawHorizon() {
  // 计算地平仪中心随俯仰偏移Y
  float cy = HUD_CY + pitch * PITCH_SCALE;
  // 转换横滚角度为弧度
  float rad = roll * PI / 180.0;

  // 定义地平仪四个角坐标
  int corners[4][2] = {
    {HUD_LEFT, HUD_TOP}, {HUD_RIGHT, HUD_TOP},
    {HUD_RIGHT, HUD_BOT}, {HUD_LEFT, HUD_BOT}
  };
  float side[4];
  // 计算四个角相对天地线的正负区域
  for (int i = 0; i < 4; i++) {
    side[i] = sin(rad) * (corners[i][0] - HUD_CX) - cos(rad) * (corners[i][1] - cy);
  }

  // 天空区域、地面区域顶点缓存
  int skyX[8], skyY[8], skyCnt = 0;
  int gndX[8], gndY[8], gndCnt = 0;

  // 分割天地多边形顶点
  for (int i = 0; i < 4; i++) {
    int j = (i + 1) % 4;
    // 小于0属于天空
    if (side[i] < 0) {
      skyX[skyCnt] = corners[i][0]; skyY[skyCnt] = corners[i][1]; skyCnt++;
    } else { // 大于0属于地面
      gndX[gndCnt] = corners[i][0]; gndY[gndCnt] = corners[i][1]; gndCnt++;
    }
    // 跨边界处计算交点
    if ((side[i] < 0) != (side[j] < 0)) {
      float t = side[i] / (side[i] - side[j]);
      int ix = corners[i][0] + t * (corners[j][0] - corners[i][0]);
      int iy = corners[i][1] + t * (corners[j][1] - corners[i][1]);
      skyX[skyCnt] = ix; skyY[skyCnt] = iy; skyCnt++;
      gndX[gndCnt] = ix; gndY[gndCnt] = iy; gndCnt++;
    }
  }

  // 填充天空和地面颜色
  if (skyCnt >= 3) fillPolygon(skyX, skyY, skyCnt, SKY_COLOR);
  if (gndCnt >= 3) fillPolygon(gndX, gndY, gndCnt, GROUND_COLOR);

  // 绘制中心红色十字标线
  int crossH_Len = 60;     // 横线长度
  int crossV_Len = 12;     // 竖线长度
  tft.fillRect(HUD_CX - crossH_Len, HUD_CY - 1, crossH_Len*2, 2, HUD_RED);
  tft.fillRect(HUD_CX - 1, HUD_CY - crossV_Len, 2, crossV_Len*2, HUD_RED);
  tft.fillCircle(HUD_CX, HUD_CY, 3, HUD_RED);  // 中心圆点

  // 俯仰刻度线长短定义
  int pitchLineLong = 40;   
  int pitchLineShort = 25;  

  // 正负30度俯仰刻度横线
  int pitch30Up_Y = HUD_CY + (15 * PITCH_SCALE);
  int pitch30Dn_Y = HUD_CY - (15 * PITCH_SCALE);
  tft.drawLine(HUD_CX - pitchLineLong, pitch30Up_Y, HUD_CX + pitchLineLong, pitch30Up_Y, HUD_WHITE);
  tft.drawLine(HUD_CX - pitchLineLong, pitch30Dn_Y, HUD_CX + pitchLineLong, pitch30Dn_Y, HUD_WHITE);

  // 正负20度俯仰刻度横线
  int pitch20Up_Y = HUD_CY + (10 * PITCH_SCALE);
  int pitch20Dn_Y = HUD_CY - (10 * PITCH_SCALE);
  tft.drawLine(HUD_CX - pitchLineLong, pitch20Up_Y, HUD_CX + pitchLineLong, pitch20Up_Y, HUD_WHITE);
  tft.drawLine(HUD_CX - pitchLineLong, pitch20Dn_Y, HUD_CX + pitchLineLong, pitch20Dn_Y, HUD_WHITE);

  // 正负10度俯仰刻度横线
  int pitch10Up_Y = HUD_CY + (5 * PITCH_SCALE);
  int pitch10Dn_Y = HUD_CY - (5 * PITCH_SCALE);
  tft.drawLine(HUD_CX - pitchLineShort, pitch10Up_Y, HUD_CX + pitchLineShort, pitch10Up_Y, HUD_WHITE);
  tft.drawLine(HUD_CX - pitchLineShort, pitch10Dn_Y, HUD_CX + pitchLineShort, pitch10Dn_Y, HUD_WHITE);

  // 俯仰刻度文字标注
  tft.setTextSize(1);
  tft.setTextColor(HUD_WHITE);
  tft.setCursor(HUD_CX + pitchLineLong + 3, pitch30Dn_Y - 4); tft.print("30");
  tft.setTextColor(HUD_WHITE);
  tft.setCursor(HUD_CX + pitchLineLong + 3, pitch30Up_Y - 4); tft.print("-30");

  tft.setTextColor(HUD_WHITE);
  tft.setCursor(HUD_CX + pitchLineLong + 3, pitch20Dn_Y - 4); tft.print("20");
  tft.setTextColor(HUD_WHITE);
  tft.setCursor(HUD_CX + pitchLineLong + 3, pitch20Up_Y - 4); tft.print("-20");

  tft.setTextColor(HUD_WHITE);
  tft.setCursor(HUD_CX + pitchLineShort + 3, pitch10Dn_Y - 4); tft.print("10");
  tft.setTextColor(HUD_WHITE);
  tft.setCursor(HUD_CX + pitchLineShort + 3, pitch10Up_Y - 4); tft.print("-10");

  // 横滚弧形刻度基础参数
  const int arcRadius = 112;
  const int arcCenterY = HUD_TOP + 120;

  // 绘制横滚外圈弧线
  for (int deg = -60; deg <= 60; deg += 2) {
    float angle = (deg - 90) * PI / 180.0;
    int x = HUD_CX + arcRadius * cos(angle);
    int y = arcCenterY + arcRadius * sin(angle);
    if (deg == -60) {
      tft.drawPixel(x, y, HUD_WHITE);
    } else {
      float prevAngle = ((deg - 2) - 90) * PI / 180.0;
      int prevX = HUD_CX + arcRadius * cos(prevAngle);
      int prevY = arcCenterY + arcRadius * sin(prevAngle);
      tft.drawLine(prevX, prevY, x, y, HUD_WHITE);
    }
  }

  // 横滚刻度刻度线与文字
  int rollMarks[] = {-60, -45, -30, -20, -10, 0, 10, 20, 30, 45, 60};
  for (int i = 0; i < 11; i++) {
    int deg = rollMarks[i];
    float angle = (deg - 90) * PI / 180.0;
    int x = HUD_CX + arcRadius * cos(angle);
    int y = arcCenterY + arcRadius * sin(angle);

    int tickLen = (deg == 0) ? 8 : 4;
    int tickX = HUD_CX + (arcRadius - tickLen) * cos(angle);
    int tickY = arcCenterY + (arcRadius - tickLen) * sin(angle);
    tft.drawLine(x, y, tickX, tickY, HUD_WHITE);

    // 不显示0刻度文字
    if (deg != 0) {
      int labelX = HUD_CX + (arcRadius - 15) * cos(angle);
      int labelY = arcCenterY + (arcRadius - 15) * sin(angle);
      tft.setTextSize(1);
      tft.setTextColor(HUD_WHITE);
      tft.setCursor(labelX - 3, labelY - 3);
      tft.print(abs(deg));
    }
  }

  // 横滚角度红色指示三角
  float rollAngle = (roll - 90) * PI / 180.0;
  int rollX = HUD_CX + (arcRadius - 12) * cos(rollAngle);
  int rollY = arcCenterY + (arcRadius - 12) * sin(rollAngle);
  tft.fillTriangle(rollX, rollY - 4, rollX - 4, rollY + 2, rollX + 4, rollY + 2, HUD_RED);
}

// ================= 多边形填充函数 用于天地区域着色 =================
void fillPolygon(int *px, int *py, int n, uint16_t color) {
  if (n < 3) return;    // 少于3个点无法构成多边形
  int minY = HUD_BOT, maxY = HUD_TOP;
  // 找出上下边界Y
  for (int i = 0; i < n; i++) {
    if (py[i] < minY) minY = py[i];
    if (py[i] > maxY) maxY = py[i];
  }
  // 限制在HUD区域内
  if (minY < HUD_TOP) minY = HUD_TOP;
  if (maxY > HUD_BOT) maxY = HUD_BOT;

  // 逐行扫描填充
  for (int y = minY; y <= maxY; y++) {
    int intersections[8], num = 0;
    for (int i = 0; i < n; i++) {
      int j = (i + 1) % 4;
      int y1 = py[i], y2 = py[j];
      // 计算水平线与边交点
      if ((y1 <= y && y2 > y) || (y2 <= y && y1 > y)) {
        float t = (float)(y - y1) / (y2 - y1);
        int x = px[i] + t * (px[j] - px[i]);
        intersections[num++] = x;
      }
    }
    // 交点排序
    for (int a = 0; a < num - 1; a++)
      for (int b = a + 1; b < num; b++)
        if (intersections[a] > intersections[b]) {
          int tmp = intersections[a];
          intersections[a] = intersections[b];
          intersections[b] = tmp;
        }
    // 成对填充横线
    for (int k = 0; k < num - 1; k += 2) {
      int x0 = intersections[k], x1 = intersections[k+1];
      if (x0 < HUD_LEFT) x0 = HUD_LEFT;
      if (x1 > HUD_RIGHT) x1 = HUD_RIGHT;
      if (x0 <= x1) tft.drawFastHLine(x0, y, x1 - x0 + 1, color);
    }
  }
}

// ================= 顶部航向条绘制函数 =================
void drawHeadBar() {
  tft.fillRect(0, 0, SCREEN_W, HEAD_BAR_H, BG_COLOR);  // 清空顶部区域

  int centerX = HUD_CX;
  float degPerPix = 2.5;       // 每像素对应角度
  int range = 60;              // 左右显示角度范围
  int barH = HEAD_BAR_H;

  tft.fillTriangle(centerX, barH, centerX - 6, barH - 14, centerX + 6, barH - 14, HUD_RED); // 航向指示三角

  // 绘制航向刻度线
  for (int deg = -range; deg <= range; deg += 5) {
    int actualDeg = (int)heading + deg;
    actualDeg = (actualDeg + 360) % 360;

    int x = centerX + deg * degPerPix;
    if (x < 0 || x >= SCREEN_W) continue;

    int lineLen = (deg % 10 == 0) ? 12 : 6;
    tft.drawLine(x, barH, x, barH - lineLen, HUD_WHITE);

    // 每10度标注数字
    if (deg % 10 == 0) {
      tft.setTextSize(1);
      int label = actualDeg;
      if (label == 0) label = 360;
      uint16_t numColor = (deg == 0) ? HUD_RED : HUD_WHITE;
      tft.setTextColor(numColor);
      int tw = tft.textWidth(String(label));
      tft.setCursor(x - tw/2, 2);
      tft.print(label);
    }
  }
}

// ================= 左侧垂直速度刻度栏绘制 =================
void drawLeftBar() {
  int barLeft = 0;
  int barTop = HEAD_BAR_H;
  int barBot = HUD_BOT;
  int barW = SIDE_BAR_W;
  int barH = barBot - barTop;
  int midY = barTop + barH / 2;

  tft.fillRect(barLeft, barTop, barW, barH, BG_COLOR); // 清空左侧栏

  tft.setTextSize(1);
  // 绘制-10 -5 5 10刻度 跳过0
  for (int v = -10; v <= 10; v += 5) {
    int y = midY - v * VSPEED_SCALE;
    if (y < barTop || y > barBot) continue;
    tft.drawLine(barW - 10, y, barW, y, HUD_WHITE);
    // 不打印0刻度文字
    if(v != 0){
      tft.setTextColor(HUD_WHITE);
      tft.setCursor(2, y - 4);
      tft.print(v);
    }
  }

  // 中间0位置 红色显示当前垂直速度 单位换行
  tft.setTextColor(HUD_RED);
  tft.setCursor(2, midY - 8);
  tft.print(climb,1);
  tft.setCursor(2, midY + 4);
  tft.print("m/s");
}

// ================= 右侧高度刻度栏绘制 =================
void drawRightBar() {
  int barLeft = SCREEN_W - SIDE_BAR_W;
  int barTop = HEAD_BAR_H;
  int barBot = HUD_BOT;
  int barW = SIDE_BAR_W;
  int barH = barBot - barTop;
  int midY = barTop + barH / 2;

  tft.fillRect(barLeft, barTop, barW, barH, BG_COLOR); // 清空右侧栏

  int baseAlt = (int)alt;
  tft.setTextSize(1);
  // 绘制刻度 跳过0
  for (int dh = -10; dh <= 10; dh += 5) {
    int y = midY - dh * ALT_SCALE;
    if (y < barTop || y > barBot) continue;
    tft.drawLine(barLeft, y, barLeft + 10, y, HUD_WHITE);
    if(dh != 0){
      tft.setTextColor(HUD_WHITE);
      tft.setCursor(barLeft + 14, y - 4);
      tft.print(dh);
    }
  }

  // 中间0位置 红色显示当前高度
  tft.setTextColor(HUD_RED);
  tft.setCursor(barLeft + 22, midY - 6);
  tft.print((int)alt);
  tft.setCursor(barLeft + 22, midY + 6);
  tft.print("m");
}

// ================= 地面右下角GPS状态文字绘制 =================
void drawGpsStatus()
{
  int x = SCREEN_W - 100;
  int y = HUD_BOT - 20;
  tft.setTextSize(1);
  tft.setTextColor(HUD_RED);
  if(gps_sats < 4)
  {
    tft.setCursor(x, y);
    tft.print("NO GPS");
  }
  else
  {
    tft.setCursor(x, y);
    tft.print("3D");
  }
}
// ================= 底部信息栏绘制 空速/地速/模式/GPS经纬度 =================
void drawBotBar() {
  int barY = SCREEN_H - BOT_BAR_H+3;
  tft.fillRect(0, barY, SCREEN_W, BOT_BAR_H, BG_COLOR);

  tft.setTextSize(1);
  tft.setTextColor(HUD_WHITE);

  // 左侧空速地速
  tft.setCursor(5, barY + 2);
  tft.print("AS:"); tft.print((int)airspeed);tft.print("m/s");
  tft.setCursor(5, barY + 14);
  tft.print("GS:"); tft.print((int)groundspeed);tft.print("m/s");

  // 右侧飞行模式
  tft.setCursor(SCREEN_W - 70, barY + 2);
  tft.print("MODE");
  tft.setCursor(SCREEN_W - 70, barY + 14);
  tft.print(flightMode);

  // 中间GPS卫星数+经纬度
  tft.setCursor(90, barY + 4);
  tft.print("GPS: ");
  tft.print(gps_sats);
  tft.setCursor(90, barY + 14);
  tft.print(gps_lat,7);
  tft.print(",");
  tft.print(gps_lon,7);
}