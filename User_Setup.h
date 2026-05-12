#ifndef USER_SETUP_H
#define USER_SETUP_H

// 驱动
#define ST7789_DRIVER
#define TFT_WIDTH  240
#define TFT_HEIGHT 320

// 软件 SPI 引脚（按你接线）
#define TFT_MOSI 12
#define TFT_SCLK 13
#define TFT_CS   5
#define TFT_DC   4
#define TFT_RST   2
#define TFT_MISO -1

// 颜色顺序（先保持 TFT_BGR，之后测试可调）
#define TFT_RGB_ORDER TFT_BGR

// 频率
#define SPI_FREQUENCY 16000000

// 加载字体
#define LOAD_GLCD
#define LOAD_FONT2
#define LOAD_FONT4

#endif