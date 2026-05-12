# ESP32 MAVLink 飞行HUD地平仪
基于 ESP32 + TFT_eSPI 320*240 横屏  
对接飞控 MAVLink 协议，全功能机载HUD平视显示器开源项目

## 演示效果
### 实物运行效果图
![HUD演示图](assets/demo1.jpg)
![HUD演示图2](assets/demo2.jpg)

### 接线实物图
![接线图](assets/wiring.jpg)

### 运行演示视频
可下载查看完整运行效果：[点击下载演示视频](assets/demo_video.mp4)

## 功能介绍
- 天地线动态地平仪 + 横滚/俯仰刻度
- 顶部航向导航刻度条
- 左侧垂直升降速度实时刻度
- 右侧相对高度刻度显示
- 底部：空速、地速、飞行模式、GPS卫星数、经纬度
- 局部刷新防抖设计，画面无闪烁

## 硬件清单
- ESP32 开发板
- 320×240 SPI TFT 显示屏
- 支持 MAVLink 飞控（Pixhawk / APM / 开源飞控）

## 引脚定义
- MAVLink 接收：GPIO16
- MAVLink 发送：GPIO17
- 波特率：57600

## 依赖库
1. TFT_eSPI
2. MAVLink

## 使用教程
1. 安装所需依赖库
2. 配置 TFT_eSPI 屏幕型号与引脚
3. 飞控开启 MAVLink 输出，波特率 57600
4. 共地接线，直接编译上传即可使用

## 项目说明
源码完全原创无删减，可直接编译使用，适合学习 MAVLink 协议解析、TFT  HUD 界面开发。