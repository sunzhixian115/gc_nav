#pragma once
// 导航 <-> 电控 串口协议（与电控共用此定义，F407 同为小端）
// CRC：crc16.h（RM 裁判系统同款），覆盖 header 到 crc 前一字节，低字节在前

#include <cstdint>

namespace carry_serial
{

#pragma pack(push, 1)

// 导航 -> 电控，17 字节，50Hz
struct NavToMcu
{
  uint8_t header;     // 0xA5
  float vx;           // m/s，车体系向前为正
  float vy;           // m/s，向左为正
  float wz;           // rad/s，逆时针为正
  uint8_t point_idx;  // 1二维码 2原料区 3粗加工区 4暂存区 5原料区 6粗加工区 7暂存区 8启停区
  uint8_t arrive;     // 0导航中 1已到点
  uint16_t crc;
};

// 电控 -> 导航，5 字节，50Hz
struct McuToNav
{
  uint8_t header;     // 0x5A
  uint8_t state;      // 0未启动 1非作业中 2作业中 3作业失败
  uint8_t point_idx;  // 刚执行完（成功或失败）第几个点，初始 0
  uint16_t crc;
};

#pragma pack(pop)

static_assert(sizeof(NavToMcu) == 17, "NavToMcu size error");
static_assert(sizeof(McuToNav) == 5, "McuToNav size error");

constexpr uint8_t kNavHeader = 0xA5;
constexpr uint8_t kMcuHeader = 0x5A;

enum McuState : uint8_t
{
  kNotStarted = 0,
  kIdle = 1,
  kWorking = 2,
  kFailed = 3,
};

}  // namespace carry_serial
