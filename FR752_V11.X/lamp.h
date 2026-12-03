
#ifndef LAMP_H
#include <stdint.h>

// 遠燈bit6,超車bit7
#define mHIBEAM (uint8_t)0xC0 // data[1]
// 左方向
// #define mTURN_LEFT 0B00010000 // 0x10 data[1]
// 右方向
// #define mTURN_RIGHT 0B00100000 // 0x20 data[1]
typedef uint8_t LampControl_t;
enum {
  eOffNightP = 0x11,
  eOffNightN = 0x31,
  eOffDayP = 0x09,
  eOffDayN = 0x29,
  eParkNightP = 0x12,
  eParkNightN = 0x32,
  eParkDayP = 0x0A,
  eParkDayN = 0x2A,
  eAutoNightP = 0x94,
  eAutoNightN = 0xB4,
  eAutoDayP = 0x0C,
  eAutoDayN = 0x4C,
  eLobeamNightP = 0x13,
  eLobeamNightN = 0x33,
  eLobeamDayP = 0x0B,
  eLobeamDayN = 0x2B,
};

void lamp(uint8_t *data);

#endif // LAMP_H