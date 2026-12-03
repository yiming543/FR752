// lamp.c

#include "lamp.h"
#include "gpio.h"

void lamp(uint8_t *data) {

  if ((data[0] & 0x0F) == 0x04) { // 0x24
    if (fTurnInState == 0) {
      switch (data[2]) {
      case eOffDayP:
        POS_OFF();
        break;
      case eOffDayN:
        POS_OFF();
        break;
      case eParkDayP:
        POS_ON();
        break;
      case eParkDayN:
        POS_ON();
        break;

      case eOffNightP:
        POS_OFF();
        break;
      case eOffNightN:
        POS_OFF();
        break;
      case eParkNightP:
        POS_ON();
        break;
      case eParkNightN:
        POS_ON();
        break;

      case eLobeamNightP:
        POS_ON();
        break;
      case eLobeamNightN:
        POS_ON();
        break;
      case eAutoNightP:
        POS_ON();
        break;
      case eAutoNightN:
        POS_ON();
        break;

      case eLobeamDayP:
        POS_ON();
        break;
      case eLobeamDayN:
        POS_ON();
        break;
      case eAutoDayP:
        POS_OFF();
        break;
      case eAutoDayN:
        DRL_ON();
        break;

      default:
        // 無法識別的資料，維持原本的狀態
        break;
      }
    }
    if ((data[1] & mHIBEAM) != 0) {
      HIBEAM_ON();
    }
  } else if ((data[0] == 0x31) &&
             ((data[1] & 0x0F) == 0x08)) { // engine + time out LED OFF
    POS_OFF();
    HIBEAM_OFF();
  } else if ((data[0] == 0x01) && ((data[1] & 0x0F) == 0x08)) { // lock
    POS_OFF();
    HIBEAM_OFF();
  } else if ((data[0] == 0x11) &&
             ((data[1] & 0x0F) == 0x08)) { // unlock + time out LED OFF
    POS_OFF();
    HIBEAM_OFF();
  }

  if ((data[1] & mHIBEAM) == 0) {
    HIBEAM_OFF();
  }
}