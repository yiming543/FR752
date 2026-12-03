/**
  LIN Slave Application

  Company:
    Microchip Technology Inc.

  File Name:
    lin_app.c

  Summary:
    LIN Slave Application

  Description:
    This source file provides the interface between the user and
    the LIN drivers.

 */

// *****************************************************************************
// Section: Included Files
// *****************************************************************************
// #include <pic.h>
#include "lin_app.h"
#include "../../lamp.h"


LampControl_t lampControl;

void LIN_Slave_Initialize(void)
{
  LIN_init(TABLE_SIZE, scheduleTable, processLIN);
}

void processLIN(void) // LIN接收資料處理
{
  uint8_t tempRxData[8];
  uint8_t cmd;

  cmd = LIN_getPacket(tempRxData);

  // ID NG return
  if (cmd == SIGNAL)
  {
    lamp(tempRxData);
  }

}