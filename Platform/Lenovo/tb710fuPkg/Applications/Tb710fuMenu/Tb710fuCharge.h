/** @file
  Read-only .470 battery and USB telemetry, shared with the charger UI.
  SPDX-License-Identifier: BSD-2-Clause-Patent
**/
#ifndef TB710FU_CHARGE_H
#define TB710FU_CHARGE_H

#include <Uefi.h>

#define TB_CHARGE_UNKNOWN  101U

typedef struct {
  UINT32  Percent;
  BOOLEAN Charging;
  BOOLEAN Pd;
  BOOLEAN Full;
  BOOLEAN Unplugged;
} TB_CHARGE_VIEW;

typedef struct {
  UINT32  Now;
  UINT32  Sent;
  UINT32  Next;
  UINT32  Field;
  BOOLEAN Pending;
  BOOLEAN HaveCapacity;
  UINT32  Percent;
  UINT32  CapacityAt;
  UINT32  Status;
  UINT32  StatusAt;
  UINT32  Adapter;
  UINT32  AdapterAt;
  BOOLEAN EverOnline;
  BOOLEAN Online;
  UINT32  OnlineAt;
  UINT32  OfflineAt;
  UINT32  OfflineCount;
} TB_CHARGE_STATE;

BOOLEAN TbGaugeRequest (TB_CHARGE_STATE *State, UINT32 Request[6]);
VOID TbGaugeReply (TB_CHARGE_STATE *State, CONST UINT8 *Data, UINT32 Length);
VOID TbGaugeView (CONST TB_CHARGE_STATE *State, UINT32 Now, TB_CHARGE_VIEW *View);
UINT32 TbChargeUsbMv (VOID);
VOID TbChargeStart (VOID);
VOID TbChargePoll (UINT32 Now, TB_CHARGE_VIEW *View);

#endif
