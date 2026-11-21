#include "ECMP-BATTERY.h"
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../datalayer/datalayer_extended.h"
#include "../devboard/utils/events.h"

// Live JDD fault code broadcast from BMS on 0x774 (e.g., 99 05 62 16 -> P0562-16)
static uint8_t jdd_dtc_b0 = 0;
static uint8_t jdd_dtc_b1 = 0;
static uint8_t jdd_dtc_ftb = 0;
static bool jdd_dtc_valid = false;

// Universal Stellantis eCMP v2 4-bit PSA nibble-sum checksum
//   checksum = (0xF - sum(CAN_ID_nibbles) - sum(payload_nibbles_except_chk)) & 0xF
static void apply_psa_checksum(CAN_frame& frame, uint8_t byte_idx, uint8_t counter, bool cnt_in_high_nibble) {
  uint8_t cnt = counter & 0x0F;
  int sum = ((frame.ID >> 8) & 0xF) + ((frame.ID >> 4) & 0xF) + (frame.ID & 0xF) + cnt;
  for (uint8_t i = 0; i < frame.DLC; i++) {
    if (i == byte_idx) {
      continue;
    }
    sum += (frame.data.u8[i] >> 4) + (frame.data.u8[i] & 0xF);
  }
  uint8_t chk = static_cast<uint8_t>((0xF - (sum & 0xF)) & 0xF);
  frame.data.u8[byte_idx] = cnt_in_high_nibble ? static_cast<uint8_t>((cnt << 4) | chk)
                                               : static_cast<uint8_t>((chk << 4) | cnt);
}

void EcmpBattery::update_values() {
  // Cell count auto-detection from 0x583 (102 for 54 kWh eCMP v2, 96 for e-3008, 108 for 108S)
  if (NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY >= 80 && NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY <= MAX_AMOUNT_CELLS) {
    datalayer_battery->info.number_of_cells = NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY;
    datalayer_battery->info.max_design_voltage_dV =
        (static_cast<uint32_t>(NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY) * MAX_CELL_VOLTAGE_MV) / 100;
    datalayer_battery->info.min_design_voltage_dV =
        (static_cast<uint32_t>(NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY) * MIN_CELL_VOLTAGE_MV) / 100;
  }

  // SOC (0x4F4: 0..1000 -> 0..10000 pptt; 1022/0x3FE at BMS boot is invalid)
  if (HV_BATT_SOC <= 1000) {
    datalayer_battery->status.real_soc = HV_BATT_SOC * 10;
  }

  // SOH (0x5B5: 0..1000 -> 0..10000 pptt; 0xFFE at BMS boot is invalid)
  if (HV_BATT_SOH > 0 && HV_BATT_SOH <= 1000) {
    datalayer_battery->status.soh_pptt = HV_BATT_SOH * 10;
  }

  // Total & remaining capacity from 0x3B4
  if (HV_BATT_SOE_MAX > 100 && HV_BATT_SOE_MAX <= 2000) {
    datalayer_battery->info.total_capacity_Wh = static_cast<uint32_t>(HV_BATT_SOE_MAX) * 100;
  }
  if (HV_BATT_SOE_HD > 0 && HV_BATT_SOE_HD < 0x3FF0) {
    datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(HV_BATT_SOE_HD) * 10;
  } else {
    datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
        (static_cast<double>(datalayer_battery->status.real_soc) / 10000.0) *
        datalayer_battery->info.total_capacity_Wh);
  }

  // Copy 0x334 cell voltages & zero out any slots beyond num_cells
  uint8_t num_cells = datalayer_battery->info.number_of_cells;
  if (num_cells > 108) {
    num_cells = 108;
  }
  for (uint8_t i = num_cells; i < MAX_AMOUNT_CELLS; i++) {
    datalayer_battery->status.cell_voltages_mV[i] = 0;
  }

  uint32_t sum_cells_mV = 0;
  uint8_t valid_cell_count = 0;
  uint16_t min_cell_mv = 0xFFFF;
  uint16_t max_cell_mv = 0;

  for (uint8_t i = 0; i < num_cells; i++) {
    uint16_t mv = cellvoltages[i];
    if (mv > 3000 && mv <= 4500) {
      datalayer_battery->status.cell_voltages_mV[i] = mv;
      sum_cells_mV += mv;
      valid_cell_count++;
      if (mv < min_cell_mv) min_cell_mv = mv;
      if (mv > max_cell_mv) max_cell_mv = mv;
    } else {
      datalayer_battery->status.cell_voltages_mV[i] = 0;
    }
  }

  // Prefer direct 0x5A3 min/max cell voltages once valid (>3000 mV); otherwise use any valid 0x334 cells received
  if (CELL_MIN_MV_5A3 > 3000 && CELL_MAX_MV_5A3 >= CELL_MIN_MV_5A3 && CELL_MAX_MV_5A3 <= 4500) {
    datalayer_battery->status.cell_min_voltage_mV = CELL_MIN_MV_5A3;
    datalayer_battery->status.cell_max_voltage_mV = CELL_MAX_MV_5A3;
  } else if (valid_cell_count > 0 && min_cell_mv != 0xFFFF) {
    datalayer_battery->status.cell_min_voltage_mV = min_cell_mv;
    datalayer_battery->status.cell_max_voltage_mV = max_cell_mv;
  } else {
    datalayer_battery->status.cell_min_voltage_mV = 3700;
    datalayer_battery->status.cell_max_voltage_mV = 3700;
  }

  // Pack Voltage (dV): use 0x373 ONLY when contactors are CLOSED and >300V; otherwise estimate from cells
  if (CONTACTORS_STATE == 2 && HV_BATT_REAL_VOLT_HD > 3000) {
    datalayer_battery->status.voltage_dV = HV_BATT_REAL_VOLT_HD;
  } else if (valid_cell_count > 0 && sum_cells_mV > 0) {
    uint32_t est_pack_mV = (sum_cells_mV / valid_cell_count) * num_cells;
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>(est_pack_mV / 100);
  } else if (CELL_MIN_MV_5A3 > 3000 && CELL_MAX_MV_5A3 > 3000) {
    uint32_t avg_mv = (static_cast<uint32_t>(CELL_MIN_MV_5A3) + CELL_MAX_MV_5A3) / 2;
    datalayer_battery->status.voltage_dV = static_cast<uint16_t>((avg_mv * num_cells) / 100);
  } else if (datalayer_battery->status.voltage_dV == 0) {
    datalayer_battery->status.voltage_dV = 3700;
  }

  // Current (dA) & Power (W): Battery-Emulator convention is POSITIVE = charging, NEGATIVE = discharging
  datalayer_battery->status.current_dA = -HV_BATT_REAL_CURR_HD;
  datalayer_battery->status.active_power_W =
      (static_cast<int32_t>(datalayer_battery->status.voltage_dV) *
       static_cast<int32_t>(datalayer_battery->status.current_dA)) / 100;

  // Max Charge & Discharge Power Limits (0x4D4 / 0x554, 100 W/bit, charge offset = 10000)
  uint32_t max_chg_W = 0;
  if (HV_BATT_STABLE_CH_POWER_HD < 10000) {
    max_chg_W = static_cast<uint32_t>(10000 - HV_BATT_STABLE_CH_POWER_HD) * 100;
  } else if (HV_BATT_NOM_CH_POWER_HD < 10000) {
    max_chg_W = static_cast<uint32_t>(10000 - HV_BATT_NOM_CH_POWER_HD) * 100;
  }
  uint32_t max_disch_W = static_cast<uint32_t>(HV_BATT_NOMINAL_DISCH_POWER_HD) * 100;
  if (max_disch_W == 0) {
    max_disch_W = static_cast<uint32_t>(HV_BATT_PEAK_DISCH_POWER_HD) * 100;
  }
  datalayer_battery->status.max_charge_power_W = max_chg_W;
  datalayer_battery->status.max_discharge_power_W = max_disch_W;

  // Temperatures from 0x3F4 (capped by 0x583 sensor count)
  uint8_t num_temps = NUMBER_OF_TEMPERATURE_SENSORS_IN_BATTERY;
  if (num_temps == 0 || num_temps > 56) {
    num_temps = 56;
  }
  int8_t min_t = 127;
  int8_t max_t = -40;
  bool found_temp = false;
  for (uint8_t i = 0; i < num_temps; i++) {
    if (celltemp_valid[i]) {
      if (celltemps[i] == 25 && TEMPERATURE_MINIMUM_C < 18) {
        continue;
      }
      found_temp = true;
      if (celltemps[i] < min_t) min_t = celltemps[i];
      if (celltemps[i] > max_t) max_t = celltemps[i];
    }
  }
  if (found_temp) {
    datalayer_battery->status.temperature_min_dC = static_cast<int16_t>(min_t) * 10;
    datalayer_battery->status.temperature_max_dC = static_cast<int16_t>(max_t) * 10;
  } else {
    datalayer_battery->status.temperature_min_dC = static_cast<int16_t>(TEMPERATURE_MINIMUM_C) * 10;
    datalayer_battery->status.temperature_max_dC = static_cast<int16_t>(TEMPERATURE_MINIMUM_C) * 10;
  }

  // Insulation resistance from 0x574 (all 4 x 13-bit fields verified)
  if (HV_BATT_FC_INSU_MINUS_RES > 0 || HV_BATT_FC_INSU_PLUS_RES > 0) {
    uint16_t insu = HV_BATT_FC_INSU_MINUS_RES;
    if (HV_BATT_FC_INSU_PLUS_RES > 0 && (insu == 0 || HV_BATT_FC_INSU_PLUS_RES < insu)) {
      insu = HV_BATT_FC_INSU_PLUS_RES;
    }
    datalayer_battery->status.insulation_resistance_kOhm = insu;
    datalayer_battery->status.insulation_resistance_available = true;
  }

  // Safety & fault events
  if (CONTACTOR_OPENING_REASON == 5 || CONTACTOR_OPENING_REASON == 6) {
    set_event(EVENT_HVIL_FAILURE, CONTACTOR_OPENING_REASON, battery_index);
  } else {
    clear_event(EVENT_HVIL_FAILURE, battery_index);
  }

  if (pid_12v < 11000) {
    set_event(EVENT_12V_LOW, 11, battery_index);
  } else {
    clear_event(EVENT_12V_LOW, battery_index);
  }
}

template <typename T>
inline String& operator<<(String& str, const T& value) {
  str += value;
  return str;
}

String EcmpBattery::get_uds_info_html() {
  String content;
  content.reserve(4000);

#define H4_COND(label, val, na_val, unit) \
  content << "<h4>" << label << ": " << (val == na_val ? "N/A" : String(val)) << unit << "</h4>"
#define H4_BOOL(label, flag) content << "<h4>" << label << ": " << (flag ? "Yes" : "No") << "</h4>"

  content << "<h3>Stellantis eCMP v2 (54 kWh / TBMU) Status</h3>";

  content << "<h4>Emulator Contactor Cmd State: ";
  switch (cmd_state) {
    case CMD_IDLE: content << "IDLE (Open)"; break;
    case CMD_WAKE_EDGE: content << "WAKE EDGE (0x342/0x27A)"; break;
    case CMD_PRECHARGE_REQ: content << "PRECHARGE REQ (0x448=0x60)"; break;
    case CMD_CLOSED_HOLD: content << "CLOSED HOLD (0x448=0x20)"; break;
  }
  content << "</h4>";

  content << "<h4>BMS Contactor State (0x4F4): ";
  switch (CONTACTORS_STATE) {
    case 0: content << "Open"; break;
    case 1: content << "Precharge"; break;
    case 2: content << "Closed"; break;
    default: content << "Unknown (" << String(CONTACTORS_STATE) << ")";
  }
  content << "</h4>";

  content << "<h4>TBMU Fault Type (0x373): ";
  switch (TBMU_FAULT_TYPE) {
    case 0: content << "No fault"; break;
    case 1: content << "Level 1: Warning Lamp"; break;
    case 2: content << "Level 2: Stop Lamp"; break;
    case 3: content << "Level 3: Stop Lamp + Contactor Opening"; break;
    case 4: content << "Level 4: Stop Lamp + Active Discharge"; break;
    case 5: content << "Level 5: Powertrain Inhibition"; break;
    default: content << "Code " << String(TBMU_FAULT_TYPE);
  }
  content << "</h4>";

  content << "<h4>Live BMS Fault (0x774): ";
  if (jdd_dtc_valid) {
    const char prefixes[4] = {'P', 'C', 'B', 'U'};
    char dtc_buf[16];
    snprintf(dtc_buf, sizeof(dtc_buf), "%c%X%X%02X-%02X",
             prefixes[(jdd_dtc_b0 >> 6) & 0x03], (jdd_dtc_b0 >> 4) & 0x03,
             jdd_dtc_b0 & 0x0F, jdd_dtc_b1, jdd_dtc_ftb);
    content << dtc_buf;
  } else {
    content << "None";
  }
  content << "</h4>";

  content << "<h4>Contactor Opening Reason (0x583): ";
  switch (CONTACTOR_OPENING_REASON) {
    case 0: content << "No error"; break;
    case 1: content << "Crash!"; break;
    case 2: content << "12V undervoltage"; break;
    case 3: content << "12V overvoltage"; break;
    case 4: content << "Battery temperature"; break;
    case 5: content << "Interlock line open"; break;
    case 6: content << "e-Service plug disconnected"; break;
    default: content << "Unknown (" << String(CONTACTOR_OPENING_REASON) << ")";
  }
  content << "</h4>";

  H4_BOOL("Crash Memorized (0x4F4)", HV_BATT_CRASH_MEMORIZED);
  content << "<h4>HV Link Voltage (0x373 / 0x353): " << String(HV_BATT_REAL_VOLT_HD / 10.0f, 1)
          << " V / " << String(HV_BATT_COP_VOLTAGE / 10.0f, 1) << " V</h4>";
  content << "<h4>BMS Current (0x373): " << String(HV_BATT_REAL_CURR_HD / 10.0f, 1) << " A</h4>";
  content << "<h4>Cells / Temp Sensors (0x583): " << String(NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY)
          << "S / " << String(NUMBER_OF_TEMPERATURE_SENSORS_IN_BATTERY) << " sensors</h4>";
  content << "<h4>Max/Min Cell (0x5A3): #" << String(CELL_MAX_IDX_5A3) << " " << String(CELL_MAX_MV_5A3)
          << " mV / #" << String(CELL_MIN_IDX_5A3) << " " << String(CELL_MIN_MV_5A3) << " mV</h4>";
  content << "<h4>SOE (0x3B4): " << String(HV_BATT_SOE_HD * 10) << " / " << String(HV_BATT_SOE_MAX * 100) << " Wh</h4>";
  content << "<h4>Insulation (0x574): - " << String(HV_BATT_FC_INSU_MINUS_RES)
          << " / + " << String(HV_BATT_FC_INSU_PLUS_RES) << "</h4>";

  H4_COND("UDS 12V Supply", pid_12v, 255, " mV");
  H4_COND("UDS Contactor Status", pid_contactor_status, 255, "");
  H4_COND("UDS Reason Open", pid_reason_open, 255, "");
  H4_COND("UDS Weld Check", pid_welding_detection, 255, "");
  H4_COND("UDS Wire Crash", pid_wire_crash, 255, "");
  H4_COND("UDS HVIL State", pid_hvil_state, 255, "");
  H4_COND("UDS BMS State", pid_bms_state, 255, "");

  H4_BOOL("Alert Battery", ALERT_BATT);
  H4_BOOL("Alert Low SOC", ALERT_LOW_SOC);
  H4_BOOL("Alert High SOC", ALERT_HIGH_SOC);
  H4_BOOL("Alert Overcharge", ALERT_OVERCHARGE);
  H4_BOOL("Alert Temp Diff", ALERT_TEMP_DIFF);
  H4_BOOL("Alert High Temp", ALERT_HIGH_TEMP);
  H4_BOOL("Alert Overvoltage", ALERT_OVERVOLTAGE);
  H4_BOOL("Alert Cell Overvoltage", ALERT_CELL_OVERVOLTAGE);
  H4_BOOL("Alert Cell Undervoltage", ALERT_CELL_UNDERVOLTAGE);
  H4_BOOL("Alert Cell Poor Consistency", ALERT_CELL_POOR_CONSIST);

  content << "<h4>Press Open Contactors before running diagnostic reset commands below:</h4>";

#undef H4_COND
#undef H4_BOOL
  return content;
}

void EcmpBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  if (!(UserRequestContactorReset || UserRequestCollisionReset || UserRequestIsolationReset)) {
    if (handle_incoming_uds_can_frame(rx_frame)) {
      return;
    }
  }

  switch (rx_frame.ID) {
    case 0x334: {  // Multiplexed 14-bit cell voltages (4 cells/frame, mux in B0[7:3])
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8 && HV_BATT_SOC <= 1000) {
        uint8_t mux = rx_frame.data.u8[0] >> 3;
        uint64_t val56 = (static_cast<uint64_t>(rx_frame.data.u8[1]) << 48) |
                         (static_cast<uint64_t>(rx_frame.data.u8[2]) << 40) |
                         (static_cast<uint64_t>(rx_frame.data.u8[3]) << 32) |
                         (static_cast<uint64_t>(rx_frame.data.u8[4]) << 24) |
                         (static_cast<uint64_t>(rx_frame.data.u8[5]) << 16) |
                         (static_cast<uint64_t>(rx_frame.data.u8[6]) << 8) |
                         (static_cast<uint64_t>(rx_frame.data.u8[7]));
        for (uint8_t k = 0; k < 4; k++) {
          uint16_t idx = mux * 4 + k;
          if (idx < NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY && idx < 108) {
            uint16_t mv = static_cast<uint16_t>((val56 >> (42 - 14 * k)) & 0x3FFF);
            if (mv > 3000 && mv <= 4500) {
              cellvoltages[idx] = mv;
            }
          }
        }
      }
      break;
    }

    case 0x3F4: {  // Multiplexed cell temperatures (7 sensors/frame, mux in B0[7:5], offset -40C)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8 && HV_BATT_SOC <= 1000) {
        uint8_t mux = (rx_frame.data.u8[0] & 0xE0) >> 5;
        for (uint8_t k = 0; k < 7; k++) {
          uint8_t idx = mux * 7 + k;
          uint8_t raw = rx_frame.data.u8[1 + k];
          if (idx < NUMBER_OF_TEMPERATURE_SENSORS_IN_BATTERY && idx < 56 && raw < 0xFA && raw != 0x28) {
            if (raw == 0x41 && TEMPERATURE_MINIMUM_C < 18) {
              continue;
            }
            celltemps[idx] = static_cast<int8_t>(static_cast<int16_t>(raw) - 40);
            celltemp_valid[idx] = true;
          }
        }
      }
      break;
    }

    case 0x353:  // 50ms: HV link voltage (0.1V) & current (0.1A, signed)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC >= 5) {
        HV_BATT_COP_VOLTAGE = (rx_frame.data.u8[1] << 5) | (rx_frame.data.u8[2] >> 3);
        HV_BATT_COP_CURRENT =
            static_cast<int16_t>((rx_frame.data.u8[3] << 8) | rx_frame.data.u8[4]) >> 3;
      }
      break;

    case 0x373:  // 100ms: HV real current (0.1A signed), HV real voltage (0.1V), fault level
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        HV_BATT_REAL_CURR_HD = static_cast<int16_t>((rx_frame.data.u8[1] << 8) | rx_frame.data.u8[2]);
        HV_BATT_REAL_VOLT_HD = ((rx_frame.data.u8[3] & 0x3F) << 8) | rx_frame.data.u8[4];
        TBMU_FAULT_TYPE = (rx_frame.data.u8[7] & 0xE0) >> 5;
      }
      break;

    case 0x4F4:  // 100ms: SOC (0.1%), Contactor state, Crash memorized
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        HV_BATT_SOC = (rx_frame.data.u8[1] << 2) | (rx_frame.data.u8[2] >> 6);
        CONTACTORS_STATE = (rx_frame.data.u8[2] & 0x30) >> 4;
        HV_BATT_CRASH_MEMORIZED = ((rx_frame.data.u8[2] & 0x08) >> 3) != 0;
      }
      break;

    case 0x3B4:  // 100ms: Remaining energy (*10 Wh) & Max energy (*100 Wh)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        uint16_t soe_hd = ((rx_frame.data.u8[4] & 0x03) << 12) | (rx_frame.data.u8[5] << 4) |
                          ((rx_frame.data.u8[6] & 0xF0) >> 4);
        uint16_t soe_max = ((rx_frame.data.u8[6] & 0x07) << 8) | rx_frame.data.u8[7];
        if (soe_hd > 0 && soe_hd < 0x3FF0) {
          HV_BATT_SOE_HD = soe_hd;
        }
        if (soe_max > 100 && soe_max <= 2000) {
          HV_BATT_SOE_MAX = soe_max;
        }
      }
      break;

    case 0x414:  // 100ms (DLC=7): Real power (100W signed)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC >= 3) {
        HV_BATT_REAL_POWER_HD =
            static_cast<int16_t>((rx_frame.data.u8[1] << 8) | rx_frame.data.u8[2]) >> 1;
      }
      break;

    case 0x554:  // 100ms: Peak discharge/charge & nominal charge power limits
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        HV_BATT_PEAK_DISCH_POWER_HD = (rx_frame.data.u8[1] << 6) | (rx_frame.data.u8[2] >> 2);
        HV_BATT_PEAK_CH_POWER_HD =
            ((rx_frame.data.u8[2] & 0x03) << 12) | (rx_frame.data.u8[3] << 4) | (rx_frame.data.u8[4] >> 4);
        HV_BATT_NOM_CH_POWER_HD =
            ((rx_frame.data.u8[4] & 0x0F) << 10) | (rx_frame.data.u8[5] << 2) | (rx_frame.data.u8[6] >> 6);
      }
      break;

    case 0x4D4:  // 100ms: Stable charge/discharge & nominal discharge power limits
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        HV_BATT_STABLE_CH_POWER_HD = (rx_frame.data.u8[1] << 6) | (rx_frame.data.u8[2] >> 2);
        HV_BATT_STABLE_DISCH_POWER_HD =
            ((rx_frame.data.u8[2] & 0x03) << 12) | (rx_frame.data.u8[3] << 4) | (rx_frame.data.u8[4] >> 4);
        HV_BATT_NOMINAL_DISCH_POWER_HD =
            ((rx_frame.data.u8[4] & 0x0F) << 10) | (rx_frame.data.u8[5] << 2) | (rx_frame.data.u8[6] >> 6);
      }
      break;

    case 0x314:  // 100ms: Min allowed discharge voltage
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC >= 3) {
        MIN_ALLOW_DISCHRG_VOLTAGE = (rx_frame.data.u8[1] << 3) | (rx_frame.data.u8[2] >> 5);
      }
      break;

    case 0x574:  // 1000ms: 4 x 13-bit Insulation resistances (with bit 12 fix on signal #4)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC >= 7) {
        HV_BATT_FC_INSU_MINUS_RES = (rx_frame.data.u8[0] << 5) | (rx_frame.data.u8[1] >> 3);
        HV_BATT_FC_VHL_INSU_PLUS_RES =
            ((rx_frame.data.u8[1] & 0x07) << 10) | (rx_frame.data.u8[2] << 2) | ((rx_frame.data.u8[3] & 0xC0) >> 6);
        HV_BATT_ONLY_INSU_MINUS_RES = ((rx_frame.data.u8[3] & 0x3F) << 7) | (rx_frame.data.u8[4] >> 1);
        HV_BATT_FC_INSU_PLUS_RES =
            ((rx_frame.data.u8[4] & 0x01) << 12) | (rx_frame.data.u8[5] << 4) | (rx_frame.data.u8[6] >> 4);
      }
      break;

    case 0x583:  // 1000ms: Alerts, Contactor Opening Reason, Temp sensor count, Cell count
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC >= 7) {
        if (rx_frame.data.u8[2] < 0xFA) {
          TEMPERATURE_MINIMUM_C = static_cast<int8_t>(static_cast<int16_t>(rx_frame.data.u8[2]) - 40);
        }
        ALERT_BATT = (rx_frame.data.u8[3] & 0x80) != 0;
        ALERT_TEMP_DIFF = (rx_frame.data.u8[3] & 0x40) != 0;
        ALERT_HIGH_TEMP = (rx_frame.data.u8[3] & 0x20) != 0;
        ALERT_OVERVOLTAGE = (rx_frame.data.u8[3] & 0x10) != 0;
        ALERT_LOW_SOC = (rx_frame.data.u8[3] & 0x08) != 0;
        ALERT_HIGH_SOC = (rx_frame.data.u8[3] & 0x04) != 0;
        ALERT_CELL_OVERVOLTAGE = (rx_frame.data.u8[3] & 0x02) != 0;
        ALERT_CELL_UNDERVOLTAGE = (rx_frame.data.u8[3] & 0x01) != 0;
        ALERT_SOC_JUMP = (rx_frame.data.u8[4] & 0x80) != 0;
        ALERT_CELL_POOR_CONSIST = (rx_frame.data.u8[4] & 0x40) != 0;
        ALERT_OVERCHARGE = (rx_frame.data.u8[4] & 0x20) != 0;
        CONTACTOR_OPENING_REASON = (rx_frame.data.u8[4] & 0x1C) >> 2;
        if (rx_frame.data.u8[5] > 0 && rx_frame.data.u8[5] <= 56) {
          NUMBER_OF_TEMPERATURE_SENSORS_IN_BATTERY = rx_frame.data.u8[5];
          for (uint8_t i = NUMBER_OF_TEMPERATURE_SENSORS_IN_BATTERY; i < 56; i++) {
            celltemp_valid[i] = false;
          }
        }
        if (rx_frame.data.u8[6] >= 80 && rx_frame.data.u8[6] <= 108) {
          NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY = rx_frame.data.u8[6];
          for (uint8_t i = NUMBER_OF_CELL_MEASUREMENTS_IN_BATTERY; i < 108; i++) {
            cellvoltages[i] = 0;
          }
        }
      }
      break;

    case 0x5A3:  // 1000ms: Direct Max & Min cell voltage (mV) + cell indices
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC == 8) {
        CELL_MAX_IDX_5A3 = rx_frame.data.u8[2];
        CELL_MAX_MV_5A3 = ((rx_frame.data.u8[3] << 8) | rx_frame.data.u8[4]) >> 2;
        CELL_MIN_IDX_5A3 = rx_frame.data.u8[5];
        CELL_MIN_MV_5A3 = ((rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7]) >> 2;
      }
      break;

    case 0x5B5:  // 1000ms: SOH (0.1% -> 0x3E8 = 100.0%)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC >= 2) {
        HV_BATT_SOH = (rx_frame.data.u8[0] << 4) | (rx_frame.data.u8[1] >> 4);
      }
      break;

    case 0x774:  // Stellantis JDD live fault broadcast: 99 [B0] [B1] [FTB] FF FF FF FF
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.DLC >= 4 && rx_frame.data.u8[0] == 0x99 && rx_frame.data.u8[1] != 0xFF) {
        jdd_dtc_b0 = rx_frame.data.u8[1];
        jdd_dtc_b1 = rx_frame.data.u8[2];
        jdd_dtc_ftb = rx_frame.data.u8[3];
        jdd_dtc_valid = true;
      }
      break;

    case 0x694:  // UDS diagnostic reset responses (Contactor / Collision / Isolation)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (UserRequestContactorReset) {
        if (rx_frame.data.u8[0] == 0x06 && rx_frame.data.u8[1] == 0x50 && rx_frame.data.u8[2] == 0x03) {
          ContactorResetStatemachine = 2;
        }
        if (rx_frame.data.u8[0] == 0x05 && rx_frame.data.u8[1] == 0x71 && rx_frame.data.u8[2] == 0x01) {
          ContactorResetStatemachine = 4;
        }
        if (rx_frame.data.u8[0] == 0x05 && rx_frame.data.u8[1] == 0x71 && rx_frame.data.u8[2] == 0x03) {
          if (rx_frame.data.u8[5] == 0x01) {
            ContactorResetStatemachine = 4;
          } else if (rx_frame.data.u8[5] == 0x02) {
            ContactorResetStatemachine = COMPLETED_STATE;
            UserRequestContactorReset = false;
            timeSpentContactorReset = COMPLETED_STATE;
          }
        }
      } else if (UserRequestCollisionReset) {
        if (rx_frame.data.u8[0] == 0x06 && rx_frame.data.u8[1] == 0x50 && rx_frame.data.u8[2] == 0x03) {
          CollisionResetStatemachine = 2;
        }
        if (rx_frame.data.u8[0] == 0x05 && rx_frame.data.u8[1] == 0x71 && rx_frame.data.u8[2] == 0x01) {
          CollisionResetStatemachine = 4;
        }
        if (rx_frame.data.u8[0] == 0x05 && rx_frame.data.u8[1] == 0x71 && rx_frame.data.u8[2] == 0x03) {
          if (rx_frame.data.u8[5] == 0x01) {
            CollisionResetStatemachine = 4;
          } else if (rx_frame.data.u8[5] == 0x02) {
            CollisionResetStatemachine = COMPLETED_STATE;
            UserRequestCollisionReset = false;
            timeSpentCollisionReset = COMPLETED_STATE;
          }
        }
      } else if (UserRequestIsolationReset) {
        if (rx_frame.data.u8[0] == 0x06 && rx_frame.data.u8[1] == 0x50 && rx_frame.data.u8[2] == 0x03) {
          IsolationResetStatemachine = 2;
        }
        if (rx_frame.data.u8[0] == 0x05 && rx_frame.data.u8[1] == 0x71 && rx_frame.data.u8[2] == 0x01) {
          IsolationResetStatemachine = 4;
        }
        if (rx_frame.data.u8[0] == 0x05 && rx_frame.data.u8[1] == 0x71 && rx_frame.data.u8[2] == 0x03) {
          if (rx_frame.data.u8[5] == 0x01) {
            IsolationResetStatemachine = 4;
          } else if (rx_frame.data.u8[5] == 0x02) {
            IsolationResetStatemachine = COMPLETED_STATE;
            UserRequestIsolationReset = false;
            timeSpentIsolationReset = COMPLETED_STATE;
          }
        }
      }
      break;

    default:
      break;
  }
}

uint16_t EcmpBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  switch (pid) {
    case PID_WELD_CHECK: pid_welding_detection = value; break;
    case PID_CONT_REASON_OPEN: pid_reason_open = value; break;
    case PID_CONTACTOR_STATUS: pid_contactor_status = value; break;
    case PID_INSULATION_NEG: pid_insulation_res_neg = value; break;
    case PID_INSULATION_POS: pid_insulation_res_pos = value; break;
    case PID_INSULATION_RES: pid_insulation_res = value; break;
    case PID_WIRE_CRASH: pid_wire_crash = value; break;
    case PID_12V: pid_12v = value; break;
    case PID_HVIL_STATE: pid_hvil_state = value; break;
    case PID_BMS_STATE: pid_bms_state = value; break;
    case PID_DATE_OF_MANUFACTURE: pid_date_of_manufacture = value; break;
    case PID_BATTERY_SERIAL:
      if (length >= 14) {
        memcpy(pid_battery_serial, data, length > 15 ? 15 : length);
      }
      break;
    default:
      break;
  }
  return 0;
}

void EcmpBattery::transmit_can(unsigned long currentMillis) {
  static bool auto_weld_reset_done = false;
  static uint8_t slice_5ms = 0;
  static unsigned long first_rx_ms = 0;

  // 1. If BMS hasn't been seen yet, send a gentle wakeup ping every 100ms
  if (datalayer_battery->status.CAN_battery_still_alive == 0) {
    first_rx_ms = 0;
    if (currentMillis - previousMillis100 >= INTERVAL_100_MS) {
      previousMillis100 = currentMillis;
      TX_27A.data = {0x8E, 0x14, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
      transmit_can_frame(&TX_27A);
    }
    return;
  }

  // 2. Listen passively for 600ms after first RX so the initial 26-frame 0x334 cell scan completes cleanly
  if (first_rx_ms == 0) {
    first_rx_ms = currentMillis;
  }
  if (currentMillis - first_rx_ms < 600) {
    return;
  }

  // 3. Auto-clear a false contactor weld latch once physical HV terminal voltage is proven < 20V
  if (cmd_state == CMD_IDLE && CONTACTORS_STATE == 0 &&
      HV_BATT_REAL_VOLT_HD < 200 && HV_BATT_COP_VOLTAGE < 200 &&
      pid_welding_detection != 0 && pid_welding_detection != NOT_SAMPLED_YET &&
      !auto_weld_reset_done && !UserRequestContactorReset) {
    UserRequestContactorReset = true;
    ContactorResetStatemachine = 0;
    timeSpentContactorReset = 0;
    auto_weld_reset_done = true;
  }

  bool reset_active = UserRequestContactorReset || UserRequestCollisionReset || UserRequestIsolationReset;
  bool want_open = (datalayer.system.status.system_status == FAULT) || reset_active;

  // 4. Contactor-closing state machine with 3.0s + <20V weld-check guard
  if (want_open) {
    if (cmd_state != CMD_IDLE) {
      cmd_state = CMD_IDLE;
      state_entered_ms = currentMillis;
      closed_confirmed_ms = 0;
    }
  } else {
    if (state_entered_ms == 0) {
      state_entered_ms = currentMillis;
    }
    unsigned long elapsed = currentMillis - state_entered_ms;
    switch (cmd_state) {
      case CMD_IDLE:
        closed_confirmed_ms = 0;
        if (elapsed >= 3000 && datalayer_battery->status.CAN_battery_still_alive > 0 &&
            HV_BATT_REAL_VOLT_HD < 200 && HV_BATT_COP_VOLTAGE < 200) {
          cmd_state = CMD_WAKE_EDGE;
          state_entered_ms = currentMillis;
        }
        break;

      case CMD_WAKE_EDGE:
        if (elapsed >= 150) {
          cmd_state = CMD_PRECHARGE_REQ;
          state_entered_ms = currentMillis;
          closed_confirmed_ms = 0;
        }
        break;

      case CMD_PRECHARGE_REQ:
        if (CONTACTORS_STATE == 2) {
          if (closed_confirmed_ms == 0) {
            closed_confirmed_ms = currentMillis;
          } else if (currentMillis - closed_confirmed_ms >= 180) {
            cmd_state = CMD_CLOSED_HOLD;
            state_entered_ms = currentMillis;
          }
        } else {
          closed_confirmed_ms = 0;
          if (elapsed >= 3000) {
            cmd_state = CMD_IDLE;
            state_entered_ms = currentMillis;
          }
        }
        break;

      case CMD_CLOSED_HOLD:
        if (CONTACTORS_STATE == 0) {
          if (elapsed >= 500) {
            cmd_state = CMD_IDLE;
            state_entered_ms = currentMillis;
          }
        } else {
          state_entered_ms = currentMillis;
        }
        break;
    }
  }

  bool hv_bus_active = (cmd_state == CMD_CLOSED_HOLD) || (HV_BATT_REAL_VOLT_HD > 200);

  // 5. UDS PID polling & Read/Erase DTC (called every loop so Read DTC & ISO-TP Flow Control work immediately!)
  if (!reset_active) {
    transmit_uds_can(currentMillis);
  }

  // 6. 250 ms UDS reset state machines
  if (currentMillis - previousMillis250 >= INTERVAL_250_MS) {
    previousMillis250 = currentMillis;
    if (UserRequestContactorReset) {
      if (ContactorResetStatemachine == 0) { transmit_can_frame(&ECMP_DIAG_START); ContactorResetStatemachine = 1; }
      if (ContactorResetStatemachine == 2) { transmit_can_frame(&ECMP_CONTACTOR_RESET_START); ContactorResetStatemachine = 3; }
      if (ContactorResetStatemachine == 4) { transmit_can_frame(&ECMP_CONTACTOR_RESET_PROGRESS); ContactorResetStatemachine = 5; }
      if (++timeSpentContactorReset > 40) {
        UserRequestContactorReset = false; ContactorResetStatemachine = COMPLETED_STATE; timeSpentContactorReset = COMPLETED_STATE;
      }
    } else if (UserRequestCollisionReset) {
      if (CollisionResetStatemachine == 0) { transmit_can_frame(&ECMP_DIAG_START); CollisionResetStatemachine = 1; }
      if (CollisionResetStatemachine == 2) { transmit_can_frame(&ECMP_COLLISION_RESET_START); CollisionResetStatemachine = 3; }
      if (CollisionResetStatemachine == 4) { transmit_can_frame(&ECMP_COLLISION_RESET_PROGRESS); CollisionResetStatemachine = 5; }
      if (++timeSpentCollisionReset > 40) {
        UserRequestCollisionReset = false; CollisionResetStatemachine = COMPLETED_STATE; timeSpentCollisionReset = COMPLETED_STATE;
      }
    } else if (UserRequestIsolationReset) {
      if (IsolationResetStatemachine == 0) { transmit_can_frame(&ECMP_DIAG_START); IsolationResetStatemachine = 1; }
      if (IsolationResetStatemachine == 2) { transmit_can_frame(&ECMP_ISOLATION_RESET_START); IsolationResetStatemachine = 3; }
      if (IsolationResetStatemachine == 4) { transmit_can_frame(&ECMP_ISOLATION_RESET_PROGRESS); IsolationResetStatemachine = 5; }
      if (++timeSpentIsolationReset > 40) {
        if (countIsolationReset < 4) { countIsolationReset++; IsolationResetStatemachine = 0; timeSpentIsolationReset = 0; }
        else { UserRequestIsolationReset = false; IsolationResetStatemachine = COMPLETED_STATE; timeSpentIsolationReset = COMPLETED_STATE; countIsolationReset = 0; }
      }
    }
  }

  // ============================================================================
  // 7. Proven 5 ms Micro-Slice Scheduler (verified 10.0 / 40.0 / 50.0 / 100.0 / 500.0 / 1000.0 ms!)
  // ============================================================================
  if (currentMillis - previousMillis10 >= 5) {
    previousMillis10 = currentMillis;
    slice_5ms = (slice_5ms + 1) % 200;  // 200 * 5ms = 1000ms full cycle

    // Even 5ms ticks (every 10ms): send 0x1F8 + 0x186 (+ 0x342 every 40ms)
    if ((slice_5ms & 1) == 0) {
      counter_10ms = (counter_10ms + 1) & 0x0F;
      if (hv_bus_active) {
        TX_186.data = {0x00, 0x00, 0x01, 0x00, 0x00, 0x00, 0x43, 0x80};
        TX_1F8.data = {0x00, 0x00, 0xA0, 0x14, 0x7F, 0xFC, 0x01, 0x00};
      } else if (cmd_state == CMD_PRECHARGE_REQ && (CONTACTORS_STATE >= 1 || (currentMillis - state_entered_ms) >= 80)) {
        TX_186.data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x43, 0x80};
        TX_1F8.data = {0x00, 0xA2, 0x94, 0x50, 0x7F, 0xFC, 0x01, 0x00};
      } else {
        TX_186.data = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
        TX_1F8.data = {0x00, 0xA2, 0x94, 0x50, 0x7F, 0xFC, 0x01, 0x00};
      }
      apply_psa_checksum(TX_1F8, 0, counter_10ms, false);
      apply_psa_checksum(TX_186, 0, counter_10ms, false);
      transmit_can_frame(&TX_1F8);
      transmit_can_frame(&TX_186);

      if ((slice_5ms % 8) == 0) {  // Every 40ms
        counter_40ms = (counter_40ms + 1) & 0x0F;
        if (cmd_state == CMD_IDLE) {
          TX_342.data = {0x00, 0x00, 0x01, 0x28, 0x00, 0x00, 0x00, 0x80};
        } else if (cmd_state == CMD_WAKE_EDGE || cmd_state == CMD_PRECHARGE_REQ) {
          TX_342.data = {0x00, 0x00, 0x41, 0x28, 0x00, 0x00, 0x00, 0x80};
        } else {
          TX_342.data = {0x00, 0x64, 0x41, 0x28, 0x00, 0x00, 0x00, 0x80};
        }
        apply_psa_checksum(TX_342, 0, counter_40ms, false);
        transmit_can_frame(&TX_342);
      }
    } else {
      // Odd 5ms ticks: send 0x17B + 0x27A (50ms) + staggered 100ms/500ms/1000ms slot
      apply_psa_checksum(TX_17B, 7, counter_10ms, true);
      transmit_can_frame(&TX_17B);

      if ((slice_5ms % 10) == 5) {  // Every 50ms: ALWAYS keep Byte 4 = 0x20 so BMS never hits 3s CAN sleep!
        if (cmd_state == CMD_IDLE) {
          TX_27A.data = {0x8E, 0x14, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
        } else if (cmd_state == CMD_WAKE_EDGE) {
          if ((currentMillis - state_entered_ms) < 75) {
            TX_27A.data = {0x8E, 0x14, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
          } else {
            TX_27A.data = {0x8E, 0x34, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
          }
        } else if (cmd_state == CMD_PRECHARGE_REQ) {
          TX_27A.data = {0x8E, 0x34, 0x00, 0x00, 0x20, 0x00, 0x00, 0x00};
        } else {
          TX_27A.data = {0x4F, 0x58, 0x00, 0x00, 0x24, 0x00, 0x00, 0x00};
        }
        transmit_can_frame(&TX_27A);
      }

      uint8_t odd_slot = (slice_5ms / 2) % 10;
      switch (odd_slot) {
        case 0:
          counter_100ms = (counter_100ms + 1) & 0x0F;
          if (cmd_state == CMD_IDLE || cmd_state == CMD_WAKE_EDGE) {
            TX_448.data.u8[1] = 0x00;
          } else if (cmd_state == CMD_PRECHARGE_REQ) {
            TX_448.data.u8[1] = 0x60;
          } else {
            TX_448.data.u8[1] = 0x20;
          }
          apply_psa_checksum(TX_448, 0, counter_100ms, false);
          transmit_can_frame(&TX_448);
          break;
        case 1:
          TX_398.data.u8[1] = hv_bus_active ? 0x1E : 0x00;
          apply_psa_checksum(TX_398, 0, counter_100ms, false);
          transmit_can_frame(&TX_398);
          break;
        case 2:
          TX_422.data.u8[5] = (cmd_state == CMD_CLOSED_HOLD) ? 0x10 : 0x00;
          apply_psa_checksum(TX_422, 0, counter_100ms, false);
          transmit_can_frame(&TX_422);
          break;
        case 3:
          apply_psa_checksum(TX_441, 0, counter_100ms, false);
          apply_psa_checksum(TX_458, 0, counter_100ms, false);
          transmit_can_frame(&TX_441);
          transmit_can_frame(&TX_458);
          break;
        case 4:
          TX_4F1.data.u8[5] = hv_bus_active ? 0x20 : 0x00;
          apply_psa_checksum(TX_4D1, 0, counter_100ms, false);
          apply_psa_checksum(TX_4F1, 0, counter_100ms, false);
          transmit_can_frame(&TX_4D1);
          transmit_can_frame(&TX_4F1);
          break;
        case 5:
          TX_526.data.u8[3] = hv_bus_active ? 0x06 : 0x00;
          transmit_can_frame(&TX_526);
          transmit_can_frame(&TX_382);
          break;
        case 6:
          if (cmd_state == CMD_CLOSED_HOLD) {
            TX_541.data = {0x00, 0x39, 0x9C, 0x07, 0xD8, 0x9C, 0x40, 0x00};
          } else {
            TX_541.data = {0x00, 0x00, 0x54, 0x00, 0x10, 0x9C, 0x40, 0x00};
          }
          apply_psa_checksum(TX_541, 0, counter_100ms, false);
          transmit_can_frame(&TX_541);
          break;
        case 7:
          TX_3E2.data.u8[4] = (cmd_state == CMD_IDLE) ? 0x01 : 0x24;
          transmit_can_frame(&TX_3E2);
          transmit_can_frame(&TX_482);
          break;
        case 8:
          // Reserved for 1000ms Network Management frame 0x591
          if (slice_5ms == 97) {
            transmit_can_frame(&TX_591);
          }
          break;
        case 9:
          if (slice_5ms == 19 || slice_5ms == 119) {  // 500 ms
            counter_500ms = (counter_500ms + 1) & 0x0F;
            apply_psa_checksum(TX_531, 0, counter_500ms, false);
            transmit_can_frame(&TX_531);
          } else if (slice_5ms == 59) {  // 1000 ms (Keep B4 = 0xE6 AWAKE!)
            TX_402.data.u8[4] = 0xE6;
            TX_402.data.u8[6] = (cmd_state == CMD_CLOSED_HOLD) ? 0x22 : 0x00;
            transmit_can_frame(&TX_402);
            transmit_can_frame(&TX_551);
          } else if (slice_5ms == 159) {  // 1000 ms
            ticks_552 += 10;
            TX_552.data.u8[0] = (ticks_552 >> 24) & 0xFF;
            TX_552.data.u8[1] = (ticks_552 >> 16) & 0xFF;
            TX_552.data.u8[2] = (ticks_552 >> 8) & 0xFF;
            TX_552.data.u8[3] = ticks_552 & 0xFF;
            transmit_can_frame(&TX_552);
            transmit_can_frame(&TX_786);
          }
          break;
      }
    }
  }
}

void EcmpBattery::setup(void) {
  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';
  datalayer_battery->info.number_of_cells = DEFAULT_NUMBER_OF_CELLS;
  datalayer_battery->info.total_capacity_Wh = 54000;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_DV;
  datalayer.system.status.battery_allows_contactor_closing = true;

  // UDS diagnostics on 0x6B4 (req) / 0x694 (rsp) — only eCMP v2 supported PIDs
  setup_uds(0x6B4, 0x694);
  static const uint16_t pid_scan_list[] = {
      PID_WELD_CHECK,
      PID_CONT_REASON_OPEN,
      PID_CONTACTOR_STATUS,
      PID_INSULATION_NEG,
      PID_INSULATION_POS,
      PID_INSULATION_RES,
      PID_WIRE_CRASH,
      PID_12V,
      PID_HVIL_STATE,
      PID_BMS_STATE,
      PID_BATTERY_SERIAL,
      PID_DATE_OF_MANUFACTURE,
  };
  set_pid_scan_list(pid_scan_list, sizeof(pid_scan_list) / sizeof(pid_scan_list[0]));
}