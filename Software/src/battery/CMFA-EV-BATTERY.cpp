#include "CMFA-EV-BATTERY.h"
#include <Arduino.h>
#include <cstring>
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../devboard/utils/events.h"
#include "BATTERIES.h"

uint16_t CmfaEvBattery::rescale_raw_SOC(uint32_t raw_SOC) {
  uint32_t calc_soc = raw_SOC / 4;
  return (calc_soc > 10000) ? 10000 : (uint16_t)calc_soc;
}

static int32_t decode_balance_word(uint32_t raw) {
  return (int32_t)(raw - 0x80000000u);
}
static int32_t bal_mAh(int32_t v) {
  return (v == INT32_MIN) ? 0 : (v * 125) / 128;
}
static int32_t bal_s(int32_t v) {
  return (v == INT32_MIN) ? 0 : (v * 225) / 64;
}

static String decode_dtc_3b(const uint8_t* b) {
  static const char pfx[4] = {'P', 'C', 'B', 'U'};
  char buf[10];
  snprintf(buf, sizeof(buf), "%c%u%X%02X%02X", pfx[(b[0] >> 6) & 0x03], (b[0] >> 4) & 0x03, b[0] & 0x0F, b[1], b[2]);
  return String(buf);
}

uint8_t CmfaEvBattery::decode_fault_severity(uint8_t b3_127, uint8_t b2_3d7) {
  const uint8_t s1 = (b3_127 >> 2) & 0x03;
  const uint8_t s2 = (b3_127 >> 4) & 0x03;
  const uint8_t s3 = (b2_3d7 >> 2) & 0x03;
  if (s3 == 2) return 3;
  if (s2 == 2) return 2;
  if (s1 == 2) return 1;
  return (s1 == 1 && s2 == 1) ? 0 : FAULT_SEVERITY_UNKNOWN;
}

int32_t CmfaEvBattery::decode_isolation_kOhm(uint16_t raw_431) {
  const uint16_t val = raw_431 >> 2;
  return (val == 0x3FFF) ? -1 : (int32_t)(val / 5);
}

void CmfaEvBattery::enable_lishen_mode() {
  if (is_lishen_bms) {
    return;
  }
  is_lishen_bms = true;
  km_finalized = true;
  if (pack_time_life == 0) {
    pack_time_life = 0x012AD9;
  }

  static const uint16_t pid_scan_list_lishen[] = {
      PID_POLL_LISHEN_ABS_TIME_SAVED, PID_POLL_ABSOLUTE_TIME_SAVED, PID_POLL_BALANCE_SWITCHES,
      PID_POLL_SOH_AVERAGE, PID_POLL_PACK_VOLTAGE, PID_POLL_AVERAGE_VOLTAGE_OF_CELLS,
      PID_POLL_HIGHEST_CELL_VOLTAGE, PID_POLL_LOWEST_CELL_VOLTAGE,
      PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE, PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE,
      PID_POLL_12V_BATTERY, PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING,
      PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING, PID_POLL_CUMULATIVE_ENERGY_IN_REGEN,
      PID_POLL_SOCZ, PID_POLL_USOC, PID_POLL_SOC_MIN, PID_POLL_SOC_MAX,
      PID_POLL_100MS_CURRENT, PID_POLL_INSTANT_CURRENT,
      PID_POLL_AVERAGE_TEMPERATURE, PID_POLL_MIN_TEMPERATURE, PID_POLL_MAX_TEMPERATURE,
      PID_POLL_MAX_REGEN, PID_POLL_MAX_DISCHARGE_POWER, PID_POLL_MAX_CHARGE_POWER,
      PID_POLL_END_OF_CHARGE_FLAG, PID_POLL_INTERLOCK_FLAG,
      PID_POLL_BALANCE_CAPACITY_TOTAL, PID_POLL_BALANCE_TIME_TOTAL,
      PID_POLL_BALANCE_CAPACITY_SLEEP, PID_POLL_BALANCE_TIME_SLEEP,
      PID_POLL_BALANCE_CAPACITY_WAKE, PID_POLL_BALANCE_TIME_WAKE,
      PID_POLL_BMS_STATE, PID_POLL_SAFETY_MODE_ROOT_CAUSE, PID_POLL_TEMPORISATION,
      PID_POLL_SOH_AVAILABLE_POWER, PID_POLL_SOH_GENERATED_POWER,
      PID_POLL_PACK_TIME_LIFE, PID_POLL_BALANCE_SWITCHES,
      PID_POLL_CELL_1, PID_POLL_CELL_2, PID_POLL_CELL_3, PID_POLL_CELL_4, PID_POLL_CELL_5, PID_POLL_CELL_6,
      PID_POLL_CELL_7, PID_POLL_CELL_8, PID_POLL_CELL_9, PID_POLL_CELL_10, PID_POLL_CELL_11, PID_POLL_CELL_12,
      PID_POLL_CELL_13, PID_POLL_CELL_14, PID_POLL_CELL_15, PID_POLL_CELL_16, PID_POLL_CELL_17, PID_POLL_CELL_18,
      PID_POLL_CELL_19, PID_POLL_CELL_20, PID_POLL_CELL_21, PID_POLL_CELL_22, PID_POLL_CELL_23, PID_POLL_CELL_24,
      PID_POLL_CELL_25, PID_POLL_CELL_26, PID_POLL_CELL_27, PID_POLL_CELL_28, PID_POLL_CELL_29, PID_POLL_CELL_30,
      PID_POLL_CELL_31, PID_POLL_CELL_32, PID_POLL_CELL_33, PID_POLL_CELL_34, PID_POLL_CELL_35, PID_POLL_CELL_36,
      PID_POLL_CELL_37, PID_POLL_CELL_38, PID_POLL_CELL_39, PID_POLL_CELL_40, PID_POLL_CELL_41, PID_POLL_CELL_42,
      PID_POLL_CELL_43, PID_POLL_CELL_44, PID_POLL_CELL_45, PID_POLL_CELL_46, PID_POLL_CELL_47, PID_POLL_CELL_48,
      PID_POLL_CELL_49, PID_POLL_CELL_50, PID_POLL_CELL_51, PID_POLL_CELL_52, PID_POLL_CELL_53, PID_POLL_CELL_54,
      PID_POLL_CELL_55, PID_POLL_CELL_56, PID_POLL_CELL_57, PID_POLL_CELL_58, PID_POLL_CELL_59, PID_POLL_CELL_60,
      PID_POLL_CELL_61, PID_POLL_CELL_62, PID_POLL_CELL_63, PID_POLL_CELL_64, PID_POLL_CELL_65, PID_POLL_CELL_66,
      PID_POLL_CELL_67, PID_POLL_CELL_68, PID_POLL_CELL_69, PID_POLL_CELL_70, PID_POLL_CELL_71, PID_POLL_CELL_72,
  };
  set_pid_scan_list(pid_scan_list_lishen, sizeof(pid_scan_list_lishen) / sizeof(pid_scan_list_lishen[0]));
}

void CmfaEvBattery::set_fake_soh(float mode) {
  int cmd = (int)(mode + 0.5f);
  bool was_sleeping = (operating_mode == 2);
  bool was_idle_rev = (operating_mode == 0);
  unsigned long now = millis();

  if (cmd == 4 && !was_sleeping) {
    // Lishen NVROL UDS sequence (10 03 -> 31 01 B0 09 -> 10 03 -> 2E 92 81 01 -> Mode 2 Sleep)
    nvrol_step = 1;
    nvrol_step_ms = now;
    nvrol_status = "Running NVROL...";
    return;
  }
  if (cmd == 5 && !was_sleeping) {
    // Clear LBC2 (0x796) DTCs and read back
    lbc2_clear_step = 1;
    lbc2_clear_ms = now;
    lbc2_dtc_str = "Clearing LBC2...";
    return;
  }

  if (cmd == 1) {
    if (operating_mode == 1) {
      operating_mode = 0;
      transition_from_idle_rev = false;
    } else {
      operating_mode = 1;
      transition_from_idle_rev = was_idle_rev;
    }
    mode_enter_ms = now;
  } else if (cmd == 2) {
    if (was_sleeping) {
      operating_mode = is_lishen_bms ? 3 : 1;  // Wake into SlowChg on Lishen, True Idle Bal on Sunwoda
      transition_from_idle_rev = false;
      mode_enter_ms = now;
    } else {
      operating_mode = 2;
      sleep_seq_start_ms = now;
      charge_power_w = 0;
      discharge_power_w = 0;
      return;
    }
  } else if (cmd == 3) {
    operating_mode = (operating_mode == 3) ? 1 : 3;
    transition_from_idle_rev = false;
    mode_enter_ms = now;
  } else {
    operating_mode = 0;
    transition_from_idle_rev = false;
    mode_enter_ms = now;
  }

  // Exact real-car 30 7F / 33 7F wakeup burst when waking from NVROL Sleep
  if (was_sleeping && operating_mode != 2) {
    has_rx_127 = false;
    waking_from_sleep = true;
    wake_burst_start_ms = now;
    wake_burst_stage = 0;
    wake_burst_cycle = 0xFF;
    wakeup_started = false;
    cold_boot_complete = false;
    subslot_100ms = 0;
    rx_127_b0 = 0;
    rx_3d7_b0 = 0;
    rx_43c_b0 = 0;
  }
}

void CmfaEvBattery::update_values() {
  if (operating_mode == 2 || waking_from_sleep) {
    datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
  }
  if (is_lishen_bms) {
    datalayer_battery->status.soh_pptt = (soh_average != 0) ? soh_average : (SOH * 100);
  } else if (soh_average != 10000 && soh_average != 0) {
    datalayer_battery->status.soh_pptt = soh_average * 50;
  } else {
    datalayer_battery->status.soh_pptt = (SOH * 100);
  }

  datalayer_battery->status.real_soc = rescale_raw_SOC(SOC_raw);
  datalayer_battery->status.current_dA = (((int32_t)current_raw - 2000) * 10) / 4;
  datalayer_battery->status.voltage_dV = pack_voltage * 5;
  datalayer_battery->info.total_capacity_Wh = 27000;
  datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
      (static_cast<double>(datalayer_battery->status.real_soc) / 10000) * datalayer_battery->info.total_capacity_Wh);

  if (operating_mode == 2) {
    charge_power_w = 0;
    discharge_power_w = 0;
    datalayer_battery->status.max_charge_power_W = 0;
    datalayer_battery->status.max_discharge_power_W = 0;
  } else if (user_selected_use_estimated_charge_limits) {
    datalayer_battery->status.max_charge_power_W = datalayer_battery->status.override_charge_power_W;
    datalayer_battery->status.max_discharge_power_W = datalayer_battery->status.override_discharge_power_W;
  } else {
    datalayer_battery->status.max_charge_power_W = charge_power_w;
    datalayer_battery->status.max_discharge_power_W = discharge_power_w;
  }

  datalayer_battery->status.temperature_min_dC = (lowest_cell_temperature * 10);
  datalayer_battery->status.temperature_max_dC = (highest_cell_temperature * 10);
  datalayer_battery->status.cell_min_voltage_mV = lowest_cell_voltage_mv;
  datalayer_battery->status.cell_max_voltage_mV = highest_cell_voltage_mv;

  if (lead_acid_voltage < 11000) {
    set_event(EVENT_12V_LOW, lead_acid_voltage, battery_index);
  }
}

template <typename T>
inline String& operator<<(String& str, const T& value) {
  str += value;
  return str;
}

static const char* decode_901e(uint8_t v) {
  switch (v) {
    case 0: return "NotUsed(0)";
    case 1: return "SlowChg(1)";
    case 2: return "FastChg(2)";
    case 3: return "Init(3)";
    case 4: return "Transitory(4)";
    case 5: return "Normal(5)";
    case 6: return "QuickDrop(6)";
    case 7: return "Unavail(7)";
    default: return "...";
  }
}

static const char* decode_901f(uint8_t v) {
  switch (v) {
    case 0: return "NoReq(0)";
    case 1: return "SlowChg(1)";
    case 2: return "FastChg(2)";
    case 3: return "Normal(3)";
    case 4: return "QuickDrop(4)";
    case 5: return "Cameleon(5)";
    case 6: return "NotUsed(6)";
    case 7: return "Unavail(7)";
    default: return "...";
  }
}

String CmfaEvBattery::get_uds_info_html() {
  String content;
  content.reserve(2400);

  String mode_str;
  if (waking_from_sleep) {
    mode_str = "WAKING BMS (3D3=30 7F -> 33 7F)...";
  } else if (operating_mode == 0) {
    mode_str = "REAL IDLE_REV / NORMAL (3D7=2A, 43C=55, 3D4=C0 72)";
  } else if (operating_mode == 1) {
    mode_str = "TRUE IDLE BALANCE (3D7=24, 43C=95, 3D4=98 02)";
  } else if (operating_mode == 3) {
    mode_str = "EXACT SLOW_CHARGE BAL (3D4=97 22, 135=80 B1)";
  } else {
    unsigned long sleep_elapsed_s = (millis() - sleep_seq_start_ms) / 1000;
    bool bms_silent = (millis() - last_bms_rx_ms) > 1500;
    if (sleep_elapsed_s < 4) {
      mode_str = "SLEEP: NVROL RAMP (" + String(5 - sleep_elapsed_s) + "s)";
    } else if (sleep_elapsed_s < 5) {
      mode_str = "SLEEP: 4-ID PRE-SLEEP (135/3D3/3D4/3D5)";
    } else {
      mode_str = "SLEEP: CAN SILENT (" + String(sleep_elapsed_s - 5) + "s) - BMS " +
                 (bms_silent ? "ASLEEP (0W | Tap Button to Wake)" : "STILL TX (Check Pin B 3FB1!)");
    }
  }

  String status_3d4;
  if (operating_mode == 2 && (millis() - sleep_seq_start_ms >= 5000)) {
    status_3d4 = "SILENT";
  } else if (km_finalized && time_finalized) {
    status_3d4 = "ACTIVE";
  } else {
    status_3d4 = "RETRY(#" + String(time_zero_retries) + ")";
  }

  const char* reload_delay = (operating_mode == 2) ? "2500" : "250";
  uint32_t hrs = absolute_time_saved / 60;
  uint32_t mins = absolute_time_saved % 60;
  int32_t cell_delta = (int32_t)highest_cell_voltage_mv - (int32_t)lowest_cell_voltage_mv;
  uint8_t sev = decode_fault_severity(severity_127, severity_3d7);
  int32_t iso_k = decode_isolation_kOhm(isolation_431);

  float soc_u_pct = is_lishen_bms ? (soc_u / 100.0f) : (soc_u * 0.5f);
  float soc_z_pct = is_lishen_bms ? (soc_z > 6 ? (soc_z - 6) * 0.5f : 0.0f) : (soc_z * 0.5f);
  float soh_pct = is_lishen_bms ? (soh_average / 100.0f) : (soh_average * 0.5f);
  uint32_t soh_pptt_disp = is_lishen_bms ? soh_average : (soh_average * 50u);
  int32_t inst_cur_mA = is_lishen_bms ? (((int32_t)instant_current_raw - 48000) * 25)
                                      : (((int32_t)instant_current_raw - 32767) * 250);
  uint32_t sum_v_mV = is_lishen_bms ? ((average_voltage_of_cells * 125u) / 128u)
                                    : ((average_voltage_of_cells * 125u) / 16u);
  uint32_t pwr_mult = is_lishen_bms ? 10u : 250u;

  // clang-format off
  content << "<h4>BMS Variant: " << (is_lishen_bms ? "LISHEN / ZOE-STYLE (Type B, LBC+LBC2)" : "SUNWODA (Type A, BMSSW590)") << "</h4>"
             "<h4>Mode: " << mode_str << "</h4>"
             "<h4>Balancing Switches (0x912B): " << active_balance_cells << " cells active [" << balance_hex_status << "]</h4>"
             "<h4><button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=0').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#2e7d32;margin:4px'>Normal (IDLE_REV)</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=1').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#00838f;margin:4px'>True Idle Balance</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=2').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#6a1b9a;margin:4px'>Sleep / Wake Cycle</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=3').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#e65100;margin:4px'>Exact SlowChg Bal</button>";
  if (is_lishen_bms) {
    content << "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=4').then(()=>setTimeout(()=>location.reload(),1800))\" style='background:#4e342e;margin:4px'>Lishen NVROL Reset</button>"
               "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=5').then(()=>setTimeout(()=>location.reload(),800))\" style='background:#37474f;margin:4px'>Clear LBC2 DTCs</button>";
  }
  content << "</h4>"
             "<h4>SOC U (0x9002): " << soc_u_pct << "% | SOC Z (0x9001): " << soc_z_pct << "%</h4>"
             "<h4>Cells: #" << lowest_cell_voltage_number << " (" << lowest_cell_voltage_mv << "mV) - #" << highest_cell_voltage_number << " (" << highest_cell_voltage_mv << "mV) | Delta: " << cell_delta << "mV</h4>";
  if (is_lishen_bms) {
    content << "<h4>Fault Sev: " << (sev == FAULT_SEVERITY_UNKNOWN ? String("?") : String(sev)) << " | Iso (0x431): " << (iso_k < 0 ? String("?") : String(iso_k) + "k&Omega;") << " | BMS(9259): " << bms_state_9259 << " | TempFlag(9281): " << (temporisation_9281 == 0xFF ? String("?") : String(temporisation_9281)) << "</h4>"
               "<h4>LBC2 DTCs (0x7B6): " << lbc2_dtc_str << " | Safety(9216): " << (safety_mode_root_cause < 0 ? String("?") : "0x" + String(safety_mode_root_cause, HEX)) << " | NVROL: " << nvrol_status << "</h4>"
               "<h4>Bal Cap Tot/Wake/Slp: " << bal_mAh(balance_capacity_total) << " / " << bal_mAh(balance_capacity_wake) << " / " << bal_mAh(balance_capacity_sleep) << " mAh</h4>"
               "<h4>Bal Time Tot/Wake/Slp: " << bal_s(balance_time_total) << " / " << bal_s(balance_time_wake) << " / " << bal_s(balance_time_sleep) << " s</h4>";
    if (cell_soc_min != INT16_MIN && cell_soc_max != INT16_MIN) {
      content << "<h4>Cell SOC Min/Max/Delta: " << (cell_soc_min / 100.0f) << "% / " << (cell_soc_max / 100.0f) << "% / " << ((cell_soc_max - cell_soc_min) / 100.0f) << "%</h4>";
    }
  } else {
    content << "<h4>UDS State (0x901E): " << decode_901e(uds_bms_state_901e) << " | Req (0x901F): " << decode_901f(uds_req_from_can_901f) << " | EOC: " << (end_of_charge ? "STOP(1)" : "OK(0)") << "</h4>";
  }
  content << "<h4>0x127 B0: 0x" << String(rx_127_b0, HEX) << " | 0x3D7 B0: 0x" << String(rx_3d7_b0, HEX) << " | 0x43C B0: 0x" << String(rx_43c_b0, HEX) << "</h4>"
             "<h4>0x3D6 Chg/Dis: " << charge_power_w << "W / " << discharge_power_w << "W | 0x3D4: " << status_3d4 << "</h4>"
             "<h4>SOH Average (0x9003): " << soh_pct << "% (" << soh_pptt_disp << "pptt)</h4>"
             "<h4>Instant / CAN current: " << inst_cur_mA << "mA / " << (((int32_t)current_raw - 2000) * 250) << "mA</h4>"
             "<h4>12V (0x9011): " << lead_acid_voltage << "mV | SumV (0x9006): " << sum_v_mV << "mV</h4>"
             "<h4>Max regen / dis / chg: " << (max_regen_power * pwr_mult) << "W / " << (max_discharge_power * pwr_mult) << "W / " << (maximum_charge_power * pwr_mult) << "W</h4>"
             "<h4>Temp avg / min / max: " << (average_temperature / 10.0f) << " / " << (minimum_temperature / 10.0f) << " / " << (maximum_temperature / 10.0f) << " &deg;C</h4>"
             "<h4>Energy dis / chg: " << cumulative_energy_when_discharging << "Wh / " << cumulative_energy_when_charging << "Wh</h4>"
             "<h4>Batt mileage (0x91CF): " << pack_time_life << "km (was " << int32_t(initial_pack_time_life) << "km)</h4>"
             "<h4>Pack time life (0x91C1): " << absolute_time_saved << "m [" << hrs << "h " << mins << "m] (was " << int32_t(initial_absolute_time_saved) << "m)</h4>";
  // clang-format on

  return content;
}

void CmfaEvBattery::handle_lbc2_response(CAN_frame rx_frame) {
  lbc2_present = true;
  enable_lishen_mode();

  uint8_t pci = (rx_frame.data.u8[0] >> 4) & 0x0F;
  bool complete = false;
  if (pci == 0) {
    lbc2_expected_len = rx_frame.data.u8[0] & 0x0F;
    if (lbc2_expected_len > 7) lbc2_expected_len = 7;
    memcpy(lbc2_rx_buf, &rx_frame.data.u8[1], lbc2_expected_len);
    lbc2_rx_len = lbc2_expected_len;
    complete = true;
  } else if (pci == 1) {
    lbc2_expected_len = ((rx_frame.data.u8[0] & 0x0F) << 8) | rx_frame.data.u8[1];
    if (lbc2_expected_len > sizeof(lbc2_rx_buf)) lbc2_expected_len = sizeof(lbc2_rx_buf);
    memcpy(lbc2_rx_buf, &rx_frame.data.u8[2], 6);
    lbc2_rx_len = 6;
    CAN_frame fc = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC2_UDS_REQUEST_ID,
                    .data = {0x30, 0x00, 0x00, 0x55, 0x55, 0x55, 0x55, 0x55}};
    transmit_can_frame(&fc);
  } else if (pci == 2 && lbc2_expected_len > lbc2_rx_len) {
    uint16_t copy_n = lbc2_expected_len - lbc2_rx_len;
    if (copy_n > 7) copy_n = 7;
    memcpy(&lbc2_rx_buf[lbc2_rx_len], &rx_frame.data.u8[1], copy_n);
    lbc2_rx_len += copy_n;
    if (lbc2_rx_len >= lbc2_expected_len) {
      complete = true;
    }
  }

  if (complete && lbc2_rx_len >= 3 && lbc2_rx_buf[0] == 0x59 && lbc2_rx_buf[1] == 0x02) {
    String out = "";
    uint8_t cnt = 0;
    for (uint16_t i = 3; i + 3 < lbc2_rx_len; i += 4) {
      if (cnt > 0) out += ", ";
      out += decode_dtc_3b(&lbc2_rx_buf[i]);
      out += (lbc2_rx_buf[i + 3] & 0x01) ? "(ACT)" : "(CONF)";
      cnt++;
    }
    lbc2_dtc_str = (cnt == 0) ? "None (0 DTCs)" : out;
  }
}

void CmfaEvBattery::poll_lbc2_and_nvrol(unsigned long currentMillis) {
  // 1. Lishen NVROL UDS sequence (10 03 -> 31 01 B0 09 -> 10 03 -> 2E 92 81 01 -> Mode 2 Sleep)
  if (nvrol_step > 0) {
    unsigned long ndt = currentMillis - nvrol_step_ms;
    if (nvrol_step == 1) {
      CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC_UDS_REQUEST_ID,
                     .data = {0x02, 0x10, 0x03, 0x55, 0x55, 0x55, 0x55, 0x55}};
      transmit_can_frame(&f);
      nvrol_status = "Sent 10 03";
      nvrol_step = 2;
    } else if (nvrol_step == 2 && ndt >= 250) {
      CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC_UDS_REQUEST_ID,
                     .data = {0x04, 0x31, 0x01, 0xB0, 0x09, 0x55, 0x55, 0x55}};
      transmit_can_frame(&f);
      nvrol_status = "Sent 31 01 B0 09";
      nvrol_step = 3;
    } else if (nvrol_step == 3 && ndt >= 800) {
      CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC_UDS_REQUEST_ID,
                     .data = {0x02, 0x10, 0x03, 0x55, 0x55, 0x55, 0x55, 0x55}};
      transmit_can_frame(&f);
      nvrol_status = "Sent 2nd 10 03";
      nvrol_step = 4;
    } else if (nvrol_step == 4 && ndt >= 1050) {
      CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC_UDS_REQUEST_ID,
                     .data = {0x04, 0x2E, 0x92, 0x81, 0x01, 0x55, 0x55, 0x55}};
      transmit_can_frame(&f);
      nvrol_status = "Sent 2E 92 81 01";
      nvrol_step = 5;
    } else if (nvrol_step == 5 && ndt >= 1400) {
      nvrol_step = 0;
      nvrol_status = "Done -> Sleeping";
      operating_mode = 2;
      sleep_seq_start_ms = currentMillis;
      charge_power_w = 0;
      discharge_power_w = 0;
    }
    return;
  }

  if (!is_lishen_bms) {
    return;
  }

  // 2. LBC2 Clear DTC sequence (0x796)
  if (lbc2_clear_step > 0) {
    unsigned long cdt = currentMillis - lbc2_clear_ms;
    if (lbc2_clear_step == 1) {
      CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC2_UDS_REQUEST_ID,
                     .data = {0x02, 0x10, 0x03, 0x55, 0x55, 0x55, 0x55, 0x55}};
      transmit_can_frame(&f);
      lbc2_clear_step = 2;
    } else if (lbc2_clear_step == 2 && cdt >= 200) {
      CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC2_UDS_REQUEST_ID,
                     .data = {0x04, 0x14, 0xFF, 0xFF, 0xFF, 0x55, 0x55, 0x55}};
      transmit_can_frame(&f);
      lbc2_clear_step = 3;
    } else if (lbc2_clear_step == 3 && cdt >= 500) {
      CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC2_UDS_REQUEST_ID,
                     .data = {0x03, 0x19, 0x02, 0x09, 0x55, 0x55, 0x55, 0x55}};
      transmit_can_frame(&f);
      lbc2_clear_step = 0;
      last_lbc2_poll_ms = currentMillis;
    }
    return;
  }

  // 3. Periodic LBC2 DTC poll every 15s on Lishen packs
  if (last_lbc2_poll_ms == 0 || (currentMillis - last_lbc2_poll_ms >= 15000)) {
    last_lbc2_poll_ms = currentMillis;
    CAN_frame f = {.FD = false, .ext_ID = false, .DLC = 8, .ID = LBC2_UDS_REQUEST_ID,
                   .data = {0x03, 0x19, 0x02, 0x09, 0x55, 0x55, 0x55, 0x55}};
    transmit_can_frame(&f);
  }
}

void CmfaEvBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  last_bms_rx_ms = millis();
  if (rx_frame.ID == LBC2_UDS_RESPONSE_ID) {
    handle_lbc2_response(rx_frame);
    return;
  }
  if (handle_incoming_uds_can_frame(rx_frame)) {
    return;
  }
  switch (rx_frame.ID) {
    case 0x127:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_127_b0 = rx_frame.data.u8[0];
      has_rx_127 = true;
      waking_from_sleep = false;
      current_raw = ((rx_frame.data.u8[1] & 0x0F) << 8) | rx_frame.data.u8[2];
      severity_127 = rx_frame.data.u8[3];
      SOC_raw = ((rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5]);
      pack_voltage = (((rx_frame.data.u8[6] & 0x03) << 8) | rx_frame.data.u8[7]);
      break;
    case 0x3D6:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (operating_mode != 2) {
        charge_power_w = rx_frame.data.u8[2] * 500;
        discharge_power_w = rx_frame.data.u8[3] * 500;
      }
      lowest_cell_temperature = (rx_frame.data.u8[4] - 40);
      SOH = rx_frame.data.u8[5];
      heartbeat = rx_frame.data.u8[6];
      highest_cell_temperature = (rx_frame.data.u8[7] - 40);
      break;
    case 0x3D7:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_3d7_b0 = rx_frame.data.u8[0];
      severity_3d7 = rx_frame.data.u8[2];
      break;
    case 0x431:
      // Transmitted by LBC2 on Lishen packs (isolation resistance in kOhm)
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      isolation_431 = (rx_frame.data.u8[0] << 8) | rx_frame.data.u8[1];
      enable_lishen_mode();
      break;
    case 0x43C:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_43c_b0 = rx_frame.data.u8[0];
      heartbeat2 = rx_frame.data.u8[2];
      if (rx_43c_b0 == 0xBF) {
        has_rx_127 = true;
        waking_from_sleep = false;
      }
      break;
    case 0x3D8:
    case 0x5A9:
    case 0x5AB:
    case 0x5C8:
    case 0x5E1:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    default:
      break;
  }
}

uint16_t CmfaEvBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  unsigned long now = millis();
  switch (pid) {
    case PID_POLL_SOCZ: soc_z = (uint16_t)value; break;
    case PID_POLL_USOC:
      if (length >= 2) enable_lishen_mode();
      soc_u = (uint16_t)value;
      break;
    case PID_POLL_SOH_AVERAGE:
      if (length >= 2) enable_lishen_mode();
      soh_average = (uint16_t)value;
      break;
    case PID_POLL_PACK_VOLTAGE: pack_voltage_uds_dV = (uint16_t)value; break;
    case PID_POLL_AVERAGE_VOLTAGE_OF_CELLS:
      if (length >= 4) enable_lishen_mode();
      average_voltage_of_cells = value;
      break;
    case PID_POLL_HIGHEST_CELL_VOLTAGE: highest_cell_voltage_mv = (uint16_t)(value * 0.976563f); break;
    case PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE: highest_cell_voltage_number = data[0]; break;
    case PID_POLL_LOWEST_CELL_VOLTAGE: lowest_cell_voltage_mv = (uint16_t)(value * 0.976563f); break;
    case PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE: lowest_cell_voltage_number = data[0]; break;
    case PID_POLL_INSTANT_CURRENT:
      if (length >= 4) enable_lishen_mode();
      instant_current_raw = value;
      break;
    case PID_POLL_100MS_CURRENT: averaged_current_raw = value; break;
    case PID_POLL_MAX_REGEN: max_regen_power = (uint16_t)value; break;
    case PID_POLL_MAX_DISCHARGE_POWER: max_discharge_power = (uint16_t)value; break;
    case PID_POLL_12V_BATTERY:
      lead_acid_voltage = is_lishen_bms ? (uint16_t)((value * 125u) / 128u) : (uint16_t)value;
      break;
    case PID_POLL_AVERAGE_TEMPERATURE:
      if (length >= 2) {
        enable_lishen_mode();
        average_temperature = (int16_t)((((int32_t)value - 640) * 5) / 8);
      } else {
        average_temperature = (int16_t)(((int32_t)value - 40) * 10);
      }
      break;
    case PID_POLL_MIN_TEMPERATURE:
      if (length >= 2) {
        enable_lishen_mode();
        minimum_temperature = (int16_t)((((int32_t)value - 640) * 5) / 8);
      } else {
        minimum_temperature = (int16_t)(((int32_t)value - 40) * 10);
      }
      break;
    case PID_POLL_MAX_TEMPERATURE:
      if (length >= 2) {
        enable_lishen_mode();
        maximum_temperature = (int16_t)((((int32_t)value - 640) * 5) / 8);
      } else {
        maximum_temperature = (int16_t)(((int32_t)value - 40) * 10);
      }
      break;
    case PID_POLL_MAX_CHARGE_POWER: maximum_charge_power = (uint16_t)value; break;
    case PID_POLL_END_OF_CHARGE_FLAG: end_of_charge = data[0] & 0x01; break;
    case PID_POLL_INTERLOCK_FLAG: interlock_flag = data[0] & 0x03; break;
    case PID_POLL_BMS_STATE_ON_CAN: uds_bms_state_901e = (uint8_t)value; break;
    case PID_POLL_REQUEST_FROM_CAN: uds_req_from_can_901f = (uint8_t)value; break;
    case PID_POLL_SOC_MIN: cell_soc_min = (int16_t)((int32_t)value - 300); break;
    case PID_POLL_SOC_MAX: cell_soc_max = (int16_t)((int32_t)value - 300); break;
    case PID_POLL_SOH_AVAILABLE_POWER: soh_available_power = (uint16_t)value; break;
    case PID_POLL_SOH_GENERATED_POWER: soh_generated_power = (uint16_t)value; break;
    case PID_POLL_SAFETY_MODE_ROOT_CAUSE: safety_mode_root_cause = data[0]; break;
    case PID_POLL_BMS_STATE: bms_state_9259 = (uint8_t)value; break;
    case PID_POLL_TEMPORISATION: temporisation_9281 = (uint8_t)value; break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING: cumulative_energy_when_discharging = value; break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING: cumulative_energy_when_charging = value; break;
    case PID_POLL_CUMULATIVE_ENERGY_IN_REGEN: cumulative_energy_in_regen = value; break;
    case PID_POLL_BALANCE_CAPACITY_TOTAL:
      balance_capacity_total = decode_balance_word(value);
      if (initial_balance_capacity_total == INT32_MIN) initial_balance_capacity_total = balance_capacity_total;
      break;
    case PID_POLL_BALANCE_TIME_TOTAL:
      balance_time_total = decode_balance_word(value);
      if (initial_balance_time_total == INT32_MIN) initial_balance_time_total = balance_time_total;
      break;
    case PID_POLL_BALANCE_CAPACITY_SLEEP:
      balance_capacity_sleep = decode_balance_word(value);
      if (initial_balance_capacity_sleep == INT32_MIN) initial_balance_capacity_sleep = balance_capacity_sleep;
      break;
    case PID_POLL_BALANCE_TIME_SLEEP:
      balance_time_sleep = decode_balance_word(value);
      if (initial_balance_time_sleep == INT32_MIN) initial_balance_time_sleep = balance_time_sleep;
      break;
    case PID_POLL_BALANCE_CAPACITY_WAKE:
      balance_capacity_wake = decode_balance_word(value);
      if (initial_balance_capacity_wake == INT32_MIN) initial_balance_capacity_wake = balance_capacity_wake;
      break;
    case PID_POLL_BALANCE_TIME_WAKE:
      balance_time_wake = decode_balance_word(value);
      if (initial_balance_time_wake == INT32_MIN) initial_balance_time_wake = balance_time_wake;
      break;
    case PID_POLL_PACK_TIME_LIFE: {
      uint32_t rx_km = (value & 0x7FFFFFFFu) >> 5;
      if (rx_km > 0) {
        if (initial_pack_time_life == UINT32_MAX || initial_pack_time_life == 0) initial_pack_time_life = rx_km;
        pack_time_life = rx_km;
        km_finalized = true;
      } else if (!km_finalized) {
        if (km_retry_start_ms == 0) km_retry_start_ms = now;
        if (now - km_retry_start_ms >= 3000) {
          initial_pack_time_life = 0;
          if (pack_time_life == 0) pack_time_life = 1;
          km_finalized = true;
        }
      }
      break;
    }
    case PID_POLL_LISHEN_ABS_TIME_SAVED: {
      uint32_t rx_min = value & 0xFFFFFFu;
      lishen_abs_time_9261 = rx_min;
      if (initial_lishen_abs_time_9261 == UINT32_MAX) initial_lishen_abs_time_9261 = rx_min;
      if (rx_min > 0) {
        if (initial_absolute_time_saved == UINT32_MAX || initial_absolute_time_saved == 0)
          initial_absolute_time_saved = rx_min;
        if (rx_min > absolute_time_saved) absolute_time_saved = rx_min;
        time_finalized = true;
      }
      break;
    }
    case PID_POLL_ABSOLUTE_TIME_SAVED: {
      uint32_t rx_min = value & 0xFFFFFFu;
      if (rx_min > 0) {
        if (initial_absolute_time_saved == UINT32_MAX || initial_absolute_time_saved == 0)
          initial_absolute_time_saved = rx_min;
        if (rx_min > absolute_time_saved) absolute_time_saved = rx_min;
        time_finalized = true;
      } else if (!time_finalized) {
        if (time_retry_start_ms == 0) time_retry_start_ms = now;
        time_zero_retries++;
        if (now - time_retry_start_ms >= 3000) {
          initial_absolute_time_saved = 0;
          if (absolute_time_saved == 0) absolute_time_saved = 1;
          time_finalized = true;
        }
      }
      break;
    }
    case PID_POLL_BALANCE_SWITCHES: {
      uint8_t total_bits = 0;
      String hex_dump = "";
      uint16_t start_b = (length > 9) ? (length - 9) : 0;
      for (uint16_t b = start_b; b < length; b++) {
        uint8_t byte_val = data[b];
        if (byte_val < 0x10) hex_dump += "0";
        String h = String(byte_val, HEX);
        h.toUpperCase();
        hex_dump += h;
      }
      uint8_t cells = datalayer_battery->info.number_of_cells;
      if (length >= (cells + 7) / 8) {
        for (uint8_t i = 0; i < cells; i++) {
          bool active = (data[length - 1 - (i >> 3)] >> (i & 7)) & 0x01;
          if (active) total_bits++;
          datalayer_battery->status.cell_balancing_status.set(i, active);
        }
      }
      active_balance_cells = total_bits;
      balance_hex_status = (total_bits > 0) ? hex_dump : "ALL OFF";
      break;
    }
    default: {
      uint8_t cellnumber = 0;
      if (pid >= PID_POLL_CELL_1 && pid <= PID_POLL_CELL_31) {
        cellnumber = (pid - PID_POLL_CELL_1);
      } else if (pid >= PID_POLL_CELL_32 && pid <= PID_POLL_CELL_62) {
        cellnumber = (pid - PID_POLL_CELL_1) - 1;
      } else if (pid >= PID_POLL_CELL_63 && pid <= PID_POLL_CELL_72) {
        cellnumber = (pid - PID_POLL_CELL_1) - 2;
      } else {
        break;
      }
      if (cellnumber < MAX_AMOUNT_CELLS) {
        uint16_t cellvoltage_reading = (uint16_t)value;
        if (cellvoltage_reading == 0) {
          cellvoltage_reading = 10;
          set_event(EVENT_BATTERY_FUSE, cellnumber, battery_index);
        }
        datalayer_battery->status.cell_voltages_mV[cellnumber] = (uint16_t)(cellvoltage_reading * 0.976563f);
      }
      break;
    }
  }

  if (!km_finalized && pid != PID_POLL_PACK_TIME_LIFE) {
    return PID_POLL_PACK_TIME_LIFE;
  }
  if (!time_finalized && pid != PID_POLL_ABSOLUTE_TIME_SAVED) {
    return PID_POLL_ABSOLUTE_TIME_SAVED;
  }
  return (pid != PID_POLL_INSTANT_CURRENT) ? PID_POLL_INSTANT_CURRENT : 0;
}

void CmfaEvBattery::transmit_can(unsigned long currentMillis) {
  if (boot_start_ms == 0) {
    boot_start_ms = currentMillis;
    last_minute_tick_ms = currentMillis;
    wake_burst_start_ms = currentMillis;
    mode_enter_ms = currentMillis;
  }

  if (currentMillis - last_minute_tick_ms >= 60000) {
    last_minute_tick_ms += 60000;
    if (operating_mode != 2 && km_finalized && time_finalized && absolute_time_saved != 0) {
      absolute_time_saved++;
    }
  }

  // =========================================================================
  // MODE 2: EXACT REAL-CAR CAN SLEEP (report_2 Gaps #5-#8)
  // =========================================================================
  if (operating_mode == 2) {
    unsigned long sleep_dt = currentMillis - sleep_seq_start_ms;
    if (sleep_dt >= 5000) return;

    if (currentMillis - previousMillis10ms >= INTERVAL_10_MS) {
      previousMillis10ms = currentMillis;

      CMFA_3D4.data.u8[0] = (pack_time_life >> 16) & 0xFF;
      CMFA_3D4.data.u8[1] = (pack_time_life >> 8) & 0xFF;
      CMFA_3D4.data.u8[2] = pack_time_life & 0xFF;
      CMFA_3D4.data.u8[3] = (absolute_time_saved >> 16) & 0xFF;
      CMFA_3D4.data.u8[4] = (absolute_time_saved >> 8) & 0xFF;
      CMFA_3D4.data.u8[5] = absolute_time_saved & 0xFF;

      CMFA_135.data.u8[1] = content_135[counter_10ms];
      CMFA_135.data.u8[3] = 0x80;
      CMFA_135.data.u8[4] = 0x01;
      CMFA_125.data.u8[3] = content_125[counter_10ms];
      CMFA_125.data.u8[6] = 0x8A;
      counter_10ms = (counter_10ms + 1) % 16;

      if (sleep_dt < 4000) {
        uint32_t dec = sleep_dt / 160;
        uint8_t b6_cnt = (dec >= 0x18) ? 0x80 : (uint8_t)(0x98 - dec);
        const uint8_t d134[8] = {0x97, 0x90, 0x98, 0x65, 0xC2, 0x4C, 0x80, 0x00};
        const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x5C, 0x4E, 0x28, 0x32};
        const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x51, 0x51, 0x76, 0x10};
        const uint8_t d261[8] = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
        const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, (uint8_t)(flip_3d3 ? 0x5D : 0xB2), 0xA0, (uint8_t)(flip_3d3 ? 0xB2 : 0x5D), 0xD5};
        const uint8_t d42b[7] = {0x69, 0x00, 0x29, 0xB2, 0x1A, 0x00, 0x00};
        const uint8_t d442[6] = {0x5C, 0x00, 0x29, 0x00, 0x68, 0x10};
        memcpy(CMFA_134.data.u8, d134, 8);
        memcpy(CMFA_231.data.u8, d231, 8);
        memcpy(CMFA_251.data.u8, d251, 8);
        memcpy(CMFA_261.data.u8, d261, 8);
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        memcpy(CMFA_42B.data.u8, d42b, 7);
        memcpy(CMFA_442.data.u8, d442, 6);
        CMFA_3D5.data.u8[3] = 0x40;
        CMFA_3D5.data.u8[5] = 0x00;
        CMFA_3D5.data.u8[6] = 0x00;
        CMFA_3D4.data.u8[6] = b6_cnt;
        CMFA_3D4.data.u8[7] = (sleep_dt < 200) ? 0x02 : ((sleep_dt < 2800) ? 0x12 : ((sleep_dt < 3800) ? 0x16 : 0x14));

        transmit_can_frame(&CMFA_135);
        transmit_can_frame(&CMFA_134);
        transmit_can_frame(&CMFA_125);
        transmit_can_frame(&CMFA_1EA);
        transmit_can_frame(&CMFA_231);
        transmit_can_frame(&CMFA_240);
        transmit_can_frame(&CMFA_251);
        transmit_can_frame(&CMFA_261);
        transmit_can_frame(&CMFA_262);

        switch (subslot_100ms) {
          case 1: transmit_can_frame(&CMFA_42B); break;
          case 2:
            if (++flip_3d3_cnt >= 5) { flip_3d3_cnt = 0; flip_3d3 = !flip_3d3; }
            transmit_can_frame(&CMFA_3D3);
            break;
          case 3: transmit_can_frame(&CMFA_3D4); break;
          case 4:
            CMFA_443.data.u8[1] = (uint8_t)((counter_100ms_443 << 2) | 0x01);
            counter_100ms_443 = (counter_100ms_443 + 5) & 0x0F;
            transmit_can_frame(&CMFA_443);
            transmit_can_frame(&CMFA_442);
            break;
          case 5: transmit_can_frame(&CMFA_59B); transmit_can_frame(&CMFA_3D5); break;
          case 6: CMFA_511.data.u8[0] = 0x04; transmit_can_frame(&CMFA_511); break;
          case 7: if (tick_100ms_count % 10 == 0) transmit_can_frame(&CMFA_69F); break;
          case 8: if (tick_100ms_count % 30 == 0) transmit_can_frame(&CMFA_5D5); break;
          case 9: tick_100ms_count++; break;
          default: break;
        }
      } else {
        // Phase 2 (4000..5000ms): ONLY 0x135, 0x3D3(44), 0x3D4(80 04), 0x3D5(E0)
        const uint8_t d3d3[8] = {0x44, 0x1E, 0x00, 0x01, (uint8_t)(flip_3d3 ? 0x5D : 0xB2), 0xA0, (uint8_t)(flip_3d3 ? 0xB2 : 0x5D), 0xCB};
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        CMFA_3D4.data.u8[6] = 0x80;
        CMFA_3D4.data.u8[7] = 0x04;
        CMFA_3D5.data.u8[3] = 0xE0;
        CMFA_3D5.data.u8[5] = 0x00;
        CMFA_3D5.data.u8[6] = 0x00;

        transmit_can_frame(&CMFA_135);
        switch (subslot_100ms) {
          case 2:
            if (++flip_3d3_cnt >= 5) { flip_3d3_cnt = 0; flip_3d3 = !flip_3d3; }
            transmit_can_frame(&CMFA_3D3);
            break;
          case 3: transmit_can_frame(&CMFA_3D4); break;
          case 5: transmit_can_frame(&CMFA_3D5); break;
          case 9: tick_100ms_count++; break;
          default: break;
        }
      }
      subslot_100ms = (subslot_100ms + 1) % 10;
    }
    return;
  }

  // =========================================================================
  // EXACT REAL-CAR WAKEUP BURST (3D3=30 7F -> +50ms -> 33 7F -> +65ms init, NO 0x431 TX!)
  // =========================================================================
  if (!has_rx_127) {
    unsigned long wdt = currentMillis - wake_burst_start_ms;
    if (waking_from_sleep && wdt >= 3000) {
      ESP.restart();
      return;
    }
    uint8_t cur_cycle = (uint8_t)((wdt / 1000) & 0xFF);
    if (cur_cycle != wake_burst_cycle) {
      wake_burst_cycle = cur_cycle;
      wake_burst_stage = 0;
    }
    unsigned long cycle_dt = wdt % 1000;
    if (wake_burst_stage == 0) {
      wake_burst_stage = 1;
      const uint8_t wake1[8] = {0x30, 0x7F, 0xFF, 0xFF, 0xFF, 0xE0, 0xFF, 0xFF};
      memcpy(CMFA_3D3.data.u8, wake1, 8);
      transmit_can_frame(&CMFA_3D3);
    } else if (wake_burst_stage == 1 && cycle_dt >= 50) {
      wake_burst_stage = 2;
      const uint8_t wake2[8] = {0x33, 0x7F, 0xFF, 0xFF, 0xFF, 0xE0, 0xFF, 0xFF};
      memcpy(CMFA_3D3.data.u8, wake2, 8);
      transmit_can_frame(&CMFA_3D3);
    } else if (wake_burst_stage == 2 && cycle_dt >= 65) {
      wake_burst_stage = 3;
      const uint8_t d3d3_i[8] = {0x47, 0x1E, 0x00, 0x01, 0xB2, 0x80, 0xB2, 0xD3};
      memcpy(CMFA_3D3.data.u8, d3d3_i, 8);
      CMFA_3D4.data.u8[0] = (pack_time_life >> 16) & 0xFF;
      CMFA_3D4.data.u8[1] = (pack_time_life >> 8) & 0xFF;
      CMFA_3D4.data.u8[2] = pack_time_life & 0xFF;
      CMFA_3D4.data.u8[3] = (absolute_time_saved >> 16) & 0xFF;
      CMFA_3D4.data.u8[4] = (absolute_time_saved >> 8) & 0xFF;
      CMFA_3D4.data.u8[5] = absolute_time_saved & 0xFF;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = 0x04;
      CMFA_135.data.u8[1] = content_135[counter_10ms];
      CMFA_135.data.u8[3] = 0x80;
      CMFA_135.data.u8[4] = 0x01;
      counter_10ms = (counter_10ms + 1) % 16;
      transmit_can_frame(&CMFA_3D3);
      transmit_can_frame(&CMFA_3D4);
      transmit_can_frame(&CMFA_135);
    }
    return;
  }

  bool bms_still_booting = (rx_127_b0 == 0xFF || rx_3d7_b0 == 0xFD || rx_3d7_b0 == 0x1C || rx_3d7_b0 == 0x25);
  if (!wakeup_started) {
    wakeup_started = true;
    if (!bms_still_booting && rx_127_b0 != 0x00) {
      wakeup_start_ms = (currentMillis > 5000) ? (currentMillis - 5000) : 0;
    } else {
      wakeup_start_ms = currentMillis;
    }
  } else if (bms_still_booting && (currentMillis - wakeup_start_ms > 4000)) {
    wakeup_start_ms = currentMillis;
    cold_boot_complete = false;
  }

  unsigned long dt = (!bms_still_booting && rx_127_b0 != 0x00 && (currentMillis - wakeup_start_ms < 4500))
                         ? 5000
                         : (currentMillis - wakeup_start_ms);
  bool in_cold_boot = (dt < 1500) || (bms_still_booting && dt < 3500);

  if (currentMillis - previousMillis10ms >= INTERVAL_10_MS) {
    previousMillis10ms = currentMillis;

    if (!in_cold_boot && !cold_boot_complete) {
      cold_boot_complete = true;
      mode_enter_ms = currentMillis;
    }
    unsigned long mdt = currentMillis - mode_enter_ms;
    bool send_2xx = true;
    bool send_500 = false;
    uint8_t b4_3d3 = flip_3d3 ? 0x5D : 0xB2;
    uint8_t b6_3d3 = flip_3d3 ? 0xB2 : 0x5D;

    if (dt < 200) {
      const uint8_t d134[8] = {0x01, 0x89, 0x7E, 0x38, 0xA2, 0xEC, 0x80, 0x00};
      const uint8_t d251[8] = {0x10, 0x00, 0x00, 0xF2, 0x2E, 0x2D, 0x76, 0x10};
      const uint8_t d262[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, b4_3d3, 0x80, b6_3d3, 0xD3};
      const uint8_t d42b[7] = {0x00, 0x00, 0x00, (uint8_t)((dt < 20) ? 0x17 : 0x10), 0x00, 0x00, 0x00};
      const uint8_t d442[6] = {0x00, 0x00, 0x2B, 0x00, 0x00, 0x10};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
      memcpy(CMFA_3D3.data.u8, d3d3, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);
      CMFA_3D5.data.u8[3] = 0xE0;
      CMFA_3D5.data.u8[5] = (dt >= 100) ? 0xFF : 0x00;
      CMFA_3D5.data.u8[6] = (dt >= 100) ? 0xFF : 0x00;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = 0x04;
      CMFA_135.data.u8[3] = 0x80;
      CMFA_135.data.u8[4] = 0x01;
    } else if (dt < 400) {
      const uint8_t d134[8] = {0x01, 0xCE, 0x3C, 0x55, 0xD2, 0xEC, 0x80, 0x00};
      const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, b4_3d3, 0x80, b6_3d3, 0xD3};
      const uint8_t d42b[7] = {0x6B, 0x00, 0x2A, (uint8_t)((dt < 300) ? 0x12 : 0x92), 0x1A, 0x00, 0x00};
      const uint8_t d442[6] = {0x5B, 0x00, 0x29, 0x00, 0x6A, 0x10};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_3D3.data.u8, d3d3, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);
      CMFA_3D5.data.u8[3] = (dt < 300) ? 0xE0 : 0x00;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = 0x14;
      CMFA_135.data.u8[3] = 0x80;
      CMFA_135.data.u8[4] = 0x01;
    } else if (in_cold_boot) {
      const uint8_t d134[8] = {0x02, 0x50, 0x8C, 0x63, 0xD2, 0x4C, 0x80, 0x00};
      const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x50, 0x4F, 0x76, 0x10};
      const uint8_t d261[8] = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
      const uint8_t d262[8] = {0x00, 0x31, 0x00, 0x01, 0x00, 0x4F, 0x00, 0x21};
      const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, b4_3d3, 0x80, b6_3d3, 0xD3};
      const uint8_t d42b[7] = {0x6B, 0x00, 0x2A, 0x92, 0x1A, 0x00, 0x00};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_261.data.u8, d261, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
      memcpy(CMFA_3D3.data.u8, d3d3, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      CMFA_3D5.data.u8[3] = (dt < 500) ? 0x00 : 0x40;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = (dt < 1200) ? 0x14 : 0x04;
      CMFA_135.data.u8[3] = 0x80;
      CMFA_135.data.u8[4] = 0x01;
    } else if (operating_mode == 0) {
      // MODE 0: REAL IDLE_REV / NORMAL READY (3D7=0x2A, 43C=0x55, Req=3)
      send_2xx = false;
      send_500 = true;
      const uint8_t d134[8] = {0x97, 0x4E, 0xDC, 0x59, 0x81, 0x8C, 0x7C, 0x00};
      const uint8_t d42b[7] = {0x5E, 0x00, 0x23, 0x90, 0x00, 0x00, 0x00};
      const uint8_t d442[6] = {0x52, 0x00, 0x2A, 0x00, 0x5E, 0x08};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);

      if (mdt < 160) {
        const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, b4_3d3, 0x80, b6_3d3, 0xB9};
        const uint8_t d500[5] = {0x00, 0xCE, 0x6F, 0x38, 0x03};
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        memcpy(CMFA_500.data.u8, d500, 5);
        CMFA_511.data.u8[0] = (mdt < 80) ? 0x04 : 0x05;
        CMFA_3D4.data.u8[6] = 0x80;
        CMFA_3D4.data.u8[7] = (mdt < 80) ? 0x06 : 0x66;
      } else if (mdt < 760) {
        const uint8_t d3d3[8] = {0x4B, 0x1E, 0x00, 0x01, b4_3d3, 0x80, b6_3d3, 0xC4};
        const uint8_t d500[5] = {(uint8_t)((mdt >= 480 && mdt < 580) ? 0x06 : 0x02), 0xBE, 0x57, 0x49, 0x28};
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        memcpy(CMFA_500.data.u8, d500, 5);
        CMFA_511.data.u8[0] = (mdt < 480) ? 0x05 : 0x00;
        CMFA_3D4.data.u8[6] = 0x80;
        CMFA_3D4.data.u8[7] = 0x66;
      } else {
        uint8_t b0_3d3 = (mdt < 1200) ? 0x8B : 0x4B;
        uint8_t b1_3d3 = (mdt < 1200) ? 0x1E : 0x22;
        const uint8_t d3d3[8] = {b0_3d3, b1_3d3, 0x00, 0x02, b4_3d3, 0x80, b6_3d3, 0xDA};
        const uint8_t d500[5] = {0x02, 0xBE, 0x57, 0x49, 0x28};
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        memcpy(CMFA_500.data.u8, d500, 5);
        CMFA_511.data.u8[0] = 0x00;
        CMFA_3D4.data.u8[6] = (mdt < 1500) ? 0x80 : 0xC0;
        CMFA_3D4.data.u8[7] = (mdt < 1500) ? 0x62 : 0x72;
      }
      CMFA_3D5.data.u8[3] = 0x00;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      CMFA_135.data.u8[3] = 0x80;
      CMFA_135.data.u8[4] = 0x01;
    } else if (operating_mode == 1) {
      // MODE 1: TRUE IDLE BALANCE (Verified Sunwoda 36-cell alternating balancing, 3D4=98 02 [Req=0])
      if (transition_from_idle_rev && mdt < 1000) {
        if (mdt < 200) {
          send_2xx = false;
          send_500 = true;
          CMFA_500.data.u8[0] = 0x00;
          const uint8_t d3d3[8] = {0x47, 0x22, 0x00, 0x02, b4_3d3, 0x80, b6_3d3, 0xDB};
          memcpy(CMFA_3D3.data.u8, d3d3, 8);
        } else {
          send_2xx = true;
          send_500 = false;
          const uint8_t d134[8] = {0x96, 0xCE, 0xA4, 0x59, 0xC2, 0x4C, 0x80, 0x00};
          const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x5B, 0x68, 0x28, 0x3C};
          const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x4A, 0x48, 0x76, 0x10};
          const uint8_t d261[8] = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x0F};
          const uint8_t d262[8] = {0x00, 0xB6, 0x00, 0x24, 0x01, 0x60, 0x00, 0x0C};
          const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, b4_3d3, 0xA0, b6_3d3, 0xDC};
          const uint8_t d42b[7] = {0x5C, 0x00, 0x21, 0xB0, 0x00, 0x00, 0x00};
          const uint8_t d442[6] = {0x5A, 0x00, 0x29, 0x00, 0x5C, 0x10};
          memcpy(CMFA_134.data.u8, d134, 8);
          memcpy(CMFA_231.data.u8, d231, 8);
          memcpy(CMFA_251.data.u8, d251, 8);
          memcpy(CMFA_261.data.u8, d261, 8);
          memcpy(CMFA_262.data.u8, d262, 8);
          memcpy(CMFA_3D3.data.u8, d3d3, 8);
          memcpy(CMFA_42B.data.u8, d42b, 7);
          memcpy(CMFA_442.data.u8, d442, 6);
          CMFA_511.data.u8[0] = 0x04;
          CMFA_3D5.data.u8[3] = 0x40;
          CMFA_3D4.data.u8[6] = (mdt < 600) ? 0xC0 : 0xA3;
          CMFA_3D4.data.u8[7] = (mdt < 600) ? 0x12 : 0x0A;
        }
      } else {
        send_2xx = true;
        send_500 = true;
        const uint8_t d134[8] = {0x97, 0x4E, 0xDC, 0x59, 0x81, 0x8C, 0x7C, 0x00};
        const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x57, 0xBC, 0x28, 0x3C};
        const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x49, 0x47, 0x76, 0x10};
        const uint8_t d261[8] = {0xAA, 0x01, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
        const uint8_t d262[8] = {0x01, 0xA3, 0x00, 0x1D, 0x00, 0x3D, 0x00, 0x0D};
        const uint8_t d3d3[8] = {0x4B, 0x1E, 0x00, 0x02, b4_3d3, 0x80, b6_3d3, 0xC5};
        const uint8_t d42b[7] = {0x5E, 0x00, 0x23, 0x90, 0x00, 0x00, 0x00};
        const uint8_t d442[6] = {0x52, 0x00, 0x2A, 0x00, 0x5E, 0x08};
        const uint8_t d500[5] = {0x02, 0xBE, 0x57, 0x49, 0x28};
        memcpy(CMFA_134.data.u8, d134, 8);
        memcpy(CMFA_231.data.u8, d231, 8);
        memcpy(CMFA_251.data.u8, d251, 8);
        memcpy(CMFA_261.data.u8, d261, 8);
        memcpy(CMFA_262.data.u8, d262, 8);
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        memcpy(CMFA_42B.data.u8, d42b, 7);
        memcpy(CMFA_442.data.u8, d442, 6);
        memcpy(CMFA_500.data.u8, d500, 5);
        CMFA_511.data.u8[0] = 0x00;
        CMFA_3D5.data.u8[3] = 0x00;
        CMFA_3D5.data.u8[5] = 0x00;
        CMFA_3D5.data.u8[6] = 0x00;
        CMFA_3D4.data.u8[6] = 0x98;
        CMFA_3D4.data.u8[7] = 0x02;
      }
      CMFA_135.data.u8[3] = 0x80;
      CMFA_135.data.u8[4] = 0x01;
    } else {
      // MODE 3: EXACT saulius_log.txt ACTIVE SLOW_CHARGE (Triggers Lishen AC-charge balancing!)
      send_2xx = true;
      send_500 = false;
      if (mdt < 500) {
        const uint8_t d134[8] = {0x97, 0x90, 0x98, 0x65, 0xC2, 0x4C, 0x80, 0x00};
        const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x27, 0x10, 0x27, 0x10};
        const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x4A, 0x48, 0x76, 0x10};
        const uint8_t d261[8] = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x0F};
        const uint8_t d262[8] = {0x00, 0xB6, 0x00, 0x24, 0x01, 0x60, 0x00, 0x0C};
        const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, b4_3d3, 0xA0, b6_3d3, 0xCA};
        const uint8_t d42b[7] = {0x5C, 0x00, 0x21, 0xB0, 0x00, 0x00, 0x00};
        const uint8_t d442[6] = {0x55, 0x00, 0x29, 0x00, 0x5C, 0x10};
        memcpy(CMFA_134.data.u8, d134, 8);
        memcpy(CMFA_231.data.u8, d231, 8);
        memcpy(CMFA_251.data.u8, d251, 8);
        memcpy(CMFA_261.data.u8, d261, 8);
        memcpy(CMFA_262.data.u8, d262, 8);
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        memcpy(CMFA_42B.data.u8, d42b, 7);
        memcpy(CMFA_442.data.u8, d442, 6);
        CMFA_3D5.data.u8[3] = 0x40;
        CMFA_3D4.data.u8[6] = 0x80;
        CMFA_3D4.data.u8[7] = 0x04;
        CMFA_135.data.u8[3] = 0x80;
        CMFA_135.data.u8[4] = 0x01;
      } else {
        const uint8_t d134[8] = {0x91, 0x4F, 0xB2, 0x5F, 0xC2, 0x4C, 0x80, 0x00};
        const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x5D, 0x3E, 0x28, 0x32};
        const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x52, 0x51, 0x76, 0x10};
        const uint8_t d261[8] = {0x55, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x0F};
        const uint8_t d262[8] = {0x01, 0x4B, 0x00, 0x29, 0x01, 0xC7, 0x00, 0x11};
        const uint8_t d3d3[8] = {0x47, 0x1F, 0x00, 0x02, b4_3d3, 0x20, b6_3d3, 0xD9};
        const uint8_t d42b[7] = {0x61, 0x07, 0xA4, 0x2A, 0x06, 0x82, 0x00};
        const uint8_t d442[6] = {0x5F, 0x04, 0x2A, 0x51, 0x68, 0x08};
        memcpy(CMFA_134.data.u8, d134, 8);
        memcpy(CMFA_231.data.u8, d231, 8);
        memcpy(CMFA_251.data.u8, d251, 8);
        memcpy(CMFA_261.data.u8, d261, 8);
        memcpy(CMFA_262.data.u8, d262, 8);
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        memcpy(CMFA_42B.data.u8, d42b, 7);
        memcpy(CMFA_442.data.u8, d442, 6);
        CMFA_3D5.data.u8[3] = 0x60;
        CMFA_3D4.data.u8[6] = 0x97;
        CMFA_3D4.data.u8[7] = 0x22;
        CMFA_135.data.u8[3] = 0x80;
        CMFA_135.data.u8[4] = 0xB1;
      }
      CMFA_511.data.u8[0] = 0x04;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
    }

    CMFA_3D4.data.u8[0] = (pack_time_life >> 16) & 0xFF;
    CMFA_3D4.data.u8[1] = (pack_time_life >> 8) & 0xFF;
    CMFA_3D4.data.u8[2] = pack_time_life & 0xFF;
    CMFA_3D4.data.u8[3] = (absolute_time_saved >> 16) & 0xFF;
    CMFA_3D4.data.u8[4] = (absolute_time_saved >> 8) & 0xFF;
    CMFA_3D4.data.u8[5] = absolute_time_saved & 0xFF;

    bool use_idle_nibble = (operating_mode == 0 || (operating_mode == 1 && (!transition_from_idle_rev || mdt >= 1000)));
    if (use_idle_nibble && !in_cold_boot) {
      CMFA_135.data.u8[1] = (content_135[counter_10ms] & 0xF0) | 0x09;
      CMFA_125.data.u8[6] = 0x5A;
    } else {
      CMFA_135.data.u8[1] = content_135[counter_10ms];
      CMFA_125.data.u8[6] = 0x8A;
    }
    CMFA_125.data.u8[3] = content_125[counter_10ms];
    counter_10ms = (counter_10ms + 1) % 16;

    transmit_can_frame(&CMFA_135);
    transmit_can_frame(&CMFA_134);
    transmit_can_frame(&CMFA_125);
    transmit_can_frame(&CMFA_1EA);
    if (send_2xx) {
      transmit_can_frame(&CMFA_231);
      transmit_can_frame(&CMFA_240);
      transmit_can_frame(&CMFA_251);
      transmit_can_frame(&CMFA_261);
      transmit_can_frame(&CMFA_262);
    }

    switch (subslot_100ms) {
      case 1: transmit_can_frame(&CMFA_42B); break;
      case 2:
        if (++flip_3d3_cnt >= 5) { flip_3d3_cnt = 0; flip_3d3 = !flip_3d3; }
        transmit_can_frame(&CMFA_3D3);
        break;
      case 3: transmit_can_frame(&CMFA_3D4); break;
      case 4:
        CMFA_443.data.u8[1] = (uint8_t)((counter_100ms_443 << 2) | 0x01);
        counter_100ms_443 = (counter_100ms_443 + 5) & 0x0F;
        transmit_can_frame(&CMFA_443);
        transmit_can_frame(&CMFA_442);
        break;
      case 5: transmit_can_frame(&CMFA_59B); transmit_can_frame(&CMFA_3D5); break;
      case 6:
        transmit_can_frame(&CMFA_511);
        if (send_500) transmit_can_frame(&CMFA_500);
        break;
      case 7: if (tick_100ms_count % 10 == 0) transmit_can_frame(&CMFA_69F); break;
      case 8: if (tick_100ms_count % 30 == 0) transmit_can_frame(&CMFA_5D5); break;
      case 9: tick_100ms_count++; break;
      default: break;
    }
    subslot_100ms = (subslot_100ms + 1) % 10;
  }

  if (!in_cold_boot) {
    poll_lbc2_and_nvrol(currentMillis);
    if (nvrol_step == 0) {
      transmit_uds_can(currentMillis);
    }
  }
}

void CmfaEvBattery::setup(void) {
  setup_uds(LBC_UDS_REQUEST_ID, LBC_UDS_RESPONSE_ID);

  // Default Sunwoda scan list — automatically switches to Lishen list on first 0x431 RX or 2B/4B DID reply!
  static const uint16_t pid_scan_list_sunwoda[] = {
      PID_POLL_PACK_TIME_LIFE, PID_POLL_ABSOLUTE_TIME_SAVED, PID_POLL_BALANCE_SWITCHES,
      PID_POLL_BMS_STATE_ON_CAN, PID_POLL_REQUEST_FROM_CAN,
      PID_POLL_SOH_AVERAGE, PID_POLL_AVERAGE_VOLTAGE_OF_CELLS, PID_POLL_HIGHEST_CELL_VOLTAGE,
      PID_POLL_LOWEST_CELL_VOLTAGE, PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE, PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE,
      PID_POLL_12V_BATTERY, PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING, PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING,
      PID_POLL_SOCZ, PID_POLL_USOC, PID_POLL_INSTANT_CURRENT,
      PID_POLL_AVERAGE_TEMPERATURE, PID_POLL_MIN_TEMPERATURE, PID_POLL_MAX_TEMPERATURE,
      PID_POLL_MAX_REGEN, PID_POLL_MAX_DISCHARGE_POWER, PID_POLL_MAX_CHARGE_POWER,
      PID_POLL_END_OF_CHARGE_FLAG, PID_POLL_INTERLOCK_FLAG,
      PID_POLL_PACK_TIME_LIFE, PID_POLL_ABSOLUTE_TIME_SAVED, PID_POLL_BALANCE_SWITCHES,
      PID_POLL_BMS_STATE_ON_CAN, PID_POLL_REQUEST_FROM_CAN,
      PID_POLL_CELL_1, PID_POLL_CELL_2, PID_POLL_CELL_3, PID_POLL_CELL_4, PID_POLL_CELL_5, PID_POLL_CELL_6,
      PID_POLL_CELL_7, PID_POLL_CELL_8, PID_POLL_CELL_9, PID_POLL_CELL_10, PID_POLL_CELL_11, PID_POLL_CELL_12,
      PID_POLL_CELL_13, PID_POLL_CELL_14, PID_POLL_CELL_15, PID_POLL_CELL_16, PID_POLL_CELL_17, PID_POLL_CELL_18,
      PID_POLL_CELL_19, PID_POLL_CELL_20, PID_POLL_CELL_21, PID_POLL_CELL_22, PID_POLL_CELL_23, PID_POLL_CELL_24,
      PID_POLL_CELL_25, PID_POLL_CELL_26, PID_POLL_CELL_27, PID_POLL_CELL_28, PID_POLL_CELL_29, PID_POLL_CELL_30,
      PID_POLL_CELL_31, PID_POLL_CELL_32, PID_POLL_CELL_33, PID_POLL_CELL_34, PID_POLL_CELL_35, PID_POLL_CELL_36,
      PID_POLL_CELL_37, PID_POLL_CELL_38, PID_POLL_CELL_39, PID_POLL_CELL_40, PID_POLL_CELL_41, PID_POLL_CELL_42,
      PID_POLL_CELL_43, PID_POLL_CELL_44, PID_POLL_CELL_45, PID_POLL_CELL_46, PID_POLL_CELL_47, PID_POLL_CELL_48,
      PID_POLL_CELL_49, PID_POLL_CELL_50, PID_POLL_CELL_51, PID_POLL_CELL_52, PID_POLL_CELL_53, PID_POLL_CELL_54,
      PID_POLL_CELL_55, PID_POLL_CELL_56, PID_POLL_CELL_57, PID_POLL_CELL_58, PID_POLL_CELL_59, PID_POLL_CELL_60,
      PID_POLL_CELL_61, PID_POLL_CELL_62, PID_POLL_CELL_63, PID_POLL_CELL_64, PID_POLL_CELL_65, PID_POLL_CELL_66,
      PID_POLL_CELL_67, PID_POLL_CELL_68, PID_POLL_CELL_69, PID_POLL_CELL_70, PID_POLL_CELL_71, PID_POLL_CELL_72,
  };
  set_pid_scan_list(pid_scan_list_sunwoda, sizeof(pid_scan_list_sunwoda) / sizeof(pid_scan_list_sunwoda[0]));

  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';
  if (allows_contactor_closing) {
    *allows_contactor_closing = true;
  }
  datalayer_battery->info.number_of_cells = 72;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_DV;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
}