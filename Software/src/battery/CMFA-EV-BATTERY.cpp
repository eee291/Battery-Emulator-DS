#include "CMFA-EV-BATTERY.h"
#include <Arduino.h>
#include <Preferences.h>
#include <cstring>
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../devboard/utils/common_functions.h"  // For crc8_table_SAE_J1850_ZER0
#include "../devboard/utils/events.h"
#include "BATTERIES.h"

static const uint16_t PID_BMS_STATE_901E = 0x901E;
static const uint16_t PID_REQ_CAN_901F = 0x901F;
static uint8_t s_bms_state_901e = 0xFF;
static uint8_t s_req_can_901f = 0xFF;
static bool s_pending_reboot = false;
static unsigned long s_reboot_req_ms = 0;
static bool s_has_rx_127 = false;

// Fast UDS scan list for Spring v2 (all 72 cells arrive via broadcast 0x5B5..0x5F7)
static const uint16_t s_v2_pid_scan_list[] = {
    0x91C1, 0x9261, 0x91CF, 0x912B, 0x9002, 0x9001, 0x9003, 0x9005, 0x9006, 0x9007,
    0x9008, 0x9009, 0x900A, 0x925D, 0x9284, 0x9012, 0x9013, 0x9014, 0x900E, 0x900F,
    0x9018, 0x9011, 0x9019, 0x901A, 0x9259, 0x925C, 0x9243, 0x9245, 0x9281,
};

// Full UDS scan list for Spring v1
static const uint16_t s_v1_pid_scan_list[] = {
    0x91CF, 0x91C1, 0x912B, 0x901E, 0x901F, 0x9003, 0x9006, 0x9007, 0x9009, 0x9008,
    0x900A, 0x9011, 0x9243, 0x9245, 0x9001, 0x9002, 0x900D, 0x9012, 0x9013, 0x9014,
    0x900E, 0x900F, 0x9018, 0x9019, 0x901A, 0x91CF, 0x91C1, 0x912B, 0x901E, 0x901F,
    0x9021, 0x9022, 0x9023, 0x9024, 0x9025, 0x9026, 0x9027, 0x9028, 0x9029, 0x902A,
    0x902B, 0x902C, 0x902D, 0x902E, 0x902F, 0x9030, 0x9031, 0x9032, 0x9033, 0x9034,
    0x9035, 0x9036, 0x9037, 0x9038, 0x9039, 0x903A, 0x903B, 0x903C, 0x903D, 0x903E,
    0x903F, 0x9041, 0x9042, 0x9043, 0x9044, 0x9045, 0x9046, 0x9047, 0x9048, 0x9049,
    0x904A, 0x904B, 0x904C, 0x904D, 0x904E, 0x904F, 0x9050, 0x9051, 0x9052, 0x9053,
    0x9054, 0x9055, 0x9056, 0x9057, 0x9058, 0x9059, 0x905A, 0x905B, 0x905C, 0x905D,
    0x905E, 0x905F, 0x9061, 0x9062, 0x9063, 0x9064, 0x9065, 0x9066, 0x9067, 0x9068,
    0x9069, 0x906A,
};

void CmfaEvBattery::lock_pack_version(PackVersion ver) {
  if (detected_pack == ver && ver != PACK_UNKNOWN) {
    return;
  }
  detected_pack = ver;

  // Save detected pack version to NVS ("bat-emulator" namespace is wiped on factory reset)
  Preferences prefs;
  if (prefs.begin("bat-emulator", false)) {
    uint8_t cur_saved = prefs.getUChar("SPRING_VER", 0);
    if (ver == PACK_UNKNOWN) {
      if (cur_saved != 0) prefs.remove("SPRING_VER");
    } else if (cur_saved != static_cast<uint8_t>(ver)) {
      prefs.putUChar("SPRING_VER", static_cast<uint8_t>(ver));
    }
    prefs.end();
  }

  if (ver == PACK_V1) {
    strncpy(datalayer.system.info.battery_protocol, "Dacia Spring v1 (CMFA 27kWh)", 63);
    datalayer.system.info.battery_protocol[63] = '\0';
    setup_uds(0x79B, 0x7BB);
    set_pid_scan_list(s_v1_pid_scan_list, sizeof(s_v1_pid_scan_list) / sizeof(s_v1_pid_scan_list[0]));
  } else if (ver == PACK_V2) {
    strncpy(datalayer.system.info.battery_protocol, "Dacia Spring v2 (BBG24 26.8kWh)", 63);
    datalayer.system.info.battery_protocol[63] = '\0';
    setup_uds(0x18DADBF1, 0x18DAF1DB);
    set_pid_scan_list(s_v2_pid_scan_list, sizeof(s_v2_pid_scan_list) / sizeof(s_v2_pid_scan_list[0]));
  } else {
    strncpy(datalayer.system.info.battery_protocol, Name, 63);
    datalayer.system.info.battery_protocol[63] = '\0';
    setup_uds(0x79B, 0x7BB);
    set_pid_scan_list(s_v1_pid_scan_list, sizeof(s_v1_pid_scan_list) / sizeof(s_v1_pid_scan_list[0]));
  }
}

uint8_t CmfaEvBattery::v2_calculate_crc(const CAN_frame& frame, uint8_t crc_xor, int8_t crc_index) {
  uint8_t crc = 0;
  for (uint8_t j = 0; j < 8; j++) {
    if (j == crc_index) continue;
    uint8_t b = (j < frame.DLC) ? frame.data.u8[j] : 0x00;
    crc = crc8_table_SAE_J1850_ZER0[(crc ^ b) & 0xFF];
  }
  return crc ^ crc_xor;
}

bool CmfaEvBattery::v2_is_corrupt(const CAN_frame& rx_frame, uint8_t crc_xor, int8_t crc_index) {
  return v2_calculate_crc(rx_frame, crc_xor, crc_index) != rx_frame.data.u8[crc_index];
}

void CmfaEvBattery::v2_decode_5_cells(const CAN_frame& rx_frame, uint8_t start_cell_idx) {
  if (start_cell_idx + 5 > 72) return;
  const uint8_t* d = rx_frame.data.u8;
  uint16_t raws[5] = {
      static_cast<uint16_t>((d[0] << 4) | (d[1] >> 4)),
      static_cast<uint16_t>(((d[1] & 0x0F) << 8) | d[2]),
      static_cast<uint16_t>((d[3] << 4) | (d[4] >> 4)),
      static_cast<uint16_t>(((d[4] & 0x0F) << 8) | d[5]),
      static_cast<uint16_t>((d[6] << 4) | (d[7] >> 4)),
  };
  for (uint8_t i = 0; i < 5; i++) {
    if (raws[i] != 0x0FFF && raws[i] > 500 && raws[i] < 2500) {
      datalayer_battery->status.cell_voltages_mV[start_cell_idx + i] = raws[i] + 2000;
    }
  }
}

uint16_t CmfaEvBattery::rescale_raw_SOC(uint32_t raw_SOC) {
  uint32_t calc_soc = raw_SOC / 4;
  return (calc_soc > 10000) ? 10000 : (uint16_t)calc_soc;
}

void CmfaEvBattery::set_fake_soh(float mode) {
  int cmd = (int)(mode + 0.5f);
  if (cmd == 3) {
    // Clear saved pack version and re-run auto-detection
    s_has_rx_127 = false;
    wakeup_started = false;
    initial_pack_time_life = UINT32_MAX;
    initial_absolute_time_saved = UINT32_MAX;
    v2_vehicle_time_9261 = UINT32_MAX;
    operating_mode = 0;
    lock_pack_version(PACK_UNKNOWN);
    return;
  }
  if (operating_mode == 2) {
    s_pending_reboot = true;
    s_reboot_req_ms = millis();
    return;
  }

  if (cmd == 1) {
    operating_mode = (operating_mode == 1) ? 0 : 1;
    sleep_seq_start_ms = millis();
  } else if (cmd == 2) {
    operating_mode = 2;
    sleep_seq_start_ms = millis();
    charge_power_w = 0;
    discharge_power_w = 0;
  } else {
    operating_mode = 0;
  }
}

void CmfaEvBattery::update_values() {
  if (operating_mode == 2 || s_pending_reboot) {
    datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
  }

  if (detected_pack == PACK_V2) {
    if (soh_average != 10000 && soh_average != 0) {
      datalayer_battery->status.soh_pptt = (soh_average <= 205) ? (soh_average * 50) : soh_average;
    } else {
      datalayer_battery->status.soh_pptt = v2_soh_broadcast_pptt;
    }

    if (soc_u > 0) {
      datalayer_battery->status.real_soc = (soc_u <= 205) ? (soc_u * 50) : soc_u;
    } else if (v2_soc_459_pptt > 0) {
      datalayer_battery->status.real_soc = v2_soc_459_pptt;
    }

    if (v2_pack_voltage_dV > 1500) {
      datalayer_battery->status.voltage_dV = v2_pack_voltage_dV;
    }
    if (v2_current_valid) {
      datalayer_battery->status.current_dA = v2_current_146_dA;
    } else if (averaged_current_raw != 32640) {
      datalayer_battery->status.current_dA = ((int32_t)averaged_current_raw - 32640) * 0.3125f;
    }

    datalayer_battery->info.total_capacity_Wh = 26800;
    datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
        (static_cast<double>(datalayer_battery->status.real_soc) / 10000.0) *
        datalayer_battery->info.total_capacity_Wh);

    if (operating_mode == 2) {
      datalayer_battery->status.max_charge_power_W = 0;
      datalayer_battery->status.max_discharge_power_W = 0;
    } else if (user_selected_use_estimated_charge_limits) {
      datalayer_battery->status.max_charge_power_W = datalayer.battery.status.override_charge_power_W;
      datalayer_battery->status.max_discharge_power_W = datalayer.battery.status.override_discharge_power_W;
    } else {
      datalayer_battery->status.max_charge_power_W =
          (maximum_charge_power > 0) ? (maximum_charge_power * 10) : v2_max_chg_power_458_W;
      datalayer_battery->status.max_discharge_power_W =
          (max_discharge_power > 0) ? (max_discharge_power * 10) : 33000;
    }

    if (minimum_temperature != 0 || maximum_temperature != 0) {
      datalayer_battery->status.temperature_min_dC = minimum_temperature;
      datalayer_battery->status.temperature_max_dC = maximum_temperature;
    } else if (v2_temp_min_9b > 200 && v2_temp_max_9b > 200) {
      datalayer_battery->status.temperature_min_dC = ((int16_t)v2_temp_min_9b * 2) - 400;
      datalayer_battery->status.temperature_max_dC = ((int16_t)v2_temp_max_9b * 2) - 400;
    }

    uint16_t min_c = 9999;
    uint16_t max_c = 0;
    for (uint8_t i = 0; i < 72; i++) {
      uint16_t cv = datalayer_battery->status.cell_voltages_mV[i];
      if (cv > 2000 && cv < 4500) {
        if (cv < min_c) min_c = cv;
        if (cv > max_c) max_c = cv;
      }
    }
    if (min_c < 4500 && max_c > 2000) {
      lowest_cell_voltage_mv = min_c;
      highest_cell_voltage_mv = max_c;
    }
    datalayer_battery->status.cell_min_voltage_mV = lowest_cell_voltage_mv;
    datalayer_battery->status.cell_max_voltage_mV = highest_cell_voltage_mv;

    if (lead_acid_voltage < 11000) {
      set_event(EVENT_12V_LOW, lead_acid_voltage, battery_index);
    }
    return;
  }

  // Spring v1 update_values
  if (soh_average != 10000 && soh_average != 0) {
    datalayer_battery->status.soh_pptt = soh_average * 50;
  } else {
    datalayer_battery->status.soh_pptt = (SOH * 100);
  }

  datalayer_battery->status.real_soc = rescale_raw_SOC(SOC_raw);
  datalayer_battery->status.current_dA = (((int32_t)current_raw * 10) / 4) - 5000;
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
    datalayer_battery->status.max_charge_power_W = datalayer.battery.status.override_charge_power_W;
    datalayer_battery->status.max_discharge_power_W = datalayer.battery.status.override_discharge_power_W;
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
  content.reserve(1800);

  const char* pack_str = (detected_pack == PACK_V1)   ? "DACIA SPRING V1 (Saved in NVS - 11b UDS 0x79B)"
                         : (detected_pack == PACK_V2) ? "DACIA SPRING V2 (Saved in NVS - 29b UDS 0x18DADBF1)"
                                                      : "AUTO-DETECTING (Probing v1 & v2)...";

  String mode_str;
  if (s_pending_reboot) {
    mode_str = "WAKING BMS & REBOOTING EMULATOR...";
  } else if (operating_mode == 0) {
    mode_str = (detected_pack == PACK_V2) ? "NORMAL DRIVE (0x083=6, 0x433=48 30)" : "NORMAL DRIVE (0x43C=0x95)";
  } else if (operating_mode == 1) {
    mode_str = (detected_pack == PACK_V2) ? "WAKE BALANCE: IDLE (0x083=0, 0x433=28 00)" : "WAKE BALANCE: IDLE (3D4=98 62)";
  } else {
    unsigned long sleep_elapsed_s = (millis() - sleep_seq_start_ms) / 1000;
    bool bms_silent = (millis() - last_bms_rx_ms) > 1500;
    if (sleep_elapsed_s < 5) {
      mode_str = "SLEEP BALANCE: NVROL COUNTDOWN (" + String(5 - sleep_elapsed_s) + "s)";
    } else {
      mode_str = "SLEEP BALANCE: CAN SILENT (" + String(sleep_elapsed_s - 5) + "s) - BMS " +
                 (bms_silent ? "ASLEEP (0W Limits | Tap Button to Wake)" : "SLEEPING...");
    }
  }

  const char* reload_delay = (operating_mode == 2) ? "3500" : "200";
  uint32_t hrs = absolute_time_saved / 60;
  uint32_t mins = absolute_time_saved % 60;

  // clang-format off
  content << "<h4>Detected Pack: " << pack_str << "</h4>"
             "<h4>Operating / Balance Mode: " << mode_str << "</h4>"
             "<h4>Balancing Switches (0x912B): " << active_balance_cells << " bits active [" << balance_hex_status << "]</h4>"
             "<h4><button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=0').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#2e7d32;margin:4px'>Normal Drive Mode</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=1').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#1565c0;margin:4px'>Toggle Wake Balance (Idle)</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=2').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#6a1b9a;margin:4px'>Toggle Sleep Balance (NVROL Sleep)</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=3').then(()=>setTimeout(()=>location.reload(),400))\" style='background:#c62828;margin:4px'>Reset Auto-Detect</button></h4>";

  if (detected_pack == PACK_V2) {
    bool v2_time_ready = (initial_absolute_time_saved != UINT32_MAX || v2_vehicle_time_9261 != UINT32_MAX);
    content << "<h4>0x051 Pack V: " << v2_pack_voltage_dV << " dV | 0x051/0x146 Current: " << v2_current_051_dA << " dA / " << v2_current_146_dA << " dA</h4>"
               "<h4>0x459 Broadcast SoC: " << (v2_soc_459_pptt / 100.0f) << "% (" << v2_display_soc_bcd << "% BCD) | UDS USOC (0x9002): " << (soc_u / 100.0f) << "%</h4>"
               "<h4>0x458/0x6D7 Broadcast SOH: " << (v2_soh_broadcast_pptt / 100.0f) << "% | UDS SOH (0x9003): " << (soh_average / 100.0f) << "%</h4>"
               "<h4>0x2DD/0x45A Temp Min/Max (9b): " << v2_temp_min_9b << " / " << v2_temp_max_9b << " raw | UDS Temp avg/min/max: " << (average_temperature / 10.0f) << " / " << (minimum_temperature / 10.0f) << " / " << (maximum_temperature / 10.0f) << " &deg;C</h4>"
               "<h4>0x457 BMS Mode: 0x" << String(v2_mode_457, HEX) << " (4C=Wait, 5C=Drive, 1C=Chg) | 0x5F5 Status: 0x" << String(v2_contactor_5f5, HEX) << " | UDS Mode (0x9259): " << bms_state << "</h4>"
               "<h4>UDS 100ms / EV2020 Current: " << (((int32_t)averaged_current_raw - 32640) * 31.25f) << "mA / " << v2_ev2020_current_mA << "mA</h4>"
               "<h4>12V (0x9011): " << lead_acid_voltage << "mV | Highest / Lowest cell: #" << highest_cell_voltage_number << " (" << highest_cell_voltage_mv << "mV) / #" << lowest_cell_voltage_number << " (" << lowest_cell_voltage_mv << "mV)</h4>"
               "<h4>Max regen / dis / chg: " << (max_regen_power * 10) << "W / " << (max_discharge_power * 10) << "W / " << ((maximum_charge_power > 0) ? (maximum_charge_power * 10) : v2_max_chg_power_458_W) << "W</h4>"
               "<h4>Pack time (0x91C1): " << absolute_time_saved << "m [" << hrs << "h " << mins << "m] | Veh time (0x9261): " << (v2_vehicle_time_9261 == UINT32_MAX ? 0 : v2_vehicle_time_9261) << "m | 0x523/0x66A TX: " << (v2_time_ready ? "ACTIVE" : "WAIT_UDS") << "</h4>";
  } else {
    bool time_ready = (initial_pack_time_life != UINT32_MAX && initial_absolute_time_saved != UINT32_MAX);
    content << "<h4>UDS State (0x901E): " << decode_901e(s_bms_state_901e) << " | Req (0x901F): " << decode_901f(s_req_can_901f) << "</h4>"
               "<h4>SOC U (0x9002): " << (soc_u * 0.5f) << "% (raw: " << soc_u << ") | SOC Z (0x9001): " << (soc_z * 0.5f) << "% (raw: " << soc_z << ")</h4>"
               "<h4>SOH Average (0x9003): " << (soh_average * 0.5f) << "% (" << (soh_average * 50) << "pptt)</h4>"
               "<h4>Instant / CAN current: " << (((int32_t)instant_current_raw - 32767) * 250) << "mA / " << (((int32_t)current_raw - 2000) * 250) << "mA</h4>"
               "<h4>12V (0x9011): " << lead_acid_voltage << "mV | SumV (0x9006): " << ((average_voltage_of_cells * 125) / 16) << "mV</h4>"
               "<h4>Highest / Lowest cell: #" << highest_cell_voltage_number << " / #" << lowest_cell_voltage_number << "</h4>"
               "<h4>Max regen / dis / chg: " << (max_regen_power * 250) << "W / " << (max_discharge_power * 250) << "W / " << (maximum_charge_power * 250) << "W</h4>"
               "<h4>Temp avg / min / max: " << (average_temperature / 10.0f) << " / " << (minimum_temperature / 10.0f) << " / " << (maximum_temperature / 10.0f) << " &deg;C</h4>"
               "<h4>Energy dis / chg: " << cumulative_energy_when_discharging << "Wh / " << cumulative_energy_when_charging << "Wh</h4>"
               "<h4>Batt mileage (0x91CF): " << pack_time_life << "km (was " << (initial_pack_time_life == UINT32_MAX ? 0 : initial_pack_time_life) << "km)</h4>"
               "<h4>Pack time life (0x91C1): " << absolute_time_saved << "m [" << hrs << "h " << mins << "m] (was " << (initial_absolute_time_saved == UINT32_MAX ? 0 : initial_absolute_time_saved) << "m)</h4>"
               "<h4>0x127 B0: 0x" << String(rx_127_b0, HEX) << " | 0x3D7 B0: 0x" << String(rx_3d7_b0, HEX) << " | 0x43C B0: 0x" << String(rx_43c_b0, HEX) << "</h4>"
               "<h4>0x3D6 Broadcast Chg/Dis: " << charge_power_w << "W / " << discharge_power_w << "W | 0x3D4: " << (operating_mode == 2 && (millis() - sleep_seq_start_ms >= 5000) ? "SILENT" : (time_ready ? "ACTIVE" : "WAIT_UDS")) << "</h4>";
  }
  // clang-format on

  return content;
}

void CmfaEvBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  last_bms_rx_ms = millis();

  if (rx_frame.ID == 0x7BB) {
    if (detected_pack != PACK_V1) lock_pack_version(PACK_V1);
  } else if (rx_frame.ID == 0x18DAF1DB) {
    if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
    datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
    handle_incoming_uds_can_frame(rx_frame);
    return;
  }

  if (handle_incoming_uds_can_frame(rx_frame)) {
    return;
  }

  switch (rx_frame.ID) {
    // Spring v1 Broadcast IDs
    case 0x127:
      if (detected_pack != PACK_V1) lock_pack_version(PACK_V1);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_127_b0 = rx_frame.data.u8[0];
      s_has_rx_127 = true;
      current_raw = ((rx_frame.data.u8[1] & 0x0F) << 8) | rx_frame.data.u8[2];
      SOC_raw = ((rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5]);
      pack_voltage = (((rx_frame.data.u8[6] & 0x03) << 8) | rx_frame.data.u8[7]);
      break;
    case 0x3D6:
      if (detected_pack != PACK_V1) lock_pack_version(PACK_V1);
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
      if (detected_pack != PACK_V1) lock_pack_version(PACK_V1);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_3d7_b0 = rx_frame.data.u8[0];
      break;
    case 0x43C:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_43c_b0 = rx_frame.data.u8[0];
      heartbeat2 = rx_frame.data.u8[2];
      break;
    case 0x3D8:
    case 0x5A9:
    case 0x5AB:
    case 0x5C8:
    case 0x5E1:
      if (detected_pack != PACK_V1) lock_pack_version(PACK_V1);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;

    // Spring v2 Broadcast IDs
    case 0x051: {
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (v2_is_corrupt(rx_frame, 0xE4, 0)) {
        datalayer_battery->status.CAN_error_counter++;
        break;
      }
      v2_interlock_051 = (rx_frame.data.u8[5] << 8) | rx_frame.data.u8[6];
      v2_pack_voltage_dV = ((rx_frame.data.u8[3] & 0x0F) << 8) | rx_frame.data.u8[4];
      int16_t raw_curr_10b = ((rx_frame.data.u8[2] & 0x7F) << 3) | (rx_frame.data.u8[3] >> 5);
      v2_current_051_dA = ((raw_curr_10b - 400) * 25) / 10;
      if (!v2_current_valid) {
        v2_current_146_dA = v2_current_051_dA;
        v2_current_valid = true;
      }
      break;
    }
    case 0x146: {
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (v2_is_corrupt(rx_frame, 0x98, 0)) {
        datalayer_battery->status.CAN_error_counter++;
        break;
      }
      int32_t raw_curr_16b = (rx_frame.data.u8[6] << 8) | rx_frame.data.u8[7];
      if (raw_curr_16b > 1000) {
        v2_current_146_dA = ((raw_curr_16b - 32000) * 125) / 100;
        v2_current_valid = true;
      }
      break;
    }
    case 0x1BC: {
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      uint16_t v_1bc = ((rx_frame.data.u8[3] << 8) | rx_frame.data.u8[4]) >> 3;
      if (v2_pack_voltage_dV == 0 && v_1bc > 1500 && v_1bc < 3500) {
        v2_pack_voltage_dV = v_1bc;
      }
      break;
    }
    case 0x2DD:
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      v2_temp_max_9b = (rx_frame.data.u8[0] << 1) | (rx_frame.data.u8[1] >> 7);
      v2_temp_min_9b = ((rx_frame.data.u8[1] & 0x7F) << 2) | (rx_frame.data.u8[2] >> 6);
      break;
    case 0x457:
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (!v2_is_corrupt(rx_frame, 0xB2, 0)) {
        v2_mode_457 = rx_frame.data.u8[3];
      }
      break;
    case 0x458:
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (!v2_is_corrupt(rx_frame, 0xF0, 0)) {
        if (rx_frame.data.u8[4] > 0 && rx_frame.data.u8[4] <= 200) {
          v2_soh_broadcast_pptt = rx_frame.data.u8[4] * 50;
        }
        v2_max_chg_power_458_W = rx_frame.data.u8[5] * 100;
      } else {
        datalayer_battery->status.CAN_error_counter++;
      }
      break;
    case 0x459: {
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      uint16_t raw_soc_13b = ((rx_frame.data.u8[2] << 8) | rx_frame.data.u8[3]) >> 3;
      if (raw_soc_13b <= 4200) {
        v2_soc_459_pptt = (raw_soc_13b * 25) / 10;
      }
      v2_display_soc_bcd = ((rx_frame.data.u8[0] >> 4) * 10) + (rx_frame.data.u8[0] & 0x0F);
      break;
    }
    case 0x45A:
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      v2_temp_min_9b = ((rx_frame.data.u8[0] & 0x3F) << 3) | (rx_frame.data.u8[1] >> 5);
      v2_temp_max_9b = ((rx_frame.data.u8[2] & 0x1F) << 4) | (rx_frame.data.u8[3] >> 4);
      break;
    case 0x5B7: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 0);  datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5C9: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 5);  datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5CB: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 10); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5CC: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 15); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5D6: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 20); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5D7: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 25); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5D9: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 30); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5EA: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 35); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5ED: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 40); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5F0: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 45); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5F1: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 50); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5F2: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 55); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5F4: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 60); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5F7: if (detected_pack != PACK_V2) lock_pack_version(PACK_V2); v2_decode_5_cells(rx_frame, 65); datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE; break;
    case 0x5B5: {
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      uint16_t c70 = (rx_frame.data.u8[0] << 4) | (rx_frame.data.u8[1] >> 4);
      uint16_t c71 = ((rx_frame.data.u8[1] & 0x0F) << 8) | rx_frame.data.u8[2];
      if (c70 != 0x0FFF && c70 > 500 && c70 < 2500) datalayer_battery->status.cell_voltages_mV[70] = c70 + 2000;
      if (c71 != 0x0FFF && c71 > 500 && c71 < 2500) datalayer_battery->status.cell_voltages_mV[71] = c71 + 2000;
      break;
    }
    case 0x5F5:
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      v2_contactor_5f5 = rx_frame.data.u8[2];
      break;
    case 0x6D7:
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      if (rx_frame.data.u8[1] > 0 && rx_frame.data.u8[1] <= 200) {
        v2_soh_broadcast_pptt = rx_frame.data.u8[1] * 50;
      }
      break;
    case 0x3AA:
    case 0x387:
    case 0x4AE:
    case 0x4AF:
    case 0x5A1:
    case 0x5A5:
    case 0x5AC:
    case 0x5AD:
    case 0x5B4:
    case 0x5DC:
    case 0x5E0:
    case 0x612:
    case 0x6B5:
    case 0x6BE:
      if (detected_pack != PACK_V2) lock_pack_version(PACK_V2);
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    default:
      break;
  }
}

uint16_t CmfaEvBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  switch (pid) {
    case PID_POLL_SOCZ: soc_z = (uint16_t)value; break;
    case PID_POLL_USOC: soc_u = (uint16_t)value; break;
    case PID_POLL_SOH_AVERAGE: soh_average = (uint16_t)value; break;
    case PID_POLL_PACK_VOLTAGE_CAN:
      if (detected_pack == PACK_V2 && v2_pack_voltage_dV == 0) v2_pack_voltage_dV = (uint16_t)value;
      break;
    case PID_POLL_AVERAGE_VOLTAGE_OF_CELLS: average_voltage_of_cells = value; break;
    case PID_POLL_HIGHEST_CELL_VOLTAGE: highest_cell_voltage_mv = (uint16_t)(value * 0.976563f); break;
    case PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE: highest_cell_voltage_number = data[0]; break;
    case PID_POLL_LOWEST_CELL_VOLTAGE: lowest_cell_voltage_mv = (uint16_t)(value * 0.976563f); break;
    case PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE: lowest_cell_voltage_number = data[0]; break;
    case PID_POLL_INSTANT_CURRENT: instant_current_raw = value; break;
    case PID_POLL_100MS_CURRENT: averaged_current_raw = value; break;
    case PID_POLL_EV2020_CURRENT: v2_ev2020_current_mA = (int32_t)value; break;
    case PID_POLL_MAX_REGEN: max_regen_power = (uint16_t)value; break;
    case PID_POLL_MAX_DISCHARGE_POWER: max_discharge_power = (uint16_t)value; break;
    case PID_POLL_12V_BATTERY:
      lead_acid_voltage = (detected_pack == PACK_V2) ? (uint16_t)((value * 1000) / 1024) : (uint16_t)value;
      break;
    case PID_POLL_AVERAGE_TEMPERATURE:
      average_temperature = (detected_pack == PACK_V2 && length >= 2)
                                ? (int16_t)((((int32_t)value * 10) / 16) - 400)
                                : (int16_t)(((int32_t)value - 40) * 10);
      break;
    case PID_POLL_MIN_TEMPERATURE:
      minimum_temperature = (detected_pack == PACK_V2 && length >= 2)
                                ? (int16_t)((((int32_t)value * 10) / 16) - 400)
                                : (int16_t)(((int32_t)value - 40) * 10);
      break;
    case PID_POLL_MAX_TEMPERATURE:
      maximum_temperature = (detected_pack == PACK_V2 && length >= 2)
                                ? (int16_t)((((int32_t)value * 10) / 16) - 400)
                                : (int16_t)(((int32_t)value - 40) * 10);
      break;
    case PID_POLL_MAX_CHARGE_POWER: maximum_charge_power = (uint16_t)value; break;
    case PID_POLL_END_OF_CHARGE_FLAG: end_of_charge = data[0]; break;
    case PID_POLL_INTERLOCK_FLAG: interlock_flag = data[0]; break;
    case PID_POLL_BMS_STATE: bms_state = (uint8_t)value; break;
    case PID_POLL_RELAY_STATUS: v2_relay_status_925c = (uint8_t)(value & 0x03); break;
    case PID_BMS_STATE_901E: s_bms_state_901e = (uint8_t)value; break;
    case PID_REQ_CAN_901F: s_req_can_901f = (uint8_t)value; break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING: cumulative_energy_when_discharging = value; break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING: cumulative_energy_when_charging = value; break;
    case PID_POLL_PACK_TIME_LIFE: {
      uint32_t rx_km = (value & 0x7FFFFFFFu) >> 5;
      // Only accept valid non-zero mileage; if 0, keep initial_pack_time_life == UINT32_MAX so we keep polling!
      if (rx_km > 0) {
        if (initial_pack_time_life == UINT32_MAX) {
          initial_pack_time_life = rx_km;
        }
        pack_time_life = rx_km;
      }
      break;
    }
    case PID_POLL_ABSOLUTE_TIME_SAVED: {
      uint32_t rx_min = (length >= 3 && data != nullptr)
                            ? ((uint32_t(data[0]) << 16) | (uint32_t(data[1]) << 8) | uint32_t(data[2]))
                            : (value & 0xFFFFFFu);
      // Only accept valid pack time (> 1 min); if 0 or 1, keep initial_absolute_time_saved == UINT32_MAX so we keep polling!
      if (rx_min > 1) {
        if (initial_absolute_time_saved == UINT32_MAX) {
          initial_absolute_time_saved = rx_min;
        }
        if (rx_min > absolute_time_saved) {
          absolute_time_saved = rx_min;
        }
      }
      break;
    }
    case PID_POLL_VEHICLE_TIME_SAVED: {
      uint32_t rx_min = (length >= 3 && data != nullptr)
                            ? ((uint32_t(data[0]) << 16) | (uint32_t(data[1]) << 8) | uint32_t(data[2]))
                            : (value & 0xFFFFFFu);
      if (rx_min > 1) {
        v2_vehicle_time_9261 = rx_min;
      } else if (initial_absolute_time_saved != UINT32_MAX && initial_absolute_time_saved > 1) {
        v2_vehicle_time_9261 = initial_absolute_time_saved;
      }
      break;
    }
    case PID_POLL_BALANCE_SWITCHES: {
      uint8_t total_bits = 0;
      String hex_dump = "";
      for (uint16_t b = 0; b < length; b++) {
        uint8_t byte_val = data[b];
        for (uint8_t bit = 0; bit < 8; bit++) {
          if (byte_val & (1 << bit)) total_bits++;
        }
        if (b < 10) {
          if (byte_val < 0x10) hex_dump += "0";
          hex_dump += String(byte_val, HEX);
        }
      }
      active_balance_cells = total_bits;
      balance_hex_status = (total_bits > 0) ? hex_dump : "ALL OFF";
      uint8_t cells = datalayer_battery->info.number_of_cells;
      if (length >= (cells + 7) / 8) {
        for (uint8_t i = 0; i < cells; i++) {
          bool bit_from_start = (data[i >> 3] >> (7 - (i & 7))) & 0x01;
          bool bit_from_end = (data[length - 1 - (i >> 3)] >> (i & 7)) & 0x01;
          datalayer_battery->status.cell_balancing_status.set(i, bit_from_start || bit_from_end);
        }
      }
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

  // Continuously re-poll 0x91C1 / 0x9261 / 0x91CF until valid non-zero values are received!
  if (detected_pack == PACK_V2) {
    if (initial_absolute_time_saved == UINT32_MAX) {
      return PID_POLL_ABSOLUTE_TIME_SAVED;
    }
    if (v2_vehicle_time_9261 == UINT32_MAX) {
      return PID_POLL_VEHICLE_TIME_SAVED;
    }
    return 0;
  }

  if (initial_pack_time_life == UINT32_MAX) {
    return PID_POLL_PACK_TIME_LIFE;
  }
  if (initial_absolute_time_saved == UINT32_MAX) {
    return PID_POLL_ABSOLUTE_TIME_SAVED;
  }
  return (pid != PID_POLL_INSTANT_CURRENT) ? PID_POLL_INSTANT_CURRENT : 0;
}

void CmfaEvBattery::v2_transmit_can(unsigned long currentMillis) {
  if (s_pending_reboot) {
    if (currentMillis - previousMillis100ms >= 100) {
      previousMillis100ms = currentMillis;
      transmit_can_frame(&V2_466);
      v2_counter_100ms = (v2_counter_100ms + 1) % 16;
      V2_47A.data.u8[1] = (v2_counter_100ms << 4) | 0x04;
      V2_47A.data.u8[2] = 0x5B; V2_47A.data.u8[3] = 0x01; V2_47A.data.u8[4] = 0x60;
      V2_47A.data.u8[0] = v2_calculate_crc(V2_47A, 0x61, 0);
      transmit_can_frame(&V2_47A);
    }
    if (currentMillis - s_reboot_req_ms >= 600) {
      ESP.restart();
    }
    return;
  }

  if (boot_start_ms == 0) {
    boot_start_ms = currentMillis;
    last_minute_tick_ms = currentMillis;
  }

  bool v2_time_ready = (initial_absolute_time_saved != UINT32_MAX || v2_vehicle_time_9261 != UINT32_MAX);

  // Hold off starting the 10ms Drive flood on warm reboot until UDS has seeded the pack time!
  if (!v2_time_ready && operating_mode != 2) {
    if (currentMillis - previousMillis100ms >= 100) {
      previousMillis100ms = currentMillis;
      v2_counter_100ms = (v2_counter_100ms + 1) % 16;
      V2_47A.data.u8[1] = (v2_counter_100ms << 4) | 0x04;
      V2_47A.data.u8[2] = 0x5B; V2_47A.data.u8[3] = 0x01; V2_47A.data.u8[4] = 0x60;
      V2_47A.data.u8[0] = v2_calculate_crc(V2_47A, 0x61, 0);
      transmit_can_frame(&V2_47A);

      V2_433.data.u8[1] = (v2_counter_100ms << 4) | 0x00;
      V2_433.data.u8[5] = 0x28; V2_433.data.u8[6] = 0x00;
      V2_433.data.u8[0] = v2_calculate_crc(V2_433, 0xA2, 0);
      transmit_can_frame(&V2_433);
    }
    transmit_uds_can(currentMillis);
    return;
  }

  uint32_t active_v2_min = (v2_vehicle_time_9261 != UINT32_MAX && v2_vehicle_time_9261 > 1)
                               ? v2_vehicle_time_9261
                               : absolute_time_saved;

  if (currentMillis - last_minute_tick_ms >= 60000) {
    last_minute_tick_ms += 60000;
    if (operating_mode != 2 && v2_time_ready) {
      if (v2_vehicle_time_9261 != UINT32_MAX) v2_vehicle_time_9261++;
      if (absolute_time_saved != 0) absolute_time_saved++;
    }
  }

  if (operating_mode == 2) {
    unsigned long sleep_dt = currentMillis - sleep_seq_start_ms;
    if (sleep_dt >= 5000) return;
  }

  if (currentMillis - previousMillis10ms >= INTERVAL_10_MS) {
    previousMillis10ms = currentMillis;
    counter_10ms = (counter_10ms + 1) % 16;

    V2_05C.data.u8[1] = (counter_10ms << 4) | 0x05;
    V2_05C.data.u8[0] = v2_calculate_crc(V2_05C, 0x18, 0);
    transmit_can_frame(&V2_05C);

    V2_07F.data.u8[1] = (counter_10ms << 4) | 0x04;
    V2_07F.data.u8[0] = v2_calculate_crc(V2_07F, 0xD6, 0);
    transmit_can_frame(&V2_07F);

    uint8_t mode_083 = (operating_mode == 0) ? 0x06 : 0x00;
    V2_083.data.u8[1] = (counter_10ms << 4) | mode_083;
    V2_083.data.u8[0] = v2_calculate_crc(V2_083, 0x21, 0);
    transmit_can_frame(&V2_083);

    V2_084.data.u8[1] = (counter_10ms << 4) | 0x00;
    V2_084.data.u8[0] = v2_calculate_crc(V2_084, 0xA1, 0);
    transmit_can_frame(&V2_084);

    V2_07E.data.u8[3] = (operating_mode == 0) ? 0x03 : 0x23;
    V2_07E.data.u8[7] = (counter_10ms << 4) | 0x00;
    V2_07E.data.u8[6] = v2_calculate_crc(V2_07E, 0x89, 6);
    transmit_can_frame(&V2_07E);

    transmit_can_frame(&V2_080);
  }

  if (currentMillis - previousMillis100ms >= 100) {
    previousMillis100ms = currentMillis;
    v2_counter_100ms = (v2_counter_100ms + 1) % 16;

    if (operating_mode == 0) {
      V2_433.data.u8[5] = 0x48; V2_433.data.u8[6] = 0x30;
      V2_47A.data.u8[2] = 0x7B; V2_47A.data.u8[3] = 0x04; V2_47A.data.u8[4] = 0x60;
      V2_256.data.u8[1] = (v2_counter_100ms << 4) | 0x05; V2_256.data.u8[5] = 0x28;
      V2_430.data.u8[3] = 0x52; V2_430.data.u8[6] = 0xE4; V2_430.data.u8[7] = 0x0C;
      V2_431.data.u8[3] = 0x08;
      V2_432.data.u8[6] = 0x9A;
    } else if (operating_mode == 1) {
      V2_433.data.u8[5] = 0x28; V2_433.data.u8[6] = 0x00;
      V2_47A.data.u8[2] = 0x5B; V2_47A.data.u8[3] = 0x01; V2_47A.data.u8[4] = 0x60;
      V2_256.data.u8[1] = (v2_counter_100ms << 4) | 0x09; V2_256.data.u8[5] = 0x20;
      V2_430.data.u8[3] = 0x49; V2_430.data.u8[6] = 0xE4; V2_430.data.u8[7] = 0x0C;
      V2_431.data.u8[3] = 0x02;
      V2_432.data.u8[6] = 0x98;
    } else {
      V2_433.data.u8[5] = 0x28; V2_433.data.u8[6] = 0x00;
      V2_47A.data.u8[2] = 0x3B; V2_47A.data.u8[3] = 0x01; V2_47A.data.u8[4] = 0x20;
      V2_256.data.u8[1] = (v2_counter_100ms << 4) | 0x09; V2_256.data.u8[5] = 0x20;
      V2_430.data.u8[3] = 0x49; V2_430.data.u8[6] = 0xE0; V2_430.data.u8[7] = 0x04;
      V2_431.data.u8[3] = 0x02;
      V2_432.data.u8[6] = 0x98;
    }

    V2_433.data.u8[1] = (v2_counter_100ms << 4) | 0x00;
    V2_433.data.u8[0] = v2_calculate_crc(V2_433, 0xA2, 0);
    transmit_can_frame(&V2_433);

    V2_47A.data.u8[1] = (v2_counter_100ms << 4) | 0x04;
    V2_47A.data.u8[0] = v2_calculate_crc(V2_47A, 0x61, 0);
    transmit_can_frame(&V2_47A);

    V2_256.data.u8[0] = v2_calculate_crc(V2_256, 0xAE, 0);
    transmit_can_frame(&V2_256);

    V2_414.data.u8[1] = (v2_counter_100ms << 4) | 0x00;
    V2_414.data.u8[0] = v2_calculate_crc(V2_414, 0x0D, 0);
    transmit_can_frame(&V2_414);

    V2_453.data.u8[1] = (v2_counter_100ms << 4) | 0x07;
    V2_453.data.u8[0] = v2_calculate_crc(V2_453, 0xD3, 0);
    transmit_can_frame(&V2_453);
  }

  if (operating_mode != 2 && (currentMillis - v2_prev_500ms >= 500)) {
    v2_prev_500ms = currentMillis;
    v2_counter_500ms = (v2_counter_500ms + 1) % 4;
    V2_020.data.u8[0] = (v2_counter_500ms << 6);
    transmit_can_frame(&V2_020);
  }

  if (currentMillis - v2_prev_1000ms >= 1000) {
    v2_prev_1000ms = currentMillis;

    if (operating_mode == 2) {
      transmit_can_frame(&V2_466);
    }

    if (v2_time_ready) {
      uint8_t t_hi = (active_v2_min >> 16) & 0xFF;
      uint8_t t_md = (active_v2_min >> 8) & 0xFF;
      uint8_t t_lo = active_v2_min & 0xFF;

      V2_523.data.u8[0] = t_hi; V2_523.data.u8[1] = t_md; V2_523.data.u8[2] = t_lo;
      transmit_can_frame(&V2_523);

      V2_66A.data.u8[4] = t_hi; V2_66A.data.u8[5] = t_md; V2_66A.data.u8[6] = t_lo;
      V2_66A.data.u8[7] = (operating_mode == 0) ? 0x87 : ((operating_mode == 1) ? 0x85 : 0x83);
      transmit_can_frame(&V2_66A);
    }

    transmit_can_frame(&V2_430);
    transmit_can_frame(&V2_431);
    transmit_can_frame(&V2_432);
  }

  if (operating_mode != 2) {
    transmit_uds_can(currentMillis);
  }
}

void CmfaEvBattery::transmit_can(unsigned long currentMillis) {
  if (detected_pack == PACK_V2) {
    v2_transmit_can(currentMillis);
    return;
  }

  if (s_pending_reboot) {
    if (currentMillis - previousMillis100ms >= 100) {
      previousMillis100ms = currentMillis;
      transmit_can_frame(&CMFA_1EA);
      transmit_can_frame(&CMFA_3D3);
      transmit_can_frame(&CMFA_59B);
    }
    if (currentMillis - s_reboot_req_ms >= 600) {
      ESP.restart();
    }
    return;
  }

  if (boot_start_ms == 0) {
    boot_start_ms = currentMillis;
    last_minute_tick_ms = currentMillis;
  }

  bool time_dids_ready = (initial_pack_time_life != UINT32_MAX && initial_absolute_time_saved != UINT32_MAX);

  if (currentMillis - last_minute_tick_ms >= 60000) {
    last_minute_tick_ms += 60000;
    if (operating_mode != 2 && time_dids_ready && absolute_time_saved != 0) {
      absolute_time_saved++;
    }
  }

  if (operating_mode == 2) {
    unsigned long sleep_dt = currentMillis - sleep_seq_start_ms;
    if (sleep_dt >= 5000) return;

    if (currentMillis - previousMillis10ms >= INTERVAL_10_MS) {
      previousMillis10ms = currentMillis;
      uint32_t dec = sleep_dt / 160;
      uint8_t b6_countdown = (dec >= 0x18) ? 0x80 : (uint8_t)(0x98 - dec);

      if (sleep_dt < 4000) {
        const uint8_t d134[8] = {0x97, 0x90, 0x98, 0x65, 0xC2, 0x4C, 0x80, 0x00};
        const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x5C, 0x4E, 0x28, 0x32};
        const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x51, 0x51, 0x76, 0x10};
        const uint8_t d261[8] = {0x55, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
        const uint8_t d3d3[8] = {0x47, 0x1F, 0x00, 0x02, 0x5D, 0x20, 0xB2, 0xDA};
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
        CMFA_3D4.data.u8[6] = b6_countdown;
        CMFA_3D4.data.u8[7] = (sleep_dt < 200) ? 0x02 : ((sleep_dt < 2800) ? 0x12 : 0x16);
      } else {
        const uint8_t d134[8] = {0x0A, 0x10, 0x98, 0x65, 0xC2, 0x4C, 0x80, 0x00};
        const uint8_t d231[8] = {0x27, 0x10, 0x25, 0x1C, 0x27, 0x32, 0x27, 0x04};
        const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB1, 0x51, 0x51, 0x76, 0x10};
        const uint8_t d261[8] = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
        const uint8_t d3d3[8] = {0x44, 0x1E, 0x00, 0x01, 0xB2, 0xA0, 0x5D, 0xD5};
        memcpy(CMFA_134.data.u8, d134, 8);
        memcpy(CMFA_231.data.u8, d231, 8);
        memcpy(CMFA_251.data.u8, d251, 8);
        memcpy(CMFA_261.data.u8, d261, 8);
        memcpy(CMFA_3D3.data.u8, d3d3, 8);
        CMFA_3D5.data.u8[3] = 0xE0;
        CMFA_3D4.data.u8[6] = 0x80;
        CMFA_3D4.data.u8[7] = 0x04;
      }

      CMFA_431.data.u8[0] = 0x9C;
      CMFA_431.data.u8[1] = 0x40;
      CMFA_3D4.data.u8[0] = (pack_time_life >> 16) & 0xFF;
      CMFA_3D4.data.u8[1] = (pack_time_life >> 8) & 0xFF;
      CMFA_3D4.data.u8[2] = pack_time_life & 0xFF;
      CMFA_3D4.data.u8[3] = (absolute_time_saved >> 16) & 0xFF;
      CMFA_3D4.data.u8[4] = (absolute_time_saved >> 8) & 0xFF;
      CMFA_3D4.data.u8[5] = absolute_time_saved & 0xFF;

      CMFA_135.data.u8[1] = content_135[counter_10ms];
      CMFA_125.data.u8[3] = content_125[counter_10ms];
      CMFA_125.data.u8[6] = 0x8A;
      counter_10ms = (counter_10ms + 1) % 16;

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
        case 0: transmit_can_frame(&CMFA_431); break;
        case 1: transmit_can_frame(&CMFA_42B); break;
        case 2: transmit_can_frame(&CMFA_3D3); break;
        case 3: if (time_dids_ready) transmit_can_frame(&CMFA_3D4); break;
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
      }
      subslot_100ms = (subslot_100ms + 1) % 10;
    }
    return;
  }

  // Wait until we have BOTH received 0x127 AND seeded valid >0 time/mileage via UDS!
  // This prevents flooding the CAN bus on a warm reboot before 0x91CF and 0x91C1 are read.
  if (!s_has_rx_127 || !time_dids_ready) {
    if (currentMillis - previousMillis100ms >= 100) {
      previousMillis100ms = currentMillis;
      transmit_can_frame(&CMFA_1EA);
      transmit_can_frame(&CMFA_3D3);
      transmit_can_frame(&CMFA_59B);

      if (detected_pack == PACK_UNKNOWN) {
        v2_counter_100ms = (v2_counter_100ms + 1) % 16;
        V2_47A.data.u8[1] = (v2_counter_100ms << 4) | 0x04;
        V2_47A.data.u8[2] = 0x5B; V2_47A.data.u8[3] = 0x01; V2_47A.data.u8[4] = 0x60;
        V2_47A.data.u8[0] = v2_calculate_crc(V2_47A, 0x61, 0);
        transmit_can_frame(&V2_47A);

        V2_433.data.u8[1] = (v2_counter_100ms << 4) | 0x00;
        V2_433.data.u8[5] = 0x28; V2_433.data.u8[6] = 0x00;
        V2_433.data.u8[0] = v2_calculate_crc(V2_433, 0xA2, 0);
        transmit_can_frame(&V2_433);

        if ((v2_counter_100ms % 5) == 0) {
          transmit_can_frame(&V2_466);
          transmit_can_frame(&V2_UDS_PROBE);
        }
      }
    }
    transmit_uds_can(currentMillis);
    return;
  }

  if (!wakeup_started) {
    if (rx_127_b0 != 0x00 && rx_127_b0 != 0xFF) {
      wakeup_started = true;
      wakeup_start_ms = (currentMillis > 5000) ? (currentMillis - 5000) : 0;
    } else if (time_dids_ready) {
      wakeup_started = true;
      wakeup_start_ms = currentMillis;
    }
  } else if (wakeup_started && (rx_127_b0 == 0x00 || rx_127_b0 == 0xFF) &&
             (currentMillis - wakeup_start_ms > 3000) && operating_mode == 0) {
    wakeup_start_ms = currentMillis;
  }

  if (currentMillis - previousMillis10ms >= INTERVAL_10_MS) {
    previousMillis10ms = currentMillis;

    unsigned long dt = 0;
    if (rx_127_b0 != 0x00 && rx_127_b0 != 0xFF && wakeup_started && (currentMillis - wakeup_start_ms < 4500)) {
      dt = 5000;
    } else if (wakeup_started) {
      dt = currentMillis - wakeup_start_ms;
    }

    if (!wakeup_started || dt < 200) {
      const uint8_t d134[8] = {0x01, 0x89, 0x7E, 0x38, 0xA2, 0xEC, 0x80, 0x00};
      const uint8_t d251[8] = {0x10, 0x00, 0x00, 0xF2, 0x2E, 0x2D, 0x76, 0x10};
      const uint8_t d262[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, 0xB2, 0x80, 0xB2, 0xD3};
      const uint8_t d42b[7] = {0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00};
      const uint8_t d442[6] = {0x00, 0x00, 0x2B, 0x00, 0x00, 0x10};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
      memcpy(CMFA_3D3.data.u8, d3d3, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);
      CMFA_431.data.u8[0] = 0xFF;
      CMFA_431.data.u8[1] = 0xFC;
      CMFA_3D5.data.u8[3] = 0xE0;
      CMFA_3D5.data.u8[5] = (dt >= 100) ? 0xFF : 0x00;
      CMFA_3D5.data.u8[6] = (dt >= 100) ? 0xFF : 0x00;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = 0x04;
    } else if (dt < 400) {
      const uint8_t d134[8] = {0x01, 0xCE, 0x3C, 0x55, 0xD2, 0xEC, 0x80, 0x00};
      const uint8_t d42b[7] = {0x6B, 0x00, 0x2A, (uint8_t)((dt < 300) ? 0x12 : 0x92), 0x1A, 0x00, 0x00};
      const uint8_t d442[6] = {0x5B, 0x00, 0x29, 0x00, 0x6A, 0x10};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);
      CMFA_431.data.u8[0] = 0x65;
      CMFA_431.data.u8[1] = 0xF0;
      CMFA_3D5.data.u8[3] = (dt < 300) ? 0xE0 : 0x00;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = 0x14;
    } else if (dt < 1500) {
      const uint8_t d134[8] = {0x02, 0x50, 0x8C, 0x63, 0xD2, 0x4C, 0x80, 0x00};
      const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x50, 0x4F, 0x76, 0x10};
      const uint8_t d262[8] = {0x00, 0x31, 0x00, 0x01, 0x00, 0x4F, 0x00, 0x21};
      const uint8_t d42b[7] = {0x6B, 0x00, 0x2A, 0x92, 0x1A, 0x00, 0x00};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      CMFA_3D5.data.u8[3] = (dt < 500) ? 0x00 : 0x40;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = 0x64;
    } else if (operating_mode == 1) {
      unsigned long idle_dt = currentMillis - sleep_seq_start_ms;
      const uint8_t d134[8] = {0x97, 0x4E, 0xDC, 0x59, 0x81, 0x8C, 0x7C, 0x00};
      const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x57, 0xBC, 0x28, 0x3C};
      const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x49, 0x47, 0x76, 0x10};
      const uint8_t d261[8] = {0xAA, 0x01, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
      const uint8_t d262[8] = {0x01, 0xA3, 0x00, 0x1D, 0x00, 0x3D, 0x00, 0x0D};
      const uint8_t d3d3[8] = {(uint8_t)((idle_dt < 800) ? 0x8B : 0x4B), 0x1E, 0x00, 0x02, 0x5D, 0x80, 0xB2, 0xC5};
      const uint8_t d42b[7] = {0x5E, 0x00, 0x23, 0x90, 0x00, 0x00, 0x00};
      const uint8_t d442[6] = {0x52, 0x00, 0x2A, 0x00, 0x5E, 0x08};
      const uint8_t d500[5] = {(uint8_t)((idle_dt < 200) ? 0x00 : 0x02), 0xBE, 0x57, 0x49, 0x28};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_231.data.u8, d231, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_261.data.u8, d261, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
      memcpy(CMFA_3D3.data.u8, d3d3, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);
      memcpy(CMFA_500.data.u8, d500, 5);
      CMFA_511.data.u8[0] = (idle_dt < 400) ? 0x05 : 0x00;
      CMFA_3D5.data.u8[3] = 0x00;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      CMFA_431.data.u8[0] = 0x9C;
      CMFA_431.data.u8[1] = 0x40;
      CMFA_3D4.data.u8[6] = (idle_dt < 900) ? 0x80 : 0x98;
      CMFA_3D4.data.u8[7] = (idle_dt < 700) ? 0x66 : 0x62;
    } else {
      const uint8_t d134[8] = {(uint8_t)((dt < 3600) ? 0x03 : 0x04), 0x10, 0x4C, 0x63, 0x62, 0x4C, 0x80, 0x00};
      const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x5B, 0x68, 0x28, 0x3C};
      const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x50, 0x4F, 0x76, 0x10};
      const uint8_t d261[8] = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
      const uint8_t d262[8] = {0x00, 0x31, 0x00, 0x01, 0x00, 0x4F, 0x00, 0x21};
      const uint8_t d3d3[8] = {0x47, 0x1E, 0x00, 0x01, 0xB2, 0x80, 0x5D, 0xD2};
      const uint8_t d42b[7] = {0x6B, 0x00, 0x2A, (uint8_t)((dt < 3000) ? 0x92 : 0xB2), 0x1A, 0x00, 0x00};
      const uint8_t d442[6] = {0x5A, 0x00, 0x29, 0x00, 0x6A, 0x10};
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
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      CMFA_431.data.u8[0] = 0x9C;
      CMFA_431.data.u8[1] = 0x40;
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = 0x64;
    }

    CMFA_3D4.data.u8[0] = (pack_time_life >> 16) & 0xFF;
    CMFA_3D4.data.u8[1] = (pack_time_life >> 8) & 0xFF;
    CMFA_3D4.data.u8[2] = pack_time_life & 0xFF;
    CMFA_3D4.data.u8[3] = (absolute_time_saved >> 16) & 0xFF;
    CMFA_3D4.data.u8[4] = (absolute_time_saved >> 8) & 0xFF;
    CMFA_3D4.data.u8[5] = absolute_time_saved & 0xFF;

    if (operating_mode == 1) {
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
    transmit_can_frame(&CMFA_231);
    transmit_can_frame(&CMFA_240);
    transmit_can_frame(&CMFA_251);
    transmit_can_frame(&CMFA_261);
    transmit_can_frame(&CMFA_262);

    switch (subslot_100ms) {
      case 0: transmit_can_frame(&CMFA_431); break;
      case 1: transmit_can_frame(&CMFA_42B); break;
      case 2: transmit_can_frame(&CMFA_3D3); break;
      case 3:
        if (time_dids_ready) transmit_can_frame(&CMFA_3D4);
        break;
      case 4:
        CMFA_443.data.u8[1] = (uint8_t)((counter_100ms_443 << 2) | 0x01);
        counter_100ms_443 = (counter_100ms_443 + 5) & 0x0F;
        transmit_can_frame(&CMFA_443);
        transmit_can_frame(&CMFA_442);
        break;
      case 5:
        transmit_can_frame(&CMFA_59B);
        transmit_can_frame(&CMFA_3D5);
        break;
      case 6:
        transmit_can_frame(&CMFA_511);
        if (operating_mode == 1) transmit_can_frame(&CMFA_500);
        break;
      case 7:
        if (tick_100ms_count % 10 == 0) transmit_can_frame(&CMFA_69F);
        break;
      case 8:
        if (tick_100ms_count % 30 == 0) transmit_can_frame(&CMFA_5D5);
        break;
      case 9: tick_100ms_count++; break;
    }
    subslot_100ms = (subslot_100ms + 1) % 10;
  }

  transmit_uds_can(currentMillis);
}

void CmfaEvBattery::setup(void) {
  datalayer.system.status.battery_allows_contactor_closing = true;
  datalayer_battery->info.number_of_cells = 72;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_DV;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;

  // Check if pack version was already auto-detected and saved in NVS
  uint8_t saved_ver = 0;
  Preferences prefs;
  if (prefs.begin("bat-emulator", true)) {
    saved_ver = prefs.getUChar("SPRING_VER", 0);
    prefs.end();
  }

  if (saved_ver == PACK_V1 || saved_ver == PACK_V2) {
    lock_pack_version(static_cast<PackVersion>(saved_ver));
  } else {
    lock_pack_version(PACK_UNKNOWN);
  }
}
