#include "CMFA-EV-BATTERY.h"
#include <Arduino.h>
#include <cstring>
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../devboard/utils/events.h"
#include "BATTERIES.h"

static const uint16_t PID_BMS_STATE_901E = 0x901E;
static const uint16_t PID_REQ_CAN_901F = 0x901F;
static uint8_t s_bms_state_901e = 0xFF;
static uint8_t s_req_can_901f = 0xFF;
static bool s_has_rx_127 = false;
static unsigned long s_wake_req_ms = 0;
static bool s_waking_from_sleep = false;
static uint16_t s_bal_len = 0;

// Startup retry state for 0x91C1 (time) and 0x91CF (mileage)
static unsigned long s_time_retry_start_ms = 0;
static uint8_t s_time_zero_retries = 0;
static bool s_time_finalized = false;
static unsigned long s_km_retry_start_ms = 0;
static bool s_km_finalized = false;

uint16_t CmfaEvBattery::rescale_raw_SOC(uint32_t raw_SOC) {
  uint32_t calc_soc = raw_SOC / 4;
  return (calc_soc > 10000) ? 10000 : (uint16_t)calc_soc;
}

void CmfaEvBattery::set_fake_soh(float mode) {
  int cmd = (int)(mode + 0.5f);
  bool was_sleeping = (operating_mode == 2);

  if (cmd == 1) {
    operating_mode = (operating_mode == 1) ? 0 : 1;
    sleep_seq_start_ms = millis();
  } else if (cmd == 2) {
    if (was_sleeping) {
      operating_mode = 0;
    } else {
      operating_mode = 2;
      sleep_seq_start_ms = millis();
      charge_power_w = 0;
      discharge_power_w = 0;
      return;
    }
  } else {
    operating_mode = 0;
  }

  // Waking up from Sleep Mode: keep RAM pack_time_life/absolute_time_saved intact,
  // send gentle 100ms wake frames until 0x127 arrives, then run full 4-step handshake!
  if (was_sleeping && operating_mode != 2) {
    s_has_rx_127 = false;
    s_waking_from_sleep = true;
    s_wake_req_ms = millis();
    wakeup_started = false;
    rx_127_b0 = 0;
  }
}

void CmfaEvBattery::update_values() {
  if (operating_mode == 2 || s_waking_from_sleep) {
    datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
  }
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
  content.reserve(1500);

  String mode_str;
  if (s_waking_from_sleep) {
    mode_str = "WAKING BMS FROM SLEEP...";
  } else if (operating_mode == 0) {
    mode_str = "NORMAL DRIVE (3D4=80 64, Req=3)";
  } else if (operating_mode == 1) {
    mode_str = "TRUE IDLE BALANCE (3D4=98 02, Req=0)";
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

  bool time_ready = (s_km_finalized && s_time_finalized);
  String status_3d4;
  if (operating_mode == 2 && (millis() - sleep_seq_start_ms >= 5000)) {
    status_3d4 = "SILENT";
  } else if (time_ready) {
    status_3d4 = "ACTIVE";
  } else {
    status_3d4 = "TX_0 + RETRY(#" + String(s_time_zero_retries) + ")";
  }

  const char* reload_delay = (operating_mode == 2) ? "2500" : "250";
  uint32_t hrs = absolute_time_saved / 60;
  uint32_t mins = absolute_time_saved % 60;
  int32_t cell_delta = (int32_t)highest_cell_voltage_mv - (int32_t)lowest_cell_voltage_mv;

  // clang-format off
  content << "<h4>Operating / Balance Mode: " << mode_str << "</h4>"
             "<h4>Balancing Switches (0x912B): " << active_balance_cells << " cells active [" << balance_hex_status << "]</h4>"
             "<h4><button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=0').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#2e7d32;margin:4px'>Normal Drive Mode</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=1').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#00838f;margin:4px'>Toggle True Idle Balance</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=2').then(()=>setTimeout(()=>location.reload()," << reload_delay << "))\" style='background:#6a1b9a;margin:4px'>Toggle Sleep Balance (NVROL)</button></h4>"
             "<h4>SOC U (0x9002): " << (soc_u * 0.5f) << "% (raw: " << soc_u << ") | SOC Z (0x9001): " << (soc_z * 0.5f) << "% (raw: " << soc_z << ")</h4>"
             "<h4>Cells: #" << lowest_cell_voltage_number << " (" << lowest_cell_voltage_mv << "mV) - #" << highest_cell_voltage_number << " (" << highest_cell_voltage_mv << "mV) | Delta: " << cell_delta << "mV</h4>"
             "<h4>UDS State (0x901E): " << decode_901e(s_bms_state_901e) << " | Req (0x901F): " << decode_901f(s_req_can_901f) << " | EOC: " << (end_of_charge ? "STOP(1)" : "OK(0)") << "</h4>"
             "<h4>0x127 B0: 0x" << String(rx_127_b0, HEX) << " | 0x3D7 B0: 0x" << String(rx_3d7_b0, HEX) << " | 0x43C B0: 0x" << String(rx_43c_b0, HEX) << "</h4>"
             "<h4>0x3D6 Chg/Dis: " << charge_power_w << "W / " << discharge_power_w << "W | 0x3D4: " << status_3d4 << "</h4>"
             "<h4>SOH Average (0x9003): " << (soh_average * 0.5f) << "% (" << (soh_average * 50) << "pptt)</h4>"
             "<h4>Instant / CAN current: " << (((int32_t)instant_current_raw - 32767) * 250) << "mA / " << (((int32_t)current_raw - 2000) * 250) << "mA</h4>"
             "<h4>12V (0x9011): " << lead_acid_voltage << "mV | SumV (0x9006): " << ((average_voltage_of_cells * 125) / 16) << "mV</h4>"
             "<h4>Max regen / dis / chg: " << (max_regen_power * 250) << "W / " << (max_discharge_power * 250) << "W / " << (maximum_charge_power * 250) << "W</h4>"
             "<h4>Temp avg / min / max: " << (average_temperature / 10.0f) << " / " << (minimum_temperature / 10.0f) << " / " << (maximum_temperature / 10.0f) << " &deg;C</h4>"
             "<h4>Energy dis / chg: " << cumulative_energy_when_discharging << "Wh / " << cumulative_energy_when_charging << "Wh</h4>"
             "<h4>Batt mileage (0x91CF): " << pack_time_life << "km (was " << int32_t(initial_pack_time_life) << "km)</h4>"
             "<h4>Pack time life (0x91C1): " << absolute_time_saved << "m [" << hrs << "h " << mins << "m] (was " << int32_t(initial_absolute_time_saved) << "m)</h4>";
  // clang-format on

  return content;
}

void CmfaEvBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  last_bms_rx_ms = millis();
  if (handle_incoming_uds_can_frame(rx_frame)) {
    return;
  }
  switch (rx_frame.ID) {
    case 0x127:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_127_b0 = rx_frame.data.u8[0];
      s_has_rx_127 = true;
      s_waking_from_sleep = false;
      current_raw = ((rx_frame.data.u8[1] & 0x0F) << 8) | rx_frame.data.u8[2];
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
    case PID_POLL_USOC: soc_u = (uint16_t)value; break;
    case PID_POLL_SOH_AVERAGE: soh_average = (uint16_t)value; break;
    case PID_POLL_AVERAGE_VOLTAGE_OF_CELLS: average_voltage_of_cells = value; break;
    case PID_POLL_HIGHEST_CELL_VOLTAGE: highest_cell_voltage_mv = (uint16_t)(value * 0.976563f); break;
    case PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE: highest_cell_voltage_number = data[0]; break;
    case PID_POLL_LOWEST_CELL_VOLTAGE: lowest_cell_voltage_mv = (uint16_t)(value * 0.976563f); break;
    case PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE: lowest_cell_voltage_number = data[0]; break;
    case PID_POLL_INSTANT_CURRENT: instant_current_raw = value; break;
    case PID_POLL_100MS_CURRENT: averaged_current_raw = value; break;
    case PID_POLL_MAX_REGEN: max_regen_power = (uint16_t)value; break;
    case PID_POLL_MAX_DISCHARGE_POWER: max_discharge_power = (uint16_t)value; break;
    case PID_POLL_12V_BATTERY: lead_acid_voltage = (uint16_t)value; break;
    case PID_POLL_AVERAGE_TEMPERATURE: average_temperature = (int16_t)(((int32_t)value - 40) * 10); break;
    case PID_POLL_MIN_TEMPERATURE: minimum_temperature = (int16_t)(((int32_t)value - 40) * 10); break;
    case PID_POLL_MAX_TEMPERATURE: maximum_temperature = (int16_t)(((int32_t)value - 40) * 10); break;
    case PID_POLL_MAX_CHARGE_POWER: maximum_charge_power = (uint16_t)value; break;
    case PID_POLL_END_OF_CHARGE_FLAG: end_of_charge = data[0] & 0x01; break;
    case PID_POLL_INTERLOCK_FLAG: interlock_flag = data[0] & 0x03; break;
    case PID_BMS_STATE_901E: s_bms_state_901e = (uint8_t)value; break;
    case PID_REQ_CAN_901F: s_req_can_901f = (uint8_t)value; break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING: cumulative_energy_when_discharging = value; break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING: cumulative_energy_when_charging = value; break;
    case PID_POLL_PACK_TIME_LIFE: {
      uint32_t rx_km = (value & 0x7FFFFFFFu) >> 5;
      if (rx_km > 0) {
        if (initial_pack_time_life == UINT32_MAX || initial_pack_time_life == 0) {
          initial_pack_time_life = rx_km;
        }
        pack_time_life = rx_km;
        s_km_finalized = true;
      } else if (!s_km_finalized) {
        if (s_km_retry_start_ms == 0) s_km_retry_start_ms = now;
        if (now - s_km_retry_start_ms >= 3000) {
          initial_pack_time_life = 0;
          if (pack_time_life == 0) pack_time_life = 1;
          s_km_finalized = true;
        }
      }
      break;
    }
    case PID_POLL_ABSOLUTE_TIME_SAVED: {
      uint32_t rx_min = value & 0xFFFFFFu;
      if (rx_min > 0) {
        if (initial_absolute_time_saved == UINT32_MAX || initial_absolute_time_saved == 0) {
          initial_absolute_time_saved = rx_min;
        }
        if (rx_min > absolute_time_saved) {
          absolute_time_saved = rx_min;
        }
        s_time_finalized = true;
      } else if (!s_time_finalized) {
        if (s_time_retry_start_ms == 0) s_time_retry_start_ms = now;
        s_time_zero_retries++;
        if (now - s_time_retry_start_ms >= 3000) {
          initial_absolute_time_saved = 0;
          if (absolute_time_saved == 0) absolute_time_saved = 1;
          s_time_finalized = true;
        }
      }
      break;
    }
    case PID_POLL_BALANCE_SWITCHES: {
      s_bal_len = length;
      uint8_t total_bits = 0;
      String hex_dump = "";
      uint16_t start_b = (length > 9) ? (length - 9) : 0;
      for (uint16_t b = 0; b < length; b++) {
        uint8_t byte_val = data[b];
        for (uint8_t bit = 0; bit < 8; bit++) {
          if (byte_val & (1 << bit)) total_bits++;
        }
        if (b >= start_b) {
          if (byte_val < 0x10) hex_dump += "0";
          String h = String(byte_val, HEX);
          h.toUpperCase();
          hex_dump += h;
        }
      }
      active_balance_cells = total_bits;
      balance_hex_status = (total_bits > 0) ? hex_dump : "ALL OFF";
      uint8_t cells = datalayer_battery->info.number_of_cells;
      if (length >= (cells + 7) / 8) {
        for (uint8_t i = 0; i < cells; i++) {
          bool active = (data[length - 1 - (i >> 3)] >> (i & 7)) & 0x01;
          datalayer_battery->status.cell_balancing_status.set(i, active);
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

  if (!s_km_finalized && pid != PID_POLL_PACK_TIME_LIFE) {
    return PID_POLL_PACK_TIME_LIFE;
  }
  if (!s_time_finalized && pid != PID_POLL_ABSOLUTE_TIME_SAVED) {
    return PID_POLL_ABSOLUTE_TIME_SAVED;
  }
  return (pid != PID_POLL_INSTANT_CURRENT) ? PID_POLL_INSTANT_CURRENT : 0;
}

void CmfaEvBattery::transmit_can(unsigned long currentMillis) {
  if (boot_start_ms == 0) {
    boot_start_ms = currentMillis;
    last_minute_tick_ms = currentMillis;
  }

  bool time_dids_ready = (s_km_finalized && s_time_finalized);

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
      }
      subslot_100ms = (subslot_100ms + 1) % 10;
    }
    return;
  }

  // Gentle 100ms wake pulse ONLY until the BMS sends its first 0x127 frame (no UDS yet, never overflows TX queue).
  // Safety net: if waking from sleep and BMS hasn't replied in 2.5s (e.g. TWAI Bus-Off), auto-reboot ESP32!
  if (!s_has_rx_127) {
    if (s_waking_from_sleep && (currentMillis - s_wake_req_ms >= 2500)) {
      ESP.restart();
      return;
    }
    if (currentMillis - previousMillis100ms >= 100) {
      previousMillis100ms = currentMillis;
      const uint8_t d3d3_wake[8] = {0x47, 0x1E, 0x00, 0x01, 0xB2, 0x80, 0x5D, 0xD2};
      memcpy(CMFA_3D3.data.u8, d3d3_wake, 8);
      transmit_can_frame(&CMFA_1EA);
      transmit_can_frame(&CMFA_3D3);
      transmit_can_frame(&CMFA_59B);
    }
    return;
  }

  if (!wakeup_started) {
    wakeup_started = true;
    if (rx_127_b0 != 0x00 && rx_127_b0 != 0xFF) {
      wakeup_start_ms = (currentMillis > 5000) ? (currentMillis - 5000) : 0;
    } else {
      wakeup_start_ms = currentMillis;
    }
  } else if ((rx_127_b0 == 0x00 || rx_127_b0 == 0xFF) &&
             (currentMillis - wakeup_start_ms > 3000) && operating_mode == 0) {
    wakeup_start_ms = currentMillis;
  }

  if (currentMillis - previousMillis10ms >= INTERVAL_10_MS) {
    previousMillis10ms = currentMillis;

    unsigned long dt = 0;
    if (rx_127_b0 != 0x00 && rx_127_b0 != 0xFF && (currentMillis - wakeup_start_ms < 4500)) {
      dt = 5000;
    } else {
      dt = currentMillis - wakeup_start_ms;
    }

    if (dt < 200) {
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
      // VERIFIED TRUE IDLE BALANCE MODE (3D4 = 98 02 [Req=0] -> 36-cell alternating 54/55 & AA balancing, ZERO DTCs!)
      const uint8_t d134[8] = {0x97, 0x4E, 0xDC, 0x59, 0x81, 0x8C, 0x7C, 0x00};
      const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x57, 0xBC, 0x28, 0x3C};
      const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x49, 0x47, 0x76, 0x10};
      const uint8_t d261[8] = {0xAA, 0x01, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
      const uint8_t d262[8] = {0x01, 0xA3, 0x00, 0x1D, 0x00, 0x3D, 0x00, 0x0D};
      const uint8_t d3d3[8] = {0x4B, 0x1E, 0x00, 0x02, 0x5D, 0x80, 0xB2, 0xC5};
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
      CMFA_431.data.u8[0] = 0x9C;
      CMFA_431.data.u8[1] = 0x40;
      CMFA_3D4.data.u8[6] = 0x98;
      CMFA_3D4.data.u8[7] = 0x02;
    } else {
      // NORMAL DRIVE MODE (3D4 = 80 64 [Req=3] -> UDS State = Normal(5))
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
      case 3: transmit_can_frame(&CMFA_3D4); break;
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
  setup_uds(0x79B, 0x7BB);

  static const uint16_t pid_scan_list[] = {
      PID_POLL_PACK_TIME_LIFE, PID_POLL_ABSOLUTE_TIME_SAVED, PID_POLL_BALANCE_SWITCHES,
      PID_BMS_STATE_901E, PID_REQ_CAN_901F,
      PID_POLL_SOH_AVERAGE, PID_POLL_AVERAGE_VOLTAGE_OF_CELLS, PID_POLL_HIGHEST_CELL_VOLTAGE,
      PID_POLL_LOWEST_CELL_VOLTAGE, PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE, PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE,
      PID_POLL_12V_BATTERY, PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING, PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING,
      PID_POLL_SOCZ, PID_POLL_USOC, PID_POLL_INSTANT_CURRENT,
      PID_POLL_AVERAGE_TEMPERATURE, PID_POLL_MIN_TEMPERATURE, PID_POLL_MAX_TEMPERATURE,
      PID_POLL_MAX_REGEN, PID_POLL_MAX_DISCHARGE_POWER, PID_POLL_MAX_CHARGE_POWER,
      PID_POLL_END_OF_CHARGE_FLAG, PID_POLL_INTERLOCK_FLAG,
      PID_POLL_PACK_TIME_LIFE, PID_POLL_ABSOLUTE_TIME_SAVED, PID_POLL_BALANCE_SWITCHES,
      PID_BMS_STATE_901E, PID_REQ_CAN_901F,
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
  set_pid_scan_list(pid_scan_list, sizeof(pid_scan_list) / sizeof(pid_scan_list[0]));

  strncpy(datalayer.system.info.battery_protocol, Name, 63);
  datalayer.system.info.battery_protocol[63] = '\0';
  datalayer.system.status.battery_allows_contactor_closing = true;
  datalayer_battery->info.number_of_cells = 72;
  datalayer_battery->info.max_design_voltage_dV = MAX_PACK_VOLTAGE_DV;
  datalayer_battery->info.min_design_voltage_dV = MIN_PACK_VOLTAGE_DV;
  datalayer_battery->info.max_cell_voltage_mV = MAX_CELL_VOLTAGE_MV;
  datalayer_battery->info.min_cell_voltage_mV = MIN_CELL_VOLTAGE_MV;
  datalayer_battery->info.max_cell_voltage_deviation_mV = MAX_CELL_DEVIATION_MV;
}