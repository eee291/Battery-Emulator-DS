#include "CMFA-EV-BATTERY.h"
#include <cstring>  //unit tests memcpy
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../devboard/utils/events.h"
#include "BATTERIES.h"

uint16_t CmfaEvBattery::rescale_raw_SOC(uint32_t raw_SOC) {
  // 0x127 Bytes 4..5 (SOC_raw) is usable SoC in 0.0025% steps (raw_SOC / 4 = pct * 100, e.g. 40000 = 100.00%)
  uint32_t calc_soc = raw_SOC / 4;
  if (calc_soc > 10000) {
    calc_soc = 10000;
  }
  return (uint16_t)calc_soc;
}

void CmfaEvBattery::set_fake_soh(float mode) {
  // Called by GET /updateFakeBattery?battery=1&SOH=X from our 3 colored buttons at the top of /advanced:
  //   SOH=0 -> Normal Drive Mode (0)
  //   SOH=1 -> Cycle Wake Balance Mode: 1 (Post-Drive Idle) -> 3 (Slow-Charge Idle) -> 0 (Drive)
  //   SOH=2 -> Toggle Sleep Balance Mode (2)
  int cmd = (int)(mode + 0.5f);
  if (cmd == 1) {
    if (operating_mode == 0 || operating_mode == 2) {
      if (operating_mode == 2) {
        wakeup_started = false;
        rx_127_b0 = 0;
        last_bms_rx_ms = 0;
      }
      operating_mode = 1;
      sleep_seq_start_ms = millis();
    } else if (operating_mode == 1) {
      operating_mode = 3;
      sleep_seq_start_ms = millis();
    } else {
      operating_mode = 0;
    }
  } else if (cmd == 2) {
    if (operating_mode == 2) {
      operating_mode = 0;
      wakeup_started = false;
      rx_127_b0 = 0;
      last_bms_rx_ms = 0;
    } else {
      operating_mode = 2;
      sleep_seq_start_ms = millis();
    }
  } else {
    bool was_sleeping = (operating_mode == 2);
    operating_mode = 0;
    if (was_sleeping) {
      wakeup_started = false;
      rx_127_b0 = 0;
      last_bms_rx_ms = 0;
    }
  }
}

void CmfaEvBattery::
    update_values() {  //This function maps all the values fetched via CAN to the correct parameters used for modbus
  if (operating_mode == 2) {
    // Keep watchdog alive while CAN bus is intentionally silenced for Sleep Balancing
    datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
  }

  if (soh_average != 10000 && soh_average != 0) {
    datalayer_battery->status.soh_pptt = soh_average * 50;  // 0x9003 is in 0.5% steps (195 -> 97.50%)
  } else {
    datalayer_battery->status.soh_pptt = (SOH * 100);
  }

  datalayer_battery->status.real_soc = rescale_raw_SOC(SOC_raw);

  datalayer_battery->status.current_dA = (((int32_t)current_raw * 10) / 4) - 5000;

  datalayer_battery->status.voltage_dV = pack_voltage * 5;

  datalayer_battery->info.total_capacity_Wh = 27000;

  //Calculate the remaining Wh amount from SOC% and max Wh value.
  datalayer_battery->status.remaining_capacity_Wh = static_cast<uint32_t>(
      (static_cast<double>(datalayer_battery->status.real_soc) / 10000) * datalayer_battery->info.total_capacity_Wh);

  if (user_selected_use_estimated_charge_limits) {  //Some packs are locked? and do not report allowed charge/discharge power
    datalayer_battery->status.max_charge_power_W = datalayer.battery.status.override_charge_power_W;

    datalayer_battery->status.max_discharge_power_W = datalayer.battery.status.override_discharge_power_W;
  } else {  //Use sane limits sent by battery
    datalayer_battery->status.max_charge_power_W = charge_power_w;

    datalayer_battery->status.max_discharge_power_W = discharge_power_w;
  }

  datalayer_battery->status.temperature_min_dC = (lowest_cell_temperature * 10);

  datalayer_battery->status.temperature_max_dC = (highest_cell_temperature * 10);

  datalayer_battery->status.cell_min_voltage_mV = lowest_cell_voltage_mv;

  datalayer_battery->status.cell_max_voltage_mV = highest_cell_voltage_mv;

  if (lead_acid_voltage < 11000) {  //11.000V
    set_event(EVENT_12V_LOW, lead_acid_voltage, battery_index);
  }
}

template <typename T>
inline String& operator<<(String& str, const T& value) {
  str += value;
  return str;
}

String CmfaEvBattery::get_uds_info_html() {
  String content;
  content.reserve(1300);

  String mode_str;
  if (operating_mode == 0) {
    mode_str = "NORMAL DRIVE (0x43C=0x95)";
  } else if (operating_mode == 1) {
    mode_str = "WAKE BALANCE 1: IDLE (0x3D7=0x2A)";
  } else if (operating_mode == 3) {
    mode_str = "WAKE BALANCE 2: CHARGE-IDLE (0x3D4=98 22)";
  } else {
    unsigned long sleep_elapsed_s = (millis() - sleep_seq_start_ms) / 1000;
    bool bms_silent = (millis() - last_bms_rx_ms) > 1500;
    if (sleep_elapsed_s < 5) {
      mode_str = "SLEEP BALANCE: NVROL COUNTDOWN (" + String(5 - sleep_elapsed_s) + "s)";
    } else {
      mode_str = "SLEEP BALANCE: CAN SILENT (" + String(sleep_elapsed_s - 5) + "s) - BMS " +
                 (bms_silent ? "ASLEEP" : "SLEEPING...");
    }
  }

  // clang-format off
  content << "<h4>Operating / Balance Mode: " << mode_str << "</h4>"
             "<h4>Balancing Switches (0x912B): " << active_balance_cells << " bits active [" << balance_hex_status << "]</h4>"
             "<h4><button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=0').then(()=>location.reload())\" style='background:#2e7d32;margin:4px'>Normal Drive Mode</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=1').then(()=>location.reload())\" style='background:#1565c0;margin:4px'>Cycle Wake Balance (1/2)</button>"
             "<button onclick=\"fetch('/updateFakeBattery?battery=1&SOH=2').then(()=>location.reload())\" style='background:#6a1b9a;margin:4px'>Toggle Sleep Balance (NVROL Sleep)</button></h4>"
             "<h4>SOC U (0x9002): " << (soc_u * 0.5f) << "% (raw: " << soc_u << ")</h4>"
             "<h4>SOC Z (0x9001): " << (soc_z * 0.5f) << "% (raw: " << soc_z << ")</h4>"
             "<h4>SOH Average (0x9003): " << (soh_average * 0.5f) << "% (" << (soh_average * 50) << "pptt)</h4>"
             "<h4>Instant / CAN current: " << (((int32_t)instant_current_raw - 32767) * 25) << "mA / " << (((int32_t)current_raw - 2000) * 250) << "mA</h4>"
             "<h4>12V voltage (0x9011): " << lead_acid_voltage << "mV</h4>"
             "<h4>Highest / Lowest cell: #" << highest_cell_voltage_number << " / #" << lowest_cell_voltage_number << "</h4>"
             "<h4>Sum of cellvoltages (0x9006): " << ((average_voltage_of_cells * 125) / 16) << "mV</h4>"
             "<h4>Max regen / dis / chg: " << (max_regen_power * 250) << "W / " << (max_discharge_power * 250) << "W / " << (maximum_charge_power * 250) << "W</h4>"
             "<h4>Temp avg / min / max: " << (average_temperature / 10.0f) << " / " << (minimum_temperature / 10.0f) << " / " << (maximum_temperature / 10.0f) << " &deg;C</h4>"
             "<h4>Energy dis / chg: " << cumulative_energy_when_discharging << "Wh / " << cumulative_energy_when_charging << "Wh</h4>"
             "<h4>Batt mileage (0x91CF): " << pack_time_life << "km (was " << int32_t(initial_pack_time_life) << "km)</h4>"
             "<h4>Pack time life (0x91C1): " << absolute_time_saved << "m (was " << int32_t(initial_absolute_time_saved) << "m)</h4>"
             "<h4>0x127 B0: 0x" << String(rx_127_b0, HEX) << " | 0x3D7 B0: 0x" << String(rx_3d7_b0, HEX) << " | 0x43C B0: 0x" << String(rx_43c_b0, HEX) << "</h4>"
             "<h4>0x3D6 Broadcast Chg/Dis: " << charge_power_w << "W / " << discharge_power_w << "W | 0x3D4: " << (operating_mode == 2 && (millis() - sleep_seq_start_ms >= 5000) ? "SILENT" : "ACTIVE") << "</h4>";
  // clang-format on

  return content;
}

void CmfaEvBattery::handle_incoming_can_frame(CAN_frame rx_frame) {
  last_bms_rx_ms = millis();

  // UDS frames (0x7BB PID/DTC replies) are handled by the superclass.
  if (handle_incoming_uds_can_frame(rx_frame)) {
    return;
  }

  switch (rx_frame.ID) {  //These frames are transmitted by the battery
    case 0x127:           //10ms , Same structure as old Zoe 0x155 message!
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_127_b0 = rx_frame.data.u8[0];
      current_raw = ((rx_frame.data.u8[1] & 0x0F) << 8) | rx_frame.data.u8[2];
      SOC_raw = ((rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5]);
      pack_voltage = (((rx_frame.data.u8[6] & 0x03) << 8) | rx_frame.data.u8[7]);
      break;
    case 0x3D6:  //100ms, Same structure as old Zoe 0x424 message!
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      charge_power_w = rx_frame.data.u8[2] * 500;
      discharge_power_w = rx_frame.data.u8[3] * 500;
      lowest_cell_temperature = (rx_frame.data.u8[4] - 40);
      SOH = rx_frame.data.u8[5];
      heartbeat = rx_frame.data.u8[6];
      highest_cell_temperature = (rx_frame.data.u8[7] - 40);
      break;
    case 0x3D7:  //100ms
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_3d7_b0 = rx_frame.data.u8[0];
      break;
    case 0x3D8:  //100ms
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x43C:  //100ms
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_43c_b0 = rx_frame.data.u8[0];
      heartbeat2 = rx_frame.data.u8[2];  //Alternates between 0x55 and 0xAA every 5th frame
      break;
    case 0x5A9:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x5AB:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x5C8:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x5E1:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    default:
      break;
  }
}

// The balancing data has a offset that needs stripping
static int32_t decode_balance_word(uint32_t raw) {
  return (int32_t)(raw - 0x80000000u);
}

uint16_t CmfaEvBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
  // Called by the UDS superclass for every successful PID response. `value` is
  // the big-endian PID value (up to 4 bytes), `data` points at the raw value
  // bytes (without the SID/DID header). Return 0 to continue the scan list.
  switch (pid) {
    case PID_POLL_SOCZ:
      soc_z = (uint16_t)value;
      break;
    case PID_POLL_USOC:
      soc_u = (uint16_t)value;
      break;
    case PID_POLL_SOH_AVERAGE:
      soh_average = (uint16_t)value;
      break;
    case PID_POLL_AVERAGE_VOLTAGE_OF_CELLS:
      average_voltage_of_cells = value;
      break;
    case PID_POLL_HIGHEST_CELL_VOLTAGE:
      highest_cell_voltage_mv = (uint16_t)(value * 0.976563f);
      break;
    case PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE:
      highest_cell_voltage_number = data[0];
      break;
    case PID_POLL_LOWEST_CELL_VOLTAGE:
      lowest_cell_voltage_mv = (uint16_t)(value * 0.976563f);
      break;
    case PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE:
      lowest_cell_voltage_number = data[0];
      break;
    case PID_POLL_CURRENT_OFFSET:
      // Not used
      break;
    case PID_POLL_INSTANT_CURRENT:
      instant_current_raw = value;
      break;
    case PID_POLL_100MS_CURRENT:
      averaged_current_raw = value;
      break;
    case PID_POLL_MAX_REGEN:
      max_regen_power = (uint16_t)value;
      break;
    case PID_POLL_MAX_DISCHARGE_POWER:
      max_discharge_power = (uint16_t)value;
      break;
    case PID_POLL_12V_BATTERY:
      lead_acid_voltage = (uint16_t)value;
      break;
    case PID_POLL_AVERAGE_TEMPERATURE:
      average_temperature = (int16_t)(((int32_t)value - 40) * 10);
      break;
    case PID_POLL_MIN_TEMPERATURE:
      minimum_temperature = (int16_t)(((int32_t)value - 40) * 10);
      break;
    case PID_POLL_MAX_TEMPERATURE:
      maximum_temperature = (int16_t)(((int32_t)value - 40) * 10);
      break;
    case PID_POLL_MAX_CHARGE_POWER:
      maximum_charge_power = (uint16_t)value;
      break;
    case PID_POLL_END_OF_CHARGE_FLAG:
      end_of_charge = data[0];
      break;
    case PID_POLL_INTERLOCK_FLAG:
      interlock_flag = data[0];
      break;
    case PID_POLL_SOH_AVAILABLE_POWER_CALCULATION:
      SOH_available_power = (uint16_t)value;
      break;
    case PID_POLL_SOH_GENERATED_POWER_CALCULATION:
      SOH_generated_power = (uint16_t)value;
      break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING:
      cumulative_energy_when_discharging = value;
      break;
    case PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING:
      cumulative_energy_when_charging = value;
      break;
    case PID_POLL_CUMULATIVE_ENERGY_IN_REGEN:
      cumulative_energy_in_regen = value;
      break;
    case PID_POLL_BALANCE_CAPACITY_TOTAL:
      balance_capacity_total = decode_balance_word(value);
      if (initial_balance_capacity_total == INT32_MIN)
        initial_balance_capacity_total = balance_capacity_total;
      break;
    case PID_POLL_BALANCE_TIME_TOTAL:
      balance_time_total = decode_balance_word(value);
      if (initial_balance_time_total == INT32_MIN)
        initial_balance_time_total = balance_time_total;
      break;
    case PID_POLL_BALANCE_CAPACITY_SLEEP:
      balance_capacity_sleep = decode_balance_word(value);
      if (initial_balance_capacity_sleep == INT32_MIN)
        initial_balance_capacity_sleep = balance_capacity_sleep;
      break;
    case PID_POLL_BALANCE_TIME_SLEEP:
      balance_time_sleep = decode_balance_word(value);
      if (initial_balance_time_sleep == INT32_MIN)
        initial_balance_time_sleep = balance_time_sleep;
      break;
    case PID_POLL_BALANCE_CAPACITY_WAKE:
      balance_capacity_wake = decode_balance_word(value);
      if (initial_balance_capacity_wake == INT32_MIN)
        initial_balance_capacity_wake = balance_capacity_wake;
      break;
    case PID_POLL_BALANCE_TIME_WAKE:
      balance_time_wake = decode_balance_word(value);
      if (initial_balance_time_wake == INT32_MIN)
        initial_balance_time_wake = balance_time_wake;
      break;
    case PID_POLL_BMS_STATE:
      bms_state = (uint8_t)value;
      break;
    case PID_POLL_TEMPORISATION:
      temporisation = value;
      break;
    case PID_POLL_PACK_TIME_LIFE:
      // DID 0x91CF is 4 bytes with bit 31 set and Step = 0.03125 km (>> 5)
      pack_time_life = (value & 0x7FFFFFFFu) >> 5;
      if (initial_pack_time_life == UINT32_MAX)
        initial_pack_time_life = pack_time_life;
      break;
    case PID_POLL_ABSOLUTE_TIME_SAVED:
      // DID 0x91C1 is 3 bytes in minutes (e.g. 0x286F2F = 2649903 min)
      absolute_time_saved = value & 0xFFFFFFu;
      if (initial_absolute_time_saved == UINT32_MAX)
        initial_absolute_time_saved = absolute_time_saved;
      break;
    case PID_POLL_BALANCE_SWITCHES: {
      // DID 0x912B returns 32 bytes. Count all set bits and capture first 9 bytes (72 bits) for display & cellmonitor
      uint8_t total_bits = 0;
      String hex_dump = "";
      for (uint16_t b = 0; b < length; b++) {
        uint8_t byte_val = data[b];
        for (uint8_t bit = 0; bit < 8; bit++) {
          if (byte_val & (1 << bit)) {
            total_bits++;
          }
        }
        if (b < 10) {
          if (byte_val < 0x10)
            hex_dump += "0";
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
    default:  //Unknown pid, or a cellvoltage
      uint8_t cellnumber = 0;
      if (pid >= PID_POLL_CELL_1 && pid <= PID_POLL_CELL_31) {  //Cellvoltage PID reply
        cellnumber = (pid - PID_POLL_CELL_1);
      } else if (pid >= PID_POLL_CELL_32 && pid <= PID_POLL_CELL_62) {
        cellnumber = (pid - PID_POLL_CELL_1) - 1;
      } else if (pid >= PID_POLL_CELL_63 && pid <= PID_POLL_CELL_72) {
        cellnumber = (pid - PID_POLL_CELL_1) - 2;
      } else {  //Unknown pid
        break;
      }

      if (cellnumber < MAX_AMOUNT_CELLS) {
        uint16_t cellvoltage_reading = (uint16_t)value;
        if (cellvoltage_reading == 0) {
          //Blown fuse/celltap. Force value to 10mV so user sees this in cellmonitor page. Also fire event
          cellvoltage_reading = 10;
          set_event(EVENT_BATTERY_FUSE, cellnumber, battery_index);
        }
        datalayer_battery->status.cell_voltages_mV[cellnumber] = (uint16_t)(cellvoltage_reading * 0.976563f);
      }

      break;
  }
  // The instantaneous current changes quickly, so sample it every other PID by
  // requesting it out-of-sequence next; the scan list then resumes where it
  // left off when the instant current response comes back (which returns 0).
  if (pid != PID_POLL_INSTANT_CURRENT) {
    return PID_POLL_INSTANT_CURRENT;
  }
  return 0;  //Continue scanning the PID list in order
}

void CmfaEvBattery::transmit_can(unsigned long currentMillis) {
  if (boot_start_ms == 0) {
    boot_start_ms = currentMillis;
    last_minute_tick_ms = currentMillis;
  }

  // Increment 0x3D4 minute counter (Bytes 3..5 = absolute_time_saved) every 60 seconds
  if (currentMillis - last_minute_tick_ms >= 60000) {
    last_minute_tick_ms += 60000;
    if (absolute_time_saved != 0) {
      absolute_time_saved++;
    }
  }

  // MODE 2: SLEEP BALANCE MODE (5s NVROL Shutdown countdown -> total CAN bus silence)
  if (operating_mode == 2) {
    unsigned long sleep_dt = currentMillis - sleep_seq_start_ms;
    if (sleep_dt >= 5000) {
      // Phase C (>= 5.0s): Complete CAN bus silence (no EVC frames, no UDS polls) so BMS sleeps and balances
      return;
    }

    if (currentMillis - previousMillis10ms >= INTERVAL_10_MS) {
      previousMillis10ms = currentMillis;

      // Phase A (0..4000ms) & Phase B (4000..5000ms): NVROL Shutdown sequence from saulius_windows.txt (4055.2s -> 4060.4s)
      uint8_t b6_countdown = 0x98;
      uint32_t dec = sleep_dt / 160;
      b6_countdown = (dec >= 0x18) ? 0x80 : (uint8_t)(0x98 - dec);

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
        // Final 1.0s before CAN silence: ramp 0x134 B0 down to 0x0A, set 0x3D4=80 04, 0x3D5=1E E0 (Sleep command)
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

      uint32_t tx_mileage = (pack_time_life != 0) ? pack_time_life : 0x00697D;
      uint32_t tx_minutes = (absolute_time_saved != 0) ? absolute_time_saved : 0x284AAA;
      CMFA_3D4.data.u8[0] = (tx_mileage >> 16) & 0xFF;
      CMFA_3D4.data.u8[1] = (tx_mileage >> 8) & 0xFF;
      CMFA_3D4.data.u8[2] = tx_mileage & 0xFF;
      CMFA_3D4.data.u8[3] = (tx_minutes >> 16) & 0xFF;
      CMFA_3D4.data.u8[4] = (tx_minutes >> 8) & 0xFF;
      CMFA_3D4.data.u8[5] = tx_minutes & 0xFF;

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
        case 0:
          transmit_can_frame(&CMFA_431);
          break;
        case 1:
          transmit_can_frame(&CMFA_42B);
          break;
        case 2:
          transmit_can_frame(&CMFA_3D3);
          break;
        case 3:
          transmit_can_frame(&CMFA_3D4);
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
          break;
        case 7:
          if (tick_100ms_count % 10 == 0)
            transmit_can_frame(&CMFA_69F);
          break;
        case 8:
          if (tick_100ms_count % 30 == 0)
            transmit_can_frame(&CMFA_5D5);
          break;
        case 9:
          tick_100ms_count++;
          break;
      }
      subslot_100ms = (subslot_100ms + 1) % 10;
    }
    return;
  }

  // MODE 0 (NORMAL DRIVE) & MODE 1 / 3 (WAKE BALANCE)
  // Wait until the BMS actually transmits on CAN (last_bms_rx_ms != 0), and if it is still
  // stuck in 0x00/0xFF after 3 seconds, automatically re-run the Step 0->1->2 handshake!
  if (!wakeup_started && last_bms_rx_ms != 0) {
    wakeup_started = true;
    if (rx_127_b0 != 0x00 && rx_127_b0 != 0xFF) {
      wakeup_start_ms = (currentMillis > 5000) ? (currentMillis - 5000) : 0;
    } else {
      wakeup_start_ms = currentMillis;
    }
  } else if (wakeup_started && (rx_127_b0 == 0x00 || rx_127_b0 == 0xFF) &&
             (currentMillis - wakeup_start_ms > 3000)) {
    wakeup_start_ms = currentMillis;  // Restart Step 0 -> Step 1 -> Step 2 handshake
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
      // Step 0: Bus Wake (0..200ms)
      const uint8_t d134[8] = {0x01, 0x89, 0x7E, 0x38, 0xA2, 0xEC, 0x80, 0x00};
      const uint8_t d251[8] = {0x10, 0x00, 0x00, 0xF2, 0x2E, 0x2D, 0x76, 0x10};
      const uint8_t d262[8] = {0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00};
      const uint8_t d42b[7] = {0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00};
      const uint8_t d442[6] = {0x00, 0x00, 0x2B, 0x00, 0x00, 0x10};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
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
      // Step 1: Precharge Request (200..400ms)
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
      // Step 2: HV Contactor Close & Power Limit Enable (400..1500ms)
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
      CMFA_3D4.data.u8[7] = 0x14;
    } else if (operating_mode == 1) {
      // Step 3B-1: WAKE BALANCE 1 (Exact live Drive -> Idle transition from saulius_windows.txt 6169.9s -> 6171.5s,
      // including 0x125 B6 = 0x5A and 0x135 B1 low nibble = 0x09!)
      unsigned long idle_dt = currentMillis - sleep_seq_start_ms;
      const uint8_t d134[8] = {0x97, 0x4E, 0xE2, 0x59, 0x71, 0x8C, 0x7C, 0x00};
      const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x57, 0xBC, 0x28, 0x3C};
      const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x49, 0x47, 0x76, 0x10};
      const uint8_t d261[8] = {0xAA, 0x01, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
      const uint8_t d262[8] = {0x01, 0xA3, 0x00, 0x1D, 0x00, 0x3D, 0x00, 0x0D};
      const uint8_t d3d3[8] = {(uint8_t)((idle_dt < 800) ? 0x8B : 0x4B), 0x22, 0x00, 0x02, 0x5D, 0x80, 0xB2, 0xDA};
      const uint8_t d42b[7] = {0x5E, 0x00, 0x23, 0x90, 0x00, 0x00, 0x00};
      const uint8_t d442[6] = {0x61, 0x20, 0x36, 0x50, 0x5E, 0x08};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_231.data.u8, d231, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_261.data.u8, d261, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
      memcpy(CMFA_3D3.data.u8, d3d3, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);
      CMFA_3D5.data.u8[3] = 0x00;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      CMFA_431.data.u8[0] = 0x9C;
      CMFA_431.data.u8[1] = 0x40;
      CMFA_3D4.data.u8[6] = (idle_dt < 900) ? 0x80 : 0x98;
      CMFA_3D4.data.u8[7] = (idle_dt < 100) ? 0x06 : ((idle_dt < 700) ? 0x66 : 0x62);
    } else if (operating_mode == 3) {
      // Step 3B-2: WAKE BALANCE 2 (Stationary Slow-Charge Idle from saulius_windows.txt 4055.1s)
      const uint8_t d134[8] = {0x97, 0x90, 0x98, 0x65, 0xC2, 0x4C, 0x80, 0x00};
      const uint8_t d231[8] = {0x27, 0x10, 0x27, 0x10, 0x5D, 0x3E, 0x28, 0x32};
      const uint8_t d251[8] = {0x00, 0x00, 0x00, 0xB2, 0x51, 0x51, 0x76, 0x10};
      const uint8_t d261[8] = {0x55, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10};
      const uint8_t d262[8] = {0x00, 0xB7, 0x00, 0x25, 0x01, 0x61, 0x00, 0x0B};
      const uint8_t d3d3[8] = {0x47, 0x1F, 0x00, 0x02, 0x5D, 0x20, 0xB2, 0xDA};
      const uint8_t d42b[7] = {0x69, 0x00, 0x29, 0x2A, 0x1A, 0x00, 0x00};
      const uint8_t d442[6] = {0x5F, 0x03, 0x2A, 0x51, 0x68, 0x08};
      memcpy(CMFA_134.data.u8, d134, 8);
      memcpy(CMFA_231.data.u8, d231, 8);
      memcpy(CMFA_251.data.u8, d251, 8);
      memcpy(CMFA_261.data.u8, d261, 8);
      memcpy(CMFA_262.data.u8, d262, 8);
      memcpy(CMFA_3D3.data.u8, d3d3, 8);
      memcpy(CMFA_42B.data.u8, d42b, 7);
      memcpy(CMFA_442.data.u8, d442, 6);
      CMFA_3D5.data.u8[3] = 0x60;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      CMFA_431.data.u8[0] = 0x9C;
      CMFA_431.data.u8[1] = 0x40;
      CMFA_3D4.data.u8[6] = 0x98;
      CMFA_3D4.data.u8[7] = 0x22;
    } else {
      // Step 3A: NORMAL DRIVE STATE (dt >= 1500ms)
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
      CMFA_3D5.data.u8[3] = 0x40;
      CMFA_3D5.data.u8[5] = 0x00;
      CMFA_3D5.data.u8[6] = 0x00;
      if (dt >= 4300) {
        CMFA_431.data.u8[0] = 0x9C;
        CMFA_431.data.u8[1] = 0x40;
      }
      CMFA_3D4.data.u8[6] = 0x80;
      CMFA_3D4.data.u8[7] = (dt < 6000) ? 0x14 : ((dt < 16000) ? 0x0C : 0x04);
    }

    // Use read values if available, or valid fallback seeds during the first 200ms of boot
    uint32_t tx_mileage = (pack_time_life != 0) ? pack_time_life : 0x00697D;  // 27005 km
    uint32_t tx_minutes = (absolute_time_saved != 0) ? absolute_time_saved : 0x284AAA;

    CMFA_3D4.data.u8[0] = (tx_mileage >> 16) & 0xFF;
    CMFA_3D4.data.u8[1] = (tx_mileage >> 8) & 0xFF;
    CMFA_3D4.data.u8[2] = tx_mileage & 0xFF;
    CMFA_3D4.data.u8[3] = (tx_minutes >> 16) & 0xFF;
    CMFA_3D4.data.u8[4] = (tx_minutes >> 8) & 0xFF;
    CMFA_3D4.data.u8[5] = tx_minutes & 0xFF;

    // 1. Transmit 10ms EVC frames (in Mode 1, 0x135 B1 low nibble is 0x09 and 0x125 B6 is 0x5A per saulius_windows.txt 6170.6s)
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

    // 2. Transmit 100ms / 1000ms EVC frames immediately from boot
    switch (subslot_100ms) {
      case 0:
        transmit_can_frame(&CMFA_431);
        break;
      case 1:
        transmit_can_frame(&CMFA_42B);
        break;
      case 2:
        transmit_can_frame(&CMFA_3D3);
        break;
      case 3:
        transmit_can_frame(&CMFA_3D4);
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
        break;
      case 7:
        if (tick_100ms_count % 10 == 0) {  // Every 1000ms
          transmit_can_frame(&CMFA_69F);
        }
        break;
      case 8:
        if (tick_100ms_count % 30 == 0) {  // Every 3000ms
          transmit_can_frame(&CMFA_5D5);
        }
        break;
      case 9:
        tick_100ms_count++;
        break;
    }
    subslot_100ms = (subslot_100ms + 1) % 10;
  }

  // UDS PID polling and DTC handling
  transmit_uds_can(currentMillis);
}

void CmfaEvBattery::setup(void) {  // Performs one time setup at startup
  // UDS: send requests to 0x79B, accept replies from the BMS on 0x7BB.
  setup_uds(0x79B, 0x7BB);

  static const uint16_t pid_scan_list[] = {
      PID_POLL_PACK_TIME_LIFE,
      PID_POLL_ABSOLUTE_TIME_SAVED,
      PID_POLL_BALANCE_SWITCHES,
      PID_POLL_SOH_AVERAGE,
      PID_POLL_AVERAGE_VOLTAGE_OF_CELLS,
      PID_POLL_HIGHEST_CELL_VOLTAGE,
      PID_POLL_LOWEST_CELL_VOLTAGE,
      PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE,
      PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE,
      PID_POLL_12V_BATTERY,
      PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING,
      PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING,
      PID_POLL_SOCZ,
      PID_POLL_USOC,
      PID_POLL_INSTANT_CURRENT,
      PID_POLL_AVERAGE_TEMPERATURE,
      PID_POLL_MIN_TEMPERATURE,
      PID_POLL_MAX_TEMPERATURE,
      PID_POLL_MAX_REGEN,
      PID_POLL_MAX_DISCHARGE_POWER,
      PID_POLL_MAX_CHARGE_POWER,
      PID_POLL_END_OF_CHARGE_FLAG,
      PID_POLL_INTERLOCK_FLAG,
      PID_POLL_PACK_TIME_LIFE,
      PID_POLL_ABSOLUTE_TIME_SAVED,
      PID_POLL_BALANCE_SWITCHES,
      PID_POLL_CELL_1,
      PID_POLL_CELL_2,
      PID_POLL_CELL_3,
      PID_POLL_CELL_4,
      PID_POLL_CELL_5,
      PID_POLL_CELL_6,
      PID_POLL_CELL_7,
      PID_POLL_CELL_8,
      PID_POLL_CELL_9,
      PID_POLL_CELL_10,
      PID_POLL_CELL_11,
      PID_POLL_CELL_12,
      PID_POLL_CELL_13,
      PID_POLL_CELL_14,
      PID_POLL_CELL_15,
      PID_POLL_CELL_16,
      PID_POLL_CELL_17,
      PID_POLL_CELL_18,
      PID_POLL_CELL_19,
      PID_POLL_CELL_20,
      PID_POLL_CELL_21,
      PID_POLL_CELL_22,
      PID_POLL_CELL_23,
      PID_POLL_CELL_24,
      PID_POLL_CELL_25,
      PID_POLL_CELL_26,
      PID_POLL_CELL_27,
      PID_POLL_CELL_28,
      PID_POLL_CELL_29,
      PID_POLL_CELL_30,
      PID_POLL_CELL_31,
      PID_POLL_CELL_32,
      PID_POLL_CELL_33,
      PID_POLL_CELL_34,
      PID_POLL_CELL_35,
      PID_POLL_CELL_36,
      PID_POLL_CELL_37,
      PID_POLL_CELL_38,
      PID_POLL_CELL_39,
      PID_POLL_CELL_40,
      PID_POLL_CELL_41,
      PID_POLL_CELL_42,
      PID_POLL_CELL_43,
      PID_POLL_CELL_44,
      PID_POLL_CELL_45,
      PID_POLL_CELL_46,
      PID_POLL_CELL_47,
      PID_POLL_CELL_48,
      PID_POLL_CELL_49,
      PID_POLL_CELL_50,
      PID_POLL_CELL_51,
      PID_POLL_CELL_52,
      PID_POLL_CELL_53,
      PID_POLL_CELL_54,
      PID_POLL_CELL_55,
      PID_POLL_CELL_56,
      PID_POLL_CELL_57,
      PID_POLL_CELL_58,
      PID_POLL_CELL_59,
      PID_POLL_CELL_60,
      PID_POLL_CELL_61,
      PID_POLL_CELL_62,
      PID_POLL_CELL_63,
      PID_POLL_CELL_64,
      PID_POLL_CELL_65,
      PID_POLL_CELL_66,
      PID_POLL_CELL_67,
      PID_POLL_CELL_68,
      PID_POLL_CELL_69,
      PID_POLL_CELL_70,
      PID_POLL_CELL_71,
      PID_POLL_CELL_72,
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