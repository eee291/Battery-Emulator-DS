#include "CMFA-EV-BATTERY.h"
#include <cstring>
#include "../communication/can/comm_can.h"
#include "../datalayer/datalayer.h"
#include "../devboard/utils/events.h"
#include "BATTERIES.h"

uint16_t CmfaEvBattery::rescale_raw_SOC(uint32_t raw_SOC) {
  uint32_t calc_soc = raw_SOC / 4;
  return (calc_soc > 10000) ? 10000 : (uint16_t)calc_soc;
}

void CmfaEvBattery::set_fake_soh(float mode) {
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
    if (operating_mode == 2) {
      wakeup_started = false;
      rx_127_b0 = 0;
      last_bms_rx_ms = 0;
    }
    operating_mode = 0;
  }
}

void CmfaEvBattery::update_values() {
  if (operating_mode == 2) {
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

  if (user_selected_use_estimated_charge_limits) {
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

String CmfaEvBattery::get_uds_info_html() {
  String content;
  content.reserve(1300);

  String mode_str;
  if (operating_mode == 0) {
    mode_str = "NORMAL DRIVE (0x43C=0x95)";
  } else if (operating_mode == 1) {
    mode_str = "WAKE BALANCE 1: IDLE (0x500+0x511)";
  } else if (operating_mode == 3) {
    mode_str = "WAKE BALANCE 2: CHARGE-IDLE (3D5=40)";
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
             "<h4>Instant / CAN current: " << (((int32_t)instant_current_raw - 32767) * 250) << "mA / " << (((int32_t)current_raw - 2000) * 250) << "mA</h4>"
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

  if (handle_incoming_uds_can_frame(rx_frame)) {
    return;
  }

  switch (rx_frame.ID) {
    case 0x127:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_127_b0 = rx_frame.data.u8[0];
      current_raw = ((rx_frame.data.u8[1] & 0x0F) << 8) | rx_frame.data.u8[2];
      SOC_raw = ((rx_frame.data.u8[4] << 8) | rx_frame.data.u8[5]);
      pack_voltage = (((rx_frame.data.u8[6] & 0x03) << 8) | rx_frame.data.u8[7]);
      break;
    case 0x3D6:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      charge_power_w = rx_frame.data.u8[2] * 500;
      discharge_power_w = rx_frame.data.u8[3] * 500;
      lowest_cell_temperature = (rx_frame.data.u8[4] - 40);
      SOH = rx_frame.data.u8[5];
      heartbeat = rx_frame.data.u8[6];
      highest_cell_temperature = (rx_frame.data.u8[7] - 40);
      break;
    case 0x3D7:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_3d7_b0 = rx_frame.data.u8[0];
      break;
    case 0x3D8:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      break;
    case 0x43C:
      datalayer_battery->status.CAN_battery_still_alive = CAN_STILL_ALIVE;
      rx_43c_b0 = rx_frame.data.u8[0];
      heartbeat2 = rx_frame.data.u8[2];
      break;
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

static int32_t decode_balance_word(uint32_t raw) {
  return (int32_t)(raw - 0x80000000u);
}

uint16_t CmfaEvBattery::handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) {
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
      lowest_cell_voltage_