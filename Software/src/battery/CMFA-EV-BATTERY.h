#ifndef CMFA_EV_BATTERY_H
#define CMFA_EV_BATTERY_H

#include "../datalayer/datalayer.h"
#include "UdsCanBattery.h"

class CmfaEvBattery : public UdsCanBattery {
 public:
  enum PackVersion : uint8_t {
    PACK_UNKNOWN = 0,
    PACK_V1 = 1,  // 2021-2023 Dacia Spring v1 (CMFA-EV, 11-bit UDS 0x79B/0x7BB)
    PACK_V2 = 2   // 2024+ Dacia Spring v2 (BBG24, 29-bit UDS 0x18DADBF1/0x18DAF1DB)
  };

  // Use this constructor for the second battery.
  CmfaEvBattery(DATALAYER_BATTERY_TYPE* datalayer_ptr, CAN_Interface targetCan) : UdsCanBattery(targetCan) {
    datalayer_battery = datalayer_ptr;
    allows_contactor_closing = nullptr;
    dtc = &datalayer_battery->dtc;

    average_voltage_of_cells = 0;
  }

  // Use the default constructor to create the first or single battery.
  CmfaEvBattery() : UdsCanBattery() {
    datalayer_battery = &datalayer.battery;
    allows_contactor_closing = &datalayer.system.status.battery_allows_contactor_closing;
    dtc = &datalayer_battery->dtc;
  }

  virtual void setup(void);
  virtual void handle_incoming_can_frame(CAN_frame rx_frame);
  virtual void update_values();
  virtual void transmit_can(unsigned long currentMillis);
  static constexpr const char* Name = "Dacia Spring v1/v2 Auto-Detect (27 kWh)";

  String get_uds_info_html() override;
  const char* get_dtc_json_filename() override { return "cmfa_dacia_spring_renault_kze_dtc.json"; }

  bool supports_charged_energy() { return true; }

  // Wired to GET /updateFakeBattery?battery=1&SOH=X for our 3 colored mode buttons at the top of /advanced
  void set_fake_soh(float mode) override;

 protected:
  // Called by the UDS superclass for each successful PID query response.
  uint16_t handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) override;

 private:
  DATALAYER_BATTERY_TYPE* datalayer_battery;

  // If not null, this battery decides when the contactor can be closed and writes the value here.
  bool* allows_contactor_closing;

  PackVersion detected_pack = PACK_UNKNOWN;
  void lock_pack_version(PackVersion ver);

  // Spring v2 helpers
  uint8_t v2_calculate_crc(const CAN_frame& frame, uint8_t crc_xor, int8_t crc_index = 0);
  bool v2_is_corrupt(const CAN_frame& rx_frame, uint8_t crc_xor, int8_t crc_index = 0);
  void v2_decode_5_cells(const CAN_frame& rx_frame, uint8_t start_cell_idx);
  void v2_transmit_can(unsigned long currentMillis);

  uint16_t rescale_raw_SOC(uint32_t raw_SOC);

  static const int MAX_PACK_VOLTAGE_DV = 3060;  // 72 cells * 4.25V = 306.0V
  static const int MIN_PACK_VOLTAGE_DV = 2185;
  static const int MAX_CELL_DEVIATION_MV = 100;
  static const int MAX_CELL_VOLTAGE_MV = 4250;  // Emergency stop if above
  static const int MIN_CELL_VOLTAGE_MV = 2700;  // Emergency stop if below

  // OBD2 / UDS PID polls (shared between Spring v1 and Spring v2 RBMS_MCPU_GW)
  static const int PID_POLL_SOCZ = 0x9001;
  static const int PID_POLL_USOC = 0x9002;
  static const int PID_POLL_SOH_AVERAGE = 0x9003;
  static const int PID_POLL_PACK_VOLTAGE_CAN = 0x9005;
  static const int PID_POLL_AVERAGE_VOLTAGE_OF_CELLS = 0x9006;
  static const int PID_POLL_HIGHEST_CELL_VOLTAGE = 0x9007;
  static const int PID_POLL_CELL_NUMBER_HIGHEST_VOLTAGE = 0x9008;
  static const int PID_POLL_LOWEST_CELL_VOLTAGE = 0x9009;
  static const int PID_POLL_CELL_NUMBER_LOWEST_VOLTAGE = 0x900A;
  static const int PID_POLL_CURRENT_OFFSET = 0x900C;
  static const int PID_POLL_INSTANT_CURRENT = 0x900D;
  static const int PID_POLL_MAX_REGEN = 0x900E;
  static const int PID_POLL_MAX_DISCHARGE_POWER = 0x900F;
  static const int PID_POLL_12V_BATTERY = 0x9011;
  static const int PID_POLL_AVERAGE_TEMPERATURE = 0x9012;
  static const int PID_POLL_MIN_TEMPERATURE = 0x9013;
  static const int PID_POLL_MAX_TEMPERATURE = 0x9014;
  static const int PID_POLL_MAX_CHARGE_POWER = 0x9018;
  static const int PID_POLL_END_OF_CHARGE_FLAG = 0x9019;
  static const int PID_POLL_INTERLOCK_FLAG = 0x901A;
  static const int PID_POLL_BATTERY_IDENTIFICATION = 0x901B;
  static const int PID_POLL_AVAILABLE_ENERGY = 0x91C8;
  static const int PID_POLL_RELAY_STATUS = 0x925C;
  static const int PID_POLL_100MS_CURRENT = 0x925D;
  static const int PID_POLL_VEHICLE_TIME_SAVED = 0x9261;  // Spring v2 Absolute Time of Vehicle saved (min)
  static const int PID_POLL_TEMPORISATION = 0x9281;
  static const int PID_POLL_EV2020_CURRENT = 0x9284;       // Spring v2 10ms avg current (int32, mA)
  static const int PID_POLL_PACK_TIME_LIFE = 0x91CF;       // Dacia Spring Pack Mileage ((val & 0x7FFFFFFF) >> 5) -> 0x3D4 B0..2
  static const int PID_POLL_ABSOLUTE_TIME_SAVED = 0x91C1;  // Dacia Spring Pack Life Time -> 0x3D4 B3..5 / v2 0x523 & 0x66A
  static const int PID_POLL_CELL_1 = 0x9021;
  static const int PID_POLL_CELL_2 = 0x9022;
  static const int PID_POLL_CELL_3 = 0x9023;
  static const int PID_POLL_CELL_4 = 0x9024;
  static const int PID_POLL_CELL_5 = 0x9025;
  static const int PID_POLL_CELL_6 = 0x9026;
  static const int PID_POLL_CELL_7 = 0x9027;
  static const int PID_POLL_CELL_8 = 0x9028;
  static const int PID_POLL_CELL_9 = 0x9029;
  static const int PID_POLL_CELL_10 = 0x902A;
  static const int PID_POLL_CELL_11 = 0x902B;
  static const int PID_POLL_CELL_12 = 0x902C;
  static const int PID_POLL_CELL_13 = 0x902D;
  static const int PID_POLL_CELL_14 = 0x902E;
  static const int PID_POLL_CELL_15 = 0x902F;
  static const int PID_POLL_CELL_16 = 0x9030;
  static const int PID_POLL_CELL_17 = 0x9031;
  static const int PID_POLL_CELL_18 = 0x9032;
  static const int PID_POLL_CELL_19 = 0x9033;
  static const int PID_POLL_CELL_20 = 0x9034;
  static const int PID_POLL_CELL_21 = 0x9035;
  static const int PID_POLL_CELL_22 = 0x9036;
  static const int PID_POLL_CELL_23 = 0x9037;
  static const int PID_POLL_CELL_24 = 0x9038;
  static const int PID_POLL_CELL_25 = 0x9039;
  static const int PID_POLL_CELL_26 = 0x903A;
  static const int PID_POLL_CELL_27 = 0x903B;
  static const int PID_POLL_CELL_28 = 0x903C;
  static const int PID_POLL_CELL_29 = 0x903D;
  static const int PID_POLL_CELL_30 = 0x903E;
  static const int PID_POLL_CELL_31 = 0x903F;

  static const int PID_POLL_DIDS_SUPPORTED_IN_RANGE_9041_9060 = 0x9040;

  static const int PID_POLL_CELL_32 = 0x9041;
  static const int PID_POLL_CELL_33 = 0x9042;
  static const int PID_POLL_CELL_34 = 0x9043;
  static const int PID_POLL_CELL_35 = 0x9044;
  static const int PID_POLL_CELL_36 = 0x9045;
  static const int PID_POLL_CELL_37 = 0x9046;
  static const int PID_POLL_CELL_38 = 0x9047;
  static const int PID_POLL_CELL_39 = 0x9048;
  static const int PID_POLL_CELL_40 = 0x9049;
  static const int PID_POLL_CELL_41 = 0x904A;
  static const int PID_POLL_CELL_42 = 0x904B;
  static const int PID_POLL_CELL_43 = 0x904C;
  static const int PID_POLL_CELL_44 = 0x904D;
  static const int PID_POLL_CELL_45 = 0x904E;
  static const int PID_POLL_CELL_46 = 0x904F;
  static const int PID_POLL_CELL_47 = 0x9050;
  static const int PID_POLL_CELL_48 = 0x9051;
  static const int PID_POLL_CELL_49 = 0x9052;
  static const int PID_POLL_CELL_50 = 0x9053;
  static const int PID_POLL_CELL_51 = 0x9054;
  static const int PID_POLL_CELL_52 = 0x9055;
  static const int PID_POLL_CELL_53 = 0x9056;
  static const int PID_POLL_CELL_54 = 0x9057;
  static const int PID_POLL_CELL_55 = 0x9058;
  static const int PID_POLL_CELL_56 = 0x9059;
  static const int PID_POLL_CELL_57 = 0x905A;
  static const int PID_POLL_CELL_58 = 0x905B;
  static const int PID_POLL_CELL_59 = 0x905C;
  static const int PID_POLL_CELL_60 = 0x905D;
  static const int PID_POLL_CELL_61 = 0x905E;
  static const int PID_POLL_CELL_62 = 0x905F;

  static const int PID_POLL_DIDS_SUPPORTED_IN_RANGE_9061_9080 = 0x9060;

  static const int PID_POLL_CELL_63 = 0x9061;
  static const int PID_POLL_CELL_64 = 0x9062;
  static const int PID_POLL_CELL_65 = 0x9063;
  static const int PID_POLL_CELL_66 = 0x9064;
  static const int PID_POLL_CELL_67 = 0x9065;
  static const int PID_POLL_CELL_68 = 0x9066;
  static const int PID_POLL_CELL_69 = 0x9067;
  static const int PID_POLL_CELL_70 = 0x9068;
  static const int PID_POLL_CELL_71 = 0x9069;
  static const int PID_POLL_CELL_72 = 0x906A;

  static const int PID_POLL_SOH_AVAILABLE_POWER_CALCULATION = 0x91BC;
  static const int PID_POLL_SOH_GENERATED_POWER_CALCULATION = 0x91BD;

  static const int PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING = 0x9243;
  static const int PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING = 0x9245;
  static const int PID_POLL_CUMULATIVE_ENERGY_IN_REGEN = 0x9247;

  static const int PID_POLL_BALANCE_CAPACITY_TOTAL = 0x924F;
  static const int PID_POLL_BALANCE_TIME_TOTAL = 0x9250;
  static const int PID_POLL_BALANCE_CAPACITY_SLEEP = 0x9251;
  static const int PID_POLL_BALANCE_TIME_SLEEP = 0x9252;
  static const int PID_POLL_BALANCE_CAPACITY_WAKE = 0x9262;
  static const int PID_POLL_BALANCE_TIME_WAKE = 0x9263;
  static const int PID_POLL_BMS_STATE = 0x9259;
  static const int PID_POLL_BALANCE_SWITCHES = 0x912B;

  // ============================================================================
  // SPRING V1 (CMFA-EV) CAN FRAMES
  // ============================================================================
  CAN_frame CMFA_1EA = {.FD = false, .ext_ID = false, .DLC = 1, .ID = 0x1EA, .data = {0x00}};
  CAN_frame CMFA_125 = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x125,
                        .data = {0x7D, 0x7D, 0x7D, 0x07, 0x82, 0x6A, 0x8A}};
  CAN_frame CMFA_134 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x134,
                        .data = {0x01, 0x89, 0x7E, 0x38, 0xA2, 0xEC, 0x80, 0x00}};
  CAN_frame CMFA_135 = {.FD = false, .ext_ID = false, .DLC = 5, .ID = 0x135, .data = {0xD5, 0x85, 0x38, 0x80, 0x01}};
  CAN_frame CMFA_231 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x231,
                        .data = {0x27, 0x10, 0x27, 0x10, 0x5B, 0x68, 0x28, 0x3C}};
  CAN_frame CMFA_240 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x240,
                        .data = {0x27, 0x02, 0x27, 0x0F, 0x28, 0x5A, 0x27, 0xCE}};
  CAN_frame CMFA_251 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x251,
                        .data = {0x00, 0x00, 0x00, 0xB2, 0x50, 0x4F, 0x76, 0x10}};
  CAN_frame CMFA_261 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x261,
                        .data = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10}};
  CAN_frame CMFA_262 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x262,
                        .data = {0x00, 0x31, 0x00, 0x01, 0x00, 0x4F, 0x00, 0x21}};
  CAN_frame CMFA_3D3 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x3D3,
                        .data = {0x47, 0x1E, 0x00, 0x01, 0xB2, 0x80, 0x5D, 0xD2}};
  CAN_frame CMFA_3D4 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x3D4,
                        .data = {0x01, 0x2A, 0xD9, 0x28, 0x4A, 0xAA, 0x80, 0x04}};
  CAN_frame CMFA_3D5 = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x3D5,
                        .data = {0xFF, 0xFF, 0x1E, 0xE0, 0x00, 0x00, 0x00}};
  CAN_frame CMFA_42B = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x42B,
                        .data = {0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00}};
  CAN_frame CMFA_431 = {.FD = false, .ext_ID = false, .DLC = 2, .ID = 0x431, .data = {0xFF, 0xFC}};
  CAN_frame CMFA_442 = {.FD = false, .ext_ID = false, .DLC = 6, .ID = 0x442,
                        .data = {0x00, 0x00, 0x2B, 0x00, 0x00, 0x10}};
  CAN_frame CMFA_443 = {.FD = false, .ext_ID = false, .DLC = 3, .ID = 0x443, .data = {0x00, 0x2D, 0x00}};
  CAN_frame CMFA_500 = {.FD = false, .ext_ID = false, .DLC = 5, .ID = 0x500, .data = {0x00, 0xCE, 0x6F, 0x38, 0x03}};
  CAN_frame CMFA_511 = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x511,
                        .data = {0x04, 0x45, 0x82, 0xC9, 0x43, 0x17, 0xBC}};
  CAN_frame CMFA_59B = {.FD = false, .ext_ID = false, .DLC = 3, .ID = 0x59B, .data = {0x00, 0x02, 0x00}};
  CAN_frame CMFA_5D5 = {.FD = false, .ext_ID = false, .DLC = 5, .ID = 0x5D5, .data = {0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame CMFA_69F = {.FD = false, .ext_ID = false, .DLC = 4, .ID = 0x69F, .data = {0x16, 0x63, 0x22, 0x5F}};

  // ============================================================================
  // SPRING V2 (BBG24) CAN FRAMES
  // ============================================================================
  CAN_frame V2_05C = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x05C,
                      .data = {0x44, 0x25, 0xDC, 0x46, 0x91, 0xA0, 0x08, 0xC0}};  // xor 0x18
  CAN_frame V2_07F = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x07F,
                      .data = {0x43, 0x24, 0x5D, 0xC2, 0xEE, 0x3E, 0x80, 0x00}};  // xor 0xD6
  CAN_frame V2_083 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x083,
                      .data = {0x36, 0x26, 0xC8, 0x64, 0x00, 0x00, 0x00, 0x8C}};  // xor 0x21 (B1 lo: 6=Drive, 0=Idle)
  CAN_frame V2_084 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x084,
                      .data = {0xBC, 0x20, 0x00, 0x00, 0x03, 0x20, 0x32, 0xA0}};  // xor 0xA1 (B1 lo: 0=Drive, 5=Chg)
  CAN_frame V2_07E = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x07E,
                      .data = {0x00, 0x00, 0x00, 0x03, 0xB0, 0x00, 0xDB, 0x00}};  // xor 0x89 (CRC in B6, ctr in B7>>4)
  CAN_frame V2_080 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x080,
                      .data = {0x7D, 0x07, 0xD0, 0x00, 0x00, 0xC8, 0xC8, 0x06}};
  CAN_frame V2_256 = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x256,
                      .data = {0x48, 0xF5, 0xFF, 0x9C, 0x40, 0x28, 0x15, 0x00}};  // xor 0xAE
  CAN_frame V2_414 = {.FD = false, .ext_ID = false, .DLC = 2, .ID = 0x414,
                      .data = {0x15, 0x90, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};  // xor 0x0D
  CAN_frame V2_433 = {.FD = false, .ext_ID = false, .DLC = 7, .ID = 0x433,
                      .data = {0x32, 0x00, 0x00, 0x00, 0xC8, 0x48, 0x30, 0x00}};  // xor 0xA2
  CAN_frame V2_453 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x453,
                      .data = {0xD4, 0x77, 0x15, 0x7D, 0xA0, 0x29, 0x2C, 0x00}};  // xor 0xD3
  CAN_frame V2_466 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x466,
                      .data = {0x24, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};  // Door open wake frame
  CAN_frame V2_47A = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x47A,
                      .data = {0x7E, 0xC4, 0x7B, 0x04, 0x60, 0x01, 0x00, 0xC4}};  // xor 0x61
  CAN_frame V2_020 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x020,
                      .data = {0x80, 0x78, 0x1E, 0xFF, 0xFF, 0xFF, 0xFF, 0x00}};
  CAN_frame V2_430 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x430,
                      .data = {0x00, 0xFE, 0x00, 0x52, 0xC8, 0xEF, 0xE4, 0x0C}};
  CAN_frame V2_431 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x431,
                      .data = {0x32, 0x19, 0xC8, 0x08, 0x01, 0x77, 0x77, 0xE0}};
  CAN_frame V2_432 = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x432,
                      .data = {0x00, 0x00, 0x00, 0x7D, 0x00, 0x30, 0x9A, 0x4C}};
  CAN_frame V2_523 = {.FD = false, .ext_ID = false, .DLC = 3, .ID = 0x523,
                      .data = {0x0B, 0xF9, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame V2_66A = {.FD = false, .ext_ID = false, .DLC = 8, .ID = 0x66A,
                      .data = {0x16, 0x40, 0x83, 0x5F, 0x0B, 0xF9, 0x00, 0x87}};
  CAN_frame V2_UDS_PROBE = {.FD = false, .ext_ID = true, .DLC = 8, .ID = 0x18DADBF1,
                            .data = {0x03, 0x22, 0x91, 0xC1, 0x00, 0x00, 0x00, 0x00}};

  unsigned long boot_start_ms = 0;
  unsigned long wakeup_start_ms = 0;
  unsigned long last_minute_tick_ms = 0;
  bool wakeup_started = false;
  uint8_t subslot_100ms = 0;
  uint8_t counter_100ms_443 = 0;
  uint16_t tick_100ms_count = 0;
  uint8_t rx_127_b0 = 0;
  uint8_t rx_3d7_b0 = 0;
  uint8_t rx_43c_b0 = 0;

  // Spring v2 live broadcast state
  uint16_t v2_pack_voltage_dV = 0;
  int16_t v2_current_051_dA = 0;
  int16_t v2_current_146_dA = 0;
  bool v2_current_valid = false;
  uint16_t v2_soc_459_pptt = 0;
  uint8_t v2_display_soc_bcd = 0;
  uint16_t v2_soh_broadcast_pptt = 9900;
  uint32_t v2_max_chg_power_458_W = 15000;
  uint16_t v2_temp_min_9b = 0;
  uint16_t v2_temp_max_9b = 0;
  uint8_t v2_mode_457 = 0;
  uint8_t v2_contactor_5f5 = 0;
  uint16_t v2_interlock_051 = 0xFFFE;
  uint8_t v2_relay_status_925c = 0;
  uint32_t v2_vehicle_time_9261 = UINT32_MAX;
  int32_t v2_ev2020_current_mA = 0;
  uint8_t v2_counter_100ms = 0;
  uint8_t v2_counter_500ms = 0;
  unsigned long v2_prev_500ms = 0;
  unsigned long v2_prev_1000ms = 0;

  // Balance & Operating modes: 0 = Normal Drive, 1 = Wake Balance 1 (Idle), 2 = Sleep Balance
  uint8_t operating_mode = 0;
  unsigned long sleep_seq_start_ms = 0;
  unsigned long last_bms_rx_ms = 0;
  uint8_t active_balance_cells = 0;
  String balance_hex_status = "None";

  bool end_of_charge = false;
  bool interlock_flag = false;
  uint16_t soc_z = 0;
  uint16_t soc_u = 0;
  uint16_t max_regen_power = 0;
  uint16_t max_discharge_power = 0;
  int16_t average_temperature = 0;
  int16_t minimum_temperature = 0;
  int16_t maximum_temperature = 0;
  uint16_t maximum_charge_power = 0;
  uint16_t SOH_available_power = 0;
  uint16_t SOH_generated_power = 0;
  uint32_t average_voltage_of_cells = 0;
  uint16_t highest_cell_voltage_mv = 3700;
  uint16_t lowest_cell_voltage_mv = 3700;
  uint16_t lead_acid_voltage = 12000;
  uint8_t highest_cell_voltage_number = 0;
  uint8_t lowest_cell_voltage_number = 0;
  uint32_t cumulative_energy_when_discharging = 0;
  uint32_t cumulative_energy_when_charging = 0;
  uint32_t cumulative_energy_in_regen = 0;
  uint32_t pack_time_life = 0;       // Km
  uint32_t absolute_time_saved = 0;  // Minutes
  // Initial values, UINT32_MAX until the DID has been read at least once
  uint32_t initial_pack_time_life = UINT32_MAX;
  uint32_t initial_absolute_time_saved = UINT32_MAX;
  uint16_t soh_average = 10000;
  int32_t balance_capacity_total = 0;
  int32_t balance_time_total = 0;
  int32_t balance_capacity_sleep = 0;
  int32_t balance_time_sleep = 0;
  int32_t balance_capacity_wake = 0;
  int32_t balance_time_wake = 0;
  int32_t initial_balance_capacity_total = INT32_MIN;
  int32_t initial_balance_time_total = INT32_MIN;
  int32_t initial_balance_capacity_sleep = INT32_MIN;
  int32_t initial_balance_time_sleep = INT32_MIN;
  int32_t initial_balance_capacity_wake = INT32_MIN;
  int32_t initial_balance_time_wake = INT32_MIN;
  uint8_t bms_state = 0;
  uint8_t temporisation = 0xFF;

  uint8_t counter_10ms = 0;
  uint8_t content_125[16] = {0x07, 0x0C, 0x01, 0x06, 0x0B, 0x00, 0x05, 0x0A,
                             0x0F, 0x04, 0x09, 0x0E, 0x03, 0x08, 0x0D, 0x02};
  uint8_t content_135[16] = {0x85, 0xD5, 0x25, 0x75, 0xC5, 0x15, 0x65, 0xB5,
                             0x05, 0x55, 0xA5, 0xF5, 0x45, 0x95, 0xE5, 0x35};
  unsigned long previousMillis100ms = 0;
  unsigned long previousMillis10ms = 0;

  static const int MAXSOC = 9000;
  static const int MINSOC = 500;

  uint8_t heartbeat = 0;
  uint8_t heartbeat2 = 0;
  uint32_t SOC_raw = 20000;
  uint16_t SOH = 99;
  int16_t current_raw = 2000;
  uint32_t instant_current_raw = 32767;
  uint32_t averaged_current_raw = 32640;
  uint16_t pack_voltage = 0;
  int16_t highest_cell_temperature = 0;
  int16_t lowest_cell_temperature = 0;
  uint32_t discharge_power_w = 0;
  uint32_t charge_power_w = 0;
};

#endif