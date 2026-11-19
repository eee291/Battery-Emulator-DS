#ifndef CMFA_EV_BATTERY_H
#define CMFA_EV_BATTERY_H
#include "../datalayer/datalayer.h"
#include "../datalayer/datalayer_extended.h"
#include "CMFA-EV-HTML.h"
#include "UdsCanBattery.h"

class CmfaEvBattery : public UdsCanBattery {
 public:
  // Constructor
  CmfaEvBattery(DATALAYER_BATTERY_TYPE* datalayer_ptr, DATALAYER_INFO_CMFAEV* extended, CAN_Interface targetCan,
                uint8_t b_index)
      : UdsCanBattery(targetCan),
        datalayer_battery(datalayer_ptr),
        datalayer_cmfa(extended),
        battery_index(b_index) {
    allows_contactor_closing = nullptr;
  }
  CmfaEvBattery() : UdsCanBattery(CAN_NATIVE), datalayer_battery(nullptr), datalayer_cmfa(nullptr), battery_index(0) {}

  static constexpr const char* Name = "CMFA platform, 27 kWh battery";

  void setup(void);
  void handle_incoming_can_frame(CAN_frame rx_frame);
  void update_values();
  void transmit_can(unsigned long currentMillis);
  String get_uds_info_html();

  bool supports_charged_energy() { return true; }
  bool supports_reset_BMS() override { return true; }
  bool supports_reset_NVROL() override { return true; }
  bool supports_factory_mode_method() override { return true; }
  void reset_BMS() override;         // Toggles Wake Balance Mode (Idle/Charge)
  void reset_NVROL() override;       // Starts / Stops Sleep Balance Mode (NVROL Sleep)
  void set_factory_mode() override;  // Returns to Normal Drive Mode

  BatteryHtmlRenderer& get_status_renderer() { return renderer; }

 protected:
  // Called by UdsCanBattery for every successful PID response.
  uint16_t handle_pid(uint16_t pid, uint32_t value, const uint8_t* data, uint16_t length) override;

 private:
  CmfaEvHtmlRenderer renderer;
  DATALAYER_BATTERY_TYPE* datalayer_battery;
  DATALAYER_INFO_CMFAEV* datalayer_cmfa;
  uint8_t battery_index;

  uint16_t rescale_raw_SOC(uint32_t SOC_raw);

  static const int MAX_PACK_VOLTAGE_DV = 3060;  // 72 cells * 4.25V = 306.0V
  static const int MIN_PACK_VOLTAGE_DV = 1900;
  static const int MAX_CELL_DEVIATION_MV = 150;
  static const int MAX_CELL_VOLTAGE_MV = 4250;  //Charging stops if one cell exceeds this value
  static const int MIN_CELL_VOLTAGE_MV = 2700;  //Discharging stops if one cell goes below this value
  static const int POLL_FOR_BATTERY_SOC = 0x9001;
  static const int MAXSOC = 9000;  //Confirmed truthful, arrow moves offline below this value
  static const int MINSOC = 500;   //Confirmed truthful, arrow moves offline above this value

  // OBD2 PID polls
  static const int PID_POLL_SOCZ = 0x9001;
  static const int PID_POLL_USOC = 0x9002;
  static const int PID_POLL_SOH_AVERAGE = 0x9003;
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
  //Note, skips 0x9040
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
  //Note, skips 0x9060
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
  static const int PID_POLL_BALANCE_SWITCHES = 0x912B;                 //Same as on Zoe?
  static const int PID_POLL_SOH_AVAILABLE_POWER_CALCULATION = 0x91BC;  //Same as on Zoe?
  static const int PID_POLL_SOH_GENERATED_POWER_CALCULATION = 0x91BD;  //Same as on Zoe?
  static const int PID_POLL_CUMULATIVE_ENERGY_WHEN_CHARGING = 0x9243;
  static const int PID_POLL_CUMULATIVE_ENERGY_WHEN_DISCHARGING = 0x9245;
  static const int PID_POLL_CUMULATIVE_ENERGY_IN_REGEN = 0x9247;  //Same as on Zoe?
  static const int PID_POLL_BALANCE_CAPACITY_TOTAL = 0x924F;      //Same as on Zoe?
  static const int PID_POLL_BALANCE_TIME_TOTAL = 0x9250;          //Same as on Zoe?
  static const int PID_POLL_BALANCE_CAPACITY_SLEEP = 0x9251;      //Same as on Zoe?
  static const int PID_POLL_BALANCE_TIME_SLEEP = 0x9252;          //Same as on Zoe?
  static const int PID_POLL_BALANCE_CAPACITY_WAKE = 0x9262;       //Same as on Zoe?
  static const int PID_POLL_BALANCE_TIME_WAKE = 0x9263;           //Same as on Zoe?
  static const int PID_POLL_BMS_STATE = 0x9259;                   //Same as on Zoe?
  static const int PID_POLL_100MS_CURRENT = 0x925D;               //Same as on Zoe?
  static const int PID_POLL_TEMPORISATION = 0x9281;               //Same as on Zoe?
  static const int PID_POLL_PACK_TIME_LIFE = 0x91CF;       //Dacia Spring Pack Mileage ((val & 0x7FFFFFFF) >> 5) -> 0x3D4 B0..2
  static const int PID_POLL_ABSOLUTE_TIME_SAVED = 0x91C1;  //Dacia Spring Pack Life Time -> 0x3D4 B3..5

  CAN_frame CMFA_1EA = {.FD = false, .ext_ID = false, .DLC = 1, .ID = 0x1EA, .data = {0x00}};
  CAN_frame CMFA_125 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 7,
                        .ID = 0x125,
                        .data = {0x7D, 0x7D, 0x7D, 0x07, 0x82, 0x6A, 0x8A}};
  CAN_frame CMFA_134 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x134,
                        .data = {0x01, 0x89, 0x7E, 0x38, 0xA2, 0xEC, 0x80, 0x00}};
  CAN_frame CMFA_135 = {.FD = false, .ext_ID = false, .DLC = 5, .ID = 0x135, .data = {0xD5, 0x85, 0x38, 0x80, 0x01}};
  CAN_frame CMFA_231 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x231,
                        .data = {0x27, 0x10, 0x27, 0x10, 0x5B, 0x68, 0x28, 0x3C}};
  CAN_frame CMFA_240 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x240,
                        .data = {0x27, 0x02, 0x27, 0x0F, 0x28, 0x5A, 0x27, 0xCE}};
  CAN_frame CMFA_251 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x251,
                        .data = {0x00, 0x00, 0x00, 0xB2, 0x50, 0x4F, 0x76, 0x10}};
  CAN_frame CMFA_261 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x261,
                        .data = {0xAA, 0x03, 0x00, 0x00, 0x27, 0x10, 0x27, 0x10}};
  CAN_frame CMFA_262 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x262,
                        .data = {0x00, 0x31, 0x00, 0x01, 0x00, 0x4F, 0x00, 0x21}};
  CAN_frame CMFA_3D3 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x3D3,
                        .data = {0x47, 0x1E, 0x00, 0x01, 0xB2, 0x80, 0x5D, 0xD2}};
  CAN_frame CMFA_3D4 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 8,
                        .ID = 0x3D4,
                        .data = {0x01, 0x2A, 0xD9, 0x28, 0x4A, 0xAA, 0x80, 0x04}};
  CAN_frame CMFA_3D5 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 7,
                        .ID = 0x3D5,
                        .data = {0xFF, 0xFF, 0x1E, 0xE0, 0x00, 0x00, 0x00}};
  CAN_frame CMFA_42B = {.FD = false,
                        .ext_ID = false,
                        .DLC = 7,
                        .ID = 0x42B,
                        .data = {0x00, 0x00, 0x00, 0x10, 0x00, 0x00, 0x00}};
  CAN_frame CMFA_431 = {.FD = false, .ext_ID = false, .DLC = 2, .ID = 0x431, .data = {0xFF, 0xFC}};
  CAN_frame CMFA_442 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 6,
                        .ID = 0x442,
                        .data = {0x00, 0x00, 0x2B, 0x00, 0x00, 0x10}};
  CAN_frame CMFA_443 = {.FD = false, .ext_ID = false, .DLC = 3, .ID = 0x443, .data = {0x00, 0x2D, 0x00}};
  CAN_frame CMFA_511 = {.FD = false,
                        .ext_ID = false,
                        .DLC = 7,
                        .ID = 0x511,
                        .data = {0x04, 0x45, 0x82, 0xC9, 0x43, 0x17, 0xBC}};
  CAN_frame CMFA_59B = {.FD = false, .ext_ID = false, .DLC = 3, .ID = 0x59B, .data = {0x00, 0x02, 0x00}};
  CAN_frame CMFA_5D5 = {.FD = false, .ext_ID = false, .DLC = 5, .ID = 0x5D5, .data = {0x00, 0x00, 0x00, 0x00, 0x00}};
  CAN_frame CMFA_69F = {.FD = false, .ext_ID = false, .DLC = 4, .ID = 0x69F, .data = {0x16, 0x63, 0x22, 0x5F}};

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

  // Balance & Operating modes: 0 = Normal Drive, 1 = Wake Balance (Idle/Charge), 2 = Sleep Balance (NVROL -> CAN Silence)
  uint8_t operating_mode = 0;
  unsigned long sleep_seq_start_ms = 0;
  unsigned long last_bms_rx_ms = 0;
  uint8_t active_balance_cells = 0;
  String balance_hex_status = "None";

  const uint8_t content_135[16] = {0x85, 0xD5, 0x25, 0x75, 0xC5, 0x15, 0x65, 0xB5,
                                   0x05, 0x55, 0xA5, 0xF5, 0x45, 0x95, 0xE5, 0x35};
  const uint8_t content_125[16] = {0x07, 0x0C, 0x01, 0x06, 0x0B, 0x00, 0x05, 0x0A,
                                   0x0F, 0x04, 0x09, 0x0E, 0x03, 0x08, 0x0D, 0x02};
  unsigned long previousMillis10ms = 0;   // will store last time a 10ms CAN Message was send
  unsigned long previousMillis100ms = 0;  // will store last time a 100ms CAN Message was send

  uint8_t counter_10ms = 0;
  uint8_t heartbeat = 0;
  uint8_t heartbeat2 = 0;
  uint8_t SOH = 99;
  uint16_t SOC_raw = 0;
  uint16_t current_raw = 0;
  uint32_t charge_power_w = 0;
  uint32_t discharge_power_w = 0;
  uint16_t pack_voltage = 300;
  int16_t lowest_cell_temperature = 0;
  int16_t highest_cell_temperature = 0;

  // Values read via UDS polling (PIDs 0x9001..0x9281). Kept as member variables
  // so the CMFA advanced HTML page can display them directly.
  uint16_t lead_acid_voltage = 12000;
  uint8_t highest_cell_voltage_number = 0;
  uint8_t lowest_cell_voltage_number = 0;
  uint16_t max_regen_power = 0;
  uint16_t max_discharge_power = 0;
  uint16_t maximum_charge_power = 0;
  uint32_t average_voltage_of_cells = 3700;
  uint16_t highest_cell_voltage_mv = 3700;
  uint16_t lowest_cell_voltage_mv = 3700;
  uint16_t soh_average = 10000;
  uint32_t cumulative_energy_when_discharging = 0;
  uint32_t cumulative_energy_when_charging = 0;
  uint32_t cumulative_energy_in_regen = 0;
  uint16_t soc_u = 0;
  uint16_t soc_z = 0;
  uint32_t instant_current_raw = 32767;
  uint32_t averaged_current_raw = 32640;
  uint16_t SOH_available_power = 0;
  uint16_t SOH_generated_power = 0;
  uint8_t end_of_charge = 1;
  uint8_t interlock_flag = 0;
  int16_t average_temperature = 0;
  int16_t minimum_temperature = 0;
  int16_t maximum_temperature = 0;
  int32_t balance_capacity_total = INT32_MIN;
  int32_t balance_time_total = INT32_MIN;
  int32_t balance_capacity_sleep = INT32_MIN;
  int32_t balance_time_sleep = INT32_MIN;
  int32_t balance_capacity_wake = INT32_MIN;
  int32_t balance_time_wake = INT32_MIN;
  uint8_t bms_state = 0;
  uint32_t temporisation = 0xFF;
  uint32_t pack_time_life = 0;
  uint32_t absolute_time_saved = 0;
  int32_t initial_balance_capacity_total = INT32_MIN;
  int32_t initial_balance_time_total = INT32_MIN;
  int32_t initial_balance_capacity_sleep = INT32_MIN;
  int32_t initial_balance_time_sleep = INT32_MIN;
  int32_t initial_balance_capacity_wake = INT32_MIN;
  int32_t initial_balance_time_wake = INT32_MIN;
  uint32_t initial_pack_time_life = UINT32_MAX;
  uint32_t initial_absolute_time_saved = UINT32_MAX;
};
#endif