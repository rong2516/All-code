/*
 * =================================================================================
 *  ระบบควบคุมไฮบริดโซลาร์อินเวอร์เตอร์อัจฉริยะ (ESP32 Smart Solar Inverter)
 *  Edition : Production + Live Fine-Tuning Config (Flash) + Anti-EMI Dual Control
 *  Display : OLED 0.96" I2C (SSD1306 128x64) - Rotated 180 deg
 * =================================================================================
 */

#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_GFX.h>
#include <Adafruit_SSD1306.h>
#include "driver/mcpwm.h"
#include "esp_timer.h"
#include <Preferences.h>
#include <ArduinoOTA.h>
#include <Update.h>
#include <esp_task_wdt.h>   

#include "soc/soc.h"
#include "soc/rtc_cntl_reg.h"

#define SCREEN_WIDTH             128
#define SCREEN_HEIGHT            64
#define OLED_RESET               -1
#define OLED_ADDRESS             0x3C      

#define CARRIER_FREQ             20000     
#define DEADTIME_TICKS           150       
#define LCD_TIMEOUT              100000UL  
#define BEACON_INTERVAL          10000UL   
#define BEACON_DURATION          500UL     
#define HOLD_TIME_THRESHOLD      1500UL    
#define SETUP_MODE_THRESHOLD     2000UL    
#define DEBOUNCE_DELAY_MS        40UL      

#define WIFI_LED                 2         
#define FAULT_PIN                15
#define GATE_PIN                 33        
#define VR_PIN                   34
#define CURRENT_PIN              35        
#define PWM_LED                  23   
#define BTN_RUN                  18   
#define BTN_MULTI                19   

#define TABLE_SIZE               512
#define TWO_PI                   6.283185307179586f
#define DT                       0.000125f 
#define ADC_RESOLUTION           4095.0f
#define V_REF                    3.3f

portMUX_TYPE timerMux = portMUX_INITIALIZER_UNLOCKED;

enum SystemMode { MODE_NORMAL, MODE_SETUP };
enum ControlSource { CTRL_PANEL, CTRL_WEB };
volatile ControlSource control_source = CTRL_PANEL;

SystemMode current_mode = MODE_NORMAL;
bool is_editing = false; 

volatile float locked_panel_freq = 0.0f;
int setup_page = 0; 
#define SETUP_PAGE_COUNT 8

int temp_power_source_mode = 1;
float temp_limit = 4.0f;
bool temp_underload_en = true;
int temp_ramp_up = 3;
int temp_ramp_dn = 3;
float temp_max_freq = 50.0f;
float temp_min_freq = 25.0f;
bool temp_is_3phase = true;

Adafruit_SSD1306 display(SCREEN_WIDTH, SCREEN_HEIGHT, &Wire, OLED_RESET);
Preferences pref;
WebServer server(80);

float sin_table[TABLE_SIZE];
volatile float current_freq = 0.0f;
volatile float phase_acc = 0.0f;
volatile float motor_current = 0.0f; 
volatile float smoothed_isr_current = 0.0f;

volatile int power_source_mode = 1; 

volatile float current_limit = -1.0f;       
volatile float motor_rated_current = 4.0f; 
volatile float auto_offset = 0.4f;          
volatile float current_cal_factor = 1.00f;   
volatile bool cal_done = false;              

// พารามิเตอร์จูนละเอียด (บันทึกลง Flash ได้จากหน้าเว็บ)
volatile float vr_takeover_hz     = 1.5f;     // ระยะบิด VR ดึงสิทธิ์กลับ PANEL (Hz)
volatile int   vr_confirm_cnt     = 6;        // จำนวนรอบยืนยันการบิด VR กัน EMI (~20ms/รอบ)
volatile float vr_deadband_hz     = 0.4f;     // ระยะกันสั่นละเอียดในโหมด PANEL (Hz)
volatile float v_center_offset    = 1.620f;   // แรงดันจุดศูนย์เซ็นเซอร์ ACS712 (V)
volatile float current_deadzone   = 0.15f;    // ตัดสัญญาณรบกวนกระแสต่ำสุด (A)
volatile float grid_adc_max       = 3480.0f;  // ค่า ADC สูงสุดโหมดกริด (PC817+VR บิดสุด)
volatile float adc_at_310v        = 2397.0f;  // ค่า ADC ที่ไฟ DC 310V
volatile float adc_at_min_volt    = 300.0f;   // ค่า ADC ต่ำสุดที่ยอมให้ทำงาน
volatile float mppt_deadband_adc  = 18.0f;    // ระยะกันแกว่ง MPPT (ADC ticks)
volatile float mppt_step_max      = 0.80f;    // สเต็ปเร่ง MPPT สูงสุด (Hz)

volatile bool underload_enable = true; 
volatile int underload_time_th = 5;        
volatile int overcurrent_trip_ms = 150;    
volatile int ramp_up_time = 1;             
volatile int ramp_dn_time = 1;             
volatile float max_freq_set = 50.0f;       
volatile float min_freq_set = 25.0f;        
volatile float v_boost_base = 0.22f;        
volatile bool load_stabilizer_enable = true; 

volatile bool sys_run = false;
volatile bool fault_latch = false;
volatile bool is_fwd = true;
volatile bool target_fwd = true;
volatile bool overcurrent_fault = false; 
volatile bool underload_fault = false;    

volatile bool reversing_in_progress = false;
volatile bool pending_target_fwd = true;

volatile int left_timer_sel = 0;          
volatile int right_timer_sel = 0;         
uint32_t left_run_start_ms = 0;
uint32_t right_run_start_ms = 0;

volatile int manual_override_sel = 0; 
volatile bool manual_user_override = false; 

volatile float web_target_freq = 50.0f;
float last_panel_vr_raw = -1.0f;
volatile bool force_panel_sync = false;

volatile int max_auto_reset_count = 3;     
volatile int auto_reset_delay_sec = 10;    
int current_auto_reset_tries = 0;
uint32_t fault_occurred_ms = 0;
bool is_auto_recovering = false;

volatile bool uv_auto_reset_enable = true;  
volatile bool uv_hold = false;
volatile int solar_wait_timeout = 5; 

volatile bool is_3phase = true;            
volatile bool lcd_saver_enable = true;     
volatile bool system_auto_run_enable = true; 

volatile bool enable_led23 = true;
volatile bool enable_led2 = true;

uint32_t last_activity_time = 0;
uint32_t last_beacon_time = 0; 
bool lcd_power = true;
bool has_oled = false;

char ssid[] = "esp32-inverter";
char pass[] = "00001234";

float last_dc_voltage = 0.0f;
float mppt_freq_offset = 0.0f;
float fuzzy_compensation = 0.0f;
float last_voltage_error = 0.0f;
uint32_t last_mppt_tick = 0;

void updateOnboardLED(uint32_t now, bool is_fault) {
    if (!enable_led2) { digitalWrite(WIFI_LED, LOW); return; }
    if (is_fault) {
        bool fast_blink = (now / 100) % 2;
        digitalWrite(WIFI_LED, fast_blink ? HIGH : LOW);
    } else {
        uint32_t cycle_ms = now % 1500;
        bool led_state = (cycle_ms < 100) || (cycle_ms >= 300 && cycle_ms < 400) || (cycle_ms >= 500 && cycle_ms < 600);
        digitalWrite(WIFI_LED, led_state ? HIGH : LOW);
    }
}

uint32_t parse_timer_to_ms(int selection) {
    if (selection == 1) return 5000UL;            
    if (selection == 2) return 10000UL;           
    if (selection == 3) return 15000UL;           
    if (selection >= 4 && selection <= 15) return (uint32_t)(selection - 3) * 5 * 60000UL; 
    if (selection >= 16 && selection <= 39) return (uint32_t)(selection - 15) * 3600000UL; 
    return 0; 
}

// ฟังก์ชัน Membership แบบสามเหลี่ยม / ไหล่ซ้าย-ขวา สำหรับ Fuzzy Logic
inline float mf_left(float x, float a, float b) {
    if (x <= a) return 1.0f;
    if (x >= b) return 0.0f;
    return (b - x) / (b - a);
}
inline float mf_tri(float x, float a, float b, float c) {
    if (x <= a || x >= c) return 0.0f;
    if (x <= b) return (x - a) / (b - a);
    return (c - x) / (c - b);
}
inline float mf_right(float x, float a, float b) {
    if (x <= a) return 0.0f;
    if (x >= b) return 1.0f;
    return (x - a) / (b - a);
}

// Fuzzy Logic แบบต่อเนื่อง (Triangular Membership + Product Inference + Weighted Average)
float computeFuzzyCompensation(float error, float delta_error) {
    // 1. Fuzzification: error (ค่าความต่างแรงดัน DC Bus เทียบ 310V)
    float e_mf[5] = {
        mf_left(error, -150.0f, -60.0f),            // NB: ตกหนัก
        mf_tri(error, -150.0f, -60.0f, 0.0f),       // NS: ตกเล็กน้อย
        mf_tri(error, -60.0f, 0.0f, 60.0f),         // ZE: พอดี
        mf_tri(error, 0.0f, 60.0f, 120.0f),         // PS: เกินเล็กน้อย
        mf_right(error, 60.0f, 120.0f)              // PB: เกินมาก
    };

    // 2. Fuzzification: delta_error (อัตราการเปลี่ยนแปลงแรงดันต่อรอบ 250ms)
    float d_mf[3] = {
        mf_left(delta_error, -50.0f, 0.0f),         // DEC: กำลังตกเร็ว
        mf_tri(delta_error, -50.0f, 0.0f, 50.0f),   // STD: คงที่
        mf_right(delta_error, 0.0f, 50.0f)          // INC: กำลังพุ่งขึ้น
    };

    // 3. Rule Base [error 5 ระดับ x delta_error 3 ระดับ] (หน่วย Hz)
    static const float rules[5][3] = {
        { -2.2f, -1.6f, -0.8f }, // NB: ตกหนัก
        { -1.2f, -0.7f, -0.2f }, // NS: ตกเล็กน้อย
        { -0.3f,  0.0f,  0.2f }, // ZE: พอดี
        {  0.0f,  0.4f,  0.8f }, // PS: เกินเล็กน้อย
        {  0.3f,  0.9f,  1.4f }  // PB: เกินมาก
    };

    // 4. Inference & Defuzzification (Weighted Average ไล่ระดับเนียนไร้รอยต่อ)
    float num = 0.0f, den = 0.0f;
    for (int i = 0; i < 5; i++) {
        if (e_mf[i] <= 0.0f) continue;
        for (int j = 0; j < 3; j++) {
            if (d_mf[j] <= 0.0f) continue;
            float w = e_mf[i] * d_mf[j];
            num += w * rules[i][j];
            den += w;
        }
    }
    return (den > 0.0001f) ? (num / den) : 0.0f;
}

// --------------------------------------------------------------------------------
// Web OTA HTML UI
// --------------------------------------------------------------------------------
const char WEB_OTA_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang='th'>
<head>
  <meta charset='UTF-8'>
  <meta name='viewport' content='width=device-width, initial-scale=1.0'>
  <title>ESP32 Web OTA Update</title>
  <style>
    body { background: #0b0f19; color: #fff; font-family: sans-serif; text-align: center; padding: 30px; }
    .card { background: #161b22; border: 1px solid #30363d; padding: 25px; border-radius: 12px; display: inline-block; max-width: 400px; width: 100%; box-shadow: 0 4px 20px rgba(0,0,0,0.5); }
    input, button { margin: 12px 0; width: 100%; padding: 12px; box-sizing: border-box; border-radius: 6px; font-weight: bold; }
    input { background: #0d1117; border: 1px solid #30363d; color: #fff; }
    button { background: #00ff88; color: #000; border: none; cursor: pointer; font-size: 15px; }
    progress { width: 100%; height: 22px; border-radius: 6px; margin-top: 10px; }
  </style>
</head>
<body>
  <div class='card'>
    <h2>🚀 ESP32 Web OTA</h2>
    <p style='color: #8b949e; font-size: 13px;'>เลือกไฟล์ .bin เพื่ออัปเดตเฟิร์มแวร์อินเวอร์เตอร์</p>
    <form method='POST' action='/update' enctype='multipart/form-data' id='upload_form'>
      <input type='file' name='update' accept='.bin' required><br>
      <button type='submit'>อัปโหลดเฟิร์มแวร์ (.bin)</button>
      <progress id='progressBar' value='0' max='100'></progress>
      <p id='status' style='font-size: 13px; color: #00f0ff;'></p>
    </form>
  </div>
  <script>
    document.getElementById('upload_form').addEventListener('submit', function(e) {
      e.preventDefault();
      var data = new FormData(this);
      var xhr = new XMLHttpRequest();
      xhr.open('POST', '/update', true);
      xhr.upload.addEventListener('progress', function(evt) {
        if (evt.lengthComputable) {
          var pct = Math.round((evt.loaded / evt.total) * 100);
          document.getElementById('progressBar').value = pct;
          document.getElementById('status').innerText = 'กำลังอัปโหลด... ' + pct + '%';
        }
      }, false);
      xhr.onload = function() {
        if (xhr.status === 200 && xhr.responseText === 'OK') {
          alert('อัปเดตสำเร็จ! กำลังรีบูตบอร์ด...');
          location.reload();
        } else {
          alert('อัปเดตล้มเหลว (FAIL)! กรุณาตรวจสอบขนาดไฟล์หรือพาร์ติชัน');
        }
      };
      xhr.send(data);
    });
  </script>
</body>
</html>
)rawliteral";

const char HTML_PAGE[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang='th'>
<head>
    <meta charset='UTF-8'>
    <meta name='viewport' content='width=device-width, initial-scale=1.0'>
    <title>ระบบควบคุมอินเวอร์เตอร์อัจฉริยะ</title>
    <style>
        :root { --bg-dark: #121824; --card-bg: #1e2640; --accent-blue: #007bff; --accent-green: #28a745; --accent-red: #dc3545; --accent-orange: #fd7e14; --accent-purple: #6f42c1; --accent-yellow: #ffc107; --text-main: #ffffff; }
        body { font-family: 'Sarabun', 'Segoe UI', sans-serif; background: var(--bg-dark); color: var(--text-main); margin: 0; padding: 15px; display: flex; flex-direction: column; align-items: center; min-height: 100vh; overflow-x: hidden; }
        .dashboard { width: 100%; max-width: 480px; position: relative; z-index: 1; }
        .vfd-display { background: #0b0f19; border: 3px solid #343a40; border-radius: 12px; padding: 20px; margin-bottom: 15px; box-shadow: inset 0 0 15px rgba(0,255,0,0.1); text-align: left; }
        .monitor-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 5px; text-align: center; }
        .freq-readout { font-size: 38px; font-family: monospace; color: #00ffcc; font-weight: bold; }
        .current-readout { font-size: 38px; font-family: monospace; color: #ff5555; font-weight: bold; }
        .status-container { display: flex; align-items: center; justify-content: space-between; margin-top: 8px; border-top: 1px solid #1a202c; padding-top: 8px; }
        .status-badge { display: inline-block; padding: 4px 10px; border-radius: 4px; font-size: 13px; font-weight: bold; text-transform: uppercase; }
        .status-run { background: rgba(40,167,69,0.2); color: #28a745; border: 1px solid #28a745; }
        .status-stop { background: rgba(220,53,69,0.2); color: #dc3545; border: 1px solid #dc3545; }
        .status-wait { background: rgba(255,193,7,0.2); color: #ffc107; border: 1px solid #ffc107; animation: blinker 1.5s linear infinite; }
        .status-fault { background: rgba(253,126,20,0.2); color: #fd7e14; border: 1px solid #fd7e14; animation: blinker 1s linear infinite; }
        .dir-badge { display: inline-block; padding: 4px 12px; border-radius: 4px; font-size: 12px; font-weight: bold; }
        .dir-fwd { background: rgba(0,123,255,0.2); color: #007bff; border: 1px solid #007bff; }
        .dir-rev { background: rgba(235,104,12,0.2); color: #fd7e14; border: 1px solid #fd7e14; }
        .card { background: var(--card-bg); border-radius: 12px; padding: 20px; margin-bottom: 15px; box-shadow: 0 4px 15px rgba(0,0,0,0.3); text-align: left; }
        h3 { margin-top: 0; border-bottom: 1px solid #2d3748; padding-bottom: 8px; color: #a0aec0; font-size: 16px; }
        .sec-title { font-size: 12px; font-weight: bold; margin: 14px 0 4px; padding: 4px 8px; border-radius: 4px; background: rgba(255,255,255,0.05); }
        .btn-group { display: flex; justify-content: space-between; margin-bottom: 10px; }
        .btn { flex: 1; padding: 14px; margin: 0 5px; border: none; border-radius: 8px; color: white; font-weight: bold; font-size: 16px; cursor: pointer; text-align: center; }
        .btn-start { background: #00e676; color: #000; }
        .btn-stop { background: #ff5252; color: #fff; }
        .btn-dir { background: #2d3748; color: #fff; border: 1px solid #4a5568; width: 100%; margin: 5px 0 10px; padding: 12px; font-size: 14px; font-weight: bold; border-radius: 8px; cursor: pointer; }
        .source-mode-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-bottom: 15px; }
        .btn-mode { padding: 12px; border-radius: 8px; border: 2px solid #4a5568; background: #1a202c; color: #a0aec0; font-weight: bold; cursor: pointer; font-size: 13px; text-align: center; transition: all 0.2s; }
        .btn-mode-active-grid { background: rgba(0, 123, 255, 0.2) !important; border-color: #007bff !important; color: #00e5ff !important; box-shadow: 0 0 10px rgba(0, 123, 255, 0.3); }
        .btn-mode-active-solar { background: rgba(255, 193, 7, 0.2) !important; border-color: #ffc107 !important; color: #ffc107 !important; box-shadow: 0 0 10px rgba(255, 193, 7, 0.3); }
        .btn-clear { background: var(--accent-orange); width: 100%; margin-bottom: 15px; display: none; }
        .slider-container { margin: 12px 0 4px; padding-top: 10px; border-top: 1px solid #1a202c; }
        .slider { -webkit-appearance: none; width: 100%; height: 10px; border-radius: 5px; background: #2d3748; outline: none; }
        .slider::-webkit-slider-thumb { -webkit-appearance: none; width: 24px; height: 24px; border-radius: 50%; background: #00e5ff; cursor: pointer; }
        .btn-menu { background: #4a5568; width: 100%; margin-top: 10px; font-size: 14px; padding: 12px; border-radius: 8px; border: none; color: white; font-weight: bold; cursor: pointer; }
        .btn-timer-group { background: var(--accent-purple); width: 100%; margin-top: 10px; font-size: 14px; padding: 12px; border-radius: 8px; border: none; color: white; font-weight: bold; cursor: pointer; }
        .btn-cal { background: transparent; border: 1px solid #ffb74d; color: #ffb74d; width: 100%; margin-top: 15px; font-size: 15px; padding: 12px; border-radius: 8px; font-weight: bold; cursor: pointer; }
        .modal { display: none; position: fixed; z-index: 1000; left: 0; top: 0; width: 100%; height: 100%; background-color: rgba(0,0,0,0.75); }
        .modal-content { background-color: var(--card-bg); margin: 4% auto; padding: 20px; border-radius: 12px; width: 92%; max-width: 440px; max-height: 85vh; overflow-y: auto; }
        .close-btn { color: #aaa; float: right; font-size: 28px; font-weight: bold; cursor: pointer; }
        .form-row { display: flex; align-items: center; justify-content: space-between; padding: 9px 0; border-bottom: 1px solid #2d3748; }
        .form-label { font-size: 12.5px; color: #e2e8f0; font-weight: bold; max-width: 55%; }
        .stepper-control { display: flex; align-items: center; background: #1a202c; border-radius: 6px; border: 1px solid #4a5568; overflow: hidden; }
        .step-btn { background: #2d3748; color: white; border: none; padding: 8px 13px; font-size: 14px; font-weight: bold; cursor: pointer; }
        .step-value { width: 68px; text-align: center; font-size: 13.5px; font-weight: bold; background: transparent; color: white; border: none; pointer-events: none; }
        select { background: #1a202c; border: 1px solid #4a5568; color: white; padding: 8px 10px; border-radius: 6px; font-size: 13px; font-weight: bold; outline: none; }
        .btn-save { background: var(--accent-blue); width: 100%; margin-top: 20px; font-size: 16px; padding: 14px; border-radius: 8px; border: none; color: white; font-weight: bold; cursor: pointer; }
        .auto-container { display: flex; align-items: center; gap: 4px; font-size: 11px; margin-top: 4px; color: #a0aec0; }
        .override-row { background: rgba(220, 53, 69, 0.15); border: 1px solid var(--accent-red); border-radius: 8px; padding: 10px; margin-bottom: 10px; }
        .led-control-grid { display: grid; grid-template-columns: 1fr 1fr; gap: 10px; margin-top: 10px; }
        .btn-led { padding: 10px; border: 1px solid #4a5568; border-radius: 6px; font-weight: bold; cursor: pointer; color: white; font-size: 12px; }
        .btn-led-on { background: rgba(40,167,69,0.2); border-color: #28a745; color: #28a745; }
        .btn-led-off { background: rgba(108,117,125,0.2); border-color: #6c757d; color: #a0aec0; }
        @keyframes blinker { 50% { opacity: 0.3; } }
    </style>
    <script>
        var isDraggingSlider = false;
        function updateFreq(val) { 
            document.getElementById('freq_val').innerText = parseFloat(val).toFixed(1) + ' Hz'; 
            fetch('/set_freq?val=' + val); 
        }
        function setPowerSource(mode) { fetch('/set_power_source?mode=' + mode); }
        function openModal() { window.sliderInitialized = false; document.getElementById('paramModal').style.display = 'block'; }
        function closeModal() { document.getElementById('paramModal').style.display = 'none'; }
        function openTimerModal() { document.getElementById('timerModal').style.display = 'block'; }
        function closeTimerModal() { document.getElementById('timerModal').style.display = 'none'; }
        function openCalModal() { document.getElementById('calModal').style.display = 'block'; }
        function closeCalModal() { document.getElementById('calModal').style.display = 'none'; }
        function toggleLed23() { fetch('/toggle_led23'); }
        function toggleLed2() { fetch('/toggle_led2'); }
        function stepValue(id, min, max, step, dec) {
            var input = document.getElementById(id);
            if (dec > 0) {
                if (input.value === "ปิด" && step > 0) { input.value = min.toFixed(dec); return; }
                var val = parseFloat(input.value);
                if (isNaN(val)) val = min;
                val += step;
                if (val < min) { input.value = "ปิด"; return; }
                if (val > max) val = max;
                input.value = val.toFixed(dec);
            } else {
                var val = parseInt(input.value);
                if ((input.value === "ปิด" || isNaN(val)) && step > 0) { input.value = (min === 0) ? 1 : min; return; }
                if (isNaN(val)) val = 0;
                val += step;
                if (val <= 0 && min === 0) { input.value = "ปิด"; }
                else if (val < min) { input.value = min; }
                else if (val > max) { input.value = max; }
                else { input.value = val; }
            }
        }
        function toggleAutoLimit(cb) {
            document.getElementById('clim_box').style.display = cb.checked ? 'none' : 'block';
            document.getElementById('clim_stepper').style.display = cb.checked ? 'none' : 'flex';
            if(cb.checked) document.getElementById('clim_box').value = -1;
            else document.getElementById('clim_box').value = 4.0;
        }
        function saveParams(e, modalId) {
            e.preventDefault();
            var form = e.target;
            var formData = new URLSearchParams(new FormData(form)).toString();
            fetch('/save?' + formData).then(r => r.text()).then(d => { 
                alert('บันทึกข้อมูลลง Flash Memory เรียบร้อยแล้ว!'); 
                window.sliderInitialized = false;
                if(modalId === 'timerModal') closeTimerModal();
                else if(modalId === 'calModal') closeCalModal();
                else closeModal();
            });
        }
    </script>
</head>
<body>
    <div class='dashboard'>
        <h2 style='text-align:center; margin-bottom:20px; color:#e2e8f0; font-weight:900; letter-spacing:1px;'>⚡ ระบบควบคุมอินเวอร์เตอร์อัจฉริยะ</h2>
        <div id='ctrl_source_badge' style='text-align:center; font-size:12px; font-weight:bold; margin-bottom:10px; color:#a0aec0;'>สิทธิ์การควบคุม: หน้าตู้ (PANEL)</div>
        <button id='btn_clear_fault' class='btn btn-clear' onclick="fetch('/clear_fault')">⚠️ ล้างสถานะข้อผิดพลาดระบบ</button>
        <div class='vfd-display'>
            <div class='monitor-grid'>
                <div><div class='freq-readout' id='display_hz'>--.-</div><div style='color: #718096; font-size: 12px; font-weight:bold;'>ความถี่ (Hz)</div></div>
                <div><div class='current-readout' id='display_amp'>-.--</div><div style='color: #718096; font-size: 12px; font-weight:bold;'>กระแสไฟฟ้า (A)</div></div>
            </div>
            <div class='slider-container'>
                <div style='display:flex; justify-content:space-between; margin-bottom:6px;'>
                    <label style='font-size:12px; font-weight:bold; color:#a0aec0;'>กำหนดความเร็วรอบ (Hz)</label>
                    <span id='freq_val' style='font-weight:bold; color:#00e5ff; font-size:13px;'>-- Hz</span>
                </div>
                <input type='range' class='slider' id='freq_slider' onmousedown='isDraggingSlider=true' onmouseup='isDraggingSlider=false' ontouchstart='isDraggingSlider=true' ontouchend='isDraggingSlider=false' oninput='updateFreq(this.value)'>
            </div>
            <div class='status-container'>
                <div id='display_status' class='status-badge status-stop'>หยุดทำงาน</div>
                <div id='display_mode_tag' style='font-size:12px; font-weight:bold; color:#d69e2e;'>3-Phase</div>
                <div id='display_dir' class='dir-badge dir-fwd'>หมุนตามเข็ม (FWD)</div>
            </div>
            <div style='margin-top: 8px; font-size: 12px; color: #a0aec0; text-align:center;' id='timer_countdown'></div>
        </div>
        <div class='card'>
            <label style='font-size:12px; font-weight:bold; color:#a0aec0; display:block; margin-bottom:6px;'>⚡ เลือกแหล่งจ่ายไฟที่ใช้งาน (Power Source)</label>
            <div class='source-mode-grid'>
                <div id='btn_mode_grid' class='btn-mode' onclick='setPowerSource(0)'>🔌 โหมดไฟบ้าน/ปั่นไฟ<br><span style='font-size:10px; font-weight:normal;'>(สตาร์ทพุ่งตาม Ramp เพียวๆ)</span></div>
                <div id='btn_mode_solar' class='btn-mode' onclick='setPowerSource(1)'>☀️ โหมดโซลาร์เซลล์<br><span style='font-size:10px; font-weight:normal;'>(เปิดตลอด/ค้าง Min Hz รอแดด)</span></div>
            </div>
            <div class='btn-group'>
                <button class='btn btn-start' onclick="fetch('/start')">เริ่มทำงาน (RUN)</button>
                <button id='btn_stop' class='btn btn-stop' onclick="fetch('/stop')">หยุดทำงาน (STOP)</button>
            </div>
            <button class='btn-dir' onclick="fetch('/toggle_dir')">🔄 สลับทิศทางการหมุน (Ramp Down &amp; Reverse)</button>
            <div class='led-control-grid'>
                <button id='btn_l23' class='btn-led btn-led-on' onclick='toggleLed23()'>💡 ไฟสถานะ PCB: เปิด</button>
                <button id='btn_l2' class='btn-led btn-led-on' onclick='toggleLed2()'>💡 ไฟสถานะบอร์ด: เปิด</button>
            </div>
            <button class='btn-cal' onclick='openCalModal()'>⚡ ปรับแต่งค่ากระแสไฟฟ้า (Calibrate)</button>
            <button class='btn-timer-group' onclick='openTimerModal()'>⏱️ ตั้งเวลาทำงานซ้าย-ขวา (Run Timers)</button>
            <button class='btn btn-menu' onclick='openModal()'>⚙️ ตั้งค่าตัวแปร VFD &amp; จูนละเอียด (Flash)</button>
            <a href='/update' target='_blank'><button class='btn-menu' style='background:#6f42c1; margin-top:10px;'>📥 อัปเดตเฟิร์มแวร์ .bin ผ่านเว็บ (OTA)</button></a>
        </div>
    </div>

    <div id='calModal' class='modal'>
        <div class='modal-content'>
            <span class='close-btn' onclick='closeCalModal()'>&times;</span>
            <h3 style='color:#ffb74d; border-bottom: 1px solid #ffb74d; padding-bottom:10px;'>⚡ สอบเทียบเซ็นเซอร์กระแสไฟฟ้า</h3>
            <form onsubmit='saveParams(event, "calModal")'>
                <div class='form-row'>
                    <div class='form-label'>ตัวคูณปรับแต่งกระแส (Current Calibration Factor)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('cal_ical_box', 0.50, 2.00, -0.05, 2)">&lt;</button>
                        <input type='text' name='p_ical' id='cal_ical_box' class='step-value' value='1.00' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('cal_ical_box', 0.50, 2.00, 0.05, 2)">&gt;</button>
                    </div>
                </div>
                <button class='btn btn-save' type='submit'>💾 ยืนยันการปรับแต่งค่า</button>
            </form>
        </div>
    </div>

    <div id='timerModal' class='modal'>
        <div class='modal-content'>
            <span class='close-btn' onclick='closeTimerModal()'>&times;</span>
            <h3 style='color:#a855f7; border-bottom: 1px solid #a855f7; padding-bottom:10px;'>⏱ ตั้งเวลาทำงานอิสระ ซ้าย-ขวา</h3>
            <form onsubmit='saveParams(event, "timerModal")'>
                <div class='form-row override-row'>
                    <div class='form-label' style='color:#ffc107;'>⚡ สวิตช์ควบคุมด้วยตนเอง (Manual Override)</div>
                    <select name='p_ovr' id='t_povr_select' style='border-color:#ffc107;'>
                        <option value='0'>อัตโนมัติ (ตามเวลาที่ตั้งไว้)</option>
                        <option value='1'>บังคับให้ทำงาน (Force Run)</option>
                        <option value='2'>บังคับให้หยุด (Force Stop)</option>
                    </select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>⏱ ตั้งเวลาหมุนซ้าย (Left Timer)</div>
                    <select name='p_ltm' id='t_ltm_select'>
                        <option value='0'>ปิดใช้งาน (OFF)</option>
                        <option value='1'>5 วินาที</option>
                        <option value='2'>10 วินาที</option>
                        <option value='3'>15 วินาที</option>
                        <option value='4'>5 นาที</option><option value='5'>10 นาที</option><option value='6'>15 นาที</option>
                        <option value='7'>20 นาที</option><option value='8'>25 นาที</option><option value='9'>30 นาที</option>
                        <option value='10'>35 นาที</option><option value='11'>40 นาที</option><option value='12'>45 นาที</option>
                        <option value='13'>50 นาที</option><option value='14'>55 นาที</option><option value='15'>60 นาที (1 ชม.)</option>
                        <option value='16'>1 ชั่วโมง</option><option value='17'>2 ชั่วโมง</option><option value='18'>3 ชั่วโมง</option>
                        <option value='19'>4 ชั่วโมง</option><option value='20'>5 ชั่วโมง</option><option value='21'>6 ชั่วโมง</option>
                        <option value='22'>7 ชั่วโมง</option><option value='23'>8 ชั่วโมง</option><option value='24'>9 ชั่วโมง</option>
                        <option value='25'>10 ชั่วโมง</option><option value='26'>11 ชั่วโมง</option><option value='27'>12 ชั่วโมง</option>
                        <option value='28'>13 ชั่วโมง</option><option value='29'>14 ชั่วโมง</option><option value='30'>15 ชั่วโมง</option>
                        <option value='31'>16 ชั่วโมง</option><option value='32'>17 ชั่วโมง</option><option value='33'>18 ชั่วโมง</option>
                        <option value='34'>19 ชั่วโมง</option><option value='35'>20 ชั่วโมง</option><option value='36'>21 ชั่วโมง</option>
                        <option value='37'>22 ชั่วโมง</option><option value='38'>23 ชั่วโมง</option><option value='39'>24 ชั่วโมง</option>
                    </select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>⏱ ตั้งเวลาหมุนขวา (Right Timer)</div>
                    <select name='p_rtm' id='t_rtm_select'>
                        <option value='0'>ปิดใช้งาน (OFF)</option>
                        <option value='1'>5 วินาที</option>
                        <option value='2'>10 วินาที</option>
                        <option value='3'>15 วินาที</option>
                        <option value='4'>5 นาที</option><option value='5'>10 นาที</option><option value='6'>15 นาที</option>
                        <option value='7'>20 นาที</option><option value='8'>25 นาที</option><option value='9'>30 นาที</option>
                        <option value='10'>35 นาที</option><option value='11'>40 นาที</option><option value='12'>45 นาที</option>
                        <option value='13'>50 นาที</option><option value='14'>55 นาที</option><option value='15'>60 นาที (1 ชม.)</option>
                        <option value='16'>1 ชั่วโมง</option><option value='17'>2 ชั่วโมง</option><option value='18'>3 ชั่วโมง</option>
                        <option value='19'>4 ชั่วโมง</option><option value='20'>5 ชั่วโมง</option><option value='21'>6 ชั่วโมง</option>
                        <option value='22'>7 ชั่วโมง</option><option value='23'>8 ชั่วโมง</option><option value='24'>9 ชั่วโมง</option>
                        <option value='25'>10 ชั่วโมง</option><option value='26'>11 ชั่วโมง</option><option value='27'>12 ชั่วโมง</option>
                        <option value='28'>13 ชั่วโมง</option><option value='29'>14 ชั่วโมง</option><option value='30'>15 ชั่วโมง</option>
                        <option value='31'>16 ชั่วโมง</option><option value='32'>17 ชั่วโมง</option><option value='33'>18 ชั่วโมง</option>
                        <option value='34'>19 ชั่วโมง</option><option value='35'>20 ชั่วโมง</option><option value='36'>21 ชั่วโมง</option>
                        <option value='37'>22 ชั่วโมง</option><option value='38'>23 ชั่วโมง</option><option value='39'>24 ชั่วโมง</option>
                    </select>
                </div>
                <button class='btn btn-save' type='submit'>💾 บันทึกการตั้งเวลา</button>
            </form>
        </div>
    </div>

    <div id='paramModal' class='modal'>
        <div class='modal-content'>
            <span class='close-btn' onclick='closeModal()'>&times;</span>
            <h3 style='color:#00ffcc; border-bottom: 1px solid #00ffcc; padding-bottom:10px;'>⚙️ ตั้งค่าพารามิเตอร์ &amp; จูนละเอียด</h3>
            <form id='paramForm' onsubmit='saveParams(event, "paramModal")'>

                <div class='sec-title' style='color:#00e5ff;'>[หมวด 1] มอเตอร์ &amp; กราฟ V/f (Motor &amp; Ramp)</div>
                <div class='form-row'>
                    <div class='form-label'>0. โหมดแหล่งจ่ายไฟ (Power Source)</div>
                    <select name='p_src' id='p_src_select'>
                        <option value='0'>โหมดไฟบ้าน / Generator (Grid)</option>
                        <option value='1'>โหมดโซลาร์เซลล์ (Solar MPPT)</option>
                    </select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>1. โหมดเฟสมอเตอร์ (Phase Mode)</div>
                    <select name='p12' id='p12_select'><option value='1'>มอเตอร์ 3 เฟส (3-Phase)</option><option value='0'>มอเตอร์ 1 เฟส (1-Phase)</option></select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>2. ความถี่สูงสุด (Max Freq Hz)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p7_box', 20, 70, -1, 0)">&lt;</button>
                        <input type='text' name='p7' id='p7_box' class='step-value' value='50' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p7_box', 20, 70, 1, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>3. ความถี่ต่ำสุด (Min Freq Hz)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p8_box', 1, 50, -1, 0)">&lt;</button>
                        <input type='text' name='p8' id='p8_box' class='step-value' value='25' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p8_box', 1, 50, 1, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>4. เวลาเร่งความเร็ว (Ramp-Up วิ)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p5_box', 0, 20, -1, 0)">&lt;</button>
                        <input type='text' name='p5' id='p5_box' class='step-value' value='3' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p5_box', 0, 20, 1, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>5. เวลาลดความเร็ว (Ramp-Down วิ)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p6_box', 0, 20, -1, 0)">&lt;</button>
                        <input type='text' name='p6' id='p6_box' class='step-value' value='3' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p6_box', 0, 20, 1, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>6. ชดเชยแรงดันรอบต่ำ (V-Boost)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('vboost_box', 0.05, 0.50, -0.01, 2)">&lt;</button>
                        <input type='text' name='p_vboost' id='vboost_box' class='step-value' value='0.22' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('vboost_box', 0.05, 0.50, 0.01, 2)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>7. ระบบรักษาเสถียรภาพแรงบิด</div>
                    <select name='p9' id='p9_select'><option value='1'>เปิดใช้งาน (ON)</option><option value='0'>ปิดใช้งาน (OFF)</option></select>
                </div>

                <div class='sec-title' style='color:#ffc107;'>[หมวด 2] จูนกันคลื่นกวน EMI &amp; สิทธิ์ควบคุม (Control &amp; Sensor)</div>
                <div class='form-row'>
                    <div class='form-label'>8. ระยะบิด VR ดึงสิทธิ์กลับตู้ (Hz)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_vrtk_box', 0.5, 10.0, -0.5, 1)">&lt;</button>
                        <input type='text' name='p_vrtk' id='p_vrtk_box' class='step-value' value='1.5' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_vrtk_box', 0.5, 10.0, 0.5, 1)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>9. หน่วงยืนยันบิด VR กันกวน (รอบx20ms)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_vrcnt_box', 1, 25, -1, 0)">&lt;</button>
                        <input type='text' name='p_vrcnt' id='p_vrcnt_box' class='step-value' value='6' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_vrcnt_box', 1, 25, 1, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>10. ระยะกันสั่น VR โหมด Panel (Hz)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_vrdb_box', 0.1, 2.0, -0.1, 1)">&lt;</button>
                        <input type='text' name='p_vrdb' id='p_vrdb_box' class='step-value' value='0.4' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_vrdb_box', 0.1, 2.0, 0.1, 1)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>11. แรงดันจุดศูนย์ ACS712 (V_Center)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_vcen_box', 1.500, 1.750, -0.005, 3)">&lt;</button>
                        <input type='text' name='p_vcen' id='p_vcen_box' class='step-value' value='1.620' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_vcen_box', 1.500, 1.750, 0.005, 3)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>12. ตัด Noise กระแสต่ำสุด (Deadzone A)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_idz_box', 0.05, 0.50, -0.05, 2)">&lt;</button>
                        <input type='text' name='p_idz' id='p_idz_box' class='step-value' value='0.15' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_idz_box', 0.05, 0.50, 0.05, 2)">&gt;</button>
                    </div>
                </div>

                <div class='form-row'>
                    <div class='form-label'>12.5 ค่า ADC สูงสุดโหมดกริด (PC817+VR)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_gadcmax_box', 2000, 4095, -10, 0)">&lt;</button>
                        <input type='text' name='p_gadcmax' id='p_gadcmax_box' class='step-value' value='3480' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_gadcmax_box', 2000, 4095, 10, 0)">&gt;</button>
                    </div>
                </div>

                <div class='sec-title' style='color:#00e676;'>[หมวด 3] จูนโซลาร์เซลล์ &amp; MPPT (Solar DC Bus)</div>
                <div class='form-row'>
                    <div class='form-label'>13. ค่า ADC ที่ไฟ DC 310V</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_adc310_box', 1500, 3500, -10, 0)">&lt;</button>
                        <input type='text' name='p_adc310' id='p_adc310_box' class='step-value' value='2397' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_adc310_box', 1500, 3500, 10, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>14. ค่า ADC ต่ำสุดที่ยอมให้หมุน</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_adcmin_box', 100, 1500, -10, 0)">&lt;</button>
                        <input type='text' name='p_adcmin' id='p_adcmin_box' class='step-value' value='300' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_adcmin_box', 100, 1500, 10, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>15. ระยะกันแกว่ง MPPT (ADC ticks)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_mpptdb_box', 5, 100, -1, 0)">&lt;</button>
                        <input type='text' name='p_mpptdb' id='p_mpptdb_box' class='step-value' value='18' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_mpptdb_box', 5, 100, 1, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>16. สเต็ปเร่ง MPPT สูงสุด (Hz/รอบ)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_mpptst_box', 0.10, 3.00, -0.10, 2)">&lt;</button>
                        <input type='text' name='p_mpptst' id='p_mpptst_box' class='step-value' value='0.80' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_mpptst_box', 0.10, 3.00, 0.10, 2)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>17. คืนค่าเมื่อแดดกลับมา (UV Auto Reset)</div>
                    <select name='p_uvrst' id='p_uvrst_select'><option value='1'>เปิดใช้งาน (ON)</option><option value='0'>ปิดใช้งาน (OFF)</option></select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>18. หน่วงรอแดดก่อนรีสตาร์ท (วินาที)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p_solarto_box', 0, 30, -1, 0)">&lt;</button>
                        <input type='text' name='p_solarto' id='p_solarto_box' class='step-value' value='5' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p_solarto_box', 0, 30, 1, 0)">&gt;</button>
                    </div>
                </div>

                <div class='sec-title' style='color:#ff5252;'>[หมวด 4] ระบบป้องกัน &amp; หน่วยความจำ (Protection &amp; System)</div>
                <div class='form-row'>
                    <div class='form-label'>19. จำกัดกระแสไฟฟ้าสูงสุด (A)</div>
                    <div>
                        <div class='stepper-control' id='clim_stepper'>
                            <button type='button' class='step-btn' onclick="stepValue('clim_box', 0.1, 10.0, -0.1, 1)">&lt;</button>
                            <input type='text' name='p1' id='clim_box' class='step-value' value='4.0' readonly>
                            <button type='button' class='step-btn' onclick="stepValue('clim_box', 0.1, 10.0, 0.1, 1)">&gt;</button>
                        </div>
                        <div class='auto-container'><input type='checkbox' name='p1_auto' id='p1_a' onchange='toggleAutoLimit(this)'> คำนวณขีดจำกัดอัตโนมัติ</div>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>20. ค่าออฟเซ็ตอัตโนมัติ (Offset A)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('aoff_box', 0.2, 0.8, -0.1, 1)">&lt;</button>
                        <input type='text' name='p_aoff' id='aoff_box' class='step-value' value='0.4' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('aoff_box', 0.2, 0.8, 0.1, 1)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>21. ป้องกันกระแสต่ำ (Underload)</div>
                    <select name='p2' id='p2_select'><option value='1'>เปิดใช้งาน (ON)</option><option value='0'>ปิดใช้งาน (OFF)</option></select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>22. หน่วงตัดเมื่อไร้โหลด (วินาที)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p3_box', 5, 30, -5, 0)">&lt;</button>
                        <input type='text' name='p3' id='p3_box' class='step-value' value='5' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p3_box', 5, 30, 5, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>23. หน่วงตัดเมื่อกระแสเกิน (ms)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p4_box', 50, 1000, -50, 0)">&lt;</button>
                        <input type='text' name='p4' id='p4_box' class='step-value' value='150' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p4_box', 50, 1000, 50, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>24. จำนวนครั้งกู้คืนระบบสูงสุด</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p16_box', 1, 5, -1, 0)">&lt;</button>
                        <input type='text' name='p16' id='p16_box' class='step-value' value='3' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p16_box', 1, 5, 1, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>25. ระยะเวลารอก่อนกู้คืน (วินาที)</div>
                    <div class='stepper-control'>
                        <button type='button' class='step-btn' onclick="stepValue('p17_box', 5, 60, -5, 0)">&lt;</button>
                        <input type='text' name='p17' id='p17_box' class='step-value' value='10' readonly>
                        <button type='button' class='step-btn' onclick="stepValue('p17_box', 5, 60, 5, 0)">&gt;</button>
                    </div>
                </div>
                <div class='form-row'>
                    <div class='form-label'>26. ระบบพักหน้าจอ (Screen Saver)</div>
                    <select name='p13' id='p13_select'><option value='1'>เปิดใช้งาน</option><option value='0'>เปิดไฟค้างตลอดเวลา</option></select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>27. บันทึกสถานะทำงาน (State Auto-Save)</div>
                    <select name='p14' id='p14_select'><option value='1'>เปิดใช้งาน</option><option value='0'>ปิดใช้งาน</option></select>
                </div>
                <div class='form-row'>
                    <div class='form-label'>28. รีเซ็ตกลับค่าโรงงาน (Factory Reset)</div>
                    <select name='p15'><option value='0'>คงค่าเดิมไว้</option><option value='1'>คืนค่าโรงงาน</option></select>
                </div>

                <button class='btn btn-save' type='submit'>💾 บันทึกค่าทั้งหมดลงหน่วยความจำ Flash</button>
            </form>
        </div>
    </div>

    <script>
        setInterval(function() {
            fetch('/runtime_data').then(r => r.json()).then(data => {
                document.getElementById('display_hz').innerText = data.freq.toFixed(1);
                document.getElementById('display_amp').innerText = data.amp.toFixed(2);
                var statusEl = document.getElementById('display_status');
                var dirEl = document.getElementById('display_dir');
                var rstBtn = document.getElementById('btn_clear_fault');
                var sliderEl = document.getElementById('freq_slider');
                var btnGrid = document.getElementById('btn_mode_grid');
                var btnSolar = document.getElementById('btn_mode_solar');
                var ctrlBadge = document.getElementById('ctrl_source_badge');
                var modeTag = document.getElementById('display_mode_tag');

                modeTag.innerText = (data.p12 == 1) ? "3-Phase" : "1-Phase";

                if(data.ctrl_src == 0) {
                    ctrlBadge.innerText = "สิทธิ์การควบคุม: หน้าตู้ (PANEL)";
                    ctrlBadge.style.color = "#ffc107";
                } else {
                    ctrlBadge.innerText = "สิทธิ์การควบคุม: เว็บเบราว์เซอร์ (WEB - ล็อกนิ่ง)";
                    ctrlBadge.style.color = "#00e5ff";
                }

                var btnStop = document.getElementById('btn_stop');
                if(data.src_mode == 0) {
                    btnGrid.className = 'btn-mode btn-mode-active-grid';
                    btnSolar.className = 'btn-mode';
                    btnStop.style.display = 'block';
                } else {
                    btnGrid.className = 'btn-mode';
                    btnSolar.className = 'btn-mode btn-mode-active-solar';
                    btnStop.style.display = 'none';
                }
                var btnL23 = document.getElementById('btn_l23');
                var btnL2 = document.getElementById('btn_l2');
                if(data.en_l23) { btnL23.innerText = '💡 ไฟสถานะ PCB: เปิด'; btnL23.className = 'btn-led btn-led-on'; }
                else { btnL23.innerText = '💡 ไฟสถานะ PCB: ปิด'; btnL23.className = 'btn-led btn-led-off'; }
                if(data.en_l2) { btnL2.innerText = '💡 ไฟสถานะบอร์ด: เปิด'; btnL2.className = 'btn-led btn-led-on'; }
                else { btnL2.innerText = '💡 ไฟสถานะบอร์ด: ปิด'; btnL2.className = 'btn-led btn-led-off'; }
                if(data.is_fwd) { dirEl.innerText = "หมุนตามเข็ม (FWD)"; dirEl.className = "dir-badge dir-fwd"; } 
                else { dirEl.innerText = "หมุนทวนเข็ม (REV)"; dirEl.className = "dir-badge dir-rev"; }
                if(data.fault) { statusEl.innerText = 'ระบบขัดข้อง'; statusEl.className = 'status-badge status-fault'; rstBtn.style.display = 'block'; } 
                else {
                    rstBtn.style.display = 'none'; 
                    if(data.is_waiting_solar) {
                        statusEl.innerText = 'เปิดค้าง Min Hz (รอแดด)'; statusEl.className = 'status-badge status-wait';
                    } else if(data.run) {
                        statusEl.innerText = 'กำลังทำงาน'; statusEl.className = 'status-badge status-run';
                    } else {
                        statusEl.innerText = 'หยุดทำงาน'; statusEl.className = 'status-badge status-stop';
                    }
                }
                document.getElementById('timer_countdown').innerText = data.timer_msg;
                
                sliderEl.min = 0; 
                sliderEl.max = data.p7_max;
                if(!isDraggingSlider) {
                    sliderEl.value = data.target_freq;
                    document.getElementById('freq_val').innerText = data.target_freq.toFixed(1) + ' Hz';
                }
                if(!window.sliderInitialized) {
                    document.getElementById('p_src_select').value = data.src_mode;
                    document.getElementById('t_povr_select').value = data.p_ovr;
                    document.getElementById('t_ltm_select').value = data.l_tm;
                    document.getElementById('t_rtm_select').value = data.r_tm;
                    document.getElementById('aoff_box').value = data.aoff.toFixed(1);
                    document.getElementById('cal_ical_box').value = data.ical.toFixed(2);
                    document.getElementById('p2_select').value = data.p2;
                    document.getElementById('p3_box').value = data.p3;
                    document.getElementById('p4_box').value = data.p4;
                    document.getElementById('p5_box').value = data.p5;
                    document.getElementById('p6_box').value = data.p6;
                    document.getElementById('p7_box').value = data.p7_max;
                    document.getElementById('p8_box').value = data.p8_min;
                    document.getElementById('vboost_box').value = data.vboost.toFixed(2);
                    document.getElementById('p9_select').value = data.p9;
                    document.getElementById('p12_select').value = data.p12;
                    document.getElementById('p13_select').value = data.p13;
                    document.getElementById('p14_select').value = data.p14;
                    document.getElementById('p16_box').value = data.p16;
                    document.getElementById('p17_box').value = data.p17;
                    document.getElementById('p_uvrst_select').value = data.p_uvrst;
                    document.getElementById('p_solarto_box').value = (data.p_solarto == 0) ? "ปิด" : data.p_solarto;

                    // เติมค่าพารามิเตอร์จูนละเอียดจาก Flash
                    document.getElementById('p_vrtk_box').value = data.vrtk.toFixed(1);
                    document.getElementById('p_vrcnt_box').value = data.vrcnt;
                    document.getElementById('p_vrdb_box').value = data.vrdb.toFixed(1);
                    document.getElementById('p_vcen_box').value = data.vcen.toFixed(3);
                    document.getElementById('p_idz_box').value = data.idz.toFixed(2);
                    document.getElementById('p_gadcmax_box').value = data.gadcmax;
                    document.getElementById('p_adc310_box').value = data.adc310;
                    document.getElementById('p_adcmin_box').value = data.adcmin;
                    document.getElementById('p_mpptdb_box').value = data.mpptdb;
                    document.getElementById('p_mpptst_box').value = data.mpptst.toFixed(2);

                    if(data.p1 == -1) {
                        document.getElementById('p1_a').checked = true;
                        document.getElementById('clim_box').style.display = 'none';
                        document.getElementById('clim_stepper').style.display = 'none';
                        document.getElementById('clim_box').value = -1;
                    } else if(data.p1 == 0.0) { 
                        document.getElementById('p1_a').checked = false;
                        document.getElementById('clim_box').style.display = 'block';
                        document.getElementById('clim_stepper').style.display = 'flex';
                        document.getElementById('clim_box').value = "ปิด"; 
                    } else { 
                        document.getElementById('p1_a').checked = false;
                        document.getElementById('clim_box').style.display = 'block';
                        document.getElementById('clim_stepper').style.display = 'flex';
                        document.getElementById('clim_box').value = data.p1.toFixed(1); 
                    }
                    window.sliderInitialized = true;
                }
            });
        }, 800);
    </script>
</body>
</html>
)rawliteral";

void handleRoot() { last_activity_time = millis(); server.send(200, "text/html", HTML_PAGE); }

void handleOTAForm() {
    server.send(200, "text/html", WEB_OTA_HTML);
}

void handleOTAUpdate() {
    HTTPUpload& upload = server.upload();
    if (upload.status == UPLOAD_FILE_START) {
        if (!Update.begin(UPDATE_SIZE_UNKNOWN)) { 
            Update.printError(Serial); 
        }
    } else if (upload.status == UPLOAD_FILE_WRITE) {
        if (Update.write(upload.buf, upload.currentSize) != upload.currentSize) { 
            Update.printError(Serial); 
        }
    } else if (upload.status == UPLOAD_FILE_END) {
        if (Update.end(true)) { 
            Serial.printf("OTA Success: %u bytes\n", upload.totalSize); 
        } else { 
            Update.printError(Serial); 
        }
    }
}

void handleStart() { 
    last_activity_time = millis(); 
    control_source = CTRL_WEB; 
    pref.putInt("ctrl_src", (int)control_source);
    if (web_target_freq < 1.0f) {
        web_target_freq = (locked_panel_freq >= 1.0f) ? locked_panel_freq : max_freq_set;
    }
    manual_override_sel = 0; 
    manual_user_override = (left_timer_sel == 0 && right_timer_sel == 0); 
    uv_hold = false;
    left_run_start_ms = millis();
    right_run_start_ms = millis();
    if (fault_latch) {
        fault_latch = false; overcurrent_fault = false; underload_fault = false; sys_run = false; current_freq = 0.0f; cal_done = false; 
        current_auto_reset_tries = 0; is_auto_recovering = false;
    } else {
        sys_run = true;
    }
    pref.putBool("run", sys_run);
    server.send(200, "text/plain", "OK"); 
}

void handleStop() { 
    last_activity_time = millis(); 
    if (power_source_mode == 1) {
        // โหมดโซลาร์: เปิดตลอด ปิดไม่ได้
        sys_run = true;
        uv_hold = false;
        pref.putBool("run", true);
        server.send(200, "text/plain", "SOLAR_ALWAYS_ON");
        return;
    }
    control_source = CTRL_WEB; 
    manual_override_sel = 0; 
    manual_user_override = true; 
    uv_hold = false;
    sys_run = false; 
    cal_done = false; 
    pref.putBool("run", sys_run);
    server.send(200, "text/plain", "OK"); 
}

void handleToggleDir() {
    last_activity_time = millis();
    if (!reversing_in_progress && sys_run) {
        pending_target_fwd = !target_fwd;
        reversing_in_progress = true; 
    } else if (!sys_run) {
        target_fwd = !target_fwd;
        is_fwd = target_fwd;
        pref.putBool("fwd", target_fwd);
    }
    server.send(200, "text/plain", "OK");
}

void handleSetPowerSource() {
    if(server.hasArg("mode")) {
        int m = server.arg("mode").toInt();
        power_source_mode = (m == 0) ? 0 : 1;
        pref.putInt("p_src", power_source_mode);
        mppt_freq_offset = 0.0f;
        fuzzy_compensation = 0.0f;
        if (power_source_mode == 0) {
            force_panel_sync = true;
        } else {
            sys_run = true;
            uv_hold = false;
            if (manual_override_sel == 2) manual_override_sel = 0;
            pref.putBool("run", true);
        }
        last_activity_time = millis();
    }
    server.send(200, "text/plain", "OK");
}

void handleToggleLed23() {
    enable_led23 = !enable_led23;
    pref.putBool("en_l23", enable_led23);
    if (!enable_led23) digitalWrite(PWM_LED, LOW);
    server.send(200, "text/plain", "OK");
}

void handleToggleLed2() {
    enable_led2 = !enable_led2;
    pref.putBool("en_l2", enable_led2);
    if (!enable_led2) digitalWrite(WIFI_LED, LOW);
    server.send(200, "text/plain", "OK");
}

void handleSetFreq() {
    if(server.hasArg("val")) {
        control_source = CTRL_WEB;
        web_target_freq = server.arg("val").toFloat();
        if (web_target_freq > max_freq_set) web_target_freq = max_freq_set;
        if (web_target_freq < 0.0f) web_target_freq = 0.0f;
        pref.putInt("ctrl_src", (int)control_source);
        pref.putFloat("web_hz", web_target_freq);
        last_activity_time = millis();
    } 
    server.send(200, "text/plain", "OK");
}

void handleClearFault() {
    last_activity_time = millis();
    fault_latch = false; overcurrent_fault = false; underload_fault = false; uv_hold = false; 
    sys_run = (power_source_mode == 1) ? true : false; 
    current_freq = 0.0f; cal_done = false; 
    current_auto_reset_tries = 0; is_auto_recovering = false;
    pref.putBool("run", sys_run);
    server.send(200, "text/plain", "OK");
}

void handleRuntimeData() {
    String t_msg = "";
    uint32_t now = millis();
    
    if (sys_run && (left_timer_sel > 0 || right_timer_sel > 0) && !manual_user_override && !fault_latch) {
        if (is_fwd) {
            uint32_t t_l_ms = parse_timer_to_ms(left_timer_sel);
            if (t_l_ms > 0) {
                uint32_t elapsed = now - left_run_start_ms;
                uint32_t rem_sec = (t_l_ms > elapsed) ? (t_l_ms - elapsed) / 1000 : 0;
                if (left_timer_sel <= 3) {
                    t_msg = "ซ้ายเหลือ: " + String(rem_sec) + " วิ";
                } else {
                    t_msg = "ซ้ายเหลือ: " + String(rem_sec / 3600) + "ชม. " + String((rem_sec % 3600) / 60) + "น. " + String(rem_sec % 60) + "วิ";
                }
            } else {
                t_msg = "หมุนซ้าย (ตามเวลาขวา)";
            }
        } else {
            uint32_t t_r_ms = parse_timer_to_ms(right_timer_sel);
            if (t_r_ms > 0) {
                uint32_t elapsed = now - right_run_start_ms;
                uint32_t rem_sec = (t_r_ms > elapsed) ? (t_r_ms - elapsed) / 1000 : 0;
                if (right_timer_sel <= 3) {
                    t_msg = "ขวาเหลือ: " + String(rem_sec) + " วิ";
                } else {
                    t_msg = "ขวาเหลือ: " + String(rem_sec / 3600) + "ชม. " + String((rem_sec % 3600) / 60) + "น. " + String(rem_sec % 60) + "วิ";
                }
            } else {
                t_msg = "หมุนขวา (ตามเวลาซ้าย)";
            }
        }
    } else {
        if (sys_run && left_timer_sel == 0 && right_timer_sel == 0) {
            t_msg = "ทำงานต่อเนื่อง (โหมดไม่ตั้งเวลา)";
        } else {
            t_msg = sys_run ? "ทำงานต่อเนื่อง (Manual)" : "ระบบหยุดทำงาน";
        }
    }

    String f_msg = "";
    if (fault_latch) {
        if (overcurrent_fault) f_msg = "ระบบตัดการทำงาน: กระแสไฟฟ้าเกินขีดจำกัด";
        else if (underload_fault) f_msg = "ระบบตัดการทำงาน: ไม่พบโหลด/กระแสต่ำกว่ากำหนด";
        else f_msg = "ระบบความปลอดภัยทำงานเพื่อปกป้องเครื่อง";
    }

    float current_target_to_web = (control_source == CTRL_PANEL) ? locked_panel_freq : web_target_freq;
    bool is_waiting_solar = (power_source_mode == 1 && sys_run && !fault_latch && current_freq <= (min_freq_set + 0.2f));

    String json = "{\"freq\":" + String(current_freq, 1) + 
                  ",\"amp\":" + String(motor_current, 2) + 
                  ",\"run\":" + String(sys_run ? "true" : "false") + 
                  ",\"is_fwd\":" + String(is_fwd ? "true" : "false") + 
                  ",\"fault\":" + String(fault_latch ? "true" : "false") + 
                  ",\"is_waiting_solar\":" + String(is_waiting_solar ? "true" : "false") +
                  ",\"ctrl_src\":" + String((int)control_source) +
                  ",\"target_freq\":" + String(current_target_to_web, 1) +
                  ",\"fault_msg\":\"" + f_msg + "\"" +
                  ",\"timer_msg\":\"" + t_msg + "\"" +
                  ",\"en_l23\":" + String(enable_led23 ? "true" : "false") +
                  ",\"en_l2\":" + String(enable_led2 ? "true" : "false") +
                  ",\"src_mode\":" + String(power_source_mode) +
                  ",\"l_tm\":" + String(left_timer_sel) +
                  ",\"r_tm\":" + String(right_timer_sel) +
                  ",\"aoff\":" + String(auto_offset, 1) +
                  ",\"ical\":" + String(current_cal_factor, 2) +
                  ",\"p1\":" + String(current_limit, 1) +
                  ",\"p2\":" + String(underload_enable ? 1 : 0) +
                  ",\"p3\":" + String(underload_time_th) +
                  ",\"p4\":" + String(overcurrent_trip_ms) +
                  ",\"p5\":" + String(ramp_up_time) +
                  ",\"p6\":" + String(ramp_dn_time) +
                  ",\"p7_max\":" + String(max_freq_set, 0) +     
                  ",\"p8_min\":" + String(min_freq_set, 0) +     
                  ",\"vboost\":" + String(v_boost_base, 2) + 
                  ",\"p9\":" + String(load_stabilizer_enable ? 1 : 0) +
                  ",\"p_ovr\":" + String(manual_override_sel) +
                  ",\"p12\":" + String(is_3phase ? 1 : 0) +
                  ",\"p13\":" + String(lcd_saver_enable ? 1 : 0) +
                  ",\"p14\":" + String(system_auto_run_enable ? 1 : 0) +
                  ",\"p16\":" + String(max_auto_reset_count) +
                  ",\"p17\":" + String(auto_reset_delay_sec) +
                  ",\"p_uvrst\":" + String(uv_auto_reset_enable ? 1 : 0) + 
                  ",\"p_solarto\":" + String(solar_wait_timeout) +
                  ",\"vrtk\":" + String(vr_takeover_hz, 1) +
                  ",\"vrcnt\":" + String(vr_confirm_cnt) +
                  ",\"vrdb\":" + String(vr_deadband_hz, 1) +
                  ",\"vcen\":" + String(v_center_offset, 3) +
                  ",\"idz\":" + String(current_deadzone, 2) +
                  ",\"gadcmax\":" + String((int)grid_adc_max) + 
                  ",\"adc310\":" + String((int)adc_at_310v) +
                  ",\"adcmin\":" + String((int)adc_at_min_volt) +
                  ",\"mpptdb\":" + String((int)mppt_deadband_adc) +
                  ",\"mpptst\":" + String(mppt_step_max, 2) + "}";
    server.send(200, "application/json", json);
}

void handleSave() {
    if(server.hasArg("p_src")) {
        power_source_mode = (server.arg("p_src").toInt() == 0) ? 0 : 1;
        pref.putInt("p_src", power_source_mode);
        if (power_source_mode == 1) { sys_run = true; uv_hold = false; pref.putBool("run", true); }
        else { force_panel_sync = true; }
    }
    if(server.hasArg("p1_auto")) { current_limit = -1.0f; } 
    else if(server.hasArg("p1")) { 
        String p1_val = server.arg("p1");
        if(p1_val == "ปิด") current_limit = 0.0f;
        else current_limit = p1_val.toFloat(); 
    }
    pref.putFloat("lim_f", current_limit);

    if(server.hasArg("p_ltm")) { 
        left_timer_sel = server.arg("p_ltm").toInt(); 
        pref.putInt("l_tm", left_timer_sel); 
        left_run_start_ms = millis();
    }
    if(server.hasArg("p_rtm")) { 
        right_timer_sel = server.arg("p_rtm").toInt(); 
        pref.putInt("r_tm", right_timer_sel); 
        right_run_start_ms = millis();
    }
    if(server.hasArg("p_ovr")) { manual_override_sel = server.arg("p_ovr").toInt(); if (power_source_mode == 1 && manual_override_sel == 2) manual_override_sel = 0; pref.putInt("p_ovr", manual_override_sel); }

    if(server.hasArg("p_aoff")) { auto_offset = server.arg("p_aoff").toFloat(); pref.putFloat("a_off", auto_offset); }
    if(server.hasArg("p_ical")) { current_cal_factor = server.arg("p_ical").toFloat(); pref.putFloat("i_cal", current_cal_factor); }
    if(server.hasArg("p2"))  { underload_enable = (server.arg("p2").toInt() == 1); pref.putBool("uden", underload_enable); }
    if(server.hasArg("p3"))  { underload_time_th = server.arg("p3").toInt(); pref.putInt("ud_t", underload_time_th); }
    if(server.hasArg("p4"))  { overcurrent_trip_ms = server.arg("p4").toInt(); pref.putInt("oc_tr", overcurrent_trip_ms); }
    if(server.hasArg("p5"))  { ramp_up_time = server.arg("p5").toInt(); pref.putInt("r_up", ramp_up_time); }
    if(server.hasArg("p6"))  { ramp_dn_time = server.arg("p6").toInt(); pref.putInt("r_dn", ramp_dn_time); }
    if(server.hasArg("p7"))  { max_freq_set = server.arg("p7").toFloat(); }
    if(server.hasArg("p8"))  { min_freq_set = server.arg("p8").toFloat(); }
    if(min_freq_set < 1.0f) min_freq_set = 1.0f;
    if(min_freq_set > max_freq_set) min_freq_set = max_freq_set;
    pref.putFloat("max_f", max_freq_set);
    pref.putFloat("min_f", min_freq_set);
    if(server.hasArg("p_vboost")) { v_boost_base = server.arg("p_vboost").toFloat(); pref.putFloat("v_bst", v_boost_base); }
    if(server.hasArg("p9"))  { load_stabilizer_enable = (server.arg("p9").toInt() == 1); pref.putBool("lsten", load_stabilizer_enable); }
    if(server.hasArg("p12")) { is_3phase = (server.arg("p12").toInt() == 1); pref.putBool("p3", is_3phase); }
    if(server.hasArg("p13")) { lcd_saver_enable = (server.arg("p13").toInt() == 1); pref.putBool("scrsen", lcd_saver_enable); }
    if(server.hasArg("p16")) { max_auto_reset_count = server.arg("p16").toInt(); pref.putInt("max_rst", max_auto_reset_count); }
    if(server.hasArg("p17")) { auto_reset_delay_sec = server.arg("p17").toInt(); pref.putInt("rst_tim", auto_reset_delay_sec); }
    if(server.hasArg("p_uvrst")) { uv_auto_reset_enable = (server.arg("p_uvrst").toInt() == 1); pref.putBool("uv_rst", uv_auto_reset_enable); }
    if(server.hasArg("p_solarto")) { 
        String sto_val = server.arg("p_solarto");
        solar_wait_timeout = (sto_val == "ปิด") ? 0 : sto_val.toInt();
        pref.putInt("solarto", solar_wait_timeout); 
    }
    if(server.hasArg("p14")) { 
        system_auto_run_enable = (server.arg("p14").toInt() == 1); 
        pref.putBool("auto_r", system_auto_run_enable); 
    }

    // บันทึกพารามิเตอร์จูนละเอียดลง Flash Memory
    if(server.hasArg("p_vrtk"))   { vr_takeover_hz = constrain(server.arg("p_vrtk").toFloat(), 0.5f, 10.0f); pref.putFloat("vr_tk", vr_takeover_hz); }
    if(server.hasArg("p_vrcnt"))  { vr_confirm_cnt = constrain(server.arg("p_vrcnt").toInt(), 1, 25); pref.putInt("vr_cnt", vr_confirm_cnt); }
    if(server.hasArg("p_vrdb"))   { vr_deadband_hz = constrain(server.arg("p_vrdb").toFloat(), 0.1f, 2.0f); pref.putFloat("vr_db", vr_deadband_hz); }
    if(server.hasArg("p_vcen"))   { v_center_offset = constrain(server.arg("p_vcen").toFloat(), 1.500f, 1.750f); pref.putFloat("v_cen", v_center_offset); }
    if(server.hasArg("p_idz"))    { current_deadzone = constrain(server.arg("p_idz").toFloat(), 0.00f, 0.50f); pref.putFloat("i_dz", current_deadzone); }
    if(server.hasArg("p_gadcmax")) { grid_adc_max = constrain(server.arg("p_gadcmax").toFloat(), 2000.0f, 4095.0f); pref.putFloat("g_adcmax", grid_adc_max); }
    if(server.hasArg("p_adc310")) { adc_at_310v = constrain(server.arg("p_adc310").toFloat(), 1500.0f, 3500.0f); pref.putFloat("adc_310", adc_at_310v); }
    if(server.hasArg("p_adcmin")) { adc_at_min_volt = constrain(server.arg("p_adcmin").toFloat(), 100.0f, 1500.0f); pref.putFloat("adc_min", adc_at_min_volt); }
    if(server.hasArg("p_mpptdb")) { mppt_deadband_adc = constrain(server.arg("p_mpptdb").toFloat(), 5.0f, 100.0f); pref.putFloat("mppt_db", mppt_deadband_adc); }
    if(server.hasArg("p_mpptst")) { mppt_step_max = constrain(server.arg("p_mpptst").toFloat(), 0.10f, 3.00f); pref.putFloat("mppt_st", mppt_step_max); }

    if(server.hasArg("p15") && server.arg("p15").toInt() == 1) {
        pref.clear();
        if (has_oled) { display.clearDisplay(); display.setCursor(0, 0); display.print("RESET FACTORY..."); display.display(); }
        delay(2000); ESP.restart();
    }
    
    manual_user_override = false; 
    cal_done = false; 
    server.send(200, "text/plain", "OK");
}

inline float fast_sin(float a) { 
    while (a < 0.0f) a += TWO_PI;
    while (a >= TWO_PI) a -= TWO_PI;
    return sin_table[(int)(a * (TABLE_SIZE / TWO_PI)) & (TABLE_SIZE - 1)]; 
}

inline void set_pwm(int t, float duty) { 
    if (duty > 98.0f) duty = 98.0f; 
    if (duty < 2.0f) duty = 2.0f; 
    mcpwm_set_duty(MCPWM_UNIT_0, (mcpwm_timer_t)t, MCPWM_OPR_A, duty); 
    mcpwm_set_duty_type(MCPWM_UNIT_0, (mcpwm_timer_t)t, MCPWM_OPR_A, MCPWM_DUTY_MODE_0); 
}

void IRAM_ATTR onTimer(void *arg) {
    portENTER_CRITICAL_ISR(&timerMux);
    float local_freq = current_freq;
    bool local_sys_run = sys_run;
    bool local_fault = fault_latch;
    bool local_uv_hold = uv_hold;
    bool local_3phase = is_3phase;
    bool local_fwd = is_fwd;
    float local_curr = smoothed_isr_current;
    portEXIT_CRITICAL_ISR(&timerMux);

    static uint8_t fault_counter = 0;
    bool hw_fault_active = (millis() > 2000UL) && (digitalRead(FAULT_PIN) == LOW);
    if (hw_fault_active || overcurrent_fault || underload_fault) { 
        fault_counter++; 
        if (fault_counter >= 20) { fault_latch = true; } 
    } else { 
        fault_counter = 0; 
    }

    if (local_freq <= 0.1f || local_fault || local_uv_hold) {
        for (int i = 0; i < 3; i++) mcpwm_set_signal_low(MCPWM_UNIT_0, (mcpwm_timer_t)i, MCPWM_OPR_A);
        return;
    }

    float active_freq = local_freq;
    float active_v_boost = v_boost_base;

    if (power_source_mode == 1) {
        active_v_boost = v_boost_base * (1.0f - (local_curr / 10.0f));
        if (active_v_boost < 0.02f) active_v_boost = 0.02f;

        if (load_stabilizer_enable && active_freq > min_freq_set && local_sys_run && !local_fault) {
            active_freq += (local_curr * 0.05f);      
            active_v_boost += (local_curr * 0.0015f); 
        }
    }

    if (active_freq > max_freq_set) active_freq = max_freq_set;

    phase_acc += active_freq * TWO_PI * DT; 
    if (phase_acc >= TWO_PI) phase_acc -= TWO_PI;

    float v_ratio = (active_freq / max_freq_set) + active_v_boost; 
    if (v_ratio > 1.0f) v_ratio = 1.0f;

    if (local_3phase) {
        float angle_shift = local_fwd ? 2.094395f : -2.094395f;
        float sA = fast_sin(phase_acc);
        float sB = fast_sin(phase_acc - angle_shift);
        float sC = fast_sin(phase_acc + angle_shift);

        float v_min = min(min(sA, sB), sC);
        float v_max = max(max(sA, sB), sC);
        float v_offset = -0.5f * (v_min + v_max);

        float vA = (sA + v_offset) * v_ratio;
        float vB = (sB + v_offset) * v_ratio;
        float vC = (sC + v_offset) * v_ratio;

        set_pwm(0, (vA * 0.5f + 0.5f) * 100.0f);
        set_pwm(1, (vB * 0.5f + 0.5f) * 100.0f);
        set_pwm(2, (vC * 0.5f + 0.5f) * 100.0f);
    } else {
        float quad_shift = local_fwd ? 1.570796f : -1.570796f;
        float sA = fast_sin(phase_acc);
        float sB = fast_sin(phase_acc - quad_shift);

        set_pwm(0, (sA * v_ratio * 0.45f + 0.5f) * 100.0f);                      
        set_pwm(1, (sB * v_ratio * 0.35f + 0.5f) * 100.0f);           
        set_pwm(2, 50.0f);                                              
    }
}

void taskControl(void *pv) {
    esp_task_wdt_add(NULL); 
    static float filtered_adc_vr = -1.0f; 
    static float filtered_dc_bus = -1.0f;
    static int vr_move_confirm_ticks = 0;
    static bool blink = false; 
    static uint32_t last_blink = 0;
    static uint32_t last_pwm_led_toggle = 0; 
    static bool pwm_led_state = false;
    
    static uint32_t btn_run_press_time = 0; 
    static bool btn_run_pressed = false;
    static bool btn_run_long_handled = false;

    static uint32_t btn_multi_press_time = 0; 
    static bool btn_multi_pressed = false;
    static bool btn_multi_long_handled = false;

    static uint32_t underload_start_time = 0; 
    static bool underload_timing = false;
    static uint32_t overcurrent_start_time = 0; 
    static bool overcurrent_timing = false;
    static float last_target_freq_check = 0.0f;
    static uint32_t stable_start_ms = 0;
    static uint32_t stable_run_start_ms = 0;
    static uint32_t waiting_solar_start_ms = 0;

    for (;;) {
        esp_task_wdt_reset(); 
        uint32_t now = millis();
        
        // 1. อ่านและกรองกระแสไฟฟ้า (ใช้ค่า v_center_offset และ current_deadzone ที่จูนได้)
        float sens_div = 0.066f * (v_center_offset / 2.50f);
        float sum_voltage_dist = 0.0f; 
        int sample_count = 8; 
        for(int i = 0; i < sample_count; i++) {
            int raw_i = analogRead(CURRENT_PIN);
            float v_i = (raw_i / ADC_RESOLUTION) * V_REF;
            sum_voltage_dist += fabsf(v_i - v_center_offset); 
        }
        float avg_voltage_dist = sum_voltage_dist / (float)sample_count;
        float rms_current = (avg_voltage_dist / sens_div) * 0.450f; 
        if (rms_current > current_deadzone) rms_current -= current_deadzone; else rms_current = 0.0f;
        
        float dynamic_current_read = (motor_current * 0.88f) + (rms_current * 0.12f);

        if (current_limit == 0.0f || !sys_run || current_freq <= 0.2f) { 
            motor_current = 0.0f; 
            cal_done = false; 
        } else { 
            motor_current = dynamic_current_read * current_cal_factor; 
        }

        float next_isr_curr = (smoothed_isr_current * 0.95f) + (motor_current * 0.05f);
        portENTER_CRITICAL(&timerMux);
        smoothed_isr_current = next_isr_curr;
        portEXIT_CRITICAL(&timerMux);

        // 2. อ่านค่า VR หน้าตู้ + ระบบยืนยันการหมุนจริงป้องกัน EMI แย่งสิทธิ์
        int raw_adc_vr = analogRead(VR_PIN);
        if (filtered_adc_vr < 0.0f) filtered_adc_vr = raw_adc_vr;
        else filtered_adc_vr = (filtered_adc_vr * 0.88f) + (raw_adc_vr * 0.12f); 
        
        float adc_clean = filtered_adc_vr;
        if (adc_clean < 80.0f) adc_clean = 0.0f;

        float g_max = (grid_adc_max >= 2000.0f) ? grid_adc_max : 3480.0f;
        float panel_pot_freq = (adc_clean / g_max) * max_freq_set;
        if (panel_pot_freq > max_freq_set) panel_pot_freq = max_freq_set;
        if (panel_pot_freq < 0.50f) panel_pot_freq = 0.0f;

        if (power_source_mode == 0) {
            // โหมดไฟบ้าน: ขา 34 เป็น VR หน้าตู้
            if (last_panel_vr_raw < 0.0f) {
                last_panel_vr_raw = panel_pot_freq;
                locked_panel_freq = panel_pot_freq;
                if (web_target_freq == 50.0f && panel_pot_freq > 1.0f) web_target_freq = panel_pot_freq;
            } else if (control_source == CTRL_WEB) {
                // เมื่อเว็บถือสิทธิ์อยู่ ต้องบิด VR เกิน vr_takeover_hz ต่อเนื่องครบ vr_confirm_cnt รอบถึงจะดึงสิทธิ์กลับ
                if (fabsf(panel_pot_freq - last_panel_vr_raw) > vr_takeover_hz) {
                    vr_move_confirm_ticks++;
                    if (vr_move_confirm_ticks >= vr_confirm_cnt) {
                        control_source = CTRL_PANEL;
                        pref.putInt("ctrl_src", (int)control_source);
                        locked_panel_freq = panel_pot_freq;
                        last_panel_vr_raw = panel_pot_freq;
                        vr_move_confirm_ticks = 0;
                        last_activity_time = now;
                    }
                } else {
                    vr_move_confirm_ticks = 0;
                }
            } else {
                // โหมด PANEL อยู่แล้ว ขยับละเอียดตาม vr_deadband_hz
                vr_move_confirm_ticks = 0;
                if (fabsf(panel_pot_freq - locked_panel_freq) > vr_deadband_hz) {
                    locked_panel_freq = panel_pot_freq;
                    last_panel_vr_raw = panel_pot_freq;
                }
            }
        } else {
            // โหมดโซลาร์เซลล์: ยกเลิกการจำค่า VR (ขา 34 ใช้เป็น DC Bus เต็มตัว)
            vr_move_confirm_ticks = 0;
            last_panel_vr_raw = -1.0f;
        }

        if (force_panel_sync) {
            locked_panel_freq = panel_pot_freq;
            last_panel_vr_raw = panel_pot_freq;
            vr_move_confirm_ticks = 0;
            force_panel_sync = false;
        }

        float vr_target = 0.0f;
        if (control_source == CTRL_PANEL) {
            vr_target = sys_run ? locked_panel_freq : 0.0f;
        } else {
            vr_target = sys_run ? web_target_freq : 0.0f;
            if (vr_target > max_freq_set) vr_target = max_freq_set;
        }
        float goal = 0.0f;

        // 2.5 จัดการตัวตั้งเวลาหมุนซ้าย-ขวาใน taskControl (ทำงานต่อเนื่องแม้ไม่ได้เปิดหน้าเว็บ)
        if (sys_run && (left_timer_sel > 0 || right_timer_sel > 0) && !manual_user_override && !fault_latch && !uv_hold && !reversing_in_progress) {
            if (is_fwd) {
                uint32_t t_l_ms = parse_timer_to_ms(left_timer_sel);
                if (t_l_ms > 0 && (now - left_run_start_ms >= t_l_ms)) {
                    uint32_t t_r_ms = parse_timer_to_ms(right_timer_sel);
                    if (t_r_ms > 0) {
                        pending_target_fwd = false;
                        reversing_in_progress = true;
                    } else if (power_source_mode == 0) {
                        sys_run = false;
                        pref.putBool("run", sys_run);
                    }
                    left_run_start_ms = now;
                    right_run_start_ms = now;
                }
            } else {
                uint32_t t_r_ms = parse_timer_to_ms(right_timer_sel);
                if (t_r_ms > 0 && (now - right_run_start_ms >= t_r_ms)) {
                    uint32_t t_l_ms = parse_timer_to_ms(left_timer_sel);
                    if (t_l_ms > 0) {
                        pending_target_fwd = true;
                        reversing_in_progress = true;
                    } else if (power_source_mode == 0) {
                        sys_run = false;
                        pref.putBool("run", sys_run);
                    }
                    left_run_start_ms = now;
                    right_run_start_ms = now;
                }
            }
        }

        if (reversing_in_progress) {
            vr_target = 0.0f;
            if (current_freq <= 0.2f) {
                is_fwd = pending_target_fwd;
                target_fwd = pending_target_fwd;
                pref.putBool("fwd", target_fwd);
                reversing_in_progress = false;
                left_run_start_ms = now;
                right_run_start_ms = now;
            }
        }

        // 3. คำนวณความถี่เป้าหมาย (Grid Mode vs Solar MPPT Mode)
        if (reversing_in_progress) {
            // ระหว่างสลับทางหมุน: บังคับลดความถี่ลง 0 ทั้งโหมด Grid และ Solar จนมอเตอร์หยุดสนิทก่อนกลับเฟส
            goal = 0.0f;
            waiting_solar_start_ms = 0;
        } else if (sys_run && !fault_latch && !uv_hold) {
            if (power_source_mode == 0) {
                goal = vr_target;
                if (goal > max_freq_set) goal = max_freq_set;
                waiting_solar_start_ms = 0;
            } 
            else {
                if (filtered_dc_bus < 0.0f) filtered_dc_bus = filtered_adc_vr;
                else filtered_dc_bus = (filtered_dc_bus * 0.94f) + (filtered_adc_vr * 0.06f);

                float dc_bus_base_freq = 0.0f;
                float adc_span = adc_at_310v - adc_at_min_volt;
                if (adc_span < 100.0f) adc_span = 100.0f;

                if (filtered_dc_bus >= adc_at_310v) {
                    dc_bus_base_freq = max_freq_set; 
                } else if (filtered_dc_bus <= adc_at_min_volt) {
                    dc_bus_base_freq = 0.0f; 
                } else {
                    dc_bus_base_freq = ((filtered_dc_bus - adc_at_min_volt) / adc_span) * max_freq_set;
                }

                // โหมดโซลาร์เซลล์: ไม่ล็อกเพดานตาม VR/Web ให้ MPPT ปรับอิสระเต็มช่วง min_freq_set .. max_freq_set ตาม DC Bus
                float active_ceiling = max_freq_set;

                float ff_compensation = 0.0f;
                float v_error_instant = filtered_dc_bus - adc_at_310v;
                if (v_error_instant < -80.0f) {
                    ff_compensation = (v_error_instant + 80.0f) * 0.025f; 
                }

                if (now - last_mppt_tick >= 250) {
                    if (last_dc_voltage <= 0.0f) last_dc_voltage = filtered_dc_bus;
                    float delta_v = filtered_dc_bus - last_dc_voltage;
                    
                    if (fabsf(delta_v) > mppt_deadband_adc) {
                        float adaptive_step = fabsf(delta_v) * 0.015f;
                        if (adaptive_step > mppt_step_max) adaptive_step = mppt_step_max;   
                        if (adaptive_step < 0.05f)         adaptive_step = 0.05f;  

                        if (delta_v > mppt_deadband_adc) {
                            mppt_freq_offset += adaptive_step;            
                        } else if (delta_v < -mppt_deadband_adc) {
                            mppt_freq_offset -= (adaptive_step * 1.3f);   
                        }
                        if (mppt_freq_offset > 10.0f)  mppt_freq_offset = 10.0f;
                        if (mppt_freq_offset < -15.0f) mppt_freq_offset = -15.0f;
                    }

                    float voltage_error = filtered_dc_bus - adc_at_310v;   
                    float delta_error = voltage_error - last_voltage_error;
                    fuzzy_compensation = computeFuzzyCompensation(voltage_error, delta_error);

                    last_dc_voltage = filtered_dc_bus;
                    last_voltage_error = voltage_error;
                    last_mppt_tick = now;
                }

                float pv_final_target = dc_bus_base_freq + mppt_freq_offset + fuzzy_compensation + ff_compensation;
                if (pv_final_target > active_ceiling) pv_final_target = active_ceiling;

                if (pv_final_target > min_freq_set) {
                    goal = pv_final_target;
                    if (goal > max_freq_set) goal = max_freq_set;
                    waiting_solar_start_ms = 0; 
                } else {
                    // ช่วงที่แรงดัน/ความถี่ยังไม่หลุดความถี่ต่ำสุด (min_freq_set): ค้างเปิดยาวที่ min_freq_set แทนการลง 0
                    goal = min_freq_set;
                    if (solar_wait_timeout > 0) {
                        if (waiting_solar_start_ms == 0) {
                            waiting_solar_start_ms = now;
                        } else if (now - waiting_solar_start_ms >= (uint32_t)(solar_wait_timeout * 1000UL)) {
                            // รีเซ็ตค่าชดเชย MPPT แทนการรีบูตบอร์ด เพื่อไม่ให้ Wi-Fi หลุดและถนอม Flash
                            mppt_freq_offset = 0.0f;
                            fuzzy_compensation = 0.0f;
                            waiting_solar_start_ms = now;
                        }
                    } else {
                        waiting_solar_start_ms = 0;
                    }
                }
            }
        } else {
            waiting_solar_start_ms = 0;
            goal = 0.0f;
        }

        // 4. ระบบป้องกัน Undervoltage / Overcurrent / Underload
        float active_max_limit = (current_limit > 0.0f) ? current_limit : 5.0f;
        if (power_source_mode == 1 && current_limit == -1.0f) { 
            if (fabsf(goal - last_target_freq_check) > 0.5f) { 
                cal_done = false; 
                last_target_freq_check = goal; 
                stable_start_ms = now; 
            } 
            else if (!cal_done && (fabsf(current_freq - goal) < 0.2f) && (current_freq > (min_freq_set + 5.0f))) {
                if (now - stable_start_ms > 3000) {
                    if (motor_current > 0.3f) { 
                        motor_rated_current = (motor_current / (current_freq / max_freq_set)); 
                        cal_done = true; 
                    }
                }
            }
            if (cal_done) {
                float dynamic_limit = (current_freq / max_freq_set) * motor_rated_current + auto_offset;
                if (dynamic_limit < 0.1f) dynamic_limit = 0.1f; 
                if (dynamic_limit < active_max_limit) active_max_limit = dynamic_limit;
            }
        }

        // โหมดโซลาร์เปิดค้างยาวที่ Min Hz: ไม่ตัด uv_hold ลง 0 Hz
        uv_hold = false;

        if (sys_run && current_freq > 0.5f && !fault_latch && current_limit != 0.0f) {
            if (motor_current > active_max_limit) { 
                if (!overcurrent_timing) { 
                    overcurrent_timing = true; 
                    overcurrent_start_time = now; 
                }
                else if (now - overcurrent_start_time >= (uint32_t)overcurrent_trip_ms) { 
                    overcurrent_fault = true; 
                    fault_latch = true; 
                    fault_occurred_ms = now;
                }
            } else { 
                overcurrent_timing = false; 
            }
        } else { 
            overcurrent_timing = false; 
        }

        if (underload_enable && sys_run && !fault_latch && (current_freq > (min_freq_set + 5.0f)) && (motor_current < 0.40f) && current_limit != 0.0f) {
            if (!underload_timing) { underload_timing = true; underload_start_time = now; } 
            else if (now - underload_start_time >= (uint32_t)(underload_time_th * 1000)) { 
                underload_fault = true; fault_latch = true; fault_occurred_ms = now;
            } 
        } else { underload_timing = false; }

        if (uv_hold && !fault_latch) {
            // แดดอ่อน: หยุดจ่าย Gate รอแรงดันกลับมาโดยไม่นับเป็น Fault และไม่รีบูตบอร์ด
            digitalWrite(GATE_PIN, HIGH);
            for (int i = 0; i < 3; i++) mcpwm_set_signal_low(MCPWM_UNIT_0, (mcpwm_timer_t)i, MCPWM_OPR_A);
            portENTER_CRITICAL(&timerMux);
            current_freq = 0.0f;
            portEXIT_CRITICAL(&timerMux);
        } else if (fault_latch) {
            digitalWrite(GATE_PIN, HIGH);
            for (int i = 0; i < 3; i++) mcpwm_set_signal_low(MCPWM_UNIT_0, (mcpwm_timer_t)i, MCPWM_OPR_A);

            if (!is_auto_recovering) {
                is_auto_recovering = true;
                fault_occurred_ms = now;
            } else {
                if (now - fault_occurred_ms >= (uint32_t)(auto_reset_delay_sec * 1000UL)) {
                    current_auto_reset_tries++;
                    if (current_auto_reset_tries > max_auto_reset_count) {
                        if (has_oled) { display.clearDisplay(); display.setCursor(0, 0); display.print("RESTART SYSTEM.."); display.display(); }
                        delay(1000);
                        ESP.restart(); 
                    }
                    fault_latch = false;
                    overcurrent_fault = false;
                    underload_fault = false;
                    uv_hold = false;
                    portENTER_CRITICAL(&timerMux);
                    current_freq = 0.0f;
                    phase_acc = 0;
                    portEXIT_CRITICAL(&timerMux);
                    cal_done = false;
                    sys_run = true;
                    left_run_start_ms = now;
                    right_run_start_ms = now;
                    pref.putBool("run", sys_run);
                    is_auto_recovering = false;
                }
            }
        } else {
            if (sys_run && current_freq > (min_freq_set + 2.0f)) {
                if (now - stable_run_start_ms > 15000UL) {
                    current_auto_reset_tries = 0;
                    is_auto_recovering = false;
                }
            } else {
                stable_run_start_ms = now;
            }
        }
        
        if (power_source_mode == 1) {
            if (!sys_run) { sys_run = true; left_run_start_ms = now; right_run_start_ms = now; }
        } else {
            if (manual_override_sel == 1) { 
                if (!sys_run) { sys_run = true; left_run_start_ms = now; right_run_start_ms = now; pref.putBool("run", sys_run); }
            } else if (manual_override_sel == 2) { 
                if (sys_run) { sys_run = false; pref.putBool("run", sys_run); }
            }
        }

        bool actual_running = (current_freq > 0.1f && !fault_latch && !uv_hold);
        digitalWrite(GATE_PIN, actual_running ? LOW : HIGH);

        bool is_system_fault = fault_latch || overcurrent_fault || underload_fault;
        updateOnboardLED(now, is_system_fault);

        if (fault_latch) { 
            if (enable_led23) digitalWrite(PWM_LED, HIGH); 
        } 
        else if (actual_running) { 
            uint32_t blink_interval = (current_freq > 0.5f) ? (uint32_t)(500.0f / (current_freq / 5.0f)) : 500;
            if (blink_interval < 20) blink_interval = 20; 

            if (now - last_pwm_led_toggle >= blink_interval) { 
                pwm_led_state = !pwm_led_state; 
                if (enable_led23) digitalWrite(PWM_LED, pwm_led_state); 
                else digitalWrite(PWM_LED, LOW);
                last_pwm_led_toggle = now; 
            } 
        } 
        else { 
            pwm_led_state = false; 
            digitalWrite(PWM_LED, LOW); 
        }

        // 5. Ramp Up / Ramp Down ความถี่
        static uint32_t last_ramp_time_ms = millis();
        uint32_t current_ramp_time_ms = millis();
        float delta_t = (current_ramp_time_ms - last_ramp_time_ms) / 1000.0f;
        last_ramp_time_ms = current_ramp_time_ms;
        if (delta_t > 0.1f) delta_t = 0.02f;
        if (delta_t <= 0.001f) delta_t = 0.001f;

        float step_up = 0.0f;
        float step_dn = 0.0f;

        if (power_source_mode == 0) {
            float rate_up = (ramp_up_time > 0) ? (max_freq_set / (float)ramp_up_time) : (max_freq_set * 10.0f);
            float rate_dn = (ramp_dn_time > 0) ? (max_freq_set / (float)ramp_dn_time) : (max_freq_set * 10.0f);
            step_up = rate_up * delta_t;
            step_dn = rate_dn * delta_t;
        } 
        else {
            step_up = (max_freq_set / 2.0f) * delta_t; 
            step_dn = (max_freq_set / 1.5f) * delta_t; 
        }

        portENTER_CRITICAL(&timerMux);
        if (current_freq < goal) { 
            current_freq += step_up; 
            if (current_freq > goal) current_freq = goal; 
        } 
        else if (current_freq > goal) { 
            current_freq -= step_dn; 
            if (current_freq < goal) current_freq = goal; 
        }
        portEXIT_CRITICAL(&timerMux);

        // 6. จัดการปุ่มกด 2 ปุ่ม (BTN_RUN ขา 18 และ BTN_MULTI ขา 19)
        bool current_raw_run   = (digitalRead(BTN_RUN) == LOW); 
        bool current_raw_multi = (digitalRead(BTN_MULTI) == LOW);

        if (current_mode == MODE_NORMAL) {
            if (current_raw_run) {
                if (!btn_run_pressed) {
                    btn_run_pressed = true; 
                    btn_run_long_handled = false;
                    btn_run_press_time = now; 
                    last_activity_time = now;
                    if(has_oled && !lcd_power){ display.ssd1306_command(SSD1306_DISPLAYON); lcd_power = true; }
                } else if (!btn_run_long_handled && (now - btn_run_press_time >= SETUP_MODE_THRESHOLD)) {
                    btn_run_long_handled = true;
                    current_mode = MODE_SETUP; 
                    setup_page = 0; 
                    is_editing = false;
                    temp_power_source_mode = power_source_mode;
                    temp_limit = current_limit; 
                    temp_underload_en = underload_enable; 
                    temp_ramp_up = ramp_up_time; 
                    temp_ramp_dn = ramp_dn_time; 
                    temp_max_freq = max_freq_set; 
                    temp_min_freq = min_freq_set;
                    temp_is_3phase = is_3phase;
                }
            } else if (btn_run_pressed) {
                uint32_t dur = now - btn_run_press_time;
                if (!btn_run_long_handled && dur >= DEBOUNCE_DELAY_MS) {
                    control_source = CTRL_PANEL; 
                    pref.putInt("ctrl_src", (int)control_source);
                    force_panel_sync = true;
                    manual_override_sel = 0; 
                    manual_user_override = (left_timer_sel == 0 && right_timer_sel == 0); 
                    uv_hold = false;
                    left_run_start_ms = now;
                    right_run_start_ms = now;
                    if(fault_latch) { 
                        fault_latch = false; overcurrent_fault = false; underload_fault = false; 
                        sys_run = (power_source_mode == 1) ? true : false; cal_done = false; 
                        current_auto_reset_tries = 0; is_auto_recovering = false;
                    } else if (power_source_mode == 1) { 
                        sys_run = true; 
                    } else {
                        sys_run = !sys_run; 
                        if(!sys_run) cal_done = false; 
                    }
                    pref.putBool("run", sys_run);
                }
                btn_run_pressed = false;
                btn_run_long_handled = false;
            }

            if (current_raw_multi) {
                if (!btn_multi_pressed) { 
                    btn_multi_pressed = true; 
                    btn_multi_long_handled = false;
                    btn_multi_press_time = now; 
                    last_activity_time = now; 
                    if(has_oled && !lcd_power){ display.ssd1306_command(SSD1306_DISPLAYON); lcd_power = true; } 
                } else if (!btn_multi_long_handled && (now - btn_multi_press_time >= HOLD_TIME_THRESHOLD)) {
                    btn_multi_long_handled = true;
                    is_3phase = !is_3phase;
                    pref.putBool("p3", is_3phase);
                }
            } else if (btn_multi_pressed) {
                uint32_t press_duration = now - btn_multi_press_time;
                if (!btn_multi_long_handled && press_duration >= 20UL) { 
                    if (sys_run && current_freq > 0.2f) {
                        pending_target_fwd = reversing_in_progress ? !pending_target_fwd : !target_fwd;
                        reversing_in_progress = true;
                    } else {
                        target_fwd = !target_fwd;
                        is_fwd = target_fwd;
                        reversing_in_progress = false;
                        pref.putBool("fwd", target_fwd);
                    }
                }
                btn_multi_pressed = false;
                btn_multi_long_handled = false;
            }

        } else if (current_mode == MODE_SETUP) {
            if (current_raw_run) {
                if (!btn_run_pressed) { 
                    btn_run_pressed = true; 
                    btn_run_long_handled = false;
                    btn_run_press_time = now; 
                    last_activity_time = now;
                } else if (!btn_run_long_handled && (now - btn_run_press_time >= HOLD_TIME_THRESHOLD)) {
                    btn_run_long_handled = true;
                    if (power_source_mode != temp_power_source_mode) {
                        power_source_mode = temp_power_source_mode;
                        pref.putInt("p_src", power_source_mode);
                        mppt_freq_offset = 0.0f;
                        fuzzy_compensation = 0.0f;
                        if (power_source_mode == 1) {
                            sys_run = true;
                            uv_hold = false;
                            if (manual_override_sel == 2) manual_override_sel = 0;
                            pref.putBool("run", true);
                        } else {
                            force_panel_sync = true;
                        }
                    }
                    current_limit = temp_limit; pref.putFloat("lim_f", current_limit);
                    underload_enable = temp_underload_en; pref.putBool("uden", underload_enable);
                    ramp_up_time = temp_ramp_up; pref.putInt("r_up", ramp_up_time);
                    ramp_dn_time = temp_ramp_dn; pref.putInt("r_dn", ramp_dn_time);
                    if (temp_min_freq > temp_max_freq) temp_min_freq = temp_max_freq;
                    max_freq_set = temp_max_freq; pref.putFloat("max_f", max_freq_set);
                    min_freq_set = temp_min_freq; pref.putFloat("min_f", min_freq_set);
                    is_3phase = temp_is_3phase; pref.putBool("p3", is_3phase);
                    current_mode = MODE_NORMAL; 
                    is_editing = false; 
                    cal_done = false;
                }
            } else if (btn_run_pressed) { 
                uint32_t press_dur = now - btn_run_press_time; 
                if (!btn_run_long_handled && press_dur >= DEBOUNCE_DELAY_MS) { 
                    is_editing = !is_editing; 
                } 
                btn_run_pressed = false; 
                btn_run_long_handled = false;
            }

            if (current_raw_multi) {
                if (!btn_multi_pressed) {
                    btn_multi_pressed = true;
                    btn_multi_press_time = now;
                    last_activity_time = now;
                }
            } else if (btn_multi_pressed) {
                uint32_t press_dur = now - btn_multi_press_time;
                if (press_dur >= DEBOUNCE_DELAY_MS) {
                    if (!is_editing) {
                        setup_page = (setup_page + 1) % SETUP_PAGE_COUNT;
                    } else {
                        if (setup_page == 0) {
                            temp_power_source_mode = (temp_power_source_mode == 0) ? 1 : 0;
                        } else if (setup_page == 1) {
                            temp_max_freq += 5.0f;
                            if (temp_max_freq > 70.0f) temp_max_freq = 25.0f;
                        } else if (setup_page == 2) {
                            temp_min_freq += 5.0f;
                            if (temp_min_freq > 45.0f) temp_min_freq = 5.0f;
                        } else if (setup_page == 3) {
                            temp_ramp_up += 1;
                            if (temp_ramp_up > 15) temp_ramp_up = 1;
                        } else if (setup_page == 4) {
                            temp_ramp_dn += 1;
                            if (temp_ramp_dn > 15) temp_ramp_dn = 1;
                        } else if (setup_page == 5) {
                            if (temp_limit < 0.0f) temp_limit = 1.0f;
                            else {
                                temp_limit += 0.5f;
                                if (temp_limit > 10.0f) temp_limit = -1.0f;
                            }
                        } else if (setup_page == 6) {
                            temp_underload_en = !temp_underload_en;
                        } else if (setup_page == 7) {
                            temp_is_3phase = !temp_is_3phase;
                        }
                    }
                }
                btn_multi_pressed = false;
            }
        }

        // 7. การแสดงผลบนจอ OLED
        if (now - last_blink > 500) { blink = !blink; last_blink = now; }
        
        if (has_oled && lcd_saver_enable && (now - last_activity_time > LCD_TIMEOUT)) { 
            lcd_power = false; uint32_t ms_since_beacon = now - last_beacon_time;
            if (ms_since_beacon >= BEACON_INTERVAL) { display.ssd1306_command(SSD1306_DISPLAYON); if (ms_since_beacon >= (BEACON_INTERVAL + BEACON_DURATION)) { display.ssd1306_command(SSD1306_DISPLAYOFF); last_beacon_time = now; } } else { display.ssd1306_command(SSD1306_DISPLAYOFF); }
        } else if (has_oled) { if (!lcd_power) { display.ssd1306_command(SSD1306_DISPLAYON); lcd_power = true; } last_beacon_time = now; }
        
        if (has_oled && (lcd_power || (now - last_beacon_time > BEACON_INTERVAL))) {
            display.clearDisplay();
            display.setTextColor(SSD1306_WHITE);

            if (current_mode == MODE_NORMAL) {
                display.setTextSize(1);
                display.setCursor(0, 0);
                display.print(power_source_mode == 0 ? "GRID" : "SOLAR");
                display.setCursor(45, 0);
                display.print(is_3phase ? "[3P]" : "[1P]");
                display.setCursor(82, 0);
                display.print(control_source == CTRL_PANEL ? "PANEL" : "WEB");

                display.setTextSize(2);
                display.setCursor(0, 16);
                display.printf("%4.1f Hz", current_freq);

                display.setTextSize(1);
                display.setCursor(0, 36);
                display.printf("I:%4.1fA | %s | T:%2.0f", motor_current, is_fwd ? "FWD" : "REV", (control_source == CTRL_PANEL) ? locked_panel_freq : web_target_freq);

                display.setCursor(0, 50);
                if (fault_latch) {
                    if (is_auto_recovering) {
                        uint32_t rem_s = (auto_reset_delay_sec * 1000UL > (now - fault_occurred_ms)) ? (auto_reset_delay_sec * 1000UL - (now - fault_occurred_ms)) / 1000 : 0;
                        display.printf("RST(%d/%d) %2ds", current_auto_reset_tries, max_auto_reset_count, rem_s);
                    } else {
                        if (overcurrent_fault) display.print("FAULT! OVERLOAD"); 
                        else if (underload_fault) display.print("FAULT! NO LOAD"); 
                        else display.print("FAULT! PLS RESET");
                    }
                } else if (reversing_in_progress) {
                    display.print("REVERSING...");
                } else if (current_freq > 0.1f) { 
                    if (power_source_mode == 1 && current_freq <= (min_freq_set + 0.2f)) {
                        if (blink) display.print("HOLD MIN (WAIT SUN)");
                        else display.printf("MIN HOLD: %.1f Hz", min_freq_set);
                    } else {
                        display.print("STATUS: RUNNING"); 
                    }
                } else { 
                    if (uv_hold) { 
                        if (blink) display.print("WAITING SOLAR..."); 
                        else display.print("LOW DC BUS"); 
                    } else { 
                        if (blink) display.print("STATUS: STOPPED"); 
                        else display.print("READY"); 
                    } 
                }
            } else {
                display.setTextSize(1);
                display.setCursor(0, 0);
                display.printf("SETUP (%d/%d) %s", setup_page + 1, SETUP_PAGE_COUNT, is_editing ? "[EDIT]" : "");
                display.drawLine(0, 10, 127, 10, SSD1306_WHITE);

                display.setTextSize(1);
                display.setCursor(0, 18);
                if (setup_page == 0) {
                    display.print("1. POWER SOURCE:");
                    display.setTextSize(2); display.setCursor(0, 32);
                    display.print(temp_power_source_mode == 1 ? "SOLAR" : "GRID");
                } else if (setup_page == 1) {
                    display.print("2. MAX FREQ (Hz):");
                    display.setTextSize(2); display.setCursor(0, 32);
                    display.printf("%.0f Hz", temp_max_freq);
                } else if (setup_page == 2) {
                    display.print("3. MIN FREQ (Hz):");
                    display.setTextSize(2); display.setCursor(0, 32);
                    display.printf("%.0f Hz", temp_min_freq);
                } else if (setup_page == 3) {
                    display.print("4. RAMP UP (Sec):");
                    display.setTextSize(2); display.setCursor(0, 32);
                    display.printf("%d s", temp_ramp_up);
                } else if (setup_page == 4) {
                    display.print("5. RAMP DOWN (Sec):");
                    display.setTextSize(2); display.setCursor(0, 32);
                    display.printf("%d s", temp_ramp_dn);
                } else if (setup_page == 5) {
                    display.print("6. CURRENT LIMIT:");
                    display.setTextSize(2); display.setCursor(0, 32);
                    if (temp_limit < 0.0f) display.print("AUTO");
                    else display.printf("%.1f A", temp_limit);
                } else if (setup_page == 6) {
                    display.print("7. UNDERLOAD PROT:");
                    display.setTextSize(2); display.setCursor(0, 32);
                    display.print(temp_underload_en ? "ON" : "OFF");
                } else if (setup_page == 7) {
                    display.print("8. PHASE MODE:");
                    display.setTextSize(2); display.setCursor(0, 32);
                    display.print(temp_is_3phase ? "3-PHASE" : "1-PHASE");
                }

                display.setTextSize(1);
                display.setCursor(0, 54);
                display.print("RUN:Edit/Hold=Save");
            }
            display.display();
        }
        vTaskDelay(20 / portTICK_PERIOD_MS);
    }
}

void setup() {
    WRITE_PERI_REG(RTC_CNTL_BROWN_OUT_REG, 
        READ_PERI_REG(RTC_CNTL_BROWN_OUT_REG) | 
        RTC_CNTL_BROWN_OUT_ENA | 
        RTC_CNTL_BROWN_OUT_PD_RF_ENA |
        (7 << RTC_CNTL_DBROWN_OUT_THRES_S));

    pinMode(GATE_PIN, OUTPUT); digitalWrite(GATE_PIN, HIGH); 
    pinMode(FAULT_PIN, INPUT_PULLUP); 
    pinMode(WIFI_LED, OUTPUT);
    pinMode(BTN_RUN, INPUT_PULLUP);   
    pinMode(BTN_MULTI, INPUT_PULLUP); 
    pinMode(PWM_LED, OUTPUT); digitalWrite(PWM_LED, LOW);
    pinMode(CURRENT_PIN, INPUT); 

    analogSetAttenuation(ADC_11db); 
    delay(200); 

    Wire.begin(21, 22); 
    Wire.setClock(100000); 

    has_oled = display.begin(SSD1306_SWITCHCAPVCC, OLED_ADDRESS);
    if (has_oled) {
        display.setRotation(2); // กลับทิศทางการแสดงผลหน้าจอ OLED 180 องศา
        display.clearDisplay();
        display.setTextColor(SSD1306_WHITE);
        display.setTextSize(1);
        display.setCursor(0, 0);
        display.print("OLED INITIALIZED");
        display.display();
    }
    
    for (int i = 0; i < TABLE_SIZE; i++) sin_table[i] = sinf((TWO_PI * i) / TABLE_SIZE);
    
    pref.begin("vfd", false); 
    
    power_source_mode = pref.getInt("p_src", 1);
    system_auto_run_enable = pref.getBool("auto_r", true);
    manual_override_sel = pref.getInt("p_ovr", 0);
    left_timer_sel = pref.getInt("l_tm", 0);
    right_timer_sel = pref.getInt("r_tm", 0);
    enable_led23 = pref.getBool("en_l23", true);
    enable_led2 = pref.getBool("en_l2", true);
    auto_offset = pref.getFloat("a_off", 0.4f);
    current_cal_factor = pref.getFloat("i_cal", 1.00f);

    // โหลดพารามิเตอร์จูนละเอียดจาก Flash Memory
    vr_takeover_hz    = pref.getFloat("vr_tk", 1.5f);
    vr_confirm_cnt    = pref.getInt("vr_cnt", 6);
    vr_deadband_hz    = pref.getFloat("vr_db", 0.4f);
    v_center_offset   = pref.getFloat("v_cen", 1.620f);
    current_deadzone  = pref.getFloat("i_dz", 0.15f);
    grid_adc_max      = pref.getFloat("g_adcmax", 3480.0f);
    adc_at_310v       = pref.getFloat("adc_310", 2397.0f);
    adc_at_min_volt   = pref.getFloat("adc_min", 300.0f);
    mppt_deadband_adc = pref.getFloat("mppt_db", 18.0f);
    mppt_step_max     = pref.getFloat("mppt_st", 0.80f);
    
    if (power_source_mode == 1) {
        // โหมดโซลาร์: ไฟเข้าเปิดทำงานอัตโนมัติทันที (ปิดไม่ได้)
        sys_run = true;
        pref.putBool("run", true);
        if (manual_override_sel == 2) manual_override_sel = 0;
    } else {
        // โหมดกริด: ข้ามทุกเงื่อนไข — ถ้าก่อนไฟดับทำงานอยู่ให้ทำต่อ ถ้าดับอยู่ให้ดับต่อ
        sys_run = pref.getBool("run", false);
    }
    left_run_start_ms = millis();
    right_run_start_ms = millis();
    target_fwd = pref.getBool("fwd", true);
    control_source = (pref.getInt("ctrl_src", (int)CTRL_PANEL) == (int)CTRL_WEB) ? CTRL_WEB : CTRL_PANEL;
    
    is_fwd = target_fwd; 
    current_freq = 0.0f;
    
    current_limit = pref.getFloat("lim_f", -1.0f); 
    underload_enable = pref.getBool("uden", true); 
    underload_time_th = pref.getInt("ud_t", 5); 
    overcurrent_trip_ms = pref.getInt("oc_tr", 150);
    ramp_up_time = pref.getInt("r_up", 3); 
    ramp_dn_time = pref.getInt("r_dn", 3); 
    max_freq_set = pref.getFloat("max_f", 50.0f); 
    min_freq_set = pref.getFloat("min_f", 25.0f);
    if (min_freq_set < 1.0f) { min_freq_set = 1.0f; }
    if (min_freq_set > max_freq_set) { min_freq_set = max_freq_set; }
    web_target_freq = constrain(pref.getFloat("web_hz", max_freq_set), 0.0f, max_freq_set);
    v_boost_base = pref.getFloat("v_bst", 0.22f); 
    load_stabilizer_enable = pref.getBool("lsten", true); 
    max_auto_reset_count = pref.getInt("max_rst", 3); 
    auto_reset_delay_sec = pref.getInt("rst_tim", 10);
    uv_auto_reset_enable = pref.getBool("uv_rst", true); 
    solar_wait_timeout = pref.getInt("solarto", 5);
    is_3phase = pref.getBool("p3", true); 
    lcd_saver_enable = pref.getBool("scrsen", true);
    
    last_activity_time = millis();
    
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0A, 25); 
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM0B, 14);
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1A, 26); 
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM1B, 12);
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM2A, 27); 
    mcpwm_gpio_init(MCPWM_UNIT_0, MCPWM2B, 13);
    
    mcpwm_config_t cfg = { 
        .frequency = CARRIER_FREQ, 
        .cmpr_a = 0, 
        .cmpr_b = 0, 
        .duty_mode = MCPWM_DUTY_MODE_0, 
        .counter_mode = MCPWM_UP_DOWN_COUNTER 
    };
    
    for (int i = 0; i < 3; i++) { 
        mcpwm_init(MCPWM_UNIT_0, (mcpwm_timer_t)i, &cfg); 
        mcpwm_deadtime_enable(MCPWM_UNIT_0, (mcpwm_timer_t)i, MCPWM_ACTIVE_HIGH_COMPLIMENT_MODE, DEADTIME_TICKS, DEADTIME_TICKS); 
    }
    
    const esp_timer_create_args_t timer_args = { .callback = &onTimer }; 
    esp_timer_handle_t timer_h; 
    esp_timer_create(&timer_args, &timer_h); 
    esp_timer_start_periodic(timer_h, 125);
    
    WiFi.mode(WIFI_OFF);
    delay(100); 

    WiFi.mode(WIFI_AP);
    WiFi.softAP(ssid, pass);
    WiFi.setTxPower(WIFI_POWER_11dBm); 

    server.on("/", handleRoot); 
    server.on("/start", handleStart); 
    server.on("/stop", handleStop); 
    server.on("/toggle_dir", handleToggleDir);
    server.on("/set_power_source", handleSetPowerSource);
    server.on("/toggle_led23", handleToggleLed23); 
    server.on("/toggle_led2", handleToggleLed2);
    server.on("/set_freq", handleSetFreq); 
    server.on("/clear_fault", handleClearFault); 
    server.on("/runtime_data", handleRuntimeData); 
    server.on("/save", handleSave);

    server.on("/update", HTTP_GET, handleOTAForm);
    server.on("/update", HTTP_POST, []() {
        server.sendHeader("Connection", "close");
        bool success = !Update.hasError();
        server.send(200, "text/plain", success ? "OK" : "FAIL");
        delay(1000);
        if (success) {
            ESP.restart();
        }
    }, handleOTAUpdate);

    server.begin();

    xTaskCreatePinnedToCore(
        taskControl,
        "TaskControl",
        8192,
        NULL,
        1,
        NULL,
        1
    );
}

void loop() {
    server.handleClient();
    vTaskDelay(2 / portTICK_PERIOD_MS);
}