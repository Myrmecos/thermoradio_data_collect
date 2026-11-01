#include <Arduino.h>
#include <Wire.h>
#include <sstream>
// #include <SparkFun_VL53L5CX_Library.h>
#include <vl53l7cx_class.h>
#include "MLX90641_API.h"
#include "MLX90640_API.h"
#include "MLX9064X_I2C_Driver.h"

bool startSignalReceived = false;
// VL53L7CX init_sensor() can hang forever on some boards/wiring.
// ThermoRadio thermal capture defaults ToF off; set to 1 to re-enable.
#ifndef ENABLE_TOF
#define ENABLE_TOF 0
#endif
bool tof_enabled = false;
// ========== Configuration of the ToF sensor ==========

#ifdef ARDUINO_SAM_DUE
  #define DEV_I2C Wire1
#else
  #define DEV_I2C Wire
#endif
// Prefer UART0 (CP210x) so JSON stream appears on the same COM used for upload.
#if defined(ARDUINO_USB_CDC_ON_BOOT) && ARDUINO_USB_CDC_ON_BOOT
  #define DataSerial Serial0
#else
  #define DataSerial Serial
#endif
#define SerialPort DataSerial

#define LPN_PIN 45
// #define I2C_RST_PIN A1
// #define PWREN_PIN A5


// SparkFun_VL53L5CX VL53L5CX;
// VL53L5CX_ResultsData tofData;
#define numPixels   64   
#define numZones    8*8 // 4x4 zones  = 16 zones
#define numTargets 3    // the number of depth/targets per zone; 4 is the max; need to set the VL53L5CX_NB_TARGET_PER_ZONE to 4 in platform.h

// ========== Configuration of the Thermal sensor ==========
// configuration for MLX sensor
int MLX_type = 0; // 0: MLX90640; 1: MLX90641
float emissivity = 1.0; // the emissivity setting of sensor
int ambient_temperature_shift = 8; // 5:mlx90641; 8:mlx90640

uint8_t REFRESH_0_5_HZ = 0b000;  // 0.5Hz
uint8_t  REFRESH_1_HZ = 0b001;  // 1Hz
uint8_t REFRESH_2_HZ = 0b010;   // 2Hz
uint8_t REFRESH_4_HZ = 0b011;   // 4Hz
uint8_t REFRESH_8_HZ = 0b100;   // 8Hz
uint8_t REFRESH_16_HZ = 0b101;  // 16Hz
uint8_t REFRESH_32_HZ = 0b110;  // 32Hz
uint8_t REFRESH_64_HZ = 0b111;  // 64Hz
// default refreshrate
uint8_t refreshrate_u8 = REFRESH_16_HZ; // May be modified based on the above 'refreshrate' configuration

const byte MLX9064x_address = 0x33; //Default 7-bit unshifted address of the MLX9064x // the default I2C address of the sensor
#define TA_SHIFT ambient_temperature_shift //Default shift for MLX9064x in open air
// for mlx90641:
static float mlx90641To[192];
paramsMLX90641 mlx90641;
// for mlx90640:
static float mlx90640To[768];
paramsMLX90640 mlx90640;


// ========== Helper functions ==========

std::string int_array_to_string(int int_array[], int size_of_array) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < size_of_array; i++) {
        oss << int_array[i];
        oss << ",";
    }
    oss << "]";
    return oss.str();
}

// Compact JSON array into a static buffer (avoids slow ostringstream + heap churn).
// Returns bytes written (not including NUL), or -1 on overflow.
static int float_array_to_json(char *dst, size_t dst_len, const float *vals, int n) {
  if (dst_len < 4) {
    return -1;
  }
  size_t pos = 0;
  dst[pos++] = '[';
  for (int i = 0; i < n; i++) {
    // 1 decimal is enough for MLX (°C); keeps UART payload ~3–4 KB.
    int w = snprintf(dst + pos, dst_len - pos, "%.1f,", vals[i]);
    if (w < 0 || (size_t)w >= dst_len - pos) {
      return -1;
    }
    pos += (size_t)w;
  }
  if (pos + 1 >= dst_len) {
    return -1;
  }
  dst[pos++] = ']';
  dst[pos] = '\0';
  return (int)pos;
}

std::string int16_array_to_string(int16_t int_array[], int size_of_array) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < size_of_array; i++) {
        oss << int_array[i];
        oss << ",";
    }
    oss << "]";
    return oss.str();
}

std::string int8_array_to_string(uint8_t int_array[], int size_of_array) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < size_of_array; i++) {
        oss << (unsigned int) int_array[i]; // Explicit cast as uint8_t is often treated as char
        oss << ",";
    }
    oss << "]";
    return oss.str();
}

std::string uint16_array_to_string(uint16_t int_array[], int size_of_array) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < size_of_array; i++) {
        oss << int_array[i];
        oss << ",";
    }
    oss << "]";
    return oss.str();
}

std::string uint32_array_to_string(uint32_t int_array[], int size_of_array) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < size_of_array; i++) {
        oss << int_array[i];
        oss << ",";
    }
    oss << "]";
    return oss.str();
}
// MLX sensor
boolean isConnected() {
    Wire.beginTransmission((uint8_t)MLX9064x_address);
    if (Wire.endTransmission() != 0) {
        return (false);    //Sensor did not ACK
    }
    return (true); //Returns true if the MLX9064x is detected on the I2C bus
}

// ========== Global variables ==========

int num_samples = 0;
int start_time = 0;
// for mlx9064x:
float ta;  // Ambient temperature
float Ta;  // Sensor ambient temperature
float tr;  // Reflected temperature based on the sensor ambient temperature
int reading_status = 0; // MLX9064x reading status

bool MLX_reading_flag = false;
bool VL53_reading_flag = false;


void print_result(VL53L7CX_ResultsData *Result,std::string &output);
// void clear_screen(void);
// void handle_cmd(uint8_t cmd);
// void display_commands_banner(void);

// Components.
VL53L7CX sensor_vl53l7cx_top(&DEV_I2C, LPN_PIN);

bool EnableAmbient = false;
bool EnableSignal = false;
uint8_t res = VL53L7CX_RESOLUTION_8X8;
// char report[256];




// void checkForCommandSignal() {
//     if (Serial.available() > 0) {
//         String command = Serial.readStringUntil('\n');
//         if (command.equalsIgnoreCase("START")) {
//             startSignalReceived = true;
//             Serial.println("Received START command. Beginning data acquisition...");
//         } else if (command.equalsIgnoreCase("STOP")) {
//             startSignalReceived = false;
//             Serial.println("Received STOP command. Halting data acquisition...");
//         }
//     }
// }

// ========== Main code ==========
void setup() {
  DataSerial.begin(921600);
  // bigger buffer for serial communication
  DataSerial.setRxBufferSize(1024);
  delay(200);
  DataSerial.println("TaTo_Onboard_L7 boot");
  Wire.begin(4,5);
  Wire.setClock(1000000);

  // ---- MLX first (must not be blocked by VL53 hang) ----
  DataSerial.println("Initializaing the thermal sensor...");
  if(MLX_type ==0){
    MLX90640_SetRefreshRate((uint8_t)MLX9064x_address, refreshrate_u8);
  }
  else{
    MLX90641_SetRefreshRate((uint8_t)MLX9064x_address, refreshrate_u8);
  }
  if (isConnected() == false) {
      DataSerial.println("MLX9064x not detected at default I2C address. Please check wiring. Freezing.");
      ESP.restart();
  }
  int status;
  uint16_t eeMLX9064x[832];
  if (MLX_type==0){
    status = MLX90640_DumpEE(MLX9064x_address, eeMLX9064x);
  }
  else{
    status = MLX90641_DumpEE(MLX9064x_address, eeMLX9064x);
  }
  if (status != 0) {
      DataSerial.println("Failed to load system parameters");
  }

  if (MLX_type==0){
    status = MLX90640_ExtractParameters(eeMLX9064x, &mlx90640);
  }
  else{
    status = MLX90641_ExtractParameters(eeMLX9064x, &mlx90641);
  }
  if (status != 0) {
    DataSerial.println("Parameter extraction failed");
  }
  DataSerial.println("MLX9064x connected");

#if ENABLE_TOF
  DataSerial.println("Init VL53L7CX...");
  sensor_vl53l7cx_top.begin();
  sensor_vl53l7cx_top.init_sensor();
  sensor_vl53l7cx_top.vl53l7cx_set_resolution(VL53L7CX_RESOLUTION_8X8);
  uint8_t resolution = 15U;
  sensor_vl53l7cx_top.vl53l7cx_set_ranging_frequency_hz(resolution);
  sensor_vl53l7cx_top.vl53l7cx_start_ranging();
  DataSerial.println("VL53L7CX ranging started");
  tof_enabled = true;
#else
  DataSerial.println("VL53L7CX skipped (ENABLE_TOF=0)");
  tof_enabled = false;
#endif

  start_time = millis();
  DataSerial.println("TaTo streaming");
}

void loop() {
  std::string output = "";
  MLX_reading_flag = false;
  VL53_reading_flag = false;

  // ============================== MLX ==============================
  // One GetFrameData → one raw chess subpage (other half stays 0). Host fills
  // holes per frame; do not merge subpages here.
  if (MLX_type==0){
    memset(mlx90640To, 0, sizeof(mlx90640To));
  }
  else{
    memset(mlx90641To, 0, sizeof(mlx90641To));
  }

  if (MLX_type==0){
    uint16_t mlx90640Frame[834];
    reading_status = MLX90640_GetFrameData(MLX9064x_address, mlx90640Frame);
    if (reading_status >= 0) {
        MLX_reading_flag = true;
        Ta = MLX90640_GetTa(mlx90640Frame, &mlx90640);
        tr = Ta - ambient_temperature_shift;
        MLX90640_CalculateTo(mlx90640Frame, &mlx90640, emissivity, tr, mlx90640To);
    }
  }
  else{
    uint16_t mlx90641Frame[242];
    reading_status = MLX90641_GetFrameData(MLX9064x_address, mlx90641Frame);
    if (reading_status >= 0) {
        Ta = MLX90641_GetTa(mlx90641Frame, &mlx90641);
        tr = Ta - ambient_temperature_shift;
        MLX90641_CalculateTo(mlx90641Frame, &mlx90641, emissivity, tr, mlx90641To);
        MLX_reading_flag = true;
    }
  }

  if (!MLX_reading_flag) {
    return;
  }

  // Fast path (ToF off): stream one compact JSON line from a static buffer.
  // Avoids std::string += of ~4KB which was a major FPS bottleneck on ESP32-S3.
  if (!tof_enabled) {
    static char json_buf[6144];
    const float *temps = (MLX_type == 0) ? mlx90640To : mlx90641To;
    const int ntemps = (MLX_type == 0) ? 768 : 192;
    int n = snprintf(json_buf, sizeof(json_buf), "{\"temperature\":");
    if (n < 0) {
      return;
    }
    int m = float_array_to_json(json_buf + n, sizeof(json_buf) - (size_t)n, temps, ntemps);
    if (m < 0) {
      return;
    }
    n += m;
    if ((size_t)n + 2 >= sizeof(json_buf)) {
      return;
    }
    json_buf[n++] = '}';
    json_buf[n++] = '\n';
    DataSerial.write((const uint8_t *)json_buf, (size_t)n);
    num_samples++;
    return;
  }

  std::string temperature;
  {
    static char arr_buf[5120];
    const float *temps = (MLX_type == 0) ? mlx90640To : mlx90641To;
    const int ntemps = (MLX_type == 0) ? 768 : 192;
    if (float_array_to_json(arr_buf, sizeof(arr_buf), temps, ntemps) < 0) {
      return;
    }
    temperature.assign(arr_buf);
  }
  output += "{\"temperature\": " + temperature;

  // ============================== optional ToF ==============================
  output += ",";
  VL53L7CX_ResultsData Results;
  uint8_t NewDataReady = 0;
  uint8_t status;
  uint32_t wait_start = millis();
  do {
    status = sensor_vl53l7cx_top.vl53l7cx_check_data_ready(&NewDataReady);
    if (millis() - wait_start > 200) {
      break;  // don't block thermal stream forever
    }
  } while (!NewDataReady);

  if ((!status) && (NewDataReady != 0)) {
    status = sensor_vl53l7cx_top.vl53l7cx_get_ranging_data(&Results);
    print_result(&Results, output);
    VL53_reading_flag = true;
  } else {
    // keep JSON valid if ToF timed out this frame
    output += "\"distance\": [],\"reflectance\": [],\"target_status\": []";
  }

  output += "}";
  DataSerial.println(output.c_str());
  num_samples++;
}



void print_result(VL53L7CX_ResultsData *Result, std::string &output) {
    char report[100];  // Buffer to hold formatted output
    output+= "\"distance\": [";
    // Iterate over the 8x8 depth data
    // for (int t = 0; t < 3; t++) {
    //     for (int i = 0; i < 8; i++) {
    //         for (int j = 0; j < 8; j++) {
    //             // Fetch the depth value for the current zone
    //             int distance = Result->distance_mm[t * 64 + i * 8 + j];
                
    //             // Append the distance value to the output string
    //             snprintf(report, sizeof(report), "%d,", distance);
                
    //             output += report;  // Append formatted result to output string
    //         }
    //     }
    // }
    for (int i = 0; i < 8; i++) {
        for (int j = 0; j < 8; j++) {
            for (int t = 0; t < 3; t++) {
                int zone = i * 8 + j;
                int idx = zone * 3 + t;

                int distance = Result->distance_mm[idx];

                snprintf(report, sizeof(report), "%d,", distance);
                output += report;
            }
        }
    }
    
    output += "],";

    output+= "\"reflectance\": [";
    // Iterate over the 8x8 depth data
    // for (int t = 0; t < 3; t++) {
    //     for (int i = 0; i < 8; i++) {
    //         for (int j = 0; j < 8; j++) {
    //             // Fetch the depth value for the current zone
    //             int reflectance = Result->reflectance[t * 64 + i * 8 + j];
                
    //             // Append the distance value to the output string
    //             snprintf(report, sizeof(report), "%d,", reflectance);
                
    //             output += report;  // Append formatted result to output string
    //         }
    //     }
    // }
    for (int i = 0; i < 8; i++) {
        for (int j = 0; j < 8; j++) {
            for (int t = 0; t < 3; t++) {
                int zone = i * 8 + j;
                int idx = zone * 3 + t;

                int reflectance = Result->reflectance[idx];

                snprintf(report, sizeof(report), "%d,", reflectance);
                output += report;
            }
        }
    }
    output += "],";

    output+= "\"target_status\": [";
    // Iterate over the 8x8 depth data
    // for (int t = 0; t < 3; t++) {
    //     for (int i = 0; i < 8; i++) {
    //         for (int j = 0; j < 8; j++) {
    //             // Fetch the depth value for the current zone
    //             int target_status = Result->target_status[t * 64 + i * 8 + j];
                
    //             // Append the distance value to the output string
    //             snprintf(report, sizeof(report), "%d,", target_status);
                
    //             output += report;  // Append formatted result to output string
    //         }
    //     }
    // }
    for (int i = 0; i < 8; i++) {
        for (int j = 0; j < 8; j++) {
            for (int t = 0; t < 3; t++) {
                int zone = i * 8 + j;
                int idx = zone * 3 + t;

                int target_status = Result->target_status[idx];

                snprintf(report, sizeof(report), "%d,", target_status);
                output += report;
            }
        }
    }
    output += "]";
    
    // delay(100);
}


// void print_result(VL53L7CX_ResultsData *Result, std::string &output)
// {
//   int8_t i, j, k, l;
//   uint8_t zones_per_line;
//   uint8_t number_of_zones = res;

//   zones_per_line = (number_of_zones == 16) ? 4 : 8;

//   // display_commands_banner();

//   output += "Cell Format :\n\n";
  
//   for (l = 0; l < VL53L7CX_NB_TARGET_PER_ZONE; l++)
//   {
//     snprintf(report, sizeof(report), " \033[38;5;10m%20s\033[0m : %20s\n", "Distance [mm]", "Status");
//     output += report;

//     if (EnableAmbient || EnableSignal)
//     {
//       snprintf(report, sizeof(report), " %20s : %20s\n", "Signal [kcps/spad]", "Ambient [kcps/spad]");
//       output += report;
//     }
//   }

//   output += "\n\n";

//   for (j = 0; j < number_of_zones; j += zones_per_line)
//   {
//     for (i = 0; i < zones_per_line; i++) 
//       output += " -----------------";
//     output += "\n";
    
//     for (i = 0; i < zones_per_line; i++)
//       output += "|                 ";
//     output += "|\n";
  
//     for (l = 0; l < VL53L7CX_NB_TARGET_PER_ZONE; l++)
//     {
//       // Print distance and status 
//       for (k = (zones_per_line - 1); k >= 0; k--)
//       {
//         if (Result->nb_target_detected[j+k]>0)
//         {
//           snprintf(report, sizeof(report), "| \033[38;5;10m%5ld\033[0m  :  %5ld ", 
//               (long)Result->distance_mm[(VL53L7CX_NB_TARGET_PER_ZONE * (j+k)) + l],
//               (long)Result->target_status[(VL53L7CX_NB_TARGET_PER_ZONE * (j+k)) + l]);
//           output += report;
//         }
//         else
//         {
//           snprintf(report, sizeof(report), "| %5s  :  %5s ", "X", "X");
//           output += report;
//         }
//       }
//       output += "|\n";

//       if (EnableAmbient || EnableSignal )
//       {
//         // Print Signal and Ambient 
//         for (k = (zones_per_line - 1); k >= 0; k--)
//         {
//           if (Result->nb_target_detected[j+k]>0)
//           {
//             if (EnableSignal)
//             {
//               snprintf(report, sizeof(report), "| %5ld  :  ", (long)Result->signal_per_spad[(VL53L7CX_NB_TARGET_PER_ZONE * (j+k)) + l]);
//               output += report;
//             }
//             else
//             {
//               snprintf(report, sizeof(report), "| %5s  :  ", "X");
//               output += report;
//             }
//             if (EnableAmbient)
//             {
//               snprintf(report, sizeof(report), "%5ld ", (long)Result->ambient_per_spad[j+k]);
//               output += report;
//             }
//             else
//             {
//               snprintf(report, sizeof(report), "%5s ", "X");
//               output += report;
//             }
//           }
//           else
//           {
//             snprintf(report, sizeof(report), "| %5s  :  %5s ", "X", "X");
//             output += report;
//           }
//         }
//         output += "|\n";
//       }
//     }
//   }
//   for (i = 0; i < zones_per_line; i++)
//     output += " -----------------";
//   output += "\n";
// }



// void toggle_resolution(void)
// {
//   sensor_vl53l7cx_top.vl53l7cx_stop_ranging();

//   switch (res)
//   {
//     case VL53L7CX_RESOLUTION_4X4:
//       res = VL53L7CX_RESOLUTION_8X8;
//       break;

//     case VL53L7CX_RESOLUTION_8X8:
//       res = VL53L7CX_RESOLUTION_4X4;
//       break;

//     default:
//       break;
//   }
//   sensor_vl53l7cx_top.vl53l7cx_set_resolution(res);
//   sensor_vl53l7cx_top.vl53l7cx_start_ranging();
// }

// void toggle_signal_and_ambient(void)
// {
//   EnableAmbient = (EnableAmbient) ? false : true;
//   EnableSignal = (EnableSignal) ? false : true;
// }

// void clear_screen(void)
// {
//   snprintf(report, sizeof(report),"%c[2J", 27); /* 27 is ESC command */
//   SerialPort.print(report);
// }

// void display_commands_banner(void)
// {
//   snprintf(report, sizeof(report),"%c[2H", 27); /* 27 is ESC command */
//   SerialPort.print(report);

//   Serial.print("53L7A1 Simple Ranging demo application\n");
//   Serial.print("--------------------------------------\n\n");

//   Serial.print("Use the following keys to control application\n");
//   Serial.print(" 'r' : change resolution\n");
//   Serial.print(" 's' : enable signal and ambient\n");
//   Serial.print(" 'c' : clear screen\n");
//   Serial.print("\n");
// }

// void handle_cmd(uint8_t cmd)
// {
//   switch (cmd)
//   {
//     case 'r':
//       toggle_resolution();
//       clear_screen();
//       break;

//     case 's':
//       toggle_signal_and_ambient();
//       clear_screen();
//       break;

//     case 'c':
//       clear_screen();
//       break;

//     default:
//       break;
//   }
// }
