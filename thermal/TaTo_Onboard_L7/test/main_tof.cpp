#include <Arduino.h>
#include <Wire.h>
#include <sstream>
// #include <SparkFun_VL53L5CX_Library.h>
#include <vl53l7cx_class.h>
// #include "MLX90641_API.h"
// #include "MLX90640_API.h"
// #include "MLX9064X_I2C_Driver.h"

bool startSignalReceived = false;
// ========== Configuration of the ToF sensor ==========

#ifdef ARDUINO_SAM_DUE
  #define DEV_I2C Wire1
#else
  #define DEV_I2C Wire
#endif
#define SerialPort Serial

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
// static float mlx90641To[192];
// paramsMLX90641 mlx90641;
// // for mlx90640:
// static float mlx90640To[768];
// paramsMLX90640 mlx90640;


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

std::string float_array_to_string(float float_array[], int size_of_array) {
    std::ostringstream oss;
    oss << "[";
    for (int i = 0; i < size_of_array; i++) {
        oss << float_array[i];
        oss << ",";
    }
    oss << "]";
    return oss.str();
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
  Serial.begin(921600);
  // biger buffer for serial communication
  Serial.setRxBufferSize(1024);
  Wire.begin(4,5);
  Wire.setClock(1000000);
  sensor_vl53l7cx_top.begin();
  sensor_vl53l7cx_top.init_sensor();
  sensor_vl53l7cx_top.vl53l7cx_set_resolution(VL53L7CX_RESOLUTION_8X8);
  uint8_t resolution = 15U;
  sensor_vl53l7cx_top.vl53l7cx_set_ranging_frequency_hz(resolution);


  // sensor_vl53l7cx_top.vl53l7cx_set_detection_thresholds_enable(0U);
  // VL53L7CX_DetectionThresholds thresholds[VL53L7CX_NB_THRESHOLDS];
  // memset(&thresholds, 0, sizeof(thresholds));
  // uint8_t i;
  // for (i = 0; i < res; i++)
  // {
  //   thresholds[i].zone_num = i;
  //   thresholds[i].measurement = VL53L7CX_DISTANCE_MM;
  //   thresholds[i].type = VL53L7CX_IN_WINDOW;
  //   thresholds[i].mathematic_operation = VL53L7CX_OPERATION_NONE;
  //   thresholds[i].param_low_thresh = 20;
  //   thresholds[i].param_high_thresh = 600;
  // }
  // // Send array of thresholds to the sensor.
  //   sensor_vl53l7cx_top.vl53l7cx_set_detection_thresholds(thresholds);

  //   // Enable thresholds detection.
  //   sensor_vl53l7cx_top.vl53l7cx_set_detection_thresholds_enable(1U);


  // thresholds[i].zone_num |= VL53L7CX_LAST_THRESHOLD;



  

  // Start Measurements
  sensor_vl53l7cx_top.vl53l7cx_start_ranging();
  // Serial.println("Initializaing the VL53L5CX sensor...");
  // VL53L5CX.begin();
  // VL53L5CX.setResolution(numZones);
  // VL53L5CX.setRangingFrequency(16);
  // // set power mode to weak up
  // VL53L5CX.setPowerMode(SF_VL53L5CX_POWER_MODE::WAKEUP);
  // VL53L5CX.setTargetOrder(SF_VL53L5CX_TARGET_ORDER::CLOSEST); // set the target order to closest
  // Serial.print("VL53L5CX Resolution - "); Serial.println(VL53L5CX.getResolution());
  // Serial.print("VL53L5CX Ranging Frequency - "); Serial.println(VL53L5CX.getRangingFrequency());
  // VL53L5CX.startRanging();
  // Serial.println("VL53L5CX connected");



  // delay(100);
  // //-------------------------------------------------------
  // Serial.println("Initializaing the thermal sensor...");
  // if(MLX_type ==0){
  //   MLX90640_SetRefreshRate((uint8_t)MLX9064x_address, refreshrate_u8);
  // }
  // else{
  //   MLX90641_SetRefreshRate((uint8_t)MLX9064x_address, refreshrate_u8);
  // }
  // if (isConnected() == false) {
  //     Serial.println("MLX9064x not detected at default I2C address. Please check wiring. Freezing.");
  //     ESP.restart();
  // }
  // // Get device parameters - We only have to do this once
  // int status;
  // uint16_t eeMLX9064x[832];
  // if (MLX_type==0){
  //   status = MLX90640_DumpEE(MLX9064x_address, eeMLX9064x);
  // }
  // else{
  //   status = MLX90641_DumpEE(MLX9064x_address, eeMLX9064x);
  // }
  // if (status != 0) {
  //     Serial.println("Failed to load system parameters");
  // }

  // if (MLX_type==0){
  //   status = MLX90640_ExtractParameters(eeMLX9064x, &mlx90640);
  // }
  // else{
  //   status = MLX90641_ExtractParameters(eeMLX9064x, &mlx90641);
  // }
  // if (status != 0) {
  //   Serial.println("Parameter extraction failed");
  // }
  // Serial.println("MLX9064x connected");



  //-------------------------------------
  // calculate the refresh rate
  // Serial.println("Starting VL53L5CX ranging");
  start_time = millis();
}

void loop() {
  // checkForCommandSignal();
  // if (!startSignalReceived) {
  //   return;
  // }
  std:: string output = "";
  //-------------------------------------------------------
  // 

  // ============================== Read Sensor data from MLX sensor to EXP32
  // if (MLX_type==0){
  //   memset(mlx90640To, 0, sizeof(mlx90640To));
  // }
  // else{
  //   memset(mlx90641To, 0, sizeof(mlx90641To));
  // }

  // if (MLX_type==0){
  //   uint16_t mlx90640Frame[834];
  //   reading_status = MLX90640_GetFrameData(MLX9064x_address, mlx90640Frame);
  //   if (reading_status < 0) {
  //       MLX_reading_flag = false;
  //   }
  //   else{
  //       MLX_reading_flag = true;
  //         // float vdd = MLX90640_GetVdd(mlx90640Frame, &mlx90640);
  //       Ta = MLX90640_GetTa(mlx90640Frame, &mlx90640);
  //       tr = Ta - ambient_temperature_shift; //Reflected temperature based on the sensor ambient temperature
  //       // ta = Ta - ambient_temperature_shift;   // Sensor ambient temperature
  //       MLX90640_CalculateTo(mlx90640Frame, &mlx90640, emissivity, tr, mlx90640To);
  //   }
  // }
  // else{
  //   uint16_t mlx90641Frame[242];
  //   reading_status = MLX90641_GetFrameData(MLX9064x_address, mlx90641Frame);
  //   if (reading_status < 0) {
  //       MLX_reading_flag = false;
  //   }
  //   else{
  //       // float vdd = MLX90641_GetVdd(mlx90641Frame, &mlx90641);
  //       Ta = MLX90641_GetTa(mlx90641Frame, &mlx90641);
  //       // ta = Ta - ambient_temperature_shift;  // Sensor ambient temperature
  //       tr = Ta - ambient_temperature_shift; //Reflected temperature based on the sensor ambient temperature
  //       MLX90641_CalculateTo(mlx90641Frame, &mlx90641, emissivity, tr, mlx90641To);
  //       MLX_reading_flag = true;
  //   }
  // }

  // if (MLX_reading_flag == true) {
  //   std::string temperature = float_array_to_string(MLX_type==0?mlx90640To:mlx90641To, MLX_type==0?768:192);
  //   output += "{\"temperature\": " + temperature + ",";
  // }
  //---------------------------------------------------------


  VL53L7CX_ResultsData Results;
  uint8_t NewDataReady = 0;
  uint8_t status;
  do {
    status = sensor_vl53l7cx_top.vl53l7cx_check_data_ready(&NewDataReady);
  } while (!NewDataReady);

  if ((!status) && (NewDataReady != 0)) {
    status = sensor_vl53l7cx_top.vl53l7cx_get_ranging_data(&Results);
    // print_result(&Results);
    print_result(&Results, output);
    VL53_reading_flag = true;

  }

  // ============================== Read Sensor data from VL53L5CX sensor to EXP32
  // if (VL53L5CX.isDataReady()) {
  //   if (VL53L5CX.getRangingData(&tofData)) {
  //     // Per zone data
  //     // std::string ambient_per_spad = uint32_array_to_string(tofData.ambient_per_spad, numPixels);
  //     // std::string nb_target_detected = int8_array_to_string(tofData.nb_target_detected, numPixels);
  //     // std::string nb_spads_enabled = uint32_array_to_string(tofData.nb_spads_enabled, numPixels);

  //     // Per target data
  //     std::string distance = int16_array_to_string(tofData.distance_mm, numPixels*numTargets);
  //     std::string reflectance = int8_array_to_string(tofData.reflectance, numPixels*numTargets);
  //     // std::string signal_per_spad = uint32_array_to_string(tofData.signal_per_spad, numPixels*numTargets);
  //     // std::string range_sigma_mm = uint16_array_to_string(tofData.range_sigma_mm, numPixels*numTargets);
  //     std::string target_status = int8_array_to_string(tofData.target_status, numPixels*numTargets);
  //     output += " \"distance\": " + distance + ", \"target_status\": " + target_status +  ", \"reflectance\": " + reflectance + "}";
  //     VL53_reading_flag = true;
  //     }
  // }

  output += "}";
  if (VL53_reading_flag == true) {
    Serial.println(output.c_str());
    num_samples++;
    VL53_reading_flag = false;
    // MLX_reading_flag = false;
  }

  // if (VL53_reading_flag == true || MLX_reading_flag == true) {
  //   output += "}"; // end of the json object
  //   // Serial.println(output.c_str());
  //   num_samples++;
  //   VL53_reading_flag = false;
  //   MLX_reading_flag = false;
  // }

  // if (num_samples == 100) {
  //   float refreshrate = 100/((millis() - start_time)/1000.0);
  //   Serial.print("Refresh rate: "); Serial.println(refreshrate);
  //   start_time = millis();
  //   num_samples = 0;
  // }
}



void print_result(VL53L7CX_ResultsData *Result, std::string &output) {
    char report[100];  // Buffer to hold formatted output
    output+= "\"distance\": [";
    // Iterate over the 8x8 depth data
    for (int t = 0; t < 3; t++) {
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < 8; j++) {
                // Fetch the depth value for the current zone
                int distance = Result->distance_mm[t * 64 + i * 8 + j];
                
                // Append the distance value to the output string
                snprintf(report, sizeof(report), "%d,", distance);
                
                output += report;  // Append formatted result to output string
            }
        }
    }
    
    output += "],";

    output+= "\"reflectance\": [";
    // Iterate over the 8x8 depth data
    for (int t = 0; t < 3; t++) {
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < 8; j++) {
                // Fetch the depth value for the current zone
                int reflectance = Result->reflectance[t * 64 + i * 8 + j];
                
                // Append the distance value to the output string
                snprintf(report, sizeof(report), "%d,", reflectance);
                
                output += report;  // Append formatted result to output string
            }
        }
    }
    output += "],";

    output+= "\"target_status\": [";
    // Iterate over the 8x8 depth data
    for (int t = 0; t < 3; t++) {
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < 8; j++) {
                // Fetch the depth value for the current zone
                int target_status = Result->target_status[t * 64 + i * 8 + j];
                
                // Append the distance value to the output string
                snprintf(report, sizeof(report), "%d,", target_status);
                
                output += report;  // Append formatted result to output string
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
