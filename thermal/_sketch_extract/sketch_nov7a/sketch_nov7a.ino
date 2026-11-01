#include <sstream>
#include <Arduino.h>
// The i2c library
#include <Wire.h>
#include "esp_camera.h"
#include <Base64.h>  // 导入 Base64 编码库
#include <WiFi.h>
#include <WiFiUdp.h>
#include <time.h> // 包含 NTP 时间同步库
#include <vl53l7cx_class.h>
#include "MLX90641_API.h"
#include "MLX90640_API.h"
#include "MLX9064X_I2C_Driver.h"
#define VL53L7CX_NB_TARGET_PER_ZONE 3U
#include "platform_config_default.h"
#define CHUNK_LENGTH 1460/2
#define PWDN_GPIO_NUM  -1
#define RESET_GPIO_NUM -1
#define XCLK_GPIO_NUM  15
#define SIOD_GPIO_NUM  4
#define SIOC_GPIO_NUM  5
#define Y9_GPIO_NUM    16
#define Y8_GPIO_NUM    17
#define Y7_GPIO_NUM    18
#define Y6_GPIO_NUM    12
#define Y5_GPIO_NUM    10
#define Y4_GPIO_NUM    8
#define Y3_GPIO_NUM    9
#define Y2_GPIO_NUM    11
#define VSYNC_GPIO_NUM 6
#define HREF_GPIO_NUM  7
#define PCLK_GPIO_NUM  13

const long gmtOffset_sec = 8 * 3600; // 东八区
const int daylightOffset_sec = 0;    // 无夏令时
const char* ntpServer = "pool.ntp.org"; // NTP 服务器
uint32_t ntpTimeOffset = 0;

// char ssid[32]; // 存储 WiFi SSID
// char password[32]; // 存储 WiFi 密码
// char udpAddress[32]; // 存储 UDP 目标地址
// int udpPort; // 存储 UDP 端口

// rewrite the configuration for different wifi environments
const char* ssid = "JH300-254ACC";// 
// const char* ssid = "AIOT";
const char* password = "12345678";
const char* udpAddress = "192.168.11.61";
// const char* udpAddress = "192.168.3.75"; // output of `ipconfig getifaddr en0`;
// const char* ssid = "HUAWEIGROLI";
// const char* password = "HJ13328312338";
// const char* udpAddress = "192.168.3.127";
// const char* ssid = "荣耀Magic7";
// const char* password = "88888888";
// const char* udpAddress = "10.105.173.96";


const int udpPort = 6900;

boolean connected = false;
WiFiUDP udp;

// ========== Configuration of the ToF sensor ==========

#ifdef ARDUINO_SAM_DUE
  #define DEV_I2C Wire1
#else
  #define DEV_I2C Wire
#endif
#define SerialPort Serial

#define LPN_PIN 45
#define numPixels   64   
#define numZones    8*8 // 4x4 zones  = 16 zones
#define numTargets 3    // the number of depth/targets per zone; 4 is the max; need to set the VL53L5CX_NB_TARGET_PER_ZONE to 4 in platform.h

// ========== Configuration of the Thermal sensor ==========
// configuration for MLX sensor
int MLX_type = 0; // 0: MLX90640; 1: MLX90641
int refreshrate = 8;              // valid values: 0(0.5 Hz),1,2,4,8,16,32,64
int reading_type = 1;              // 1: one frame contain one subpage. 2: one frame contains two subpages;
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

void syncNTPTime() {
    struct tm timeinfo;
    if (!getLocalTime(&timeinfo)) {
        Serial.println("Failed to obtain NTP time");
        return;
    }

    struct timeval tv;
    tv.tv_sec = mktime(&timeinfo);  // 将 `tm` 转为 Unix 时间戳（秒）
    tv.tv_usec = 0;                // 微秒部分设置为 0
    settimeofday(&tv, nullptr);    // 同步系统时间

    Serial.print("NTP Time synchronized: ");
    Serial.println(asctime(&timeinfo));
}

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

boolean isConnected() {
    Wire.beginTransmission((uint8_t)MLX9064x_address);
    if (Wire.endTransmission() != 0) {
        return (false);    //Sensor did not ACK
    }
    return (true); //Returns true if the MLX9064x is detected on the I2C bus
}

void mlx_data_convert(float *source, uint8_t *dest, int size) {
    for (int i = 0; i < size; i++) {  // 修正索引问题
        float scaled = roundf(source[i] * 100.0f);  // Scale and round
        uint16_t scaled_uint16 = 0;
        if (scaled < 0)
        {
            scaled_uint16 = 0;   // Clamp negative values to 0
        }
        else if (scaled > 65535)
        {
            scaled_uint16 = 65535; // Clamp values greater than 65535 to 65535
        }
        else
        {
            scaled_uint16 = (uint16_t) scaled;
        }
        dest[i * 2] = (scaled_uint16 >> 8) & 0xFF;   // 高字节
        dest[i * 2 + 1] = scaled_uint16 & 0xFF;      // 低字节
    }
}

// ========== Global variables ==========

int num_samples = 0;
int start_time = 0;
// for mlx9064x:
// float ta;  // Ambient temperature
float Ta;  // Sensor ambient temperature
float tr;  // Reflected temperature based on the sensor ambient temperature
int reading_status = 0; // MLX9064x reading status

bool MLX_reading_flag = false;
bool VL53_reading_flag = false;

// for vl53l7cx:
VL53L7CX sensor_vl53l7cx_top(&DEV_I2C, LPN_PIN);
bool EnableAmbient = false;
bool EnableSignal = false;
uint8_t res = VL53L7CX_RESOLUTION_8X8;


// ========== Main code ==========
void setup() {
  Serial.begin(921600);
  Serial.println("Start Config Camera");
// initialize the camera
  camera_config_t config;
  config.pin_d0 = Y2_GPIO_NUM;
  config.pin_d1 = Y3_GPIO_NUM;
  config.pin_d2 = Y4_GPIO_NUM;
  config.pin_d3 = Y5_GPIO_NUM;
  config.pin_d4 = Y6_GPIO_NUM;
  config.pin_d5 = Y7_GPIO_NUM;
  config.pin_d6 = Y8_GPIO_NUM;
  config.pin_d7 = Y9_GPIO_NUM;
  config.pin_xclk = XCLK_GPIO_NUM;
  config.pin_pclk = PCLK_GPIO_NUM;
  config.pin_vsync = VSYNC_GPIO_NUM;
  config.pin_href = HREF_GPIO_NUM;
  config.pin_sccb_sda = SIOD_GPIO_NUM;
  config.pin_sccb_scl = SIOC_GPIO_NUM;
  config.pin_pwdn = PWDN_GPIO_NUM;
  config.pin_reset = RESET_GPIO_NUM;
  config.ledc_timer = LEDC_TIMER_0;
  config.ledc_channel   = LEDC_CHANNEL_0;

  config.jpeg_quality = 20;
  config.fb_count = 3;    
  config.xclk_freq_hz = 24000000;
  config.pixel_format = PIXFORMAT_JPEG; //YUV422,GRAYSCALE,RGB565,JPEG
  config.fb_location = CAMERA_FB_IN_PSRAM;
  config.frame_size = FRAMESIZE_VGA;
  
  if (psramFound()) {
      Serial.println("PSRAM FOUND"); // when run code alwayse PSRAM FOUND.
    }
  if (esp_camera_init(&config) != ESP_OK) {
        Serial.println("Failed to initialize camera.");
        return;
    }
  
  // WiFi connection
  Serial.println("Start Connecting WiFi");
  connectToWiFi(ssid, password);
  // while (!(strlen(ssid) > 0 && strlen(password) > 0)) {
  //   getWiFiAndUdpConfig();    // loading the configuration from the serial port
  //   connectToWiFi(ssid, password);
  // }
  delay(100);
  configTime(gmtOffset_sec, daylightOffset_sec, ntpServer);
  syncNTPTime();
  delay(100);

//   Serial.setRxBufferSize(1024);
  Wire.begin(4,5);
  Wire.setClock(1000000);

Serial.println("Start Config ToF");
// initialize the tof sensor
  sensor_vl53l7cx_top.begin();
  sensor_vl53l7cx_top.init_sensor();
  sensor_vl53l7cx_top.vl53l7cx_set_resolution(VL53L7CX_RESOLUTION_8X8);
  uint8_t resolution = 15U;
  sensor_vl53l7cx_top.vl53l7cx_set_ranging_frequency_hz(resolution);
  sensor_vl53l7cx_top.vl53l7cx_start_ranging();

// initialize the thermal sensor
  switch (refreshrate)
  {
  case 0:
    refreshrate_u8 = 0b000;
    break;
  case 1:
    refreshrate_u8 = 0b001;
    break;
  case 2:
    refreshrate_u8 = 0b010;
    break;
  case 4:
    refreshrate_u8 = 0b011;
    break;
  case 8:
    refreshrate_u8 = 0b100;
    break;
  case 16:
    refreshrate_u8 = 0b101;
    break;
  case 32:
    refreshrate_u8 = 0b110;
    break;
  case 64:
    refreshrate_u8 = 0b111;
    break;
  default:
    refreshrate_u8 = 0b101;
  }
  // setting the refreshrate
  Serial.println("Start Config IRA");
  MLX90640_SetRefreshRate((uint8_t)MLX9064x_address, refreshrate_u8);
  delay(100);
  // Get device parameters - We only have to do this once
  int status;
  uint16_t eeMLX9064x[832];

  status = MLX90640_DumpEE(MLX9064x_address, eeMLX9064x);

  if (status != 0)
  {
    Serial.println("Failed to load system parameters");
  }

  status = MLX90640_ExtractParameters(eeMLX9064x, &mlx90640);

  if (status != 0)
  {
    Serial.println("Parameter extraction failed");
  }

  // finish the setup
  start_time = millis();
  Serial.println("End of the Configuration!!!!!!!!!");
}


uint16_t frame_id = 0;
uint16_t mlx90640Frame[834];
uint8_t NewDataReady = 0;
uint8_t status;
int mlx_status;
VL53L7CX_ResultsData Results;

void loop() {
    Serial.println("DEBUG: loop");
    static unsigned long previousMillisCamera = 0;
    std:: string output = "";
    unsigned long startTime = millis();

    NewDataReady = 0;
    status = sensor_vl53l7cx_top.vl53l7cx_check_data_ready(&NewDataReady);
    if ((!status) && (NewDataReady != 0)) {
      status = sensor_vl53l7cx_top.vl53l7cx_get_ranging_data(&Results);
      VL53_reading_flag = true;
      Serial.println("depth read something");
    }
    else {
      Serial.println("depth read nothing");
      VL53_reading_flag = false;
    }

    mlx_status = MLX90640_GetFrameData(MLX9064x_address, mlx90640Frame);
    if (mlx_status < 0)
    {
        Serial.println("MLX read nothing");
        MLX_reading_flag = false;
    }
    else
    {
        Serial.println("MLX read something");
        Ta = MLX90640_GetTa(mlx90640Frame, &mlx90640);
        tr = Ta - ambient_temperature_shift; // Reflected temperature based on the sensor ambient temperature
        MLX90640_CalculateTo(mlx90640Frame, &mlx90640, emissivity, tr, mlx90640To);
        // std::string To_str= float_array_to_string(mlx90640To, 768);
        // Serial.println(To_str.c_str());
        MLX_reading_flag = true;
    }

    if (connected) {
      camera_fb_t* fb = NULL;
      esp_err_t res = ESP_OK;
      fb = esp_camera_fb_get();
      if (!fb) {
        Serial.println("Camera capture failed");
        esp_camera_fb_return(fb);
        return;
      }
      if (fb->format != PIXFORMAT_JPEG) {
        Serial.println("PIXFORMAT_JPEG not implemented");
        esp_camera_fb_return(fb);
        return;
      }
      Serial.println("camera read something");
      frame_id++;
      sendPacketData((const char*)fb->buf, fb->len, CHUNK_LENGTH, frame_id, &Results, mlx90640To);
      if (frame_id>5000){
        frame_id = 0;
      }
      esp_camera_fb_return(fb);
    }
}

uint64_t getTimestamp() {
    struct timeval tv;
    gettimeofday(&tv, nullptr);

    // 秒级转毫秒 + 微秒部分转毫秒
    uint64_t timestamp_ms = tv.tv_sec * 1000ULL + tv.tv_usec / 1000;
    return timestamp_ms;
}

// // 从串口读取WiFi和UDP配置信息
// void getWiFiAndUdpConfig() {
//     if (Serial.available() > 0) {
//         // 读取并解析一行输入，假设每个参数之间用 ',' 分隔
//         char inputBuffer[128];
//         readSerialInput(inputBuffer, sizeof(inputBuffer));

//         // 假设输入格式是: "ssid,password,udpAddress,udpPort"
//         char* token = strtok(inputBuffer, ",");
//         if (token != nullptr) {
//             strncpy(ssid, token, sizeof(ssid) - 1);
//             ssid[sizeof(ssid) - 1] = '\0';
//         }

//         token = strtok(nullptr, ",");
//         if (token != nullptr) {
//             strncpy(password, token, sizeof(password) - 1);
//             password[sizeof(password) - 1] = '\0';
//         }

//         token = strtok(nullptr, ",");
//         if (token != nullptr) {
//             strncpy(udpAddress, token, sizeof(udpAddress) - 1);
//             udpAddress[sizeof(udpAddress) - 1] = '\0';
//         }

//         token = strtok(nullptr, ",");
//         if (token != nullptr) {
//             udpPort = atoi(token);
//         }

//         Serial.println("Configuration received:");
//         Serial.print("SSID: ");
//         Serial.println(ssid);
//         Serial.print("Password: ");
//         Serial.println(password);
//         Serial.print("UDP Address: ");
//         Serial.println(udpAddress);
//         Serial.print("UDP Port: ");
//         Serial.println(udpPort);
//     }
// }

// 从串口读取输入
void readSerialInput(char* buffer, size_t bufferSize) {
    size_t index = 0;
    unsigned long startMillis = millis();
    while (true) {
        if (Serial.available() > 0) {
            char incomingByte = Serial.read();
            if (incomingByte == '\n' || incomingByte == '\r') {
                // 如果遇到换行符或回车符，表示输入结束
                buffer[index] = '\0'; // 添加字符串结束符
                break;
            } else {
                if (index < bufferSize - 1) {
                    buffer[index++] = incomingByte; // 存储输入字符
                }
            }
        }

        // // 超时控制，避免一直等待输入
        // if (millis() - startMillis > 5000) {
        //     buffer[0] = '\0'; // 如果超时未输入任何内容，则清空缓冲区
        //     break;
        // }
        Serial.println(" dengdai");

    }
}

void connectToWiFi(const char* ssid, const char* pwd) {
  Serial.println("Connecting to WiFi network: " + String(ssid));

  WiFi.disconnect(true);
  WiFi.mode(WIFI_STA);  // 确保 ESP32 处于正确的工作模式
  WiFi.begin(ssid, pwd);

  int retryCount = 0;
  while (WiFi.status() != WL_CONNECTED && retryCount < 20) {
    delay(500);
    Serial.print(".");
    retryCount++;
  }

  if (WiFi.status() == WL_CONNECTED) {
    Serial.println("\nConnected to WiFi!");
    Serial.print("IP Address: ");
    Serial.println(WiFi.localIP());
    connected = true;
  } else {
    Serial.println("\nFailed to connect to WiFi");
  }
}


void WiFiEvent(WiFiEvent_t event) {
  switch (event) {
    case IP_EVENT_STA_GOT_IP:
      Serial.print("WiFi connected! IP address: ");
      Serial.println(WiFi.localIP());
      udp.begin(WiFi.localIP(), udpPort);
      connected = true;
      break;
    case WIFI_EVENT_STA_DISCONNECTED:
      Serial.println("WiFi lost connection");
      connected = false;
      break;
  }
}


void sendPacketData(const char* buf, uint16_t len, uint16_t chunkLength, uint16_t frameId, VL53L7CX_ResultsData *Results, float *mlx90640To) {
    uint8_t serializedResults[1024]; // 分配一个足够大的缓冲区存储序列化的数据
    size_t serializedLength = serializeResults(Results, serializedResults, sizeof(serializedResults));
    Serial.println("DEBUG: ready to send data via UDP");
    uint8_t MLXResults[1600];
    mlx_data_convert(mlx90640To, MLXResults, 768);
    size_t MLXLength = 768*2;
    uint64_t timestamp = getTimestamp(); // 获取当前时间戳
    // 发送 Results 数据包，附加类型标识符 'R'
    uint8_t buffer[chunkLength + 13]; // 1字节数据类型 + 2字节帧序号 + 2字节包序号 + 数据
    size_t blen = chunkLength;
    size_t rest = serializedLength % blen;
    uint16_t packetCount = 0;

    // send ToF data
    if(VL53_reading_flag == true){
        Serial.println("DEBUG: depth ready to send");
        for (size_t i = 0; i < serializedLength / blen; ++i) {
        packetCount++; // 包序号递增
        buffer[0] = 'R';                // 数据类型标识符，'R' 表示是 Results 数据
        buffer[1] = frameId & 0xFF;      // 帧序号低位
        buffer[2] = (frameId >> 8) & 0xFF; // 帧序号高位
        buffer[3] = packetCount & 0xFF;    // 包序号低位
        buffer[4] = (packetCount >> 8) & 0xFF; // 包序号高位

        for (int j = 0; j < 8; ++j) {
            buffer[5 + j] = (timestamp >> (j * 8)) & 0xFF;
        }

        memcpy(buffer + 13, serializedResults + (i * blen), blen);
        
        udp.beginPacket(udpAddress, udpPort);
        udp.write(buffer, blen + 13);
        udp.endPacket();
        }

        if (rest) {
            packetCount++;
            buffer[0] = 'R';                // 数据类型标识符，'R' 表示是 Results 数据
            buffer[1] = frameId & 0xFF;      // 帧序号低位
            buffer[2] = (frameId >> 8) & 0xFF; // 帧序号高位
            buffer[3] = packetCount & 0xFF;    // 包序号低位
            buffer[4] = (packetCount >> 8) & 0xFF; // 包序号高位
            for (int j = 0; j < 8; ++j) {
                buffer[5 + j] = (timestamp >> (j * 8)) & 0xFF;
            }
            memcpy(buffer + 13, serializedResults + (serializedLength - rest), rest);
            udp.beginPacket(udpAddress, udpPort);
            udp.write(buffer, rest + 13);
            udp.endPacket();
        }
    }

    // send thermal data
    packetCount = 0;  // 重置包序号
    rest = MLXLength % blen;
    if(MLX_reading_flag==true){
        Serial.println("DEBUG: thermal ready to send");
        for (size_t i = 0; i < MLXLength / blen; ++i) {
        packetCount++; // 包序号递增
        buffer[0] = 'T';                // 数据类型标识符，'T' 表示是 MLX 数据
        buffer[1] = frameId & 0xFF;      // 帧序号低位
        buffer[2] = (frameId >> 8) & 0xFF; // 帧序号高位
        buffer[3] = packetCount & 0xFF;    // 包序号低位
        buffer[4] = (packetCount >> 8) & 0xFF; // 包序号高位
        for (int j = 0; j < 8; ++j) {
            buffer[5 + j] = (timestamp >> (j * 8)) & 0xFF;
        }
        memcpy(buffer + 13, MLXResults + (i * blen), blen);
        
        udp.beginPacket(udpAddress, udpPort);
        udp.write(buffer, blen + 13);
        udp.endPacket();
        }
        if (rest) {
            packetCount++;
            buffer[0] = 'T';                // 数据类型标识符，'T' 表示是 MLX 数据
            buffer[1] = frameId & 0xFF;      // 帧序号低位
            buffer[2] = (frameId >> 8) & 0xFF; // 帧序号高位
            buffer[3] = packetCount & 0xFF;    // 包序号低位
            buffer[4] = (packetCount >> 8) & 0xFF; // 包序号高位
            for (int j = 0; j < 8; ++j) {
                buffer[5 + j] = (timestamp >> (j * 8)) & 0xFF;
            }
            memcpy(buffer + 13, MLXResults + (MLXLength - rest), rest);
            
            udp.beginPacket(udpAddress, udpPort);
            udp.write(buffer, rest + 13);
            udp.endPacket();
        }
    }
    
    // 发送相机数据包，附加类型标识符 'C'
    // send camera data
    packetCount = 0;  // 重置包序号
    rest = len % blen;
    Serial.println("DEBUG: depth ready to send");
    for (size_t i = 0; i < len / blen; ++i) {
        packetCount++; // 包序号递增
        buffer[0] = 'C';                // 数据类型标识符，'C' 表示是相机数据
        buffer[1] = frameId & 0xFF;      // 帧序号低位
        buffer[2] = (frameId >> 8) & 0xFF; // 帧序号高位
        buffer[3] = packetCount & 0xFF;    // 包序号低位
        buffer[4] = (packetCount >> 8) & 0xFF; // 包序号高位
        for (int j = 0; j < 8; ++j) {
            buffer[5 + j] = (timestamp >> (j * 8)) & 0xFF;
        }
        memcpy(buffer + 13, buf + (i * blen), blen);
        
        udp.beginPacket(udpAddress, udpPort);
        udp.write(buffer, blen + 13);
        udp.endPacket();
    }

    if (rest) {
        packetCount++;
        buffer[0] = 'C';                // 数据类型标识符，'C' 表示是相机数据
        buffer[1] = frameId & 0xFF;      // 帧序号低位
        buffer[2] = (frameId >> 8) & 0xFF; // 帧序号高位
        buffer[3] = packetCount & 0xFF;    // 包序号低位
        buffer[4] = (packetCount >> 8) & 0xFF; // 包序号高位
        for (int j = 0; j < 8; ++j) {
            buffer[5 + j] = (timestamp >> (j * 8)) & 0xFF;
        }
        memcpy(buffer + 13, buf + (len - rest), rest);
        udp.beginPacket(udpAddress, udpPort);
        udp.write(buffer, rest + 13);
        udp.endPacket();
    }
    

}


size_t serializeResults(VL53L7CX_ResultsData *Results, uint8_t *buffer, size_t bufferSize) {
    size_t offset = 0;

    // 序列化 distance_mm
    for (int t = 0; t < 3; t++) {
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < 8; j++) {
                if (offset + 2 >= bufferSize) {
                    return offset; // 防止缓冲区溢出
                }
                int index = t * 64 + i * 8 + j;
                uint16_t distance = Results->distance_mm[index];
                buffer[offset++] = (distance >> 8) & 0xFF;
                buffer[offset++] = distance & 0xFF;
            }
        }
    }

    // 序列化 reflectance
    for (int t = 0; t < 3; t++) {
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < 8; j++) {
                if (offset + 1 >= bufferSize) {
                    return offset; // 防止缓冲区溢出
                }
                int index = t * 64 + i * 8 + j;
                buffer[offset++] = Results->reflectance[index];
            }
        }
    }

    // 序列化 target_status
    for (int t = 0; t < 3; t++) {
        for (int i = 0; i < 8; i++) {
            for (int j = 0; j < 8; j++) {
                if (offset + 1 >= bufferSize) {
                    return offset; // 防止缓冲区溢出
                }
                int index = t * 64 + i * 8 + j;
                buffer[offset++] = Results->target_status[index];
            }
        }
    }

    return offset; // 返回序列化的总长度
}




