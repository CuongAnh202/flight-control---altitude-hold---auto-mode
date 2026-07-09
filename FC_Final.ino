#include <Wire.h>
#include "driver/rmt_tx.h"
#include <TinyGPS++.h>
#include <WiFi.h>
#include <HardwareSerial.h>
#include <Adafruit_BMP280.h>         
#include <BasicLinearAlgebra.h>    

TinyGPSPlus gps;
HardwareSerial GPSserial(1);  
#define RXD1 18  
#define TXD1 17  
const char* ssid = "Lucifer";
const char* password = "12345679";
WiFiServer server(80);

#define MAX_POINTS 200          // Số lượng điểm tọa độ tối đa lưu trữ trong bộ nhớ để vẽ bản đồ
float latHistory[MAX_POINTS];   // Mảng lưu lịch sử các vĩ độ (Latitude) đã bay qua
float lonHistory[MAX_POINTS];   // Mảng lưu lịch sử các kinh độ (Longitude) đã bay qua
volatile int pointCount = 0;    // Biến đếm số lượng điểm tọa độ hiện có trong mảng
TaskHandle_t GPSWebTaskHandle = NULL;

using namespace BLA;                

uint32_t LoopTimer;
float t=0.004;      //time cycle

//============ Giá trị Gyro và Accel ==============
float RatePitch, RateRoll, RateYaw;
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;

float RateCalibrationPitch, RateCalibrationRoll, RateCalibrationYaw, AccXCalibration, AccYCalibration, AccZCalibration;

float InputRoll, InputThrottle, InputPitch, InputYaw;
float DesiredRateRoll, DesiredRatePitch, DesiredRateYaw;            // Tốc độ góc mong muốn    
float ErrorRateRoll, ErrorRatePitch, ErrorRateYaw;                  // Sai số giữ mong muốn và thực tế
float PrevErrorRateRoll, PrevErrorRatePitch, PrevErrorRateYaw;      // Sai số chu kỳ trước
float PrevItermRateRoll, PrevItermRatePitch, PrevItermRateYaw;      // Giá trị tích phân tích lũy chu kỳ trước

float PRateRoll = 0.7;      float PRatePitch = PRateRoll; 
float IRateRoll = 1;      float IRatePitch = IRateRoll; 
float DRateRoll = 0.009;    float DRatePitch = DRateRoll;

float PRateYaw = 3; 
float IRateYaw = 2.5; 
float DRateYaw = 0;

float DesiredAngleRoll, DesiredAnglePitch;      // Góc nghiêng mong muốn
float ErrorAngleRoll, ErrorAnglePitch;          // sai số giữa mong muốn và thực tế 
float PrevErrorAngleRoll, PrevErrorAnglePitch;  // Sai số ở chu kỳ trước
float PrevItermAngleRoll, PrevItermAnglePitch;  // Tích phân ở chu kỳ trước

float PAngleRoll=1; float PAnglePitch=PAngleRoll;
float IAngleRoll=0; float IAnglePitch=IAngleRoll;
float DAngleRoll=0; float DAnglePitch=DAngleRoll;

//=========== Đọc MPU6050 ===========
void gyro_signals() {               
  Wire.beginTransmission(0x68); 
  Wire.write(0x1B); 
  Wire.write(0x08); 
  Wire.endTransmission();                               
  Wire.beginTransmission(0x68); 
  Wire.write(0x43); 
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);
  int16_t GyroX=Wire.read()<<8 | Wire.read();
  int16_t GyroY=Wire.read()<<8 | Wire.read();
  int16_t GyroZ=Wire.read()<<8 | Wire.read();
  Wire.beginTransmission(0x68); 
  Wire.write(0x3B); 
  Wire.endTransmission(); 
  Wire.requestFrom(0x68,6);
  int16_t AccXLSB = Wire.read() << 8 | Wire.read();
  int16_t AccYLSB = Wire.read() << 8 | Wire.read();
  int16_t AccZLSB = Wire.read() << 8 | Wire.read();
  RateRoll=(float)GyroX/65.5; 
  RatePitch=(float)GyroY/65.5; 
  RateYaw=(float)GyroZ/65.5;
  AccX=(float)AccXLSB/4096; 
  AccY=(float)AccYLSB/4096; 
  AccZ=(float)AccZLSB/4096;
}
void calibrateMPU() {
  float gyroRollSum = 0, gyroPitchSum = 0, gyroYawSum = 0;
  float accXSum = 0, accYSum = 0, accZSum = 0;
  for(int i = 0; i < 2000; i++) {
    gyro_signals();
    gyroRollSum += RateRoll; 
    gyroPitchSum += RatePitch; 
    gyroYawSum += RateYaw;
    accXSum += AccX; 
    accYSum += AccY; 
    accZSum += (AccZ - 1.0);
    delay(1);
  }
  RateCalibrationRoll = gyroRollSum / 2000; 
  RateCalibrationPitch = gyroPitchSum / 2000; 
  RateCalibrationYaw = gyroYawSum / 2000;
  AccXCalibration = accXSum / 2000; 
  AccYCalibration = accYSum / 2000; 
  AccZCalibration = accZSum / 2000;
}

//==============BMP280=============
Adafruit_BMP280 bmp;
float refAltitude = 0.0;        // Độ cao tham chiếu mặt đất lúc khởi động (đơn vị: cm)
float seaLevelhPa = 1013.25;    // Áp suất mực nước biển tiêu chuẩn (đơn vị: hPa)
float measured_alt = 0.0;       // Độ cao đo được trực tiếp từ khí áp kế (đơn vị: cm)
uint8_t bmp_read_counter = 0;   // Bộ đếm chu kỳ để giảm tần suất đọc cảm biến (tránh làm chậm vòng lặp)

float TargetAltitude = 0;         // Độ cao mục tiêu cần giữ khi bật AltHold (đơn vị: cm)
float HoverThrottle = 1500;       // Mức ga treo cố định, lưu lại tại thời điểm gạt công tắc giữ độ cao
bool AltHoldEnabled = false;      // Trạng thái bật/tắt chế độ giữ độ cao hiện tại
bool PrevAltHoldEnabled = false;  // Trạng thái giữ độ cao ở chu kỳ trước (để bắt cạnh lên kích hoạt)

float ErrorAlt = 0;       // Sai số giữa độ cao mục tiêu và độ cao ước lượng thực tế
float PrevErrorAlt = 0;   // Sai số độ cao ở chu kỳ trước
float PrevItermAlt = 0;   // Tích phân ở chu kỳ trước

float PAlt = 1.5; 
float IAlt = 0.002; 
float DAlt = 0.01;

//=========== DSHOT ============
static constexpr gpio_num_t ESC1_PIN = GPIO_NUM_11;
static constexpr gpio_num_t ESC2_PIN = GPIO_NUM_10;
static constexpr gpio_num_t ESC3_PIN = GPIO_NUM_13;
static constexpr gpio_num_t ESC4_PIN = GPIO_NUM_12;
const gpio_num_t ESC_PINS[4] = {ESC1_PIN, ESC2_PIN, ESC3_PIN, ESC4_PIN};

float MotorInput1, MotorInput2, MotorInput3, MotorInput4;
// Định nghĩa xung thời gian theo chuẩn DShot sử dụng bộ RMT (Remote Control)
#define RMT_RES_HZ       40000000UL   // Tần số xung nhịp cấp cho bộ RMT (40MHz)
#define T1H              99           // Thời gian mức CAO cho bit 1 (đơn vị: số chu kỳ clock RMT)
#define T1L              34           // Thời gian mức THẤP cho bit 1
#define T0H              49           // Thời gian mức CAO cho bit 0
#define T0L              84           // Thời gian mức THẤP cho bit 0
#define EOF_TICKS        200          // Thời gian nghỉ tối thiểu cuối khung truyền (Reset time)
#define FRAME_SIZE       17           // Khung truyền gồm 16 bit dữ liệu + 1 ký hiệu kết thúc khung

rmt_channel_handle_t txChan[4] = {};  // Kênh truyền tín hiệu RMT tương ứng với 4 động cơ
rmt_encoder_handle_t enc[4] = {};     // Bộ mã hóa dữ liệu RMT cho từng kênh
rmt_symbol_word_t sym[4][FRAME_SIZE]; // Mảng chứa chuỗi xung RMT (mức logic và thời gian) sẽ gửi đi
// Hàm tính toán mã kiểm tra lỗi CRC cho gói tin DShot (Gồm 11 bit xung + 1 bit Telemetry)
uint16_t dshotCRC(uint16_t packet){
  uint16_t c = 0, d = packet;
  for(int i=0;i<3;i++){
    c ^= d;
    d >>= 4;
  }
  return c & 0x0F;  // Trả về 4 bit checksum
}
// Hàm biên dịch giá trị ga số (DShot value) thành chuỗi xung nhịp mức logic (High/Low) cụ thể
void buildFrame(int motor, uint16_t throttle)
{
    if(throttle > 2000)
        throttle = 2000;

    uint16_t pkt = (throttle << 1);   // Dịch trái 1 bit (bit cuối cùng bằng 0 nghĩa là tắt Telemetry)
    uint16_t word = (pkt << 4) | dshotCRC(pkt);   // Gộp khung dữ liệu với 4 bit CRC vừa tính toán
    // Phân rã dữ liệu 16 bit thành chuỗi xung cao thấp nạp vào bộ nhớ RMT
    for(int i=0;i<16;i++)
    {
        bool one = word & (1 << (15 - i));
        sym[motor][i] ={ one ? T1H : T0H, 1,
                         one ? T1L : T0L, 0 };
    }
    sym[motor][16] = {EOF_TICKS, 0, 0, 0};    // Chèn xung kết thúc khung truyền
}
// Hàm ra lệnh xuất xung đồng thời đến cả 4 ESC thông qua Driver RMT
void sendMotors( uint16_t m1, uint16_t m2, uint16_t m3, uint16_t m4 )
{
  buildFrame(0,m1);
  buildFrame(1,m2);
  buildFrame(2,m3);
  buildFrame(3,m4);

  rmt_transmit_config_t cfg = { .loop_count = 0};
  // Bắt đầu kích hoạt truyền dữ liệu trên cả 4 kênh RMT
  for(int i=0;i<4;i++)
    rmt_transmit( txChan[i], enc[i], sym[i], sizeof(sym[i]), &cfg);
}
// Hàm cấu hình và khởi tạo các kênh phần cứng RMT
bool initRMT(){
  for(int i=0;i<4;i++){
    rmt_tx_channel_config_t ch = {};

    ch.gpio_num          = ESC_PINS[i];
    ch.clk_src           = RMT_CLK_SRC_DEFAULT;
    ch.resolution_hz     = RMT_RES_HZ;
    ch.mem_block_symbols = 48;
    ch.trans_queue_depth = 4;

    if(rmt_new_tx_channel(&ch, &txChan[i]) != ESP_OK) { return false; }

    rmt_copy_encoder_config_t ec = {};
    rmt_new_copy_encoder(&ec, &enc[i]);
    rmt_enable(txChan[i]);
  }
    return true;
}
// Hàm Arm ESC
void armESCs(){
  uint32_t start = millis();
  while(millis() - start < 3000){
    sendMotors(0,0,0,0);
    delayMicroseconds(500);
  }
}
uint16_t pwmToDshot(float pwm){
  pwm = constrain(pwm, 1000, 2000);
  return map((int)pwm, 1000, 2000, 48, 2000);
}

// ============= RECEIVER =============
volatile int ReceiverValue[6];
bool hasUpdate = false;
// Cấu trúc định nghĩa dữ liệu cho một chân đọc kênh PWM
struct ReadChannel {
  const uint8_t pin;                  // Số chân GPIO cấu hình nhận xung
  volatile unsigned long startTime;   // Thời điểm bắt đầu xuất hiện xung cao (HIGH)
  volatile unsigned long pulseWidth;  // Độ rộng của xung đo được (từ 1000us đến 2000us)
  volatile bool NewData;
};
// Khai báo mảng gán cấu hình chân thực tế cho 6 kênh điều khiển
ReadChannel channels[6] = {
  {4, 0, 0, false},
  {5, 0, 0, false},
  {6, 0, 0, false},
  {7, 0, 0, false},
  {15, 0, 0, false},
  {16, 0, 0, false} 
};
// Hàm xử lý ngắt (ISR) chạy khi có sự thay đổi trạng thái chân (Lên/Xuống) để đo độ rộng xung PWM
void IRAM_ATTR handlePWM(void* arg) {
  ReadChannel* ch= static_cast<ReadChannel*>(arg);
  if (digitalRead(ch->pin) == HIGH) 
    ch->startTime = micros();   // Ghi lại thời điểm bắt đầu lên mức cao
  else{
    unsigned long width = micros() - ch->startTime;   // Tính toán thời gian duy trì mức cao
    if (width > 999 && width < 2001) {                // Lọc bỏ các xung nhiễu ngoài dải tiêu chuẩn
      ch->pulseWidth = width; 
      ch->NewData = true;
    }
  }
}
// Hàm sao chép dữ liệu từ các biến ngắt vào mảng toàn cục một cách an toàn (tránh tranh chấp dữ liệu)
void read_receiver() {
  noInterrupts();       // Tạm khóa ngắt để quá trình copy dữ liệu không bị đứt đoạn giữa chừng
  for (int i = 0; i < 6; i++){
    ReceiverValue[i] = channels[i].pulseWidth;
    if (channels[i].NewData){
      hasUpdate = true; channels[i].NewData = false;
    }
  }
  interrupts();         // Mở lại ngắt sau khi hoàn tất
}

//=============== KALMAN 1 chiều ===================
float KalmanAngleRoll=0, KalmanUncertaintyAngleRoll=0;
float KalmanAnglePitch=0, KalmanUncertaintyAnglePitch=0;
float Kalman1DOutput[]={0,0};

void kalman_1d(
  float KalmanState, 
  float KalmanUncertainty, 
  float KalmanInput, 
  float KalmanMeasurement
){
  // Bước 1: Dự đoán trạng thái mới dựa trên tốc độ góc và thời gian trích mẫu `t`
  KalmanState = KalmanState + (t*KalmanInput);
  KalmanUncertainty = KalmanUncertainty + (t*t*4*4);
  // Bước 2: Tính toán Hệ số Kalman (Kalman Gain)
  float KalmanGain = KalmanUncertainty /(KalmanUncertainty + 3*3);
  // Bước 3: Cập nhật lại góc tối ưu bằng cách bù trừ sai lệch đo đạc thực tế theo hệ số Gain
  KalmanState = KalmanState + KalmanGain*(KalmanMeasurement-KalmanState);
  KalmanUncertainty = (1 - KalmanGain) * KalmanUncertainty;
  Kalman1DOutput[0] = KalmanState; 
  Kalman1DOutput[1] = KalmanUncertainty;
}

//=============== KALMAN 2 chiều ================
float AltitudeKalman, VelocityVerticalKalman;
float var_A = 100.0;      // Phương sai nhiễu của gia tốc kế trục Z
float var_baro = 1000.0;  // Phương sai nhiễu của cảm biến áp suất (Khí áp kế)

BLA::Matrix<2, 1, float> S, G, K;       // S: Trạng thái [Độ cao; Vận tốc], G: Ma trận điều khiển, K: Hệ số Kalman Gain
BLA::Matrix<2, 2, float> F, Q, P, I;    // F: Chuyển trạng thái, Q: Nhiễu hệ thống, P: Sai số hiệp biến, I: Ma trận đơn vị
BLA::Matrix<1, 2, float> H;             // H: Ma trận đo lường quan sát
BLA::Matrix<1, 1, float> M, R, L, Acc;  // M: Đo thực tế từ Baro, R: Nhiễu cảm biến, Acc: Gia tốc đầu vào
// Hàm dung hợp gia tốc dọc (Accel Z) và độ cao khí áp để ước lượng chính xác độ cao và vận tốc dọc

void kalman_2d(float input1, float input2) {
  Acc = { input1 };
  M = { input2 };
  // Dự đoán
  S = F * S + G * Acc;
  P = F * P * ~F + Q; 
  // Cập nhật
  L = H * P * ~H + R;
  K = P * ~H * Inverse(L);
  S = S + K * (M - H * S);
  P = (I - K * H) * P;

  AltitudeKalman = S(0);
  VelocityVerticalKalman = S(1);
}

//=========== PID =============
float PIDReturn[] = {0, 0, 0};

void pid_equation(
  float Error, 
  float P, float I, float D, 
  float PrevError, 
  float PrevIterm
){
  float Pterm = P * Error;
  float Iterm = PrevIterm +( I * (Error + PrevError) * (t/2));
  if (Iterm > 400) Iterm = 400; 
  else if (Iterm < -400) Iterm = -400;
  float Dterm = D *( (Error - PrevError)/t);
  float PIDOutput = Pterm + Iterm + Dterm;
  if (PIDOutput > 400) PIDOutput = 400; 
  else if (PIDOutput < -400) PIDOutput = -400;
  
  PIDReturn[0] = PIDOutput; 
  PIDReturn[1] = Error; 
  PIDReturn[2] = Iterm;
}

//================== GPS và Web ===================
volatile float lastLat = 0;       // Vĩ độ mới nhất cập nhật từ GPS
volatile float lastLon = 0;       // Kinh độ mới nhất cập nhật từ GPS
volatile float lastSpeed = 0;     // Tốc độ di chuyển mặt đất (km/h)
volatile float lastCourse = 0;    // Hướng mũi drone di chuyển so với hướng Bắc (0 - 360 độ)
volatile float lastAlt = 0;       // Độ cao so với mực nước biển do vệ tinh tính toán (m)
volatile bool hasFix = false;     // Cờ trạng thái báo GPS đã khóa thành công tọa độ (bắt đủ vệ tinh)
volatile int lastSats = 0;        // Số lượng vệ tinh hiện đang kết nối được
volatile unsigned long lastFixTime = 0;   // Lưu mốc thời gian nhận dữ liệu GPS thành công cuối cùng
volatile bool loggingEnabled = false;     // Cờ cho phép bắt đầu ghi lại quỹ đạo đường bay thực tế
volatile bool loggingStarted = false;     // Cờ đánh dấu đã khởi tạo điểm xuất phát ghi quỹ đạo thành công
volatile float startLat = 0.0;    // Vĩ độ tại điểm xuất phát (gốc tọa độ)
volatile float startLon = 0.0;    // Kinh độ tại điểm xuất phát (gốc tọa độ)

volatile bool hasRefLine = false;   // Cờ báo hiệu đã tính toán xong khung đường bay hình vuông tham chiếu ảo
float refLat[5];                    // Mảng chứa tọa độ vĩ độ của 5 đỉnh hình vuông tham chiếu (Đỉnh 5 trùng Đỉnh 1 để khép kín)
float refLon[5];                    // Mảng chứa tọa độ kinh độ của 5 đỉnh hình vuông tham chiếu
const float SQUARE_SIDE_LEN = 5.0f; // Chiều dài cạnh hình vuông 5m
#ifndef DEG_TO_RAD
#define DEG_TO_RAD 0.01745329251994329577   // Hệ số đổi đổi từ góc Độ sang góc Radian
#endif
bool CH6_On = false;
bool prevCH6_On = false;
void handleRoot(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: text/html; charset=utf-8");
  client.println("Connection: close");
  client.println();

  client.println("<!DOCTYPE html>");
  client.println("<html><head><meta charset='utf-8'>");
  client.println("<title>ESP32 GPS Tracker</title>");
  client.println("<meta name='viewport' content='width=device-width, initial-scale=1.0'>");
  client.println("<link rel='stylesheet' href='https://unpkg.com/leaflet@1.7.1/dist/leaflet.css'/>");
  client.println("<script src='https://unpkg.com/leaflet@1.7.1/dist/leaflet.js'></script>");
  client.println("<style>");
  client.println("html,body{margin:0;padding:0;height:100%;}");
  client.println("#map{height:90%;}");
  client.println("#status{height:10%;padding:8px;font-family:sans-serif;font-size:14px;box-sizing:border-box;}");
  client.println("</style>");
  client.println("</head><body>");
  client.println("<div id='status'>Đang tải dữ liệu GPS...</div>");
  client.println("<div id='map'></div>");
  client.println("<script>");

  client.println("var map=L.map('map').setView([10.762622,106.660172],13);");
  client.println("L.tileLayer('https://{s}.tile.openstreetmap.org/{z}/{x}/{y}.png',{maxZoom:19}).addTo(map);");
  client.println("var marker=L.marker([10.762622,106.660172]).addTo(map);");
  client.println("var polyline=L.polyline([], {color:'red'}).addTo(map);");  // quỹ đạo thực tế
  client.println("var refLine=L.polyline([], {color:'blue'}).addTo(map);");  // đường tham chiếu 10m

  client.println("function updateFromServer(){");
  client.println("  fetch('/data').then(r=>r.json()).then(data=>{");
  client.println("    if(data.hasFix){");
  client.println("      var latlng=[data.lat, data.lon];");
  client.println("      marker.setLatLng(latlng);");
  client.println("      if(data.path && data.path.length>0){");
  client.println("        polyline.setLatLngs(data.path);");
  client.println("        map.fitBounds(polyline.getBounds(), {maxZoom:18});");
  client.println("      } else {");
  client.println("        map.setView(latlng, 18);");
  client.println("      }");
  client.println("      if(data.hasRef && data.ref && data.ref.length>0){");
  client.println("        refLine.setLatLngs(data.ref);");
  client.println("      } else {");
  client.println("        refLine.setLatLngs([]);");
  client.println("      }");
  client.println("      var popupHtml='* Vị trí hiện tại<br>' +");
  client.println("        '* Tốc độ: ' + data.speed.toFixed(1) + ' km/h<br>' +");
  client.println("        '* Hướng: ' + data.course.toFixed(1) + '°<br>' +");
  client.println("        '* Độ cao: ' + data.altitude.toFixed(1) + ' m<br>' +");
  client.println("        '* Vệ tinh: ' + data.sats;");
  client.println("      marker.bindPopup(popupHtml).openPopup();");
  client.println("      var statusText='GPS OK - Sats: ' + data.sats;");
  client.println("      if(data.logging){ statusText += ' | ĐANG GHI QUỸ ĐẠO (CH6 ON)'; }");
  client.println("      document.getElementById('status').innerText=statusText;");
  client.println("    } else {");
  client.println("      document.getElementById('status').innerText=' Chưa có kết nối GPS hoặc chưa bắt được tín hiệu vệ tinh. Vui lòng kiểm tra nguồn và dây RX/TX của module GPS.';");
  client.println("      refLine.setLatLngs([]);");
  client.println("    }");
  client.println("  }).catch(e=>{console.log(e);});");
  client.println("}");
  client.println("setInterval(updateFromServer, 1000);");
  client.println("updateFromServer();");
  client.println("</script>");

  client.println("</body></html>");
}
// Hàm đóng gói toàn bộ trạng thái hoạt động và mảng tọa độ GPS thành chuỗi dữ liệu JSON gửi qua Web API
void handleData(WiFiClient& client) {
  client.println("HTTP/1.1 200 OK");
  client.println("Content-Type: application/json");
  client.println("Connection: close");
  client.println();

  client.print("{");

  client.print("\"hasFix\":");
  client.print(hasFix ? "true" : "false");
  client.print(",\"lat\":");
  client.print(lastLat, 6);
  client.print(",\"lon\":");
  client.print(lastLon, 6);
  client.print(",\"speed\":");
  client.print(lastSpeed, 2);
  client.print(",\"course\":");
  client.print(lastCourse, 2);
  client.print(",\"altitude\":");
  client.print(lastAlt, 2);
  client.print(",\"sats\":");
  client.print(lastSats);
  client.print(",\"logging\":");
  client.print(loggingEnabled ? "true" : "false");
  client.print(",\"hasRef\":");
  client.print(hasRefLine ? "true" : "false");
  // Đường thực tế
  client.print(",\"path\":[");
  for (int i = 0; i < pointCount; i++) {
    client.print("[");
    client.print(latHistory[i], 6);
    client.print(",");
    client.print(lonHistory[i], 6);
    client.print("]");
    if (i < pointCount - 1) client.print(",");
  }
  client.print("]");
  // Đường tham chiếu HÌNH VUÔNG (5 điểm)
  client.print(",\"ref\":[");
  if (hasRefLine) {
    for (int i = 0; i < 5; i++) {
      client.print("[");
      client.print(refLat[i], 6);
      client.print(",");
      client.print(refLon[i], 6);
      client.print("]");
      if (i < 4) client.print(",");
    }
  }
  client.print("]");
  client.print("}");
}
void GPSWebTask(void *pvParameters)
{
  while (true) {
    // Đọc dữ liệu từ GPS
    while (GPSserial.available()) {
      gps.encode(GPSserial.read());
    }
    // Đọc kênh CH6 
    prevCH6_On = CH6_On;
    CH6_On = (ReceiverValue[5] > 1500);  // ngưỡng: >1500us coi như ON
    // Phát hiện cạnh lên: CH6 OFF -> ON => bắt đầu ghi quỹ đạo mới
    if (!prevCH6_On && CH6_On) {
      loggingEnabled = true;
      loggingStarted = false;
      hasRefLine = false;
      pointCount = 0;   // reset quỹ đạo cũ
      Serial.println("BAT DAU GHI QUY DAO");
    }
    // Phát hiện cạnh xuống: CH6 ON -> OFF => dừng ghi
    if (prevCH6_On && CH6_On) {
      loggingEnabled = false;
      Serial.println("DUNG GHI QUY DAO");
    }
    // Nếu có dữ liệu GPS mới
    if (gps.location.isUpdated()) {
      lastLat = gps.location.lat();
      lastLon = gps.location.lng();
      lastSpeed = gps.speed.kmph();
      lastCourse = gps.course.deg();
      lastAlt = gps.altitude.meters();
      lastSats = gps.satellites.value();
      hasFix = gps.location.isValid();
      lastFixTime = millis();
      // Nếu CH6 đang ON và có fix GPS -> xử lý quỹ đạo + đường tham chiếu
      if (loggingEnabled && hasFix) {
        // Lần đầu tiên sau khi bật CH6: lấy điểm bắt đầu + tạo đường tham chiếu hinhvuong
        if (!loggingStarted) {
          startLat = lastLat;
          startLon = lastLon;
          // Lấy hướng mũi hiện tại của drone (Heading)
          float currentHeading = gps.course.isValid() ? gps.course.deg() : 0.0f;
          // --- TÍNH TOÁN HÌNH VUÔNG 5M ---
          // Điểm 0: Vị trí xuất phát
          refLat[0] = startLat;
          refLon[0] = startLon;
          // Hệ số chuyển đổi mét sang độ
          float metersPerLat = 111320.0f;
          float metersPerLon = 111320.0f * cos(startLat * DEG_TO_RAD);
          // --- Cạnh 1: Tiến 5m (Theo hướng Heading) ---
          float rad1 = currentHeading * DEG_TO_RAD;
          float dLat1 = (SQUARE_SIDE_LEN * cos(rad1)) / metersPerLat;
          float dLon1 = (SQUARE_SIDE_LEN * sin(rad1)) / metersPerLon;
          refLat[1] = refLat[0] + dLat1;
          refLon[1] = refLon[0] + dLon1;
          // --- Cạnh 2: Sang phải 5m (Heading + 90 độ) ---
          float rad2 = (currentHeading + 90.0f) * DEG_TO_RAD;
          float dLat2 = (SQUARE_SIDE_LEN * cos(rad2)) / metersPerLat;
          float dLon2 = (SQUARE_SIDE_LEN * sin(rad2)) / metersPerLon;
          refLat[2] = refLat[1] + dLat2;
          refLon[2] = refLon[1] + dLon2;
          // --- Cạnh 3: Lùi 5m (Heading + 180 độ) ---
          float rad3 = (currentHeading + 180.0f) * DEG_TO_RAD;
          float dLat3 = (SQUARE_SIDE_LEN * cos(rad3)) / metersPerLat;
          float dLon3 = (SQUARE_SIDE_LEN * sin(rad3)) / metersPerLon;
          refLat[3] = refLat[2] + dLat3;
          refLon[3] = refLon[2] + dLon3;
          // --- Cạnh 4: Về điểm xuất phát (Khép kín hình vuông) ---
          refLat[4] = refLat[0];
          refLon[4] = refLon[0];

          hasRefLine = true;
          loggingStarted = true;
        }
        if (pointCount < MAX_POINTS) {
          latHistory[pointCount] = lastLat;
          lonHistory[pointCount] = lastLon;
          pointCount++;
        }else {
          for (int i = 1; i < MAX_POINTS; i++) {
            latHistory[i - 1] = latHistory[i];
            lonHistory[i - 1] = lonHistory[i];
          }
          latHistory[MAX_POINTS - 1] = lastLat;
          lonHistory[MAX_POINTS - 1] = lastLon;
        }
      }
    }
    if (hasFix && millis() - lastFixTime > 5000){
      hasFix = false;
    }
    // ================= WEB SERVER =================
    WiFiClient client = server.available();
    if (client) {
      unsigned long start = millis();
      while (!client.available() && millis() - start < 500) {
        vTaskDelay(1);
      }
      if (client.available()) {
        String req = client.readStringUntil('\r');
        client.readStringUntil('\n');
        while (client.available()) client.read();
        if (req.indexOf("GET /data") >= 0) {
          handleData(client);
        } else {
          handleRoot(client);
        }
        client.stop();
      }
    }
    vTaskDelay(1);
  }
}

// =================== AUTO MISSION ===================
const int MISSION_SPEED = 100;       // Nghiêng ~10 độ (0.1 * 100).
const int MISSION_TIME_SQ = 3000;    // Thời gian bay mỗi cạnh (3s)
const int MISSION_HOVER_TIME = 3000; // Thời gian nghỉ giữa các cạnh (3s)

boolean auto_mode = false;           // Trạng thái bật/tắt toàn bộ chế độ bay tự động tổng thể
boolean auto_mission_active = false;  // Cờ báo hiệu quy trình tự động đang trong trạng thái kích hoạt chạy
byte auto_mission_phase = 0;          // Biến quản lý trạng thái các bước bay
unsigned long auto_mission_phase_start = 0;   // Ghi nhớ mốc thời gian bắt đầu bước hiện tại nhằm so khớp Timer hành trình
boolean auto_mode_prev = false;      // Biến lưu trạng thái công tắc ở chu kỳ trước để nhận diện thao tác gạt bật

void update_auto_mission(
  float &target_roll, 
  float &target_pitch, 
  float &target_yaw
) {
  // CH6 > 1700 để kích hoạt
  bool auto_switch = (ReceiverValue[5] > 1700);
  auto_mode = auto_switch; // Gạt lên là ON, gạt xuống là OFF hoàn toàn
  // An toàn: Ngắt khi chưa Arm (Throttle < 1050)
  if (ReceiverValue[2] < 1050) {
    auto_mission_active = false;
    auto_mission_phase = 0;
    auto_mode = false;
    auto_mode_prev = false;
    return;
  }
  // Manual Override: Ngắt nếu người lái đụng vào tay cầm (ngưỡng 80)
  int manual_threshold = 80;
  if (abs(ReceiverValue[0] - 1500) > manual_threshold || 
      abs(ReceiverValue[1] - 1500) > manual_threshold || 
      abs(ReceiverValue[3] - 1500) > manual_threshold) {
      
      if (auto_mission_active) {
          Serial.println(">>> CAN THIEP BANG TAY! Huy che do tu dong.");
          auto_mission_active = false; 
          auto_mission_phase = 0;
      }
  }
  // Khởi động Mission nếu bật công tắc + tay gạt đang ở giữa
  if (!auto_mode_prev && auto_mode) {
    if (abs(ReceiverValue[0] - 1500) < manual_threshold && abs(ReceiverValue[1] - 1500) < manual_threshold) {
        auto_mission_active = true;
        auto_mission_phase = 1;
        auto_mission_phase_start = millis();
        Serial.println(">>> BAT DAU: MISSION HINH VUONG");
    } else {
        Serial.println(">>>Vui long tha tay can gat ve giua!");
    }
  }
  auto_mode_prev = auto_mode;
  if (!auto_mode) {  
    auto_mission_phase = 0; 
    return; 
  }
  // Quản lý trạng thái bằng Timer
  unsigned long now_ms = millis();
  unsigned long elapsed = now_ms - auto_mission_phase_start;
  // Các phase lẻ (1, 3, 5, 7) dùng thời gian di chuyển, phase chẵn (2, 4, 6, 8) dùng thời gian giữ cân bằng 
  unsigned long time_limit = (auto_mission_phase % 2 != 0) ? MISSION_TIME_SQ : MISSION_HOVER_TIME;

  if (elapsed >= time_limit) {
    auto_mission_phase++;
    auto_mission_phase_start = now_ms;    // Reset mốc thời gian cho bước kế tiếp
    // Debug luồng bay
    if(auto_mission_phase == 2) Serial.println("-> HOVER 1 (Goc 1)");
    else if(auto_mission_phase == 3) Serial.println("-> MOVE 2: SANG PHAI");
    else if(auto_mission_phase == 4) Serial.println("-> HOVER 2 (Goc 2)");
    else if(auto_mission_phase == 5) Serial.println("-> MOVE 3: LUI");
    else if(auto_mission_phase == 6) Serial.println("-> HOVER 3 (Goc 3)");
    else if(auto_mission_phase == 7) Serial.println("-> MOVE 4: SANG TRAI");
    else if(auto_mission_phase == 8) Serial.println("-> HOVER 4 (Finish)");
    else if(auto_mission_phase > 8) {
      Serial.println(">>> HOAN THANH MISSION. Tra quyen dieu khien!");
      auto_mission_phase = 0;
      auto_mode = false;
      return;
    }
  }
  // Gửi tín hiệu bay tự động, ghi đè hoàn toàn tay cầm
  target_roll = 1500;
  target_pitch = 1500;
  target_yaw = 1500;
  // Phase Lẻ là giai đoạn Di chuyển (Lệch 10 độ = 100 pwm)
  if (auto_mission_phase == 1) { 
    target_pitch -= MISSION_SPEED;  // Cạnh 1: TIẾN
  } else if (auto_mission_phase == 3) { 
    target_roll += MISSION_SPEED;   // Cạnh 2: PHẢI
  } else if (auto_mission_phase == 5) { 
    target_pitch += MISSION_SPEED;  // Cạnh 3: LÙI
  } else if (auto_mission_phase == 7) { 
    target_roll -= MISSION_SPEED;   // Cạnh 4: TRÁI
  }
}

// ============================== SETUP ==============================
void setup() {
  Serial.begin(115200);
  GPSserial.begin(9600, SERIAL_8N1, RXD1, TXD1);
  pinMode(14, OUTPUT);

  // RECEIVER
  for (int i = 0; i < 6; i++){
    pinMode(channels[i].pin, INPUT_PULLDOWN);
    attachInterruptArg(
      digitalPinToInterrupt(channels[i].pin), handlePWM, &channels[i], CHANGE
    );
  }
  delay(100);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\n Kết nối WiFi thành công");
  Serial.print(" IP của ESP32: ");
  Serial.println(WiFi.localIP());
  
  // MPU6050
  Wire.setClock(400000);
  Wire.begin(8,9);
  delay(250);
  Wire.beginTransmission(0x68); 
  Wire.write(0x1A); 
  Wire.write(0x05); 
  Wire.endTransmission();
  Wire.beginTransmission(0x68); 
  Wire.write(0x1C); 
  Wire.write(0x10); 
  Wire.endTransmission();     
  Wire.beginTransmission(0x68); 
  Wire.write(0x6B); 
  Wire.write(0x00); 
  Wire.endTransmission();

  // BMP280
  if (!bmp.begin(0x76)) { 
    Serial.println("BMP280 connection failed");
  } else {
    bmp.setSampling(Adafruit_BMP280::MODE_NORMAL,
                    Adafruit_BMP280::SAMPLING_X2,
                    Adafruit_BMP280::SAMPLING_X16,
                    Adafruit_BMP280::FILTER_X16,
                    Adafruit_BMP280::STANDBY_MS_1);        
    Serial.println("Calibrating Altitude...");
    float sumAlt = 0;
    for (int i = 0; i < 5000; i++) {
      sumAlt += bmp.readAltitude(seaLevelhPa);
      delay(1);
    }
    refAltitude = (sumAlt / 5000.0) * 100.0; // cm
  }
  // Khởi tạo các ma trận Kalman_2D
  S = { 0.0, 0.0 };
  F = { 1.0, 0.004, 
        0.0, 1.0 };
  Acc = { 0 };
  G = { 0.5f * 0.004 * 0.004, 0.004 };
  Q = G * var_A * ~G;
  M = { 0.0 };
  H = { 1.0, 0.0 };
  I = {1, 0, 0, 1};
  R = { var_baro };
  P = { 0.0, 0.0, 
        0.0, 0.0 };
  S = { 0.0 };
  K = { 0.0, 0.0 };
  // ---------------------------------------------------

  digitalWrite(14, HIGH);

  if(!initRMT()) { while(1); }
  armESCs();

  digitalWrite(14, LOW); 
  delay(1000); 
  digitalWrite(14, HIGH);

  calibrateMPU();

  delay(2000); 
  digitalWrite(14, LOW);

  server.begin();
  Serial.println("GPS/Web task running on Core 0");

  xTaskCreatePinnedToCore(GPSWebTask, "GPS_WEB", 12000, NULL, 1, &GPSWebTaskHandle, 0);

  LoopTimer = micros();
}

// ============================== LOOP ==============================
void loop() {
  read_receiver();
  float Roll = ReceiverValue[0];
  float Pitch = ReceiverValue[1];
  float Yaw = ReceiverValue[3];
  if (Roll > 1490 && Roll < 1510) Roll = 1500;
  if (Pitch > 1490 && Pitch < 1510) Pitch = 1500;
  if (Yaw > 1490 && Yaw < 1510) Yaw = 1500;

  // Đọc BMP280 mỗi 4 vòng lặp (khoảng 62.5Hz)
  if (++bmp_read_counter >= 4) {
      measured_alt = (bmp.readAltitude(seaLevelhPa) * 100.0) - refAltitude; 
      bmp_read_counter = 0;
  }
  
  gyro_signals();
  RateRoll -= RateCalibrationRoll; 
  RatePitch -= RateCalibrationPitch; 
  RateYaw -= RateCalibrationYaw;
  AccX -= AccXCalibration; 
  AccY -= AccYCalibration; 
  AccZ -= AccZCalibration;

  AngleRoll = atan(AccY / sqrt(AccX*AccX + AccZ*AccZ))*57.29;
  AnglePitch = -atan(AccX / sqrt(AccY*AccY + AccZ*AccZ))*57.29;

  kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, RateRoll, AngleRoll);
  KalmanAngleRoll = Kalman1DOutput[0]; 
  KalmanUncertaintyAngleRoll = Kalman1DOutput[1];

  kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, RatePitch, AnglePitch);
  KalmanAnglePitch = Kalman1DOutput[0]; 
  KalmanUncertaintyAnglePitch = Kalman1DOutput[1];
  // Phép xoay ma trận lượng giác chuyển đổi vec-tơ gia tốc thô trục Z sang hệ quy chiếu quán tính Trái Đất
  float AccZInertial = -sin(AnglePitch * (3.142/180)) * AccX
                     + cos(AnglePitch * (3.142/180)) * sin(AngleRoll * (3.142/180)) * AccY
                     + cos(AnglePitch * (3.142/180)) * cos(AngleRoll * (3.142/180)) * AccZ;

  // Loại bỏ hằng số trọng lực 1G tĩnh, chuyển đổi đơn vị từ lực G sang gia tốc cm/s^2
  AccZInertial = (AccZInertial - 1) * 9.81 * 100;

  kalman_2d(AccZInertial, measured_alt);
  
  DesiredAngleRoll = 0.1 * (Roll - 1500);
  DesiredAnglePitch = 0.1 * (Pitch - 1500);
  DesiredRateYaw = - 0.15 * (Yaw - 1500);

  update_auto_mission(Roll, Pitch, Yaw);    //Xử lý bay tự động 

  //=============== BỘ ĐIỀU KHIỂN ĐỘ CAO ===============
  AltHoldEnabled = (ReceiverValue[4] > 1500 && ReceiverValue[2] > 1100);

  if (AltHoldEnabled) {
    // Khi vừa gạt công tắc kích hoạt giữ độ cao
    if (!PrevAltHoldEnabled) {
        TargetAltitude = AltitudeKalman;  // Lưu mốc độ cao
        HoverThrottle = ReceiverValue[2]; // Lưu mốc tay ga
        PrevItermAlt = 0;
        PrevErrorAlt = 0;
    }
    ErrorAlt = TargetAltitude - AltitudeKalman;
    pid_equation(ErrorAlt, PAlt, IAlt, DAlt, PrevErrorAlt, PrevItermAlt);
    float ThrottleAdjustment = PIDReturn[0];
    PrevErrorAlt = PIDReturn[1];
    PrevItermAlt = PIDReturn[2];

    InputThrottle = HoverThrottle + ThrottleAdjustment;
  } else {
    InputThrottle = ReceiverValue[2];
    PrevItermAlt = 0;
    PrevErrorAlt = 0;
  }
  PrevAltHoldEnabled = AltHoldEnabled;

  ErrorAngleRoll = DesiredAngleRoll - KalmanAngleRoll;
  ErrorAnglePitch = DesiredAnglePitch - KalmanAnglePitch;

  //===== PID của Angle =====
  pid_equation(ErrorAngleRoll, PAngleRoll, IAngleRoll, DAngleRoll, PrevErrorAngleRoll, PrevItermAngleRoll);
  DesiredRateRoll=PIDReturn[0]; 
  PrevErrorAngleRoll=PIDReturn[1]; 
  PrevItermAngleRoll=PIDReturn[2];
  
  pid_equation(ErrorAnglePitch, PAnglePitch, IAnglePitch, DAnglePitch, PrevErrorAnglePitch, PrevItermAnglePitch);
  DesiredRatePitch=PIDReturn[0]; 
  PrevErrorAnglePitch=PIDReturn[1]; 
  PrevItermAnglePitch=PIDReturn[2];

  ErrorRateRoll = DesiredRateRoll - RateRoll;
  ErrorRatePitch = DesiredRatePitch - RatePitch;
  ErrorRateYaw = DesiredRateYaw - RateYaw;

  //===== PID của Roll/Pitch/Yaw =====
  pid_equation(ErrorRateRoll, PRateRoll, IRateRoll, DRateRoll, PrevErrorRateRoll, PrevItermRateRoll);
  InputRoll = PIDReturn[0]; 
  PrevErrorRateRoll = PIDReturn[1]; 
  PrevItermRateRoll = PIDReturn[2];

  pid_equation(ErrorRatePitch, PRatePitch, IRatePitch, DRatePitch, PrevErrorRatePitch, PrevItermRatePitch);
  InputPitch = PIDReturn[0]; 
  PrevErrorRatePitch = PIDReturn[1]; 
  PrevItermRatePitch = PIDReturn[2];

  pid_equation(ErrorRateYaw, PRateYaw, IRateYaw, DRateYaw, PrevErrorRateYaw, PrevItermRateYaw);
  InputYaw = PIDReturn[0]; 
  PrevErrorRateYaw = PIDReturn[1]; 
  PrevItermRateYaw = PIDReturn[2];

  //===== Motor =====
  if (InputThrottle > 1900) InputThrottle = 1900;

  MotorInput1 =  (InputThrottle - InputRoll - InputPitch - InputYaw); 
  MotorInput2 =  (InputThrottle - InputRoll + InputPitch + InputYaw); 
  MotorInput3 =  (InputThrottle + InputRoll + InputPitch - InputYaw); 
  MotorInput4 =  (InputThrottle + InputRoll - InputPitch + InputYaw); 

  if (MotorInput1 > 2000) MotorInput1 = 1999;
  if (MotorInput2 > 2000) MotorInput2 = 1999;
  if (MotorInput3 > 2000) MotorInput3 = 1999;
  if (MotorInput4 > 2000) MotorInput4 = 1999;

  if (ReceiverValue[2] < 1050 ) {  
    sendMotors(0,0,0,0);
    // Reset PID
    PrevErrorRateRoll=0; PrevErrorRatePitch=0; PrevErrorRateYaw=0;
    PrevItermRateRoll=0; PrevItermRatePitch=0; PrevItermRateYaw=0;
    PrevErrorAngleRoll = 0; PrevErrorAnglePitch = 0;
    PrevItermAngleRoll = 0; PrevItermAnglePitch = 0;
    PrevItermAlt = 0;
    PrevErrorAlt = 0;
    return;
  }

  // Gửi tín hiệu tới ESC
  sendMotors(
    pwmToDshot(MotorInput1),
    pwmToDshot(MotorInput2),
    pwmToDshot(MotorInput3),
    pwmToDshot(MotorInput4)
  );

  while (micros() - LoopTimer < (t*1000000));
  LoopTimer = micros();
}