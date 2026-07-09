#include <WiFi.h>
#include <WebServer.h>
#include <Wire.h>
#include <Adafruit_NeoPixel.h>

#define PIN 48
#define NumberLED 1
Adafruit_NeoPixel pixels(NumberLED, PIN, NEO_GRB + NEO_KHZ800);

// ================= WIFI =================
const char* ssid = "Lucifer";
const char* password = "12345679";
WebServer server(80);

// Task Handle cho WebServer
TaskHandle_t WebServerTaskHandle = NULL;

//=========== Gyro Value ===========
float RatePitch, RateRoll, RateYaw;
float RateCalibrationPitch, RateCalibrationRoll, RateCalibrationYaw,AccXCalibration,AccYCalibration,AccZCalibration;

float InputRoll, InputThrottle, InputPitch, InputYaw;
float DesiredRateRoll, DesiredRatePitch, DesiredRateYaw;
float ErrorRateRoll, ErrorRatePitch, ErrorRateYaw;
float PrevErrorRateRoll, PrevErrorRatePitch, PrevErrorRateYaw;
float PrevItermRateRoll, PrevItermRatePitch, PrevItermRateYaw;

float PRateRoll = 0;
float IRateRoll = 0;
float DRateRoll = 0;

float PRatePitch = 0;
float IRatePitch = 0;
float DRatePitch = 0;

float PRateYaw = 0;
float IRateYaw = 0;
float DRateYaw = 0;

//============= Acc Value =============
float AccX, AccY, AccZ;
float AngleRoll, AnglePitch;

float DesiredAngleRoll, DesiredAnglePitch;
float ErrorAngleRoll, ErrorAnglePitch;
float PrevErrorAngleRoll, PrevErrorAnglePitch;
float PrevItermAngleRoll, PrevItermAnglePitch;

float PAngleRoll=0; float PAnglePitch=PAngleRoll;
float IAngleRoll=0; float IAnglePitch=IAngleRoll;
float DAngleRoll=0; float DAnglePitch=DAngleRoll;

//=========== Setup ESC ===========
#define ESC_FREQUENCY   250
#define ESC_RESOLUTION  12

#define PWM_MAX         4095
#define PWM_PERIOD_US   4000
uint32_t LoopTimer;
float t=0.004;      //time cycle

float MotorInput1, MotorInput2, MotorInput3, MotorInput4;

#define ESC1_PIN 11
#define ESC2_PIN 10
#define ESC3_PIN 13
#define ESC4_PIN 12

void writeESC(uint8_t pin, uint16_t pulse_us) {
  pulse_us = constrain(pulse_us, 1000, 2000);
  uint32_t duty = ((uint32_t)pulse_us * PWM_MAX) / PWM_PERIOD_US;
  ledcWrite(pin, duty);
}
void armESCs() {
  writeESC(ESC1_PIN, 1000);
  writeESC(ESC2_PIN, 1000);
  writeESC(ESC3_PIN, 1000);
  writeESC(ESC4_PIN, 1000);
  delay(3000);
}

// ============= RECEIVER =============
int ReceiverValue[4];
bool hasUpdate = false;

struct ReadChannel {
  const uint8_t pin;
  volatile unsigned long startTime;
  volatile unsigned long pulseWidth;
  volatile bool NewData;
};
ReadChannel channels[4] = {
  {4, 0, 0, false},
  {5, 0, 0, false},
  {6, 0, 0, false},
  {7, 0, 0, false}
};
void IRAM_ATTR handlePWM(void* arg) {
  ReadChannel* ch = static_cast<ReadChannel*>(arg);
  if (digitalRead(ch->pin) == HIGH)
    ch->startTime = micros();
  else {
    unsigned long width = micros() - ch->startTime;
    if (width > 999 && width < 2001) {
      ch->pulseWidth = width;
      ch->NewData = true;
    }
  }
}
void read_receiver() {
  noInterrupts();
  for (int i = 0; i < 4; i++) {
    ReceiverValue[i] = channels[i].pulseWidth;
    if (channels[i].NewData) {
      hasUpdate = true;
      channels[i].NewData = false;
    }
  }
  interrupts();
}

//=============== KALMAN ===================
float KalmanAngleRoll=0, KalmanUncertaintyAngleRoll=2*2;
float KalmanAnglePitch=0, KalmanUncertaintyAnglePitch=2*2;
float Kalman1DOutput[]={0,0};

void kalman_1d(float KalmanState, float KalmanUncertainty, float KalmanInput, float KalmanMeasurement) {
  KalmanState = KalmanState + (t*KalmanInput);
  KalmanUncertainty = KalmanUncertainty + (t*t*4*4);
  float KalmanGain = KalmanUncertainty /(KalmanUncertainty + 3*3);
  KalmanState = KalmanState + KalmanGain*(KalmanMeasurement-KalmanState);
  KalmanUncertainty = (1 - KalmanGain) * KalmanUncertainty;
  Kalman1DOutput[0] = KalmanState; 
  Kalman1DOutput[1] = KalmanUncertainty;
}

//============ Read MPU6050 =============
void gyro_signals() {
  Wire.beginTransmission(0x68);
  Wire.write(0x3B);
  Wire.endTransmission(); 
  Wire.requestFrom(0x68,6);
  int16_t AccXLSB = Wire.read() << 8 | Wire.read();
  int16_t AccYLSB = Wire.read() << 8 | Wire.read();
  int16_t AccZLSB = Wire.read() << 8 | Wire.read();                                          
  Wire.beginTransmission(0x68);
  Wire.write(0x43);
  Wire.endTransmission();
  Wire.requestFrom(0x68,6);
  int16_t GyroX=Wire.read()<<8 | Wire.read();
  int16_t GyroY=Wire.read()<<8 | Wire.read();
  int16_t GyroZ=Wire.read()<<8 | Wire.read();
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

//========= PID ==========
float PIDReturn[]={0, 0, 0};

void pid_equation(float Error, float P , float I, float D, float PrevError, float PrevIterm) 
{
  float Pterm=P*Error;
  float Iterm=PrevIterm+I*(Error+PrevError)*0.004/2;
   
  if (Iterm > 400) 
       Iterm=400;
  else if (Iterm <-400) 
       Iterm=-400;
   
  float Dterm=D*(Error-PrevError)/0.004;
  float PIDOutput= Pterm+Iterm+Dterm;
   
  if (PIDOutput>400) 
       PIDOutput=400;
  else if (PIDOutput <-400) 
       PIDOutput=-400;
  PIDReturn[0]=PIDOutput;
  PIDReturn[1]=Error;
  PIDReturn[2]=Iterm;
}

float complementaryAngleRoll = 0.0f;
float complementaryAnglePitch = 0.0f;

//=========== WebServer HTML ============
String webpage() {
  String page = "<!DOCTYPE html><html><head><meta name='viewport' content='width=device-width, initial-scale=1'>";
  page += "<title>ESP32 PID Tuning</title><style>body{font-family:Arial;text-align:center;background:#111;color:white;}";
  page += "input{width:100px;height:30px;font-size:18px;margin:5px;}button{width:150px;height:40px;font-size:18px;background:green;color:white;border:none;border-radius:10px;}";
  page += ".box{background:#222;padding:20px;margin:20px;border-radius:15px;display:inline-block;}</style></head><body>";
  page += "<h1>ESP32-S3 PID TUNER</h1><form action='/update'>";
  
  page += "<div class='box'><h2>ROLL PID</h2>P:<input type='number' step='0.001' name='rP' value='" + String(PRateRoll,4) + "'><br>I:<input type='number' step='0.001' name='rI' value='" + String(IRateRoll,4) + "'><br>D:<input type='number' step='0.001' name='rD' value='" + String(DRateRoll,4) + "'><br></div>";
  page += "<div class='box'><h2>PITCH PID</h2>P:<input type='number' step='0.001' name='pP' value='" + String(PRatePitch,4) + "'><br>I:<input type='number' step='0.001' name='pI' value='" + String(IRatePitch,4) + "'><br>D:<input type='number' step='0.001' name='pD' value='" + String(DRatePitch,4) + "'><br></div>";
  page += "<div class='box'><h2>ANGLE ROLL PID</h2>P:<input type='number' step='0.001' name='aP' value='" + String(PAngleRoll,4) + "'><br>I:<input type='number' step='0.001' name='aI' value='" + String(IAngleRoll,4) + "'><br>D:<input type='number' step='0.001' name='aD' value='" + String(DAngleRoll,4) + "'><br></div>";
  page += "<div class='box'><h2>YAW PID</h2>P:<input type='number' step='0.001' name='yP' value='" + String(PRateYaw,4) + "'><br>I:<input type='number' step='0.001' name='yI' value='" + String(IRateYaw,4) + "'><br>D:<input type='number' step='0.001' name='yD' value='" + String(DRateYaw,4) + "'><br></div><br>";
  page += "<button type='submit'>UPDATE PID</button></form></body></html>";
  return page;
}

void handleRoot() { server.send(200, "text/html", webpage()); }

void handleUpdate() {
  if(server.hasArg("rP")) PRateRoll = server.arg("rP").toFloat();
  if(server.hasArg("rI")) IRateRoll = server.arg("rI").toFloat();
  if(server.hasArg("rD")) DRateRoll = server.arg("rD").toFloat();

  if(server.hasArg("pP")) PRatePitch = server.arg("pP").toFloat();
  if(server.hasArg("pI")) IRatePitch = server.arg("pI").toFloat();
  if(server.hasArg("pD")) DRatePitch = server.arg("pD").toFloat();

  if(server.hasArg("aP")) { PAngleRoll = server.arg("aP").toFloat(); PAnglePitch = PAngleRoll; }
  if(server.hasArg("aI")) { IAngleRoll = server.arg("aI").toFloat(); IAnglePitch = IAngleRoll; }
  if(server.hasArg("aD")) { DAngleRoll = server.arg("aD").toFloat(); DAnglePitch = DAngleRoll; }

  if(server.hasArg("yP")) PRateYaw = server.arg("yP").toFloat();
  if(server.hasArg("yI")) IRateYaw = server.arg("yI").toFloat();
  if(server.hasArg("yD")) DRateYaw = server.arg("yD").toFloat();
  
  server.send(200, "text/html", webpage());
}

// ================= TASK WEB SERVER (CORE 0) =================
void WebServerTask(void *pvParameters) {
  Serial.print("WebServer Task dang chay tren Core: ");
  Serial.println(xPortGetCoreID());
  
  for(;;) {
    server.handleClient();
    vTaskDelay(pdMS_TO_TICKS(5)); // Delay 5ms de nhuong thoi gian cho core 0 handle task he thong WiFi
  }
}

void setup() {
  Serial.begin(115200);
  pixels.begin();
  pixels.setBrightness(30);

  WiFi.begin(ssid, password);
  Serial.print("Connecting WiFi");
  while(WiFi.status() != WL_CONNECTED) {
    delay(500);
    Serial.print(".");
  }
  Serial.println("\nWiFi connected");
  Serial.print("IP Address: ");
  Serial.println(WiFi.localIP());

  server.on("/", handleRoot);
  server.on("/update", handleUpdate);
  server.begin();
  Serial.println("WebServer started");

  // KHỞI TẠO TÁCH CORE 0 CHO WEB SERVER
  xTaskCreatePinnedToCore(
    WebServerTask,          /* Ham thuc thi Task */
    "WebServerTask",        /* Ten Task */
    8192,                   /* Stack size (8KB de tranh crash vung nho khi handle String) */
    NULL,                   /* Tham so truyen vao */
    1,                      /* Muc do uu tien (Priority) */
    &WebServerTaskHandle,   /* Task Handle */
    0                       /* Ghim vao CORE 0 */
  );

  for (int i = 0; i < 4; i++){
    pinMode(channels[i].pin, INPUT_PULLDOWN);
    attachInterruptArg(digitalPinToInterrupt(channels[i].pin), handlePWM, &channels[i], CHANGE);
  }
  delay(100);
  
  Wire.setClock(400000);
  Wire.begin(8,9);
  delay(250);
  Wire.beginTransmission(0x68);
  Wire.write(0x6B);
  Wire.write(0x00);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1A);
  Wire.write(0x03);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1C);
  Wire.write(0x10);
  Wire.endTransmission();
  Wire.beginTransmission(0x68);
  Wire.write(0x1B); 
  Wire.write(0x8);
  Wire.endTransmission();         

  pixels.setPixelColor(0, pixels.Color(255,0,0));
  pixels.show();

  pinMode(ESC1_PIN, OUTPUT); 
  pinMode(ESC2_PIN, OUTPUT);
  pinMode(ESC3_PIN, OUTPUT);
  pinMode(ESC4_PIN, OUTPUT);

  ledcAttach(ESC1_PIN, ESC_FREQUENCY, ESC_RESOLUTION);
  ledcAttach(ESC2_PIN, ESC_FREQUENCY, ESC_RESOLUTION);
  ledcAttach(ESC3_PIN, ESC_FREQUENCY, ESC_RESOLUTION);
  ledcAttach(ESC4_PIN, ESC_FREQUENCY, ESC_RESOLUTION);
  armESCs();

  pixels.setPixelColor(0, pixels.Color(0,255,0));
  pixels.show();

  calibrateMPU();

  delay(2000);
  pixels.setPixelColor(0, pixels.Color(0,0,255));
  pixels.show();
  delay(2000);
  pixels.clear();
  pixels.show();

  LoopTimer = micros();
}

// ================= FLIGHT CONTROL LOOP (CORE 1 MẶC ĐỊNH) =================
void loop() {
  read_receiver();
  if (ReceiverValue[0] > 1490 && ReceiverValue[0] < 1510) ReceiverValue[0] = 1500;
  if (ReceiverValue[1] > 1490 && ReceiverValue[1] < 1510) ReceiverValue[1] = 1500;
  if (ReceiverValue[3] > 1490 && ReceiverValue[3] < 1510) ReceiverValue[3] = 1500;
  
  gyro_signals();
  RateRoll -= RateCalibrationRoll;
  RatePitch -= RateCalibrationPitch;
  RateYaw -= RateCalibrationYaw;
  AccX -= AccXCalibration ;
  AccY -= AccYCalibration ;
  AccZ -= AccZCalibration;
  
  AngleRoll = atan(AccY/sqrt(AccX*AccX+AccZ*AccZ))* 57.29;
  AnglePitch = -atan(AccX/sqrt(AccY*AccY+AccZ*AccZ))* 57.29;

  kalman_1d(KalmanAngleRoll, KalmanUncertaintyAngleRoll, RateRoll, AngleRoll);
  KalmanAngleRoll = Kalman1DOutput[0];
  KalmanUncertaintyAngleRoll = Kalman1DOutput[1];

  kalman_1d(KalmanAnglePitch, KalmanUncertaintyAnglePitch, RatePitch, AnglePitch);
  KalmanAnglePitch = Kalman1DOutput[0];
  KalmanUncertaintyAnglePitch = Kalman1DOutput[1];

  DesiredAngleRoll = 0.1*(ReceiverValue[0]-1500);
  DesiredAnglePitch = 0.1*(ReceiverValue[1]-1500);
  InputThrottle = ReceiverValue[2];
  DesiredRateYaw = - 0.15*(ReceiverValue[3]-1500);

  ErrorAngleRoll = DesiredAngleRoll - KalmanAngleRoll;
  ErrorAnglePitch = DesiredAnglePitch - KalmanAnglePitch;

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

  pid_equation(ErrorRateRoll, PRateRoll, IRateRoll, DRateRoll, PrevErrorRateRoll, PrevItermRateRoll);
        InputRoll=PIDReturn[0];
        PrevErrorRateRoll=PIDReturn[1];
        PrevItermRateRoll=PIDReturn[2];
  pid_equation(ErrorRatePitch, PRatePitch, IRatePitch, DRatePitch, PrevErrorRatePitch, PrevItermRatePitch);
        InputPitch=PIDReturn[0];
        PrevErrorRatePitch=PIDReturn[1];
        PrevItermRatePitch=PIDReturn[2];
  pid_equation(ErrorRateYaw, PRateYaw, IRateYaw, DRateYaw, PrevErrorRateYaw, PrevItermRateYaw);
        InputYaw=PIDReturn[0];
        PrevErrorRateYaw=PIDReturn[1];
        PrevItermRateYaw=PIDReturn[2];

  if (InputThrottle > 1900) InputThrottle = 1900;

  // Mixer motor điều khiển
  MotorInput1 =  (InputThrottle - InputRoll - InputPitch - InputYaw); // front right
  MotorInput2 =  (InputThrottle - InputRoll + InputPitch + InputYaw); // rear right
  MotorInput3 =  (InputThrottle + InputRoll + InputPitch - InputYaw); // rear left
  MotorInput4 =  (InputThrottle + InputRoll - InputPitch + InputYaw); // front left

  // Giới hạn PWM motor
  if (MotorInput1 > 2000) MotorInput1 = 1990;
  if (MotorInput2 > 2000) MotorInput2 = 1990;
  if (MotorInput3 > 2000) MotorInput3 = 1990;
  if (MotorInput4 > 2000) MotorInput4 = 1990;

  // Khóa ga an toàn (Disarm)
  if (ReceiverValue[2] < 1040 ) {  
    MotorInput1 = 1000; 
    MotorInput2 = 1000; 
    MotorInput3 = 1000; 
    MotorInput4 = 1000;
    
    PrevErrorRateRoll=0; PrevErrorRatePitch=0; PrevErrorRateYaw=0;
    PrevItermRateRoll=0; PrevItermRatePitch=0; PrevItermRateYaw=0;
    PrevErrorAngleRoll=0; PrevErrorAnglePitch=0;    
    PrevItermAngleRoll=0; PrevItermAnglePitch=0;
  }

  // Xuất tín hiệu ra ESC
  writeESC(ESC1_PIN, MotorInput1);
  writeESC(ESC2_PIN, MotorInput2);
  writeESC(ESC3_PIN, MotorInput3);
  writeESC(ESC4_PIN, MotorInput4);

  // // Reciever signals
  // Serial.print("CH1:");
  // Serial.print(ReceiverValue[0]);
  // Serial.print(" ");
  // Serial.print("CH2:");
  // Serial.print(ReceiverValue[1]);
  // Serial.print(" ");
  // Serial.print("CH3:");
  // Serial.print(ReceiverValue[2]);
  // Serial.print(" ");
  // Serial.print("CH4:");
  // Serial.print(ReceiverValue[3]);
  // Serial.println(" ");

  // //Motor PWMs in us
  // Serial.print("M1= ");
  // Serial.print(MotorInput1);
  // Serial.print("  M2= ");
  // Serial.print(MotorInput2);
  // Serial.print("  M3= ");
  // Serial.print(MotorInput3);
  // Serial.print("  M4= ");
  // Serial.print(MotorInput4);
  // Serial.println(" ");

  // //Reciever translated rates
  // Serial.print("DesiredRateRoll:");
  // Serial.print(DesiredRateRoll);
  // Serial.print("  ");
  // Serial.print("DesiredRatePitch:");
  // Serial.print(DesiredRatePitch);
  // Serial.print("  ");
  // Serial.print("DesiredRateYaw:");
  // Serial.print(DesiredRateYaw);
  // Serial.print(" -- ");

  // // Acc values
  // Serial.print("Acc values: ");
  // Serial.print("AccX:");
  // Serial.print(AccX);
  // Serial.print("  ");
  // Serial.print("AccY:");
  // Serial.print(AccY);
  // Serial.print("  ");
  // Serial.print("AccZ:");
  // Serial.print(AccZ);
  // Serial.println(" -- ");

  // // Print the gyroscope values
  // Serial.print("Gyro values: ");
  // Serial.print("RateRoll:");
  // Serial.print(RateRoll);
  // Serial.print("RatePitch:");
  // Serial.print(RatePitch);
  // Serial.print("RateYaw:");
  // Serial.print(RateYaw);
  // Serial.print("  ");
  // Serial.println(" -- ");

  // // PID outputs
  // Serial.print("InputRoll:");
  // Serial.print(InputRoll);
  // Serial.print("  ");
  // Serial.print("InputPitch:");
  // Serial.print(InputPitch);
  // Serial.print("  ");
  // Serial.print("InputYaw:");
  // Serial.print(InputYaw);
  // Serial.println(" -- ");

  // // Angles from MPU
  // Serial.print("AngleRoll:");
  // Serial.print(AngleRoll);
  // Serial.print("  ");
  // Serial.print("AnglePitch:");
  // Serial.print(AnglePitch);
  // Serial.println(" -- ");

  // Serial.print("KalmanAngleRoll:");
  // Serial.print(KalmanAngleRoll);
  // Serial.print("  ");
  // Serial.print("KalmanAnglePitch:");
  // Serial.print(KalmanAnglePitch);
  // Serial.println(" ");  

  while (micros() - LoopTimer < (t * 1000000));
  LoopTimer = micros();
}