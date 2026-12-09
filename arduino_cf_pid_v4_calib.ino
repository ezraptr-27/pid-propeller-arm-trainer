// ============================================================
//  arduino_cf_pid_v4_calib.ino
//  Firmware GABUNGAN untuk SkripsiFinalV5.pde
//    = arduino_cf_pid_v3.ino  (PID + Complementary Filter + ESC)
//    + MPU6050_Calibration.ino (kalibrasi offset accel & gyro)
//
//  Sensor : MPU6050 (I2C, tanpa library eksternal, tanpa DMP)
//  Board  : Arduino Uno/Nano (ATmega328), SDA=A4, SCL=A5, ESC=D9
//
// ------------------------------------------------------------
//  DUA MODE OPERASI
// ------------------------------------------------------------
//  OP_FLIGHT (default saat boot)
//    - Perilaku sama seperti arduino_cf_pid_v3.ino
//    - Kirim telemetri 20 Hz: ANG:,PWM:,SP:,KP:,KI:,KD:,TB:,TBSRC:,MODE:,RUN:,MPU:
//    - Terima: MODE:PID,... / MODE:MANUAL,... / STOP / SYNC
//
//  OP_CALIB (tab Kalibrasi di Processing)
//    - Motor dipaksa 1000 us, PID di-reset, telemetri ANG: DIHENTIKAN
//      (Processing memakai ketiadaan ANG: untuk tahu firmware sedang kalibrasi)
//    - Terima: H / C / V / R / P  (satu huruf per baris)
//    - Kirim : STATUS,<state>,PROG:n / OFFSET,... / VERIFY,...
//
//  Perpindahan mode (semua lewat satu baris perintah + '\n'):
//    H          -> masuk OP_CALIB, balas STATUS   (dikirim Processing saat buka tab Kalibrasi)
//    C / V / R  -> otomatis masuk OP_CALIB juga   (motor dimatikan demi keamanan)
//    SYNC       -> kembali ke OP_FLIGHT + kirim telemetri (saat keluar dari tab Kalibrasi)
//    MODE:...   -> kembali ke OP_FLIGHT bila datang dari tab kontrol
//
//  Offset kalibrasi sekarang VARIABEL (bukan const): hasil kalibrasi langsung
//  dipakai PID tanpa upload ulang. Saat reboot nilainya kembali ke DEFAULT_OFFSET_*
//  di bawah, jadi salin hasil dari tab Kalibrasi ke konstanta itu agar permanen.
// ============================================================

#include <Wire.h>
#include <Servo.h>

Servo my_esc;

// ===================== PIN =====================
const int ESC_PIN = 9;

// ===================== MPU6050 REGISTER =====================
#define MPU_ADDR          0x68
#define REG_PWR_MGMT_1    0x6B
#define REG_ACCEL_CFG     0x1C
#define REG_GYRO_CFG      0x1B
#define REG_ACCEL_XOUT_H  0x3B
#define REG_GYRO_XOUT_H   0x43

// Sensitivitas untuk range ±2g dan ±250 deg/s
const float   ACCEL_SENS = 16384.0f;   // LSB per g
const float   GYRO_SENS  = 131.0f;     // LSB per (deg/s)
const int16_t AZ_TARGET  = 16384;      // bacaan AZ saat diam (1 g)

// ===================== OFFSET KALIBRASI =====================
// Nilai awal (dipakai saat boot). Perbarui dari hasil tab Kalibrasi.
const int16_t DEFAULT_OFFSET_AX = -1235;
const int16_t DEFAULT_OFFSET_AY = -469;
const int16_t DEFAULT_OFFSET_AZ = -781;
const int16_t DEFAULT_OFFSET_GX =  198;
const int16_t DEFAULT_OFFSET_GY =  -430;
const int16_t DEFAULT_OFFSET_GZ =  -124;

// Offset aktif (dipakai PID dan diubah oleh kalibrasi)
int16_t offsetAX = DEFAULT_OFFSET_AX, offsetAY = DEFAULT_OFFSET_AY, offsetAZ = DEFAULT_OFFSET_AZ;
int16_t offsetGX = DEFAULT_OFFSET_GX, offsetGY = DEFAULT_OFFSET_GY, offsetGZ = DEFAULT_OFFSET_GZ;

// ===================== PARAMETER KALIBRASI =====================
const int BUFFERSIZE      = 500;   // sampel yang dirata-rata tiap iterasi
const int DISCARD_SAMPLES = 100;   // sampel awal dibuang
const int ACCEL_DEADZONE  = 8;     // toleransi accel (LSB)
const int GYRO_DEADZONE   = 1;     // toleransi gyro (LSB)
const int MAX_ITERATION   = 30;    // batas iterasi

long meanAX, meanAY, meanAZ, meanGX, meanGY, meanGZ;

// ===================== MODE OPERASI & STATUS KALIBRASI =====================
enum OpMode { OP_FLIGHT, OP_CALIB };
OpMode opMode = OP_FLIGHT;

// Status yang dikenali Processing: READY, WAITING, RUNNING, DONE, VERIFYING,
// VERIFIED_OK, VERIFIED_WARN, ERROR_MPU, ERROR_READ
const char* calStatus = "READY";
bool calibDone = false;

// ===================== SENSOR RAW (mode flight) =====================
int16_t Acc_rawX, Acc_rawY, Acc_rawZ;
int16_t Gyr_rawX, Gyr_rawY, Gyr_rawZ;

// ===================== ORIENTASI =====================
float Acceleration_angle[2] = {0.0f, 0.0f};
float Gyro_rate[2]          = {0.0f, 0.0f};
float Total_angle[2]        = {0.0f, 0.0f};  // [0]=pitch  [1]=roll
bool  seedFilter            = false;         // true -> isi sudut filter dari accel (setelah kalibrasi)

const float rad_to_deg = 180.0f / 3.141592654f;

// ===================== TIMING =====================
float         elapsedTime  = 0.01f;
unsigned long currentTime  = 0;
unsigned long previousTime = 0;

// ===================== THROTTLE BASE =====================
// Lookup table TB per setpoint. Processing membaca TB: dan TBSRC: dari telemetri.
struct TBEntry { float sp; int tb; };
const TBEntry TB_TABLE[] = {
  { 0.0f, 1000}, { 5.0f, 1100}, {10.0f, 1180},
  {15.0f, 1230}, {20.0f, 1254}, {25.0f, 1275},
  {30.0f, 1295}, {35.0f, 1310}, {40.0f, 1320}, {45.0f, 1330}
};
const int TB_TABLE_LEN = sizeof(TB_TABLE) / sizeof(TB_TABLE[0]);

double throttle_base = 1254.0;

double lookupThrottleBase(float sp) {
  float absSP = abs(sp);
  if (absSP <= TB_TABLE[0].sp) return TB_TABLE[0].tb;
  for (int i = 1; i < TB_TABLE_LEN; i++) {
    if (absSP <= TB_TABLE[i].sp) {
      float t = (absSP - TB_TABLE[i-1].sp) / (TB_TABLE[i].sp - TB_TABLE[i-1].sp);
      return TB_TABLE[i-1].tb + t * (TB_TABLE[i].tb - TB_TABLE[i-1].tb);
    }
  }
  return TB_TABLE[TB_TABLE_LEN-1].tb;
}

// ===================== PID =====================
float PID            = 0.0f;
float pwmOutput      = 1000.0f;
float error          = 0.0f;
float previous_error = 0.0f;

float pid_p = 0.0f;
float pid_i = 0.0f;
float pid_d = 0.0f;

double kp = 0.0;
double ki = 0.0;
double kd = 0.0;

float desired_angle = 0.0f;
float dFiltered     = 0.0f;

// ===================== MODE KONTROL =====================
enum ControlMode { PID_MODE, MANUAL_MODE };
ControlMode mode = PID_MODE;

bool  systemStarted = false;
float manualPWM     = 1000.0f;

// ===================== ESC =====================
bool          escReady    = false;
unsigned long escBootTime = 0;
const unsigned long escArmDelayMs = 8500;  // sama dengan escArmDelayMs di Processing

// ===================== MPU STATUS =====================
bool mpuAvailable = false;
unsigned long lastMpuCheck = 0;
const unsigned long mpuRetryInterval = 1000;
int mpuFailCount = 0;
const int mpuFailLimit = 5;

// ===================== SERIAL =====================
String inputString = "";

// ===================== TIMER TELEMETRY & DEBUG =====================
unsigned long lastTelemetry = 0;
const unsigned long telemetryInterval = 50;  // 20 Hz

unsigned long lastDebug = 0;
const unsigned long debugInterval = 500;

// ===================== PROTOTYPES =====================
bool    initMPU();
bool    ensureMPU();
void    readMPU6050();
void    readSerialCommand();
void    parseCommand(String cmd);
void    handleCalibCommand(char c);
void    enterCalibMode();
void    enterFlightMode();
void    resetPIDState();
void    updateTiming();
void    handleEscArming();
void    computePID();
void    updateESC();
void    sendTelemetry();
void    sendFullTelemetry();
void    sendDebug();
void    runCalibration();
bool    calibrationProcedure();
void    runVerification();
bool    meanSensors();
bool    readRawIMU(int16_t &ax, int16_t &ay, int16_t &az,
                   int16_t &gx, int16_t &gy, int16_t &gz);
int16_t read16();
void    writeRegister(byte reg, byte data);
void    sendStatus(int progress);
void    sendOffsets();
void    reportReadError();

// =====================================================================
//  SETUP
// =====================================================================
void setup() {
  Serial.begin(115200);
  delay(300);
  Serial.println(F("BOOT OK"));

  Wire.begin();
  Wire.setClock(100000);
  delay(100);

  mpuAvailable = initMPU();
  if (!mpuAvailable) calStatus = "ERROR_MPU";

  inputString.reserve(120);
  my_esc.attach(ESC_PIN);
  my_esc.writeMicroseconds(1000);

  escBootTime   = millis();
  previousTime  = millis();
  lastTelemetry = millis();
  lastDebug     = millis();
  lastMpuCheck  = millis();

  Serial.println(F("SETUP DONE"));
}

// =====================================================================
//  LOOP
// =====================================================================
void loop() {
  // Perintah dibaca paling awal. Kalibrasi bersifat blocking, maka
  // updateTiming() dipanggil SESUDAH-nya agar waktu kalibrasi tidak
  // ikut masuk ke elapsedTime milik filter/PID.
  readSerialCommand();
  updateTiming();
  handleEscArming();

  // --- Mode kalibrasi: motor mati, tanpa telemetri PID ---
  if (opMode == OP_CALIB) return;

  // --- ESC belum selesai arming ---
  if (!escReady) {
    my_esc.writeMicroseconds(1000);
    sendTelemetry();
    return;
  }

  // --- Retry MPU jika gagal ---
  if (!mpuAvailable && millis() - lastMpuCheck >= mpuRetryInterval) {
    lastMpuCheck = millis();
    mpuAvailable = initMPU();
  }

  if (mpuAvailable) readMPU6050();

  if (systemStarted) {
    if (mode == PID_MODE) computePID();
    else PID = 0.0f;
  } else {
    PID = 0.0f;
  }

  updateESC();
  sendTelemetry();
  sendDebug();
}

// =====================================================================
//  ESC ARMING  (berjalan di kedua mode, berbasis millis)
// =====================================================================
void handleEscArming() {
  if (!escReady && millis() - escBootTime >= escArmDelayMs) {
    escReady = true;
    Serial.println(F("ESC:READY"));
  }
}

// =====================================================================
//  INIT MPU  (wake-up + set range ±2g / ±250 dps)
// =====================================================================
bool initMPU() {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_PWR_MGMT_1);
  Wire.write(0x00);
  byte err = Wire.endTransmission(true);

  Serial.print(F("MPU INIT ERR = "));
  Serial.println(err);

  if (err == 0) {
    delay(100);
    writeRegister(REG_ACCEL_CFG, 0x00);  // ±2g
    writeRegister(REG_GYRO_CFG,  0x00);  // ±250 deg/s
    delay(50);
    mpuFailCount = 0;
    return true;
  }
  return false;
}

// Dipanggil sebelum kalibrasi: pastikan MPU hidup (coba init ulang bila perlu)
bool ensureMPU() {
  if (!mpuAvailable) mpuAvailable = initMPU();
  return mpuAvailable;
}

// =====================================================================
//  BACA MPU6050 + COMPLEMENTARY FILTER  (mode flight)
// =====================================================================
void readMPU6050() {
  // --- Baca Accelerometer ---
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    mpuFailCount++;
    if (mpuFailCount >= mpuFailLimit) mpuAvailable = false;
    return;
  }

  int n = Wire.requestFrom(MPU_ADDR, 6, true);
  if (n < 6) {
    mpuFailCount++;
    if (mpuFailCount >= mpuFailLimit) mpuAvailable = false;
    return;
  }

  Acc_rawX = read16() + offsetAX;
  Acc_rawY = read16() + offsetAY;
  Acc_rawZ = read16() + offsetAZ;

  Acceleration_angle[0] =
    atan((Acc_rawY / ACCEL_SENS) /
         sqrt(pow((Acc_rawX / ACCEL_SENS), 2) +
              pow((Acc_rawZ / ACCEL_SENS), 2))) * rad_to_deg;

  Acceleration_angle[1] =
    atan(-1.0f * (Acc_rawX / ACCEL_SENS) /
         sqrt(pow((Acc_rawY / ACCEL_SENS), 2) +
              pow((Acc_rawZ / ACCEL_SENS), 2))) * rad_to_deg;

  // --- Baca Gyroscope (hanya X dan Y) ---
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_GYRO_XOUT_H);
  if (Wire.endTransmission(false) != 0) {
    mpuFailCount++;
    if (mpuFailCount >= mpuFailLimit) mpuAvailable = false;
    return;
  }

  n = Wire.requestFrom(MPU_ADDR, 4, true);
  if (n < 4) {
    mpuFailCount++;
    if (mpuFailCount >= mpuFailLimit) mpuAvailable = false;
    return;
  }

  Gyr_rawX = read16() + offsetGX;
  Gyr_rawY = read16() + offsetGY;

  Gyro_rate[0] = Gyr_rawX / GYRO_SENS;
  Gyro_rate[1] = Gyr_rawY / GYRO_SENS;

  // --- Complementary Filter ---
  if (seedFilter) {
    // Setelah kalibrasi: mulai dari sudut accelerometer, bukan dari nilai lama
    Total_angle[0] = Acceleration_angle[0];
    Total_angle[1] = Acceleration_angle[1];
    seedFilter = false;
  } else {
    Total_angle[0] = 0.995f * (Total_angle[0] + Gyro_rate[0] * elapsedTime)
                   + 0.005f *  Acceleration_angle[0];

    Total_angle[1] = 0.98f  * (Total_angle[1] + Gyro_rate[1] * elapsedTime)
                   + 0.02f  *  Acceleration_angle[1];
  }

  mpuFailCount = 0;
  mpuAvailable = true;
}

// =====================================================================
//  HITUNG PID
// =====================================================================
void computePID() {
  error = desired_angle - Total_angle[0];

  if (abs(error) < 0.8f) {
    PID = 0.0f;
    previous_error = error;
    return;
  }

  pid_p = kp * error;

  if (abs(error) < 15.0f) {
    pid_i += ki * error * elapsedTime;
    pid_i  = constrain(pid_i, -100.0f, 100.0f);
  } else {
    pid_i *= 0.95f;
  }

  float derivative = (error - previous_error) / elapsedTime;
  derivative = constrain(derivative, -200.0f, 200.0f);
  dFiltered  = 0.8f * dFiltered + 0.2f * derivative;
  pid_d      = kd * dFiltered;

  PID = constrain(pid_p + pid_i + pid_d, -300.0f, 300.0f);

  previous_error = error;
}

// =====================================================================
//  ESC OUTPUT
// =====================================================================
void updateESC() {
  if (!systemStarted) {
    pwmOutput = 1000;
  } else if (mode == MANUAL_MODE) {
    pwmOutput = manualPWM;
  } else {
    pwmOutput = throttle_base + PID;  // TB sudah mencakup kompensasi hover
  }

  pwmOutput = constrain(pwmOutput, 1000, 2000);
  my_esc.writeMicroseconds((int)pwmOutput);
}

// =====================================================================
//  SERIAL COMMAND READER
//  Tiap baris (diakhiri '\n') langsung diproses, jadi dua perintah yang
//  datang sekaligus (mis. saat kalibrasi blocking) tidak saling menyatu.
// =====================================================================
void readSerialCommand() {
  while (Serial.available()) {
    char inChar = (char)Serial.read();
    if (inChar == '\n') {
      parseCommand(inputString);
      inputString = "";
    } else if (inChar != '\r') {
      inputString += inChar;
      if (inputString.length() > 120) inputString = "";
    }
  }
}

// =====================================================================
//  PARSE COMMAND
//
//  Dari Processing (tab Kontrol / Simulasi / Auto-Tune):
//    "SYNC"                                   -> OP_FLIGHT + telemetri segera
//    "STOP"                                   -> matikan sistem, reset PID
//    "MODE:MANUAL,RUN:<0|1>,PWM:<nilai>"      -> open loop manual
//    "MODE:PID,RUN:<0|1>,P<kp>,I<ki>,D<kd>,F0.000,S<setpoint>"
//                                             -> mode PID (,F diabaikan)
//
//  Dari Processing (tab Kalibrasi), satu huruf per baris:
//    "H" handshake/masuk OP_CALIB   "C" kalibrasi   "V" verifikasi
//    "R" reset offset ke 0          "P" kirim OFFSET
//
//  Perintah lama FF:, FF_CFG:, TB: dihapus: SkripsiFinalV5.pde tidak
//  mengirimnya lagi, TB ditentukan oleh lookup table dari setpoint.
// =====================================================================
void parseCommand(String cmd) {
  cmd.trim();
  if (cmd.length() == 0) return;

  // --- SYNC. Processing V5 mengirim "SYNC" tanpa '\n' pada handshake awal,
  //     sehingga bisa menempel di depan perintah berikutnya. Ditangani di sini.
  if (cmd.startsWith("SYNC")) {
    enterFlightMode();
    sendFullTelemetry();
    cmd = cmd.substring(4);
    cmd.trim();
    if (cmd.length() == 0) return;
  }

  // --- Perintah tab Kalibrasi (satu huruf) ---
  if (cmd.length() == 1) {
    char c = cmd.charAt(0);
    if (c == 'H' || c == 'C' || c == 'V' || c == 'R' || c == 'P') {
      handleCalibCommand(c);
      return;
    }
  }

  // --- STOP ---
  if (cmd == "STOP") {
    systemStarted = false;
    pwmOutput     = 1000;
    resetPIDState();
    return;
  }

  // --- MODE:MANUAL / MODE:PID ---
  bool        newSystemStarted = systemStarted;
  ControlMode newMode          = mode;
  float       newManualPWM     = manualPWM;
  double      newKp = kp, newKi = ki, newKd = kd;
  float       newSetpoint = desired_angle;

  int idxRun = cmd.indexOf("RUN:");
  if (idxRun >= 0) {
    int runEnd = cmd.indexOf(',', idxRun);
    if (runEnd < 0) runEnd = cmd.length();
    newSystemStarted = (cmd.substring(idxRun + 4, runEnd).toInt() == 1);
  }

  if (cmd.startsWith("MODE:MANUAL")) {
    int idxPWM = cmd.indexOf("PWM:");
    if (idxPWM > 0) {
      int pwmEnd = cmd.indexOf(',', idxPWM);
      if (pwmEnd < 0) pwmEnd = cmd.length();
      newManualPWM = constrain(
        cmd.substring(idxPWM + 4, pwmEnd).toFloat(), 1000, 2000);
    }
    newMode = MANUAL_MODE;
  }
  else if (cmd.startsWith("MODE:PID")) {
    int idxP = cmd.indexOf(",P");
    int idxI = cmd.indexOf(",I");
    int idxD = cmd.indexOf(",D");
    int idxF = cmd.indexOf(",F");   // selalu 0.000 dari Processing, diabaikan
    int idxS = cmd.indexOf(",S");

    if (idxP > 0 && idxI > idxP && idxD > idxI) {
      newKp = cmd.substring(idxP + 2, idxI).toFloat();
      newKi = cmd.substring(idxI + 2, idxD).toFloat();

      int endD;
      if      (idxF > idxD) endD = idxF;
      else if (idxS > idxD) endD = idxS;
      else                  endD = cmd.length();
      newKd = cmd.substring(idxD + 2, endD).toFloat();

      if (idxS > 0) newSetpoint = cmd.substring(idxS + 2).toFloat();

      newMode = PID_MODE;
    } else {
      return;  // format tidak valid
    }
  } else {
    return;    // perintah tidak dikenal
  }

  // Perintah kontrol datang -> pastikan kita di mode flight
  enterFlightMode();

  // Selama ESC belum arming, RUN:1 diabaikan (perilaku v3: perintah tidak diproses)
  if (!escReady) newSystemStarted = false;

  bool modeChanged = (newMode != mode);
  systemStarted    = newSystemStarted;
  mode             = newMode;
  manualPWM        = newManualPWM;
  kp = newKp; ki = newKi; kd = newKd;
  desired_angle = newSetpoint;
  throttle_base = lookupThrottleBase(desired_angle);
  if (modeChanged) resetPIDState();
}

// =====================================================================
//  PERPINDAHAN MODE
// =====================================================================
void enterCalibMode() {
  if (opMode == OP_CALIB) return;
  opMode        = OP_CALIB;
  systemStarted = false;          // motor wajib mati selama kalibrasi
  pwmOutput     = 1000;
  resetPIDState();
  my_esc.writeMicroseconds(1000); // Servo tetap memberi pulsa 1000 us di background
  if (strcmp(calStatus, "ERROR_READ") == 0 || strcmp(calStatus, "ERROR_MPU") == 0)
    calStatus = "READY";
}

void enterFlightMode() {
  if (opMode == OP_FLIGHT) return;
  opMode = OP_FLIGHT;
  Wire.setClock(100000);
  resetPIDState();
  previousTime = millis();        // buang waktu yang lewat selama kalibrasi
  elapsedTime  = 0.01f;
  seedFilter   = true;            // mulai filter dari sudut accel dengan offset terbaru
  if (mpuAvailable) readMPU6050();
}

// =====================================================================
//  PERINTAH TAB KALIBRASI
// =====================================================================
void handleCalibCommand(char c) {
  enterCalibMode();

  switch (c) {
    case 'H':
      if (!ensureMPU()) { calStatus = "ERROR_MPU"; sendStatus(0); return; }
      if (strcmp(calStatus, "ERROR_MPU") == 0) calStatus = "READY";
      sendStatus(calibDone ? 100 : 0);
      break;

    case 'C':
      if (!ensureMPU()) { calStatus = "ERROR_MPU"; sendStatus(0); return; }
      runCalibration();
      break;

    case 'V':
      if (!ensureMPU()) { calStatus = "ERROR_MPU"; sendStatus(0); return; }
      runVerification();
      break;

    case 'R':
      offsetAX = offsetAY = offsetAZ = 0;
      offsetGX = offsetGY = offsetGZ = 0;
      calibDone = false;
      calStatus = "READY";
      sendStatus(0);
      break;

    case 'P':
      sendOffsets();
      break;
  }
}

// =====================================================================
//  PROSES KALIBRASI
// =====================================================================
void runCalibration() {
  calibDone = false;
  Wire.setClock(400000);                 // lebih cepat selama kalibrasi (600 sampel/iterasi)
  bool ok = calibrationProcedure();
  Wire.setClock(100000);                 // kembalikan ke clock PID

  if (!ok) { reportReadError(); return; }

  calibDone = true;
  calStatus = "DONE";
  sendStatus(100);
}

bool calibrationProcedure() {
  // Mean dihitung SETELAH offset diterapkan, jadi offset lama (default/hasil
  // kalibrasi sebelumnya) harus dinolkan dulu agar estimasi awal benar.
  offsetAX = offsetAY = offsetAZ = 0;
  offsetGX = offsetGY = offsetGZ = 0;

  // Tahap 1: tunggu sensor stabil + estimasi awal
  calStatus = "WAITING";
  sendStatus(0);
  if (!meanSensors()) return false;

  offsetAX = -meanAX;
  offsetAY = -meanAY;
  offsetAZ = (AZ_TARGET - meanAZ);
  offsetGX = -meanGX;
  offsetGY = -meanGY;
  offsetGZ = -meanGZ;

  // Tahap 2: koreksi iteratif
  calStatus = "RUNNING";
  int iteration = 0;

  while (iteration < MAX_ITERATION) {
    iteration++;

    if (!meanSensors()) return false;

    int ready = 0;

    if (abs(meanAX) <= ACCEL_DEADZONE) ready++;
    else offsetAX -= meanAX / ACCEL_DEADZONE;

    if (abs(meanAY) <= ACCEL_DEADZONE) ready++;
    else offsetAY -= meanAY / ACCEL_DEADZONE;

    if (abs(AZ_TARGET - meanAZ) <= ACCEL_DEADZONE) ready++;
    else offsetAZ += (AZ_TARGET - meanAZ) / ACCEL_DEADZONE;

    if (abs(meanGX) <= GYRO_DEADZONE) ready++;
    else offsetGX -= meanGX / (GYRO_DEADZONE + 1);

    if (abs(meanGY) <= GYRO_DEADZONE) ready++;
    else offsetGY -= meanGY / (GYRO_DEADZONE + 1);

    if (abs(meanGZ) <= GYRO_DEADZONE) ready++;
    else offsetGZ -= meanGZ / (GYRO_DEADZONE + 1);

    int prog = constrain((ready * 15) + (iteration * 2), 0, 95);
    calStatus = "RUNNING";
    sendStatus(prog);

    if (ready == 6) break;   // semua sumbu dalam toleransi
  }
  return true;
}

// =====================================================================
//  PROSES VERIFIKASI
// =====================================================================
void runVerification() {
  calStatus = "VERIFYING";
  sendStatus(0);

  Wire.setClock(400000);
  bool ok = meanSensors();
  Wire.setClock(100000);
  if (!ok) { reportReadError(); return; }

  float vAX = meanAX / ACCEL_SENS;
  float vAY = meanAY / ACCEL_SENS;
  float vAZ = meanAZ / ACCEL_SENS;
  float vGX = meanGX / GYRO_SENS;
  float vGY = meanGY / GYRO_SENS;
  float vGZ = meanGZ / GYRO_SENS;

  Serial.print(F("VERIFY,AX:")); Serial.print(vAX, 4);
  Serial.print(F(",AY:"));       Serial.print(vAY, 4);
  Serial.print(F(",AZ:"));       Serial.print(vAZ, 4);
  Serial.print(F(",GX:"));       Serial.print(vGX, 4);
  Serial.print(F(",GY:"));       Serial.print(vGY, 4);
  Serial.print(F(",GZ:"));       Serial.println(vGZ, 4);

  // Kriteria sama dengan calHandleLine() di Processing
  bool pass = (abs(vAX) < 0.01) && (abs(vAY) < 0.01) && (abs(vAZ - 1.0) < 0.01) &&
              (abs(vGX) < 0.5)  && (abs(vGY) < 0.5)  && (abs(vGZ) < 0.5);

  calStatus = pass ? "VERIFIED_OK" : "VERIFIED_WARN";
  sendStatus(100);
}

// =====================================================================
//  RATA-RATA PEMBACAAN SENSOR (offset aktif sudah diterapkan)
// =====================================================================
bool meanSensors() {
  long sumAX = 0, sumAY = 0, sumAZ = 0;
  long sumGX = 0, sumGY = 0, sumGZ = 0;
  int16_t ax, ay, az, gx, gy, gz;

  int total = BUFFERSIZE + DISCARD_SAMPLES;

  for (int i = 0; i < total; i++) {
    if (!readRawIMU(ax, ay, az, gx, gy, gz)) return false;

    if (i >= DISCARD_SAMPLES) {
      sumAX += (ax + offsetAX);
      sumAY += (ay + offsetAY);
      sumAZ += (az + offsetAZ);
      sumGX += (gx + offsetGX);
      sumGY += (gy + offsetGY);
      sumGZ += (gz + offsetGZ);
    }
  }

  meanAX = sumAX / BUFFERSIZE;
  meanAY = sumAY / BUFFERSIZE;
  meanAZ = sumAZ / BUFFERSIZE;
  meanGX = sumGX / BUFFERSIZE;
  meanGY = sumGY / BUFFERSIZE;
  meanGZ = sumGZ / BUFFERSIZE;

  return true;
}

// 14 byte sekali baca: accel(6) + suhu(2) + gyro(6)
bool readRawIMU(int16_t &ax, int16_t &ay, int16_t &az,
                int16_t &gx, int16_t &gy, int16_t &gz) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(REG_ACCEL_XOUT_H);
  if (Wire.endTransmission(false) != 0) return false;

  uint8_t received = Wire.requestFrom((int)MPU_ADDR, 14, true);
  if (received != 14) return false;

  ax = read16();
  ay = read16();
  az = read16();
  read16();               // buang suhu
  gx = read16();
  gy = read16();
  gz = read16();

  return true;
}

// =====================================================================
//  HELPER I2C
// =====================================================================
// Baca 2 byte big-endian. High byte dibaca eksplisit lebih dulu karena
// urutan evaluasi "Wire.read() << 8 | Wire.read()" tidak dijamin oleh C++.
int16_t read16() {
  uint8_t hi = Wire.read();
  uint8_t lo = Wire.read();
  return (int16_t)(((uint16_t)hi << 8) | lo);
}

void writeRegister(byte reg, byte data) {
  Wire.beginTransmission(MPU_ADDR);
  Wire.write(reg);
  Wire.write(data);
  Wire.endTransmission(true);
}

// =====================================================================
//  KIRIM KE PROCESSING (protokol tab Kalibrasi)
// =====================================================================
void sendStatus(int progress) {
  Serial.print(F("STATUS,"));
  Serial.print(calStatus);
  Serial.print(F(",PROG:"));
  Serial.println(progress);
}

void sendOffsets() {
  Serial.print(F("OFFSET,AX:")); Serial.print(offsetAX);
  Serial.print(F(",AY:"));       Serial.print(offsetAY);
  Serial.print(F(",AZ:"));       Serial.print(offsetAZ);
  Serial.print(F(",GX:"));       Serial.print(offsetGX);
  Serial.print(F(",GY:"));       Serial.print(offsetGY);
  Serial.print(F(",GZ:"));       Serial.println(offsetGZ);
}

void reportReadError() {
  calStatus = "ERROR_READ";
  sendStatus(0);
}

// =====================================================================
//  RESET PID STATE
// =====================================================================
void resetPIDState() {
  PID            = 0.0f;
  error          = 0.0f;
  previous_error = 0.0f;
  pid_p          = 0.0f;
  pid_i          = 0.0f;
  pid_d          = 0.0f;
  dFiltered      = 0.0f;
}

// =====================================================================
//  TIMING
// =====================================================================
void updateTiming() {
  currentTime  = millis();
  elapsedTime  = (currentTime - previousTime) / 1000.0f;
  if (elapsedTime <= 0.001f) elapsedTime = 0.001f;
  previousTime = currentTime;
}

// =====================================================================
//  TELEMETRY (mode flight, 20 Hz) — format sesuai serialEvent() Processing V5
//    ANG: PWM: SP: KP: KI: KD: TB: TBSRC: MODE: RUN: MPU:
// =====================================================================
void sendTelemetry() {
  if (millis() - lastTelemetry >= telemetryInterval) {
    lastTelemetry = millis();
    sendFullTelemetry();
  }
}

void sendFullTelemetry() {
  Serial.print(F("ANG:"));   Serial.print(Total_angle[0], 3);
  Serial.print(F(",PWM:"));  Serial.print(pwmOutput, 1);
  Serial.print(F(",SP:"));   Serial.print(desired_angle, 2);
  Serial.print(F(",KP:"));   Serial.print(kp, 3);
  Serial.print(F(",KI:"));   Serial.print(ki, 3);
  Serial.print(F(",KD:"));   Serial.print(kd, 3);
  Serial.print(F(",TB:"));   Serial.print(throttle_base, 1);
  Serial.print(F(",TBSRC:TBL"));
  Serial.print(F(",MODE:")); Serial.print(mode == MANUAL_MODE ? "MANUAL" : "PID");
  Serial.print(F(",RUN:"));  Serial.print(systemStarted ? 1 : 0);
  Serial.print(F(",MPU:"));  Serial.println(mpuAvailable ? 1 : 0);
}

// =====================================================================
//  DEBUG (tiap 500 ms, baris diawali "DBG" diabaikan Processing)
// =====================================================================
void sendDebug() {
  if (millis() - lastDebug >= debugInterval) {
    lastDebug = millis();
    Serial.print(F("DBG | angle=")); Serial.print(Total_angle[0], 2);
    Serial.print(F(" | sp="));       Serial.print(desired_angle, 2);
    Serial.print(F(" | err="));      Serial.print(error, 2);
    Serial.print(F(" | P="));        Serial.print(pid_p, 2);
    Serial.print(F(" | I="));        Serial.print(pid_i, 2);
    Serial.print(F(" | D="));        Serial.print(pid_d, 2);
    Serial.print(F(" | PID="));      Serial.print(PID, 2);
    Serial.print(F(" | TB="));       Serial.print(throttle_base, 1);
    Serial.print(F(" | pwm="));      Serial.print(pwmOutput, 1);
    Serial.print(F(" | run="));      Serial.print(systemStarted);
    Serial.print(F(" | mpu="));      Serial.println(mpuAvailable ? "OK" : "FAIL");
  }
}
