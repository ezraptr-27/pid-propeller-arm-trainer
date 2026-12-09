// ================================================================
//  PID Dashboard + Auto-Tune ZN — Complementary Filter
//  + Model Fisika Sistem Nyata (Tab Simulasi ZN)
//
//  GABUNGAN dari:
//    File 1: Dashboard utama + slider PID + parsing data + CSV + ZN
//    File 2: Tab Simulasi ZN berbasis model fisika nyata
//    File 3: Tab Kalibrasi MPU6050  (digabung di bagian bawah file ini)
// ================================================================

import processing.serial.*;
Serial myPort;

// ======================= TAB / HALAMAN =======================
int activePage = 0;
String[] pageLabels = {"Dashboard", "Control", "Simulasi ZN", "Auto-Tune", "Kalibrasi"};
final int PAGE_CALIB = 4;     // indeks tab Kalibrasi (kode ada di bagian "TAB KALIBRASI" di bawah)
float tabH = 44;
float tabW = 135;

// ======================= DATA UTAMA =======================
float sudut     = 0;
float Kp        = 0, Ki = 0, Kd = 0;
float arduinoTB  = 0;     // TB aktual yang dipakai Arduino (dari telemetri TB:)
String tbSource  = "---"; // "EXT" = dari Processing, "TBL" = dari lookup table Arduino
boolean mpuOK    = false; // status MPU6050 dari Arduino
float setpoint  = 0;
float outputPID = 1000;

float[] hSudut    = new float[500];
float[] hSetpoint = new float[500];
float[] hOutput   = new float[500];
float[] hStep     = new float[500];
float[] hTime     = new float[500];
float sP=0, sI=0, sD=0, sPWM=0;
float propAngle=0;
boolean serialConnected=false;

// ======================= SERIAL CONFIG (runtime) =======================
String[] availablePorts = {};
int selectedPortIndex   = -1;
int selectedBaudIndex   = 4;     // default: 115200
int[] baudOptions       = {9600, 19200, 38400, 57600, 115200, 230400};
String[] baudLabels     = {"9600", "19200", "38400", "57600", "115200", "230400"};
boolean showSerialPanel = false;
String  serialMsg       = "";    // pesan status terakhir

// ── Search / Manual COM port ──
String  comSearchText   = "";    // teks yang diketik user
boolean comSearchFocus  = false; // apakah input field aktif/terfokus
String  manualPortName  = "";    // nama port manual hasil search

// ======================= TB DARI ARDUINO =======================
// TB dihitung sepenuhnya oleh Arduino (lookup table per setpoint)
// Processing hanya menampilkan nilai yang diterima via telemetri TB:

// ======================= VARIABEL TAMBAHAN DARI FILE 2 =======================
// (throttleBase, sTB dipakai di handleMouseSimZN)
float throttleBase = 1254.0;  // µs throttle base (sama dengan phy_TB)
float sTB  = 0;               // slider throttle base (0-1)

// ======================= MODE KONTROL =======================
boolean manualMode=false, systemStarted=false;
float   manualPWM=1000;
boolean waitingInitialSync=true, userDragging=false;

// ── AUTO GO ──
boolean autoGoActive   = false;
int     autoGoState    = 0;
long    autoGoStartMs  = 0;
long    autoGoSettleMs = 0;
float   autoGoTarget   = 0;
float   autoGoPeak     = 0;
float   autoGoSettleBand  = 1.0;
int     autoGoSettleReqMs = 2000;
float autoBtnX=750, autoBtnY=190, autoBtnW=110, autoBtnH=32;

// ======================= ESC =======================
boolean escReady   = false;
int connectTime    = 0, lastSendTime = 0;
final int sendIntervalMs = 50, escArmDelayMs = 8500;

// ======================= CSV =======================
PrintWriter csvWriter;
boolean recordCSV    = false;
int     csvStartMillis = 0;
String  csvFileName    = "";

// ======================= STEP RESPONSE METRICS =======================
float riseTime=-1, settlingTime=-1, overshoot=0;
float steadyStateError=0, peakTime=-1, peakValue=0;
float iae=0, ise=0, itae=0;
boolean stepActive      = false;
int     stepStartMillis = 0;
float   initialValue=0, finalValue=0;
float   tolerancePercent = 0.05;

// ======================= ZN LIVE =======================
ArrayList<Float> znPeakTimes  = new ArrayList<Float>();
ArrayList<Float> znPeakValues = new ArrayList<Float>();
float znLastVal = Float.NaN;
int   znLastSign = 0;
float znNoiseThreshold = 0.15;
float znTuEstimate=-1, znLastAmplitude=-1;
String znStatus = "MENCARI...";
boolean autoZoom = false;

// ======================= SIMULASI ZN (lama, tidak dipakai di draw tapi variabelnya dipertahankan) =======================
float simKu=0, simTu=0, simWu=0;
float znKp_P=0, znKi_P=0, znKd_P=0;
float znKp_PI=0, znKi_PI=0, znKd_PI=0;
float znKp_PID=0, znKi_PID=0, znKd_PID=0;
float[] simOscY  = new float[400];
float[] simRespY = new float[400];
int simCtrlType = 2;
String[] simCtrlLabels = {"P", "PI", "PID"};
float simRT=-1, simST=-1, simOS=0, simSSE=0, simIAE=0;
boolean znApplied = false;

// ======================= AUTO-TUNE =======================
int  atState = 0;
long atStateStart=0, atTotalStart=0;
float atTargetSP=10.0, atKpStart=0.5, atKpStep=0.3, atKpMax=30.0;
float atSettleBand=1.5;
int   atSettleMs=3000, atSeekTimeout=120000, atMoveTimeout=60000, atArmTimeout=12000;
float atFoundKu=-1, atFoundTu=-1;
float atResultKp=-1, atResultKi=-1, atResultKd=-1;
float atFinalAngle=0, atRiseTime=-1, atSettleTime=-1, atOvershoot=0;
ArrayList<String> atLog = new ArrayList<String>();
float atCurrentKpSweep=0;
long  atLastKpStep=0;
int   atKpStepIntervalMs=2000;
long  atSettleEntryMs=-1;
float atSpMoveStart=0, atPeakDuringMove=0;
long  atMoveStartMs=0;
float[] atHist   = new float[600];
float[] atHistSP = new float[600];
long  atHistLastMs=0;

// ======================= STEP BUTTONS =======================
float[] stepValues = {-10, -5, 0, 5, 10};
String[] stepLabels = {"-10°", "-5°", "0°", "+5°", "+10°"};
float btnX=390, btnY=140, btnW=58, btnH=28, btnGap=8;
float modeBtnX=390, modeBtnY=190, modeBtnW=130, modeBtnH=32;
float startBtnX=540, startBtnY=190, startBtnW=90, startBtnH=32;
float resetBtnX=650, resetBtnY=190, resetBtnW=90, resetBtnH=32;

// =====================================================================
//  PARAMETER FISIK SISTEM (dari File 2)
// =====================================================================
float phy_L      = 0.350;
float phy_lm     = 0.145;
float phy_mp     = 0.119;
float phy_mt     = 0.180;
float phy_g      = 9.81;
float phy_rShaft = 0.004;
float phy_mShaft = 7850 * PI * 0.004*0.004 * 0.350;
float phy_mBear  = 2 * 0.045;
float phy_mu     = 0.002;
float phy_mSys;
float phy_J;
float phy_b;
float phy_mgl;
float phy_Kpwm;
float phy_TB     = 1254.0;
float phy_omegaN;
float phy_zeta;

// ======================= ZN SIMULATION STATE (File 2) =======================
float[] znPhysOscY  = new float[500];
float[] znPhysRespY = new float[500];

float znPhysKu=0, znPhysTu=0;
float phy_trueKu = 2.94;  // Ku fisika sejati — tetap, dihitung saat initPhysics

// ── Ku/Tu per setpoint (linearisasi di titik operasi masing-masing) ──
// Setiap setpoint memiliki Ku, Tu, Kp, Ki, Kd yang BERBEDA karena sin(θ_SP) ≠ 0
float[] SP_LIST      = {-10, -5, 0, 5, 10};  // derajat
float[] spKu         = new float[5];
float[] spTu         = new float[5];
float[] spKp_PID     = new float[5];
float[] spKi_PID     = new float[5];
float[] spKd_PID     = new float[5];

// ── Nilai tabel REAL-TIME dari slider (bukan dari Ku fisika tetap) ──
// Ini yang berubah saat slider digeser — ditampilkan di panel kanan atas
float rt_Ku=0, rt_Tu=0;
float rt_Kp_P=0, rt_Ki_P=0, rt_Kd_P=0;
float rt_Kp_PI=0, rt_Ki_PI=0, rt_Kd_PI=0;
float rt_Kp_PID=0, rt_Ki_PID=0, rt_Kd_PID=0;
float znPhysKp_P=0, znPhysKi_P=0, znPhysKd_P=0;
float znPhysKp_PI=0, znPhysKi_PI=0, znPhysKd_PI=0;
float znPhysKp_PID=0, znPhysKi_PID=0, znPhysKd_PID=0;

float znPhysRT=-1, znPhysST=-1, znPhysOS=0, znPhysSSE=0, znPhysIAE=0;

int    znPhysCtrl  = 2;
String[] znCtrlLbl = {"P", "PI", "PID"};


final float ZN_KP_MAX = 6.0;   // 2× Ku agar slider bisa melampaui Ku
float znKpTest = 1.0;

float znSimSP  = 0.0;    // default 0° — sama dengan tab Control

// Slider parameter fisik (0-1)
float slJ    = 0;
float slB    = 0;
float slKpwm = 0;
float slKpT  = 0;
float slTB   = 0;

boolean znPhysApplied = false;

// ================================================================
//  SETUP
// ================================================================
void setup() {
  size(1100, 750, P3D);
  surface.setResizable(true);
  surface.setLocation(100, 50);
  surface.setTitle("Kendali PID Stabilisasi Sumbu Tunggal");
  pixelDensity(displayDensity());
  resetSystemLocal();
  initPhysics();  // inisialisasi model fisika
  calInit();      // inisialisasi tab Kalibrasi (bagian TAB KALIBRASI di bawah)
  // Auto-scan port tersedia
  availablePorts = Serial.list();
  println("Port ditemukan: " + availablePorts.length);
  // Pre-select: prioritaskan COM4 atau satu-satunya port
  for (int i = 0; i < availablePorts.length; i++) {
    if (availablePorts[i].equals("COM4") || availablePorts[i].contains("COM4")) {
      selectedPortIndex = i;
      break;
    }
  }
  if (selectedPortIndex < 0 && availablePorts.length == 1) selectedPortIndex = 0;
  // Auto-connect jika port sudah ditemukan, sinon tampilkan panel
  if (selectedPortIndex >= 0) {
    connectSerial();
  } else {
    showSerialPanel = true;
    serialMsg = availablePorts.length == 0 ? "Tidak ada port ditemukan" : "Pilih port lalu klik Hubungkan";
  }
}

// ================================================================
//  DRAW
// ================================================================
void draw() {
  background(15);
  if (activePage != 2 && activePage != PAGE_CALIB) lights();
  if (serialConnected && !escReady && millis()-connectTime >= escArmDelayMs) escReady = true;

  if (atState > 0 && atState < 7) updateAutoTune();
  if (atState > 0 && millis()-atHistLastMs >= 50) {
    atHistLastMs = millis();
    updateHistory(atHist, sudut);
    updateHistory(atHistSP, setpoint);
  }

  updateAutoGo();
  updateKalibrasi();
  drawTabBar();
  pushMatrix();
  translate(0, tabH+4);
  if      (activePage == 0) drawPageDashboard();
  else if (activePage == 1) drawPageControl();
  else if (activePage == 2) drawPageSimulasiZN();
  else if (activePage == 3) drawPageAutoTune();
  else if (activePage == PAGE_CALIB) drawPageKalibrasi();
  popMatrix();
  // Overlay konfigurasi serial (selalu di atas segalanya)
  if (showSerialPanel) drawSerialConfigOverlay();
}

// ================================================================
//  PINDAH TAB (satu pintu agar tab Kalibrasi aman)
// ================================================================
void setActivePage(int p) {
  p = constrain(p, 0, pageLabels.length-1);
  if (p == activePage) return;
  if (p == PAGE_CALIB) enterCalibrationPage();   // hentikan PID/auto-tune dulu
  if (activePage == PAGE_CALIB) leaveCalibrationPage();  // firmware gabungan: kembali ke mode PID
  activePage = p;
}

// ================================================================
//  TAB BAR
// ================================================================
void drawTabBar() {
  noStroke();
  fill(25);
  rect(0, 0, width, tabH);
  stroke(40);
  strokeWeight(1);
  line(0, tabH, width, tabH);
  String[] sc = {"[1]", "[2]", "[3]", "[4]", "[5]"};
  for (int i = 0; i < pageLabels.length; i++) {
    float tx = 12 + i*(tabW+5);
    boolean active = (i == activePage);
    noStroke();
    fill(active ? color(0, 120, 220) : color(45));
    rect(tx, 5, tabW, tabH-8, 8);
    if (!active) {
      stroke(65);
      strokeWeight(0.5);
      noFill();
      rect(tx, 5, tabW, tabH-8, 8);
    }
    fill(active ? 255 : 170);
    textAlign(CENTER, CENTER);
    textSize(12);
    noStroke();
    text(pageLabels[i], tx+tabW/2, tabH/2-3);
    fill(active ? color(180, 220, 255) : color(90));
    textSize(9);
    text(sc[i]+" / ←→", tx+tabW/2, tabH/2+9);
  }
  if (atState > 0 && atState < 7) {
    float tx = 12 + 3*(tabW+5);
    fill(255, 180, 0);
    noStroke();
    ellipse(tx+tabW-10, 10, 9, 9);
  }
  if (calBusy()) {   // indikator: kalibrasi sedang berjalan
    float tx = 12 + PAGE_CALIB*(tabW+5);
    fill(255, 180, 0);
    noStroke();
    ellipse(tx+tabW-10, 10, 9, 9);
  }
  textAlign(RIGHT, CENTER);
  textSize(9);
  fill(color(80));
  text("← → atau [1]-[5]", width-70, tabH/2-4);
  // Tombol Serial Config (klik untuk buka panel)
  float scBtnW=110, scBtnH=28, scBtnX=width-245, scBtnY=(tabH-scBtnH)/2;
  noStroke();
  fill(showSerialPanel ? color(0, 100, 200) : serialConnected ? color(0, 60, 30) : color(80, 30, 30));
  rect(scBtnX, scBtnY, scBtnW, scBtnH, 6);
  stroke(serialConnected ? color(0, 200, 100) : color(200, 80, 80));
  strokeWeight(0.8);
  noFill();
  rect(scBtnX, scBtnY, scBtnW, scBtnH, 6);
  noStroke();
  textSize(10);
  fill(serialConnected ? color(80, 255, 120) : color(255, 90, 90));
  textAlign(LEFT, CENTER);
  text("⚙ "+(serialConnected ? "Serial:OK" : "Serial:OFF"), scBtnX+8, tabH/2+1);
  if (serialConnected && selectedPortIndex >= 0 && selectedPortIndex < availablePorts.length) {
    fill(120);
    textSize(8);
    text(availablePorts[selectedPortIndex]+" "+baudOptions[selectedBaudIndex], scBtnX+8, tabH/2+11);
  }
  fill(escReady ? color(80, 255, 120) : color(255, 180, 80));
  textAlign(RIGHT, CENTER);
  textSize(10);
  text("ESC:"+(escReady?"RDY":"ARM"), width-14, tabH/2+5);
  textAlign(LEFT);
}

// ================================================================
//  HALAMAN 0: DASHBOARD
// ================================================================
void drawPageDashboard() {
  pushMatrix();
  translate(width*0.60, height*0.25-tabH, 0);
  rotateZ(radians(sudut));
  drawArmAndMotor();
  popMatrix();

  fill(200);
  textSize(13);
  textAlign(LEFT);
  text("Sudut   : "+nf(sudut, 1, 2)+"°", 40, 40);
  text("Setpoint: "+nf(setpoint, 1, 2)+"°", 40, 58);
  text("PWM Out : "+nf(outputPID, 1, 1), 40, 76);
  text("Kp="+nf(Kp, 1, 3)+"  Ki="+nf(Ki, 1, 3)+"  Kd="+nf(Kd, 1, 3), 40, 94);
  fill(color(255, 200, 80));
  text("Throttle Base: "+nf(arduinoTB, 1, 0)+"µs  (otomatis dari Arduino)", 40, 112);
  fill(200);
  text("Mode: "+(manualMode?"MANUAL":"PID")+"   "+(systemStarted?"RUNNING":"STOPPED"), 40, 130);

  if (atState > 0) {
    String[] sn = {"", "ARMING", "SWEEP Kp", "HITUNG ZN", "APPLY PID", "STABILISASI", "SETTLING", "✓ SELESAI", "✗ GAGAL"};
    fill(atState==7 ? color(80, 255, 130) : atState==8 ? color(255, 80, 80) : color(255, 200, 80));
    text("AUTO-TUNE: "+sn[constrain(atState, 0, 8)], 40, 148);
    if (atResultKp > 0) text("Kp="+nf(atResultKp, 1, 3)+" Ki="+nf(atResultKi, 1, 3)+" Kd="+nf(atResultKd, 1, 3), 40, 164);
  }

  float margin=60, graphW=(width-margin*4)/3, graphH=145;
  float yPos = height-210-tabH;
  float angMin=-45, angMax=45;
  if (autoZoom) {
    float mn=hSudut[0], mx2=hSudut[0];
    for (int i=0; i<hSudut.length; i++) {
      if (hSudut[i]<mn)mn=hSudut[i];
      if (hSudut[i]>mx2)mx2=hSudut[i];
    }
    float pad = max(1.0, (mx2-mn)*0.2);
    angMin=mn-pad;
    angMax=mx2+pad;
  }
  renderGraph(margin-40, yPos, graphW, graphH, hSudut, color(0, 255, 0),
    "Sudut vs Target"+(autoZoom?" [Z]":""), angMin, angMax, hSetpoint);
  drawStepResponseGraph(margin+graphW+margin-90, yPos, graphW, graphH);

  displayMetrics(780, 60);
  displayZNLivePanel(780, 260);
  fill(recordCSV ? color(255, 80, 80) : color(150));
  textSize(11);
  textAlign(LEFT);
  text("CSV:"+(recordCSV?"REC":"OFF")+" (R)", 40, height-tabH-16);
  fill(autoZoom ? color(120, 200, 255) : color(150));
  text("Zoom:"+(autoZoom?"ON":"OFF")+" (Z)", 140, height-tabH-16);
}

// ================================================================
//  HALAMAN 1: CONTROL
// ================================================================
void drawPageControl() {
  textAlign(LEFT);
  fill(255);
  textSize(22);
  text("PID CONTROL", 40, 50);
  stroke(0, 150, 255);
  strokeWeight(2);
  line(40, 58, 340, 58);
  noStroke();

  if (!manualMode) {
    drawSlider(40, 100, "Kp (Proportional)", sP, color(255, 100, 100));
    drawPlusMinusButtons(40, 100);
    drawSlider(40, 160, "Ki (Integral)", sI, color(100, 255, 100));
    drawPlusMinusButtons(40, 160);
    drawSlider(40, 220, "Kd (Derivative)", sD, color(100, 100, 255));
    drawPlusMinusButtons(40, 220);
    // ── Throttle Base dari Arduino (otomatis via lookup table) ──
    float tbPanX=40, tbPanY=380, tbPanW=430, tbPanH=30;
    fill(arduinoTB>0 ? color(10, 28, 10) : color(22));
    stroke(arduinoTB>0 ? color(0, 140, 60) : color(45));
    strokeWeight(0.8);
    rect(tbPanX, tbPanY, tbPanW, tbPanH, 6);
    fill(arduinoTB>0 ? color(80, 220, 120) : color(90));
    noStroke();
    textAlign(LEFT, CENTER);
    textSize(11);
    text("Throttle Base (Arduino): "
      +(arduinoTB>0 ? nf(arduinoTB, 1, 0)+" µs  — otomatis dari lookup table setpoint"
      : "menunggu data..."),
      tbPanX+12, tbPanY+tbPanH/2);
    textAlign(LEFT);
  } else {
    drawSlider(40, 100, "PWM Manual", sPWM, color(255, 200, 0));
    drawPlusMinusButtons(40, 100);
    fill(200);
    textSize(13);
    text("PWM Value: "+nf(manualPWM, 1, 0), 40, 135);
    fill(90);
    textSize(11);
    text("Mode manual untuk pengujian open loop", 40, 155);
  }

  fill(180);
  textSize(13);
  text("STEP TEST SETPOINT", 390, 120);
  drawStepButtons();
  drawButton(modeBtnX, modeBtnY, modeBtnW, modeBtnH, manualMode?"Switch to PID":"Switch to PWM", false);
  drawButton(startBtnX, startBtnY, startBtnW, startBtnH, systemStarted?"RUNNING":"START", systemStarted);
  drawButton(resetBtnX, resetBtnY, resetBtnW, resetBtnH, "RESET", false);
  drawButton(autoBtnX, autoBtnY, autoBtnW, autoBtnH, autoGoActive?"■ STOP AUTO":"▶ AUTO GO", autoGoActive);

  if (autoGoActive) {
    String[] autoStates = {"", "BERGERAK...", "✓ STEADY STATE"};
    color[] autoColors  = {color(80), color(255, 200, 80), color(80, 255, 120)};
    fill(autoColors[autoGoState]);
    textSize(12);
    textAlign(LEFT);
    text("AUTO: "+autoStates[autoGoState], autoBtnX, autoBtnY+44);
    if (autoGoState == 2) {
      fill(180);
      textSize(11);
      text("Settle: "+nf((autoGoSettleMs-autoGoStartMs)/1000.0, 1, 2)+"s", autoBtnX, autoBtnY+60);
      text("SS Error: "+nf(abs(sudut-autoGoTarget), 1, 3)+"°", autoBtnX, autoBtnY+76);
      text("Overshoot: "+nf(max(0, autoGoPeak-autoGoTarget), 1, 2)+"°", autoBtnX, autoBtnY+92);
    }
  }

  if (atResultKp > 0) {
    float rx=autoBtnX, ry=autoBtnY+110;
    fill(26);
    noStroke();
    rect(rx-4, ry-4, autoBtnW+54, 84, 6);
    fill(100, 255, 160);
    textSize(10);
    textAlign(LEFT);
    text("HASIL AUTO-TUNE", rx, ry+10);
    stroke(40);
    line(rx, ry+14, rx+autoBtnW+50, ry+14);
    noStroke();
    fill(255, 200, 80);
    textSize(11);
    text("Kp="+nf(atResultKp, 1, 3), rx, ry+28);
    fill(100, 255, 160);
    text("Ki="+nf(atResultKi, 1, 3), rx, ry+44);
    fill(100, 160, 255);
    text("Kd="+nf(atResultKd, 1, 3), rx, ry+60);
  }

  float gW=(width-120)/2, gH=130, gY=height-200-tabH;
  renderGraph(40, gY, gW, gH, hSudut, color(0, 255, 0), "Sudut vs Target", -45, 45, hSetpoint);
  renderGraph(60+gW, gY, gW, gH, hOutput, color(255, 200, 0), "PWM Output", 1000, 2000, null);

  fill(serialConnected ? color(80, 255, 120) : color(255, 90, 90));
  textSize(12);
  textAlign(LEFT);
  text("Serial:"+(serialConnected?"OK":"OFF"), 40, height-tabH-14);
  fill(systemStarted ? color(80, 255, 120) : color(255, 180, 80));
  text("System:"+(systemStarted?"STARTED":"STOPPED"), 160, height-tabH-14);
  fill(escReady ? color(80, 255, 120) : color(255, 180, 80));
  text("ESC:"+(escReady?"READY":"ARMING..."), 320, height-tabH-14);
  fill(mpuOK ? color(80, 255, 120) : color(255, 100, 100));
  text("MPU:"+(mpuOK?"OK":"ERR"), 465, height-tabH-14);
  fill(recordCSV ? color(255, 80, 80) : color(180));
  text("CSV:"+(recordCSV?"REC":"OFF")+" (R)", 675, height-tabH-14);
  fill(arduinoTB>0 ? color(100, 255, 160) : color(100));
  text("TB="+nf(arduinoTB, 1, 0)+"µs", 580, height-tabH-14);
  if (calBusy()) {
    fill(255, 180, 80);
    text("KALIBRASI AKTIF — kontrol PID dikunci sampai kalibrasi selesai", 40, height-tabH-36);
  }
}

// ================================================================
//  SERIAL EVENT
// ================================================================
void serialEvent(Serial p) {
  try {
    String inStr = trim(p.readStringUntil('\n'));
    if (inStr == null || inStr.length() == 0) return;
    if (inStr.startsWith("DBG")) return;

    // Protokol firmware kalibrasi (STATUS, / OFFSET, / VERIFY,) -> tab Kalibrasi.
    // Dicek SEBELUM parser telemetri PID agar tidak ikut mengisi grafik/CSV.
    if (calHandleLine(inStr)) return;

    String[] list = split(inStr, ',');
    if (list.length < 2) {
      calLogRaw(inStr);
      return;
    }
    boolean gotTelemetry = false;
    for (String s : list) {
      s = trim(s);
      if (s.startsWith("ANG:")) {
        sudut = float(s.substring(4));
        calLastTelemetryMs = millis();   // penanda: firmware PID sedang aktif
        gotTelemetry = true;
      } else if (s.startsWith("PWM:")) {
        outputPID = float(s.substring(4));
        gotTelemetry = true;
      } else if (s.startsWith("SP:")) {
        setpoint = float(s.substring(3));
        gotTelemetry = true;
      } else if (s.startsWith("KP:")) {
        Kp = float(s.substring(3));
        if (!userDragging) sP=constrain(map(Kp, 0, 15, 0, 1), 0, 1);
        gotTelemetry = true;
      } else if (s.startsWith("KI:")) {
        Ki = float(s.substring(3));
        if (!userDragging) sI=constrain(map(Ki, 0, 15, 0, 1), 0, 1);
        gotTelemetry = true;
      } else if (s.startsWith("KD:")) {
        Kd = float(s.substring(3));
        if (!userDragging) sD=constrain(map(Kd, 0, 10, 0, 1), 0, 1);
        gotTelemetry = true;
      } else if (s.startsWith("TB:")) {
        arduinoTB = float(s.substring(3));
        gotTelemetry = true;
      } else if (s.startsWith("TBSRC:")) {
        tbSource = s.substring(6);
        gotTelemetry = true;
      } else if (s.startsWith("MPU:")) {
        mpuOK = int(s.substring(4)) == 1;
        gotTelemetry = true;
      } else if (s.startsWith("MODE:")) {
        manualMode = s.substring(5).equals("MANUAL");
        gotTelemetry = true;
      } else if (s.startsWith("RUN:")) {
        systemStarted = int(s.substring(4)) == 1;
        gotTelemetry = true;
      }
    }
    // Baris yang bukan telemetri PID (mis. log biasa firmware kalibrasi)
    // tidak boleh menggeser grafik & CSV.
    if (!gotTelemetry) {
      calLogRaw(inStr);
      return;
    }
    updateZNDetector();
    updateHistory(hSudut, sudut);
    updateHistory(hSetpoint, setpoint);
    updateHistory(hOutput, outputPID);
    updateHistory(hStep, sudut);
    float t = stepActive ? (millis()-stepStartMillis)/1000.0 : 0;
    updateHistory(hTime, t);
    if (stepActive) analyzeStepResponse();
    logDataCSV();
    waitingInitialSync = false;
  }
  catch(Exception ex) {
    println("Serial err:"+ex.getMessage());
  }
}

// ================================================================
//  SEND CONTROL
// ================================================================
void sendControlToArduino() {
  if (myPort == null || !escReady) return;
  // Jangan kirim perintah PID ke Arduino saat tab Kalibrasi aktif, kalibrasi
  // berjalan, atau Arduino terdeteksi menjalankan firmware kalibrasi.
  if (activePage == PAGE_CALIB || calBusy() || calFirmwareActive()) return;
  if (millis()-lastSendTime < sendIntervalMs) return;
  lastSendTime = millis();
  String run = systemStarted ? "1" : "0";
  if (manualMode)
    myPort.write("MODE:MANUAL,RUN:"+run+",PWM:"+nf(manualPWM, 1, 0)+"\n");
  else
    myPort.write("MODE:PID,RUN:"+run+
      ",P"+nf(Kp, 1, 3)+
      ",I"+nf(Ki, 1, 3)+
      ",D"+nf(Kd, 1, 3)+
      ",F0.000"+
      ",S"+nf(setpoint, 1, 2)+"\n");
}

// ================================================================
//  SEND FF CONFIG (throttle base terpisah)
// ================================================================
// sendFFToArduino() dihapus — Arduino urus TB sendiri via lookup table

// ================================================================
//  AUTO GO
// ================================================================
void updateAutoGo() {
  if (!autoGoActive || !systemStarted) return;
  if (sudut > autoGoPeak) autoGoPeak = sudut;
  if (autoGoState == 1) {
    boolean inBand = abs(sudut-autoGoTarget) <= autoGoSettleBand;
    if (inBand) {
      if (autoGoSettleMs==0) autoGoSettleMs=millis();
      if (millis()-autoGoSettleMs>=autoGoSettleReqMs) autoGoState=2;
    } else autoGoSettleMs = 0;
  }
}

// ================================================================
//  AUTO-TUNE
// ================================================================
void startAutoTune() {
  if (!serialConnected) {
    atLog.add("[ERR] Serial tidak terhubung");
    return;
  }
  if (calBusy() || calFirmwareActive()) {
    atLog.add("[ERR] Kalibrasi aktif / firmware kalibrasi terdeteksi");
    return;
  }
  atState=1;
  atStateStart=millis();
  atTotalStart=millis();
  atFoundKu=-1;
  atFoundTu=-1;
  atResultKp=-1;
  atResultKi=-1;
  atResultKd=-1;
  atRiseTime=-1;
  atSettleTime=-1;
  atOvershoot=0;
  atFinalAngle=0;
  atCurrentKpSweep=atKpStart;
  atSettleEntryMs=-1;
  atLog.clear();
  atLog.add("[1] Memulai Auto-Tune...");
  atLog.add("    Target SP  : "+nf(atTargetSP, 1, 1)+"°");
  atLog.add("    Kp awal    : "+nf(atKpStart, 1, 2));
  atLog.add("    Kp step    : "+nf(atKpStep, 1, 2));
  atLog.add("    Band stabil: ±"+nf(atSettleBand, 1, 1)+"°");
  for (int i=0; i<atHist.length; i++) {
    atHist[i]=sudut;
    atHistSP[i]=0;
  }
  manualMode=false;
  Kp=atKpStart;
  Ki=0;
  Kd=0;
  setpoint=0;
  sP=constrain(map(Kp, 0, 15, 0, 1), 0, 1);
  sI=0;
  sD=0;
  systemStarted=true;
  resetZNDetector();
  sendControlToArduino();
}

void stopAutoTune() {
  if (atState == 0) return;
  atState = 0;
  atLog.add("[STOP] Auto-Tune dihentikan manual.");
  systemStarted = false;
  sendControlToArduino();
}

void updateAutoTune() {
  long now=millis();
  long elapsed=now-atStateStart;
  if (atState==1) {
    if (escReady) {
      atLog.add("[2] ESC ready. Mulai sweep Kp...");
      atState=2;
      atStateStart=now;
      atLastKpStep=now;
      resetZNDetector();
      Kp=atCurrentKpSweep;
      Ki=0;
      Kd=0;
      sP=constrain(map(Kp, 0, 15, 0, 1), 0, 1);
      sendControlToArduino();
    } else if (elapsed>atArmTimeout) {
      atState=8;
      atLog.add("[ERR] ESC timeout arm");
    }
    return;
  }
  if (atState==2) {
    if (elapsed>atSeekTimeout) {
      atState=8;
      atLog.add("[ERR] Timeout seek osilasi");
      return;
    }
    if (now-atLastKpStep>=atKpStepIntervalMs) {
      atLastKpStep=now;
      atCurrentKpSweep=min(atCurrentKpSweep+atKpStep, atKpMax);
      Kp=atCurrentKpSweep;
      sP=constrain(map(Kp, 0, 15, 0, 1), 0, 1);
      sendControlToArduino();
      resetZNDetector();
      atLog.add("    Kp="+nf(Kp, 1, 3)+"  ["+znStatus+"]");
    }
    if (znStatus.startsWith("STABIL") && znTuEstimate>0 && znPeakTimes.size()>=5) {
      atFoundKu=Kp;
      atFoundTu=znTuEstimate;
      atLog.add("[3] Ku="+nf(atFoundKu, 1, 3)+"  Tu="+nf(atFoundTu, 1, 3)+"s");
      atState=3;
      atStateStart=now;
    }
    if (atCurrentKpSweep>=atKpMax && !znStatus.startsWith("STABIL")) {
      atState=8;
      atLog.add("[ERR] Kp max tercapai");
    }
    return;
  }
  if (atState==3) {
    atResultKp=0.6*atFoundKu;
    atResultKi=atResultKp/(0.5*atFoundTu);
    atResultKd=atResultKp*(0.125*atFoundTu);
    atLog.add("[4] ZN-PID: Kp="+nf(atResultKp, 1, 4)+" Ki="+nf(atResultKi, 1, 4)+" Kd="+nf(atResultKd, 1, 4));
    atState=4;
    atStateStart=now;
    return;
  }
  if (atState==4) {
    Kp=atResultKp;
    Ki=atResultKi;
    Kd=atResultKd;
    sP=constrain(map(Kp, 0, 15, 0, 1), 0, 1);
    sI=constrain(map(Ki, 0, 15, 0, 1), 0, 1);
    sD=constrain(map(Kd, 0, 10, 0, 1), 0, 1);
    setpoint=0;
    sendControlToArduino();
    atLog.add("[5] PID di-apply. Stabilisasi 2s...");
    atState=5;
    atStateStart=now;
    atMoveStartMs=now+2000;
    atSpMoveStart=sudut;
    atPeakDuringMove=sudut;
    return;
  }
  if (atState==5) {
    if (now>=atMoveStartMs) {
      setpoint=atTargetSP;
      sendControlToArduino();
      atLog.add("[6] Bergerak ke "+nf(atTargetSP, 1, 1)+"°...");
      atSpMoveStart=sudut;
      atPeakDuringMove=sudut;
      atRiseTime=-1;
      atSettleEntryMs=-1;
      stepActive=true;
      initialValue=sudut;
      finalValue=atTargetSP;
      stepStartMillis=(int)now;
      for (int i=0; i<hSudut.length; i++) {
        hSudut[i]=sudut;
        hSetpoint[i]=setpoint;
        hOutput[i]=outputPID;
        hStep[i]=sudut;
        hTime[i]=0;
      }
      atState=6;
      atStateStart=now;
    }
    return;
  }
  if (atState==6) {
    if (elapsed>atMoveTimeout) {
      atState=8;
      atLog.add("[ERR] Timeout move ke SP");
      return;
    }
    if (sudut>atPeakDuringMove) atPeakDuringMove=sudut;
    float delta=atTargetSP-atSpMoveStart;
    if (atRiseTime<0 && delta!=0 && (sudut-atSpMoveStart)/delta>=0.9) atRiseTime=(now-atStateStart)/1000.0;
    boolean inBand=abs(sudut-atTargetSP)<=atSettleBand;
    if (inBand) {
      if (atSettleEntryMs<0)atSettleEntryMs=now;
    } else atSettleEntryMs=-1;
    if (atSettleEntryMs>0 && now-atSettleEntryMs>=atSettleMs) {
      atSettleTime=(now-atStateStart)/1000.0;
      atFinalAngle=sudut;
      atOvershoot=max(0, (atPeakDuringMove-atTargetSP)/max(0.001, abs(delta))*100);
      atState=7;
      atStateStart=now;
      atLog.add("[7] STABIL!");
      atLog.add("    Sudut="+nf(atFinalAngle, 1, 2)+"°  Rise="+nf(atRiseTime, 1, 2)+"s");
      atLog.add("    Settle="+nf(atSettleTime, 1, 2)+"s  OS="+nf(atOvershoot, 1, 1)+"%");
      atLog.add("    SS err="+nf(abs(atFinalAngle-atTargetSP), 1, 2)+"°");
      znApplied=true;
    }
  }
}

// ================================================================
//  HALAMAN 3: AUTO-TUNE
// ================================================================
void drawPageAutoTune() {
  float AH=height-tabH-4, PX=18, PW=272, GX=300, GW=width-GX-12;
  fill(255);
  textSize(17);
  textAlign(LEFT);
  text("AUTO-TUNE — Ziegler-Nichols Otomatis", PX, 32);
  stroke(0, 175, 255);
  strokeWeight(1.5);
  line(PX, 38, GX+GW, 38);
  noStroke();
  String[] cLbl={"Target SP (°)", "Kp Awal", "Kp Step", "Kp Max", "Band Stabil (°)", "Stabil Min (s)"};
  float[] cVal={atTargetSP, atKpStart, atKpStep, atKpMax, atSettleBand, atSettleMs/1000.0};
  float[] cMin={-45, 0.1, 0.05, 5, 0.2, 0.5};
  float[] cMax={45, 5, 2, 60, 10, 10};
  color[] cCol={color(100, 200, 255), color(255, 185, 75), color(175, 255, 120), color(255, 100, 100), color(200, 135, 255), color(100, 255, 200)};
  float SH=34, CFG_Y=48, CFG_H=CFG_Y+14+cLbl.length*SH;
  fill(26);
  noStroke();
  rect(PX-5, CFG_Y-4, PW+10, CFG_H-CFG_Y+10, 8);
  fill(155);
  textSize(9);
  text("KONFIGURASI", PX, CFG_Y+9);
  stroke(42);
  line(PX, CFG_Y+12, PX+PW, CFG_Y+12);
  noStroke();
  for (int i=0; i<cLbl.length; i++) {
    float CY=CFG_Y+18+i*SH;
    float n=constrain((cVal[i]-cMin[i])/(cMax[i]-cMin[i]), 0, 1);
    fill(cCol[i]);
    textSize(10);
    textAlign(LEFT);
    text(cLbl[i]+": "+nf(cVal[i], 1, i==0||i==4?1:2), PX, CY);
    stroke(36);
    strokeWeight(3.5);
    line(PX, CY+7, PX+PW, CY+7);
    stroke(cCol[i]);
    line(PX, CY+7, PX+n*PW, CY+7);
    fill(cCol[i]);
    noStroke();
    ellipse(PX+n*PW, CY+7, 13, 13);
    fill(58);
    textSize(7);
    textAlign(LEFT);
    text(nf(cMin[i], 1, 1), PX, CY+18);
    textAlign(RIGHT);
    text(nf(cMax[i], 1, 1), PX+PW, CY+18);
    textAlign(LEFT);
  }
  float TBY=CFG_H+10;
  boolean running=(atState>0&&atState<7);
  noStroke();
  fill(running?color(175, 38, 38):color(0, 135, 65));
  rect(PX, TBY, PW/2-4, 30, 7);
  stroke(running?color(210, 55, 55):color(0, 175, 85));
  strokeWeight(0.8);
  noFill();
  rect(PX, TBY, PW/2-4, 30, 7);
  noStroke();
  fill(255);
  textAlign(CENTER, CENTER);
  textSize(12);
  text(running?"■  STOP":"▶  MULAI", PX+(PW/2-4)/2, TBY+15);
  noStroke();
  fill(color(52, 52, 165));
  rect(PX+PW/2+4, TBY, PW/2-4, 30, 7);
  stroke(color(75, 75, 200));
  strokeWeight(0.8);
  noFill();
  rect(PX+PW/2+4, TBY, PW/2-4, 30, 7);
  noStroke();
  fill(255);
  textAlign(CENTER, CENTER);
  textSize(12);
  text("↺  RESET", PX+PW/2+4+(PW/2-4)/2, TBY+15);
  textAlign(LEFT);
  String[] SN={"IDLE", "ARMING", "SWEEP Kp", "HITUNG ZN", "APPLY PID", "STABILISASI", "SETTLING", "✓  SELESAI", "✗  GAGAL"};
  color[] SC2={color(68), color(255, 180, 50), color(100, 200, 255), color(200, 255, 100), color(255, 200, 80), color(80, 200, 255), color(100, 255, 200), color(80, 255, 130), color(255, 80, 80)};
  int si=constrain(atState, 0, 8);
  noStroke();
  fill(SC2[si]);
  rect(PX, TBY+36, PW, 23, 5);
  fill(atState==7?color(0, 45, 12):atState==8?color(55, 0, 0):0);
  textAlign(CENTER, CENTER);
  textSize(11);
  text("STATUS: "+SN[si], PX+PW/2, TBY+47);
  textAlign(LEFT);
  float pg=0;
  if (atState==1)pg=0.05;
  else if (atState==2)pg=0.1+0.4*(atCurrentKpSweep/max(0.01, atKpMax));
  else if (atState==3)pg=0.55;
  else if (atState==4)pg=0.65;
  else if (atState==5)pg=0.70;
  else if (atState==6)pg=0.70+0.30*min(1, (millis()-atStateStart)/(float)atMoveTimeout);
  else if (atState==7)pg=1.0;
  fill(30);
  noStroke();
  rect(PX, TBY+64, PW, 9, 4);
  fill(pg<1?color(0, 135, 210):color(0, 195, 95));
  rect(PX, TBY+64, PW*pg, 9, 4);
  fill(135);
  textSize(8);
  textAlign(CENTER);
  text(nf(pg*100, 1, 0)+"%", PX+PW/2, TBY+72);
  textAlign(LEFT);
  float RY=TBY+80, RH=AH-RY-8;
  fill(24);
  noStroke();
  rect(PX-5, RY-4, PW+10, RH, 8);
  float CA=PX, CB=PX+PW/2+4, CW2=PW/2-6;
  fill(atResultKp>0?color(95, 255, 155):color(95));
  textSize(8.5);
  text("HASIL ZN-PID", CA, RY+10);
  stroke(38);
  line(CA, RY+13, CA+CW2, RY+13);
  noStroke();
  textSize(11);
  fill(255, 200, 75);
  text("Ku="+(atFoundKu>0?nf(atFoundKu, 1, 3):"-"), CA, RY+27);
  fill(255, 200, 75);
  text("Tu="+(atFoundTu>0?nf(atFoundTu, 1, 3)+"s":"-"), CA, RY+41);
  fill(255, 100, 100);
  text("Kp="+(atResultKp>0?nf(atResultKp, 1, 4):"-"), CA, RY+57);
  fill(100, 255, 155);
  text("Ki="+(atResultKi>0?nf(atResultKi, 1, 4):"-"), CA, RY+71);
  fill(100, 155, 255);
  text("Kd="+(atResultKd>0?nf(atResultKd, 1, 4):"-"), CA, RY+85);
  fill(atState==7?color(95, 255, 155):color(95));
  textSize(8.5);
  text("PERFORMA", CB, RY+10);
  stroke(38);
  line(CB, RY+13, CB+CW2, RY+13);
  noStroke();
  fill(175);
  textSize(11);
  text("SP:"+nf(atTargetSP, 1, 1)+"°", CB, RY+27);
  text("Akhir:"+(atFinalAngle!=0?nf(atFinalAngle, 1, 2)+"°":"-"), CB, RY+41);
  text("Rise:"+(atRiseTime>0?nf(atRiseTime, 1, 2)+"s":"-"), CB, RY+57);
  text("Settle:"+(atSettleTime>0?nf(atSettleTime, 1, 2)+"s":"-"), CB, RY+71);
  text("OS:"+(atState>=7?nf(atOvershoot, 1, 1)+"%":"-"), CB, RY+85);
  stroke(38);
  strokeWeight(1);
  line(GX-5, 44, GX-5, AH-4);
  noStroke();
  float GY=46, GH=AH*0.53;
  fill(20);
  noStroke();
  rect(GX, GY, GW, GH, 7);
  fill(175);
  textSize(11);
  textAlign(CENTER);
  text("Respons Sudut Real-Time", GX+GW/2, GY-15);
  float yMn=-15, yMx=max(atTargetSP*1.6, 22);
  stroke(32);
  strokeWeight(0.5);
  for (float v=-10; v<=yMx; v+=5) {
    float gy2=map(v, yMn, yMx, GY+GH, GY);
    if (gy2>=GY&&gy2<=GY+GH) {
      line(GX, gy2, GX+GW, gy2);
      fill(72);
      textSize(8);
      textAlign(RIGHT);
      text(nf(v, 1, 0)+"°", GX-2, gy2+3);
    }
  }
  float spy=map(atTargetSP, yMn, yMx, GY+GH, GY);
  stroke(55, 115, 255);
  strokeWeight(1);
  strokeCap(SQUARE);
  for (float xi=GX; xi<GX+GW; xi+=12)line(xi, spy, xi+6, spy);
  float bU=map(atTargetSP+atSettleBand, yMn, yMx, GY+GH, GY), bD=map(atTargetSP-atSettleBand, yMn, yMx, GY+GH, GY);
  fill(0, 95, 45, 28);
  noStroke();
  rect(GX, bU, GW, bD-bU);
  stroke(0, 170, 75, 65);
  strokeWeight(0.5);
  line(GX, bU, GX+GW, bU);
  line(GX, bD, GX+GW, bD);
  stroke(75, 215, 75);
  strokeWeight(1.5);
  noFill();
  beginShape();
  for (int i=0; i<atHist.length; i++) {
    float px2=map(i, 0, atHist.length-1, GX, GX+GW);
    float py2=constrain(map(atHist[i], yMn, yMx, GY+GH, GY), GY, GY+GH);
    vertex(px2, py2);
  }
  endShape();
  textAlign(LEFT);
  fill(75, 215, 75);
  textSize(9);
  text("— Sudut", GX+6, GY+GH-7);
  fill(55, 115, 255);
  text("— SP", GX+64, GY+GH-7);
  if (atState==2) {
    fill(255, 200, 75);
    textSize(9);
    textAlign(RIGHT);
    text("Kp="+nf(atCurrentKpSweep, 1, 2)+"/"+nf(atKpMax, 1, 1), GX+GW-4, GY+12);
  }
  if (atState>0&&atState<8) {
    fill(100);
    textSize(9);
    textAlign(RIGHT);
    text("t="+((millis()-atTotalStart)/1000)+"s", GX+GW-4, GY+GH-7);
  }
  float LY=GY+GH+8, LH=AH-LY-6;
  fill(16);
  noStroke();
  rect(GX, LY, GW, LH, 7);
  fill(125);
  textSize(9);
  textAlign(LEFT);
  text("LOG AUTO-TUNE", GX+6, LY+11);
  stroke(36);
  line(GX+4, LY+14, GX+GW-4, LY+14);
  noStroke();
  int maxL=(int)((LH-20)/13), si2=max(0, atLog.size()-maxL);
  for (int i=si2; i<atLog.size(); i++) {
    String ln=atLog.get(i);
    color lc;
    if (ln.startsWith("[ERR]"))lc=color(255, 85, 85);
    else if (ln.contains("STABIL")||ln.contains("STOP"))lc=color(80, 255, 130);
    else if (ln.startsWith("[3]")||ln.startsWith("[4]"))lc=color(255, 200, 75);
    else if (ln.startsWith("    "))lc=color(150);
    else lc=color(95, 195, 255);
    fill(lc);
    textSize(9);
    text(ln, GX+6, LY+22+(i-si2)*13);
  }
  textAlign(LEFT);
}

// ================================================================
//  HALAMAN 2: SIMULASI ZN — MODEL FISIKA (dari File 2, lengkap)
// ================================================================

// ================================================================
//  HELPER — Badge langkah simulasi ZN
// ================================================================
void drawStepBadge(float x, float y, String num, String label, color c) {
  noStroke();
  fill(c);
  ellipse(x+8, y+5, 16, 16);
  fill(0);
  textSize(9);
  textAlign(CENTER, CENTER);
  text(num, x+8, y+5);
  fill(200);
  textSize(10);
  textAlign(LEFT);
  text(label, x+20, y+9);
  textAlign(LEFT);
  noStroke();
}

void drawPageSimulasiZN() {
  // Di P3D renderer, depth buffer bisa menyembunyikan text/shape 2D.
  // Disable sementara agar semua elemen tab ini selalu terlihat.
  hint(DISABLE_DEPTH_TEST);

  float AH = height - tabH - 4;
  float PW = 290;
  float GX = PW + 18;
  float GW = width - GX - 10;

  // ================================================================
  // PANEL KIRI — Panduan Langkah & Parameter Tetap
  // ================================================================

  // Judul tab
  fill(255);
  textSize(14);
  textAlign(LEFT);
  noStroke();
  text("SIMULASI ZIEGLER-NICHOLS", 10, 22);
  stroke(255, 165, 0);
  strokeWeight(1.5);
  line(10, 26, PW, 26);
  noStroke();

  // ── LANGKAH 1: Pilih Setpoint ──────────────────────────────────
  float stepY = 34;
  drawStepBadge(10, stepY, "1", "Pilih sudut target (Setpoint)", color(0, 150, 255));
  float spY = stepY + 20;
  // Opsi sama dengan tab Control: -10, -5, 0, +5, +10
  float[] spOpts   = {-10, -5, 0, 5, 10};
  String[] spLabels = {"-10°", "-5°", "0°", "+5°", "+10°"};
  float btnWsp = 50, btnHsp = 24, gapSP = 5;
  for (int i = 0; i < spOpts.length; i++) {
    float bx = 10 + i*(btnWsp+gapSP);
    boolean sel = (znSimSP == spOpts[i]);
    noStroke();
    fill(sel ? color(0, 120, 220) : color(40));
    rect(bx, spY, btnWsp, btnHsp, 5);
    if (sel) {
      stroke(80, 180, 255);
      strokeWeight(1);
      noFill();
      rect(bx, spY, btnWsp, btnHsp, 5);
      noStroke();
    }
    fill(sel ? 255 : 160);
    textAlign(CENTER, CENTER);
    textSize(11);
    text(spLabels[i], bx+btnWsp/2, spY+btnHsp/2);
  }
  textAlign(LEFT);

  // ── LANGKAH 2: Naikkan Kp uji ──────────────────────────────────
  float s2Y = spY + btnHsp + 14;
  drawStepBadge(10, s2Y, "2", "Naikkan Kp uji — cari Ku", color(255, 140, 50));

  // Slider Kp uji — SATU-SATUNYA slider yang bisa diubah mahasiswa
  float sliderX = 10, sliderY = s2Y + 22, sliderW = PW - 20;
  float curKpT = map(slKpT, 0, 1, 0, ZN_KP_MAX);

  // Track slider
  stroke(35);
  strokeWeight(5);
  line(sliderX, sliderY, sliderX+sliderW, sliderY);
  // Tanda posisi Ku di slider (segitiga kuning) — Ku per setpoint aktif
  float kuMarkX = sliderX + map(znPhysKu, 0, ZN_KP_MAX, 0, sliderW);
  kuMarkX = constrain(kuMarkX, sliderX, sliderX+sliderW);
  fill(255, 200, 50);
  noStroke();
  triangle(kuMarkX-5, sliderY-10, kuMarkX+5, sliderY-10, kuMarkX, sliderY-4);
  textSize(7);
  textAlign(CENTER);
  text("Ku="+nf(znPhysKu, 1, 2), kuMarkX, sliderY-11);
  textAlign(LEFT);

  // Fill warna berdasarkan rasio Kp uji terhadap Ku per setpoint aktif
  float ratio2 = znKpTest / max(0.001, znPhysKu);
  color slFill;
  if      (ratio2 < 0.85) slFill = color(255, 160, 30);
  else if (ratio2 < 0.95) slFill = color(200, 230, 80);
  else if (ratio2 < 1.06) slFill = color(80, 255, 130);
  else                    slFill = color(255, 80, 80);
  stroke(slFill);
  strokeWeight(5);
  line(sliderX, sliderY, sliderX+slKpT*sliderW, sliderY);
  fill(slFill);
  noStroke();
  ellipse(sliderX+slKpT*sliderW, sliderY, 16, 16);

  fill(255);
  textSize(10);
  textAlign(LEFT);
  String kuHint = "  (Ku@"+nf(znSimSP, 1, 0)+"° = "+nf(znPhysKu, 1, 3)+")";
  text("Kp uji = "+nf(curKpT, 1, 3)+kuHint, sliderX, sliderY+14);

  String oscSt;
  color oscCol;
  if      (ratio2 < 0.85) {
    oscSt = "Teredam — naikkan Kp uji  (target Ku="+nf(znPhysKu, 1, 2)+")";
    oscCol = color(255, 160, 30);
  } else if (ratio2 < 0.95) {
    oscSt = "Hampir — sedikit lagi menuju Ku";
    oscCol = color(200, 230, 80);
  } else if (ratio2 < 1.06) {
    oscSt = "✔ Ku ditemukan!  Kp uji ≈ "+nf(znPhysKu, 1, 3);
    oscCol = color(80, 255, 130);
  } else {
    oscSt = "Melampaui Ku — turunkan sedikit";
    oscCol = color(255, 80, 80);
  }
  float stBoxY = sliderY + 20;
  noStroke();
  fill(oscCol, 40);
  rect(10, stBoxY, PW-20, 20, 4);
  stroke(oscCol, 120);
  strokeWeight(0.8);
  noFill();
  rect(10, stBoxY, PW-20, 20, 4);
  noStroke();
  fill(oscCol);
  textSize(10);
  textAlign(CENTER, CENTER);
  text(oscSt, 10+(PW-20)/2, stBoxY+10);
  textAlign(LEFT);

  // Scroll hint
  fill(80);
  textSize(8);
  text("← scroll mouse di slider untuk presisi →", sliderX, stBoxY+28);

  // ── LANGKAH 3: Pilih Tipe Kontrol ──────────────────────────────
  float s3Y = stBoxY + 38;
  drawStepBadge(10, s3Y, "3", "Pilih tipe kontrol PID", color(150, 100, 255));
  float ctY = s3Y + 18;
  String[] ctDesc = {"Hanya P(paling sederhana)", "P + I(eliminasi offset)", "P + I + D(terlengkap)"};
  for (int i = 0; i < 3; i++) {
    float bx = 10 + i*93;
    boolean sel = (i == znPhysCtrl);
    noStroke();
    fill(sel?color(0, 100, 200):color(35));
    rect(bx, ctY, 86, 32, 5);
    if (sel) {
      stroke(80, 160, 255);
      strokeWeight(1);
      noFill();
      rect(bx, ctY, 86, 32, 5);
      noStroke();
    }
    fill(sel?255:140);
    textAlign(CENTER, CENTER);
    textSize(11);
    text(znCtrlLbl[i], bx+43, ctY+11);
    fill(sel?color(180, 220, 255):color(80));
    textSize(8);
    text(i==0?"Sederhana":i==1?"Kurangi offset":"Lebih stabil", bx+43, ctY+24);
  }
  textAlign(LEFT);

  // ── HASIL ZN ───────────────────────────────────────────────────
  float resY = ctY + 44;
  fill(22);
  noStroke();
  rect(10, resY, PW-20, 72, 5);
  stroke(50);
  strokeWeight(0.5);
  noFill();
  rect(10, resY, PW-20, 72, 5);
  noStroke();

  // Label header hasil
  fill(255, 200, 80);
  textSize(9);
  textAlign(LEFT);
  text("HASIL ZIEGLER-NICHOLS:", 16, resY+12);
  stroke(50);
  line(16, resY+14, PW-14, resY+14);
  noStroke();

  // Nilai Ku / Tu
  fill(200);
  textSize(9);
  text("Ku =", 16, resY+26);
  fill(255, 200, 80);
  textSize(10);
  text(nf(znPhysKu, 1, 2), 46, resY+26);
  fill(200);
  textSize(9);
  text("Tu =", 100, resY+26);
  fill(255, 200, 80);
  textSize(10);
  text(nf(znPhysTu, 1, 2)+"s", 126, resY+26);

  // Parameter PID yang akan dipakai
  float useKp2 = (znPhysCtrl==0)?rt_Kp_P:(znPhysCtrl==1)?rt_Kp_PI:rt_Kp_PID;
  float useKi2 = (znPhysCtrl==0)?rt_Ki_P:(znPhysCtrl==1)?rt_Ki_PI:rt_Ki_PID;
  float useKd2 = (znPhysCtrl==0)?rt_Kd_P:(znPhysCtrl==1)?rt_Kd_PI:rt_Kd_PID;
  fill(255, 100, 100);
  textSize(9);
  text("Kp:", 16, resY+42);
  fill(255);
  textSize(10);
  text(nf(useKp2, 1, 3), 36, resY+42);
  fill(100, 255, 160);
  textSize(9);
  text("Ki:", 100, resY+42);
  fill(255);
  textSize(10);
  text(nf(useKi2, 1, 4), 120, resY+42);
  fill(100, 160, 255);
  textSize(9);
  text("Kd:", 180, resY+42);
  fill(255);
  textSize(10);
  text(nf(useKd2, 1, 3), 200, resY+42);

  // Catatan ringkas formula ZN
  fill(80);
  textSize(8);
  textAlign(LEFT);
  if      (znPhysCtrl==0) text("Kp = 0.5×Ku", 16, resY+58);
  else if (znPhysCtrl==1) text("Kp=0.45×Ku  Ki=Kp/(0.833×Tu)", 16, resY+58);
  else                    text("Kp=0.6×Ku  Ki=Kp/(0.5×Tu)  Kd=Kp×0.125×Tu", 16, resY+58);

  // ── LANGKAH 4: Terapkan ke Hardware ────────────────────────────
  float s4Y = resY + 82;
  drawStepBadge(10, s4Y, "4", "Terapkan ke sistem nyata", color(80, 200, 100));
  float apY = s4Y + 18;
  float apX = 40, apW = PW-80, apH = 24;   // geser 30 px dari tiap sisi
  boolean canApply = serialConnected && escReady && !calBusy() && !calFirmwareActive();
  noStroke();
  fill(canApply?(znPhysApplied?color(0, 100, 50):color(0, 150, 70)):color(35));
  rect(apX, apY, apW, apH, 7);
  stroke(canApply?color(0, 220, 100):color(60));
  strokeWeight(0.8);
  noFill();
  rect(apX, apY, apW, apH, 7);
  noStroke();
  fill(canApply?255:80);
  textAlign(CENTER, CENTER);
  textSize(11);
  text(znPhysApplied?"✓ Diterapkan — Apply Ulang":"▶ Apply ZN-PID ke Hardware", apX+apW/2, apY+apH/2);
  textAlign(LEFT);
  textAlign(LEFT);
  if (!canApply) {
    fill(200, 100, 50);
    textSize(8);
    text((calBusy()||calFirmwareActive())?"Firmware kalibrasi aktif":serialConnected?"Tunggu ESC:RDY...":"Serial tidak terhubung", 14, apY+32);
  }
  if (znPhysApplied) {
    fill(80, 255, 130);
    textSize(8);
    text("✔ Kp="+nf(useKp2, 1, 3)+" Ki="+nf(useKi2, 1, 4)+" Kd="+nf(useKd2, 1, 3)+" sudah dikirim", 14, apY+32);
  }

  // ── Panel parameter fisik (fixed, di bawah) ─────────────────────
  float phyY = apY + 42;
  fill(18);
  noStroke();
  rect(10, phyY, PW-20, 100, 5);
  stroke(40);
  strokeWeight(0.5);
  noFill();
  rect(10, phyY, PW-20, 100, 5);
  noStroke();
  fill(120);
  textSize(8);
  textAlign(LEFT);
  text("PARAMETER FISIK SISTEM (tetap)", 16, phyY+11);
  stroke(38);
  line(16, phyY+13, PW-14, phyY+13);
  noStroke();
  // 2 kolom, 4 baris
  String[] pLbl = {"Massa sistem", "Momen inersia J", "Redaman b", "Freq. natural ωn",
    "Damping ζ", "Throttle Base", "Kpwm gain"};
  String[] pVal = {
    nf(phy_mSys*1000, 1, 0)+" g",
    nf(phy_J*1000, 1, 2)+"×10⁻³ kg·m²",
    nf(phy_b*1000, 1, 3)+"×10⁻³",
    nf(phy_omegaN, 1, 2)+" rad/s",
    nf(phy_zeta, 1, 4),
    nf(phy_TB, 1, 0)+" µs",
    nf(phy_Kpwm, 1, 4)
  };
  color[] pCol = {
    color(200), color(100, 200, 255), color(180, 130, 255), color(100, 255, 180),
    color(255, 200, 80), color(255, 140, 50), color(150, 220, 150)
  };
  for (int i = 0; i < 7; i++) {
    int col = i % 2;
    int row = i / 2;
    float px = col == 0 ? 14 : PW/2 + 4;
    float py = phyY + 24 + row*18;
    fill(pCol[i]);
    textSize(7.5);
    textAlign(LEFT);
    text(pLbl[i]+":", px, py);
    fill(220);
    textSize(7.5);
    textAlign(col==0?RIGHT:RIGHT);
    text(pVal[i], px + (col==0?PW/2-22:PW/2-22), py);
  }
  textAlign(LEFT);

  // Divider vertikal panel kiri/kanan
  stroke(40);
  strokeWeight(1);
  line(PW+8, 10, PW+8, AH-4);
  noStroke();

  // ================================================================
  // PANEL KANAN — layout bersih
  //
  //  [ROW A] TY       .. TY+TH_A    → Tabel ZN real-time (dari slider)
  //  [ROW SP] TY+TH_A+6 .. +SPH     → Tabel ringkasan Ku/Kp/Ki/Kd per setpoint
  //  [ROW B] setelahnya              → Grafik osilasi P-only
  //  [ROW C] ...                     → Grafik closed-loop
  //  [ROW D] AH-MH .. AH            → Tabel metrik
  // ================================================================

  // ── ROW A: Tabel ZN REAL-TIME (berubah saat slider digeser) ──
  float TY   = 12;
  float TH_A = 122;
  fill(22);
  noStroke();
  rect(GX, TY, GW, TH_A, 6);

  // Label judul + indikator "LIVE"
  fill(190);
  textSize(10);
  textAlign(LEFT);
  text("TABEL ZIEGLER-NICHOLS  SP="+nf(znSimSP, 1, 0)+"°", GX+8, TY+12);
  // Badge LIVE — pakai ratio2 yang sudah dihitung di atas (tidak deklarasi ulang)
  boolean nearKu = (ratio2 >= 0.95 && ratio2 < 1.06);
  noStroke();
  fill(nearKu ? color(80, 255, 130) : color(255, 160, 30));
  rect(GX+GW-52, TY+3, 46, 13, 4);
  fill(0);
  textSize(8);
  textAlign(CENTER);
  text(nearKu ? "✔ Ku FOUND" : "Kp uji: "+nf(znKpTest, 1, 2), GX+GW-29, TY+10);
  textAlign(LEFT);

  stroke(40);
  line(GX+4, TY+15, GX+GW-4, TY+15);
  noStroke();

  // Baris Ku/Tu — dual: Ku fisika (referensi) vs Kp uji slider
  float halfW = GW / 2.0;
  fill(255, 200, 80);
  textSize(9);
  textAlign(LEFT);
  text("Ku(SP) = "+nf(znPhysKu, 1, 3)+"  [fisika]", GX+8, TY+27);
  text("Tu(SP) = "+nf(znPhysTu, 1, 3)+"s", GX+8, TY+39);
  fill(100, 200, 255);
  text("Kp uji = "+nf(znKpTest, 1, 3)+"  [slider]", GX+halfW+4, TY+27);
  text("Tu uji = "+nf(rt_Tu, 1, 3)+"s", GX+halfW+4, TY+39);
  fill(150);
  textSize(8);
  text("wn="+nf(phy_omegaN, 1, 2)+" rad/s  zeta="+nf(phy_zeta, 1, 4), GX+8, TY+50);

  // Header kolom tabel
  float[] cX = {GX+6, GX+54, GX+150, GX+246, GX+342, GX+438};
  String[] cH = {"Tipe", "Kp", "Ki", "Kd", "Ti(s)", "Td(s)"};
  stroke(35);
  line(GX+4, TY+54, GX+GW-4, TY+54);
  noStroke();
  // Sub-header: fisika vs slider
  fill(255, 200, 80);
  textSize(7.5);
  textAlign(CENTER);
  text("← dari Ku fisika (referensi) →", GX + GW*0.5, TY+52);
  textAlign(LEFT);
  fill(80);
  textSize(8);
  for (int c=0; c<cH.length; c++) {
    textAlign(c==0 ? LEFT : RIGHT);
    text(cH[c], cX[c]+(c==0?0:46), TY+53);
  }
  stroke(30);
  line(GX+4, TY+55, GX+GW-4, TY+55);
  noStroke();

  // 3 baris tabel — NILAI REAL-TIME dari slider (rt_Ku, rt_Tu)
  float Ti_rt_PI  = rt_Tu > 0 ? 0.833 * rt_Tu : 0;
  float Ti_rt_PID = rt_Tu > 0 ? 0.500 * rt_Tu : 0;
  float Td_rt_PID = rt_Tu > 0 ? 0.125 * rt_Tu : 0;
  String[] rn = {"P", "PI", "PID"};
  // [Kp, Ki, Kd] per tipe — semua dari nilai SLIDER real-time
  float[][] KVals = {
    {rt_Kp_P, rt_Ki_P, rt_Kd_P},
    {rt_Kp_PI, rt_Ki_PI, rt_Kd_PI},
    {rt_Kp_PID, rt_Ki_PID, rt_Kd_PID}
  };
  float[] TiVals = {0, Ti_rt_PI, Ti_rt_PID};
  float[] TdVals = {0, 0, Td_rt_PID};

  for (int r=0; r<3; r++) {
    float ry = TY + 69 + r*16;
    boolean sel = (r == znPhysCtrl);
    if (sel) {
      fill(0, 55, 25);
      noStroke();
      rect(GX+2, ry-11, GW-4, 14, 3);
    }
    fill(sel ? color(100, 255, 160) : color(160));
    textSize(9);
    textAlign(LEFT);
    text(rn[r], cX[0], ry);
    textAlign(RIGHT);
    text(nf(KVals[r][0], 1, 3), cX[1]+46, ry);
    text(nf(KVals[r][1], 1, 4), cX[2]+46, ry);
    text(r<2?"0.000":nf(KVals[r][2], 1, 3), cX[3]+46, ry);
    text(r==0?"∞":nf(TiVals[r], 1, 3), cX[4]+46, ry);
    text(r<2?"0.000":nf(TdVals[r], 1, 3), cX[5]+46, ry);
  }
  textAlign(LEFT);

  // Catatan kecil: slider vs fisika
  fill(60);
  textSize(7.5);
  text("↑ nilai berubah real-time saat slider digeser (Ku uji = "+nf(znKpTest, 1, 2)+")",
    GX+6, TY+TH_A-3);

  // ── ROW SP: Tabel Ku/Kp/Ki/Kd per Setpoint ──────────────────────
  float SPY  = TY + TH_A + 8;
  float SPH  = 88;   // tinggi tabel per-setpoint
  fill(18);
  noStroke();
  rect(GX, SPY, GW, SPH, 6);

  fill(140);
  textSize(9);
  textAlign(LEFT);
  text("PERBANDINGAN PARAMETER PID PER SETPOINT (linearisasi di titik operasi)", GX+8, SPY+11);
  fill(70);
  textSize(7.5);
  text("Ku(θ) = Ku(0°)×cos(θ) — makin jauh dari 0°, makin kecil Ku → Kp/Ki/Kd berbeda",
    GX+8, SPY+20);
  stroke(35);
  line(GX+4, SPY+23, GX+GW-4, SPY+23);
  noStroke();

  // Header kolom per-setpoint
  float spColW = GW / 6.0;
  String[] spHdr = {"SP (°)", "Ku", "Tu (s)", "Kp PID", "Ki PID", "Kd PID"};
  fill(85);
  textSize(8);
  textAlign(CENTER);
  for (int c=0; c<6; c++) text(spHdr[c], GX + c*spColW + spColW/2, SPY+31);
  stroke(30);
  line(GX+4, SPY+33, GX+GW-4, SPY+33);
  noStroke();

  for (int i=0; i<SP_LIST.length; i++) {
    float rowY = SPY + 43 + i*10;
    boolean isSel = (SP_LIST[i] == znSimSP);
    if (isSel) {
      fill(0, 50, 20);
      noStroke();
      rect(GX+2, rowY-8, GW-4, 11, 2);
    }
    // Highlight baris aktif dengan warna berbeda
    color rowCol = isSel ? color(100, 255, 160) : color(130);
    fill(rowCol);
    textSize(8);
    textAlign(CENTER);
    String spStr = (SP_LIST[i]>=0?"+":"")+nf(SP_LIST[i], 1, 0);
    text(spStr, GX + 0*spColW + spColW/2, rowY);
    text(nf(spKu[i], 1, 3), GX + 1*spColW + spColW/2, rowY);
    text(nf(spTu[i], 1, 3), GX + 2*spColW + spColW/2, rowY);
    // Warna Kp/Ki/Kd: merah/hijau/biru
    fill(isSel ? color(255, 120, 120) : color(200, 90, 90));
    text(nf(spKp_PID[i], 1, 3), GX + 3*spColW + spColW/2, rowY);
    fill(isSel ? color(120, 255, 140) : color(90, 180, 100));
    text(nf(spKi_PID[i], 1, 3), GX + 4*spColW + spColW/2, rowY);
    fill(isSel ? color(120, 160, 255) : color(90, 110, 180));
    text(nf(spKd_PID[i], 1, 3), GX + 5*spColW + spColW/2, rowY);
  }
  textAlign(LEFT);

  // ── ROW B: Grafik Osilasi P-only ──
  float G1Y = SPY + SPH + 14;
  float MH  = 52;
  float gapAB = 12;
  float totalGH = AH - G1Y - MH - gapAB - 6;
  float G1H = totalGH * 0.40;
  float G2Y = G1Y + G1H + gapAB;
  float G2H = AH - G2Y - MH - 6;

  // Label di atas grafik osilasi
  fill(160);
  textSize(9);
  textAlign(LEFT);
  text("OSILASI P-ONLY   Kp uji = "+nf(znKpTest, 1, 3)+
    "   Ku("+nf(znSimSP, 1, 0)+"°) = "+nf(znPhysKu, 1, 3)+
    "   Tu = "+nf(rt_Tu, 1, 3)+"s", GX+4, G1Y-4);

  fill(20);
  noStroke();
  rect(GX, G1Y, GW, G1H, 5);

  // Y-axis SP line dan grid
  float oscCenter = znSimSP;  // grafik osilasi berpusat di SP
  float oscYmin = oscCenter - 50, oscYmax = oscCenter + 50;
  stroke(30);
  strokeWeight(0.5);
  for (float v = oscCenter-45; v <= oscCenter+45; v += 15) {
    float gy = map(v, oscYmin, oscYmax, G1Y+G1H, G1Y);
    if (gy > G1Y && gy < G1Y+G1H) {
      line(GX+1, gy, GX+GW-1, gy);
      fill(60);
      textSize(7);
      textAlign(RIGHT);
      text(nf(v, 1, 0), GX-2, gy+3);
    }
  }
  // SP center line
  float spLine = map(oscCenter, oscYmin, oscYmax, G1Y+G1H, G1Y);
  stroke(60, 120, 255, 120);
  strokeWeight(1);
  line(GX, spLine, GX+GW, spLine);

  // Kurva osilasi
  stroke(80, 220, 120);
  strokeWeight(1.8);
  noFill();
  beginShape();
  for (int i=0; i<znPhysOscY.length; i++) {
    float px = map(i, 0, znPhysOscY.length-1, GX+1, GX+GW-1);
    float py = constrain(map(znPhysOscY[i], oscYmin, oscYmax, G1Y+G1H, G1Y), G1Y, G1Y+G1H);
    vertex(px, py);
  }
  endShape();

  // Status osilasi di grafik — pakai znPhysKu per setpoint aktif
  float ratio = znKpTest / max(0.001, znPhysKu);
  String oscSt2;
  color oscCol2;
  if      (ratio < 0.85) {
    oscSt2 = "Teredam — naikkan Kp uji";
    oscCol2 = color(255, 180, 50);
  } else if (ratio < 0.95) {
    oscSt2 = "Hampir stabil";
    oscCol2 = color(200, 230, 80);
  } else if (ratio < 1.06) {
    oscSt2 = "✔ Osilasi sustained — Ku ditemukan!";
    oscCol2 = color(80, 255, 130);
  } else {
    oscSt2 = "Divergen — turunkan Kp uji";
    oscCol2 = color(255, 80, 80);
  }
  fill(20, 18);
  noStroke();
  rect(GX+4, G1Y+G1H-18, 220, 14, 3);
  fill(oscCol2);
  textSize(9);
  textAlign(LEFT);
  text(oscSt2, GX+8, G1Y+G1H-7);

  // Label di atas grafik closed-loop — tampilkan Kp/Ki/Kd real-time dari slider
  float rtKp = (znPhysCtrl==0)?rt_Kp_P:(znPhysCtrl==1)?rt_Kp_PI:rt_Kp_PID;
  float rtKi = (znPhysCtrl==0)?rt_Ki_P:(znPhysCtrl==1)?rt_Ki_PI:rt_Ki_PID;
  float rtKd = (znPhysCtrl==0)?rt_Kd_P:(znPhysCtrl==1)?rt_Kd_PI:rt_Kd_PID;
  fill(160);
  textSize(9);
  textAlign(LEFT);
  text("CLOSED-LOOP "+znCtrlLbl[znPhysCtrl]+"  SP="+nf(znSimSP, 1, 0)+"°" +
    "  Kp="+nf(rtKp, 1, 3)+" Ki="+nf(rtKi, 1, 3)+" Kd="+nf(rtKd, 1, 3),
    GX+4, G2Y-4);

  fill(20);
  noStroke();
  rect(GX, G2Y, GW, G2H, 5);

  // Rentang Y — aman untuk SP=0 (tidak div-by-zero)
  float absSP   = max(abs(znSimSP), 5.0);
  float respYmin, respYmax;
  if (znSimSP >= 0) {
    respYmin = -absSP * 0.15;
    respYmax =  absSP * 1.55;
  } else {
    respYmin = znSimSP * 1.55;
    respYmax = abs(znSimSP) * 0.15;
  }
  // Grid
  float gridStep = (respYmax - respYmin) / 5.0;
  stroke(30);
  strokeWeight(0.5);
  for (int gi=0; gi<=5; gi++) {
    float gv = respYmin + gi*gridStep;
    float gy = map(gv, respYmin, respYmax, G2Y+G2H, G2Y);
    if (gy > G2Y && gy < G2Y+G2H) {
      line(GX+1, gy, GX+GW-1, gy);
      fill(60);
      textSize(7);
      textAlign(RIGHT);
      text(nf(gv, 1, 1), GX-2, gy+3);
    }
  }
  // SP line
  float spyR = constrain(map(znSimSP, respYmin, respYmax, G2Y+G2H, G2Y), G2Y, G2Y+G2H);
  stroke(60, 120, 255, 180);
  strokeWeight(1);
  strokeCap(SQUARE);
  for (float xi=GX; xi<GX+GW; xi+=10) line(xi, spyR, xi+5, spyR);
  // Band ±5%
  float bU2 = constrain(map(znSimSP*1.05, respYmin, respYmax, G2Y+G2H, G2Y), G2Y, G2Y+G2H);
  float bD2 = constrain(map(znSimSP*0.95, respYmin, respYmax, G2Y+G2H, G2Y), G2Y, G2Y+G2H);
  if (bU2 > bD2) {
    float tmp=bU2;
    bU2=bD2;
    bD2=tmp;
  }
  fill(0, 90, 40, 28);
  noStroke();
  rect(GX, bU2, GW, bD2-bU2);

  // Kurva PID (merah)
  noFill();
  stroke(230, 80, 80);
  strokeWeight(1.8);
  beginShape();
  for (int i=0; i<znPhysRespY.length; i++) {
    float px = map(i, 0, znPhysRespY.length-1, GX+1, GX+GW-1);
    float py = constrain(map(znPhysRespY[i], respYmin, respYmax, G2Y+G2H, G2Y), G2Y, G2Y+G2H);
    vertex(px, py);
  }
  endShape();
  // Legenda kanan bawah grafik
  textAlign(LEFT);
  fill(230, 80, 80);
  textSize(8);
  text("PID", GX+6, G2Y+G2H-6);
  fill(60, 120, 255);
  text("Setpoint", GX+36, G2Y+G2H-6);
  fill(0, 160, 80);
  text("+/-5%", GX+100, G2Y+G2H-6);

  // ── ROW D: Tabel Metrik (tinggi tetap MH=52) ──
  float MX = GX, MY = AH - MH;
  fill(20);
  noStroke();
  rect(MX, MY, GW, MH, 5);
  float cw7 = GW / 7.0;
  String[] mHdr = {"", "Rise (s)", "Settle (s)", "OS (%)", "SSE (deg)", "IAE"};
  float cw6 = GW / 6.0;
  fill(85);
  textSize(8);
  textAlign(CENTER);
  for (int c=0; c<mHdr.length; c++) text(mHdr[c], MX+cw6*c+cw6/2, MY+11);
  stroke(35);
  line(MX+2, MY+14, MX+GW-2, MY+14);
  noStroke();
  String[] mRow = {"PID", nf(znPhysRT, 1, 2), nf(znPhysST, 1, 2), nf(znPhysOS, 1, 1), nf(znPhysSSE, 1, 2), nf(znPhysIAE, 1, 2)};
  float ry2 = MY + 32;
  fill(color(230, 80, 80));
  textSize(9);
  textAlign(CENTER);
  for (int c=0; c<mRow.length; c++) text(mRow[c], MX+cw6*c+cw6/2, ry2);
  textAlign(LEFT);

  // Kembalikan depth test agar tab lain tidak terganggu
  hint(ENABLE_DEPTH_TEST);
}

// ================================================================
//  INIT FISIKA
// ================================================================
void initPhysics() {
  phy_mSys = phy_mt + phy_mShaft + phy_mBear;

  float d_p = phy_L/2 - phy_lm;
  float I_p = (1.0/12)*phy_mp*phy_L*phy_L + phy_mp*d_p*d_p;

  float I_s0 = (1.0/12)*phy_mShaft*phy_L*phy_L;
  float d_s  = phy_L/2 - phy_lm;
  float I_s  = I_s0 + phy_mShaft*d_s*d_s;

  float m_motor = phy_mt - phy_mp;
  float I_m     = m_motor * phy_lm * phy_lm;

  phy_J   = I_p + I_s + I_m;
  float F_rad = phy_mSys * phy_g;
  phy_b   = phy_mu * F_rad * phy_rShaft;

  float l_cm = (phy_mp*abs(phy_L/2-phy_lm) + phy_mShaft*abs(phy_L/2-phy_lm)) / phy_mSys;
  phy_mgl = phy_mSys * phy_g * l_cm;

  phy_Kpwm = phy_mgl * 1000.0 / 2.94;

  // Ku fisika sejati di θ=0° (linearisasi di origin)
  phy_trueKu = phy_mgl * 1000.0 / phy_Kpwm;

  phy_omegaN = sqrt(phy_mgl / phy_J);
  phy_zeta   = phy_b / (2 * sqrt(phy_J * phy_mgl));

  // ── Hitung Ku/Tu/PID untuk setiap setpoint ──
  // Di titik operasi θ_SP, linearisasi menggunakan cos(θ_SP):
  //   mgl_eff = mgl * cos(θ_SP)
  //   Ku(θ_SP) = mgl_eff * 1000 / Kpwm
  // Makin jauh dari 0°, makin kecil cos(θ) → makin kecil Ku → makin kecil Kp/Ki/Kd
  for (int i = 0; i < SP_LIST.length; i++) {
    float sp_rad  = radians(SP_LIST[i]);
    float mgl_eff = phy_mgl * cos(sp_rad);            // gain gravitasi efektif
    spKu[i]  = max(0.01, mgl_eff * 1000.0 / phy_Kpwm);

    float wnSq = (mgl_eff / phy_J + phy_Kpwm * spKu[i] / (1000.0 * phy_J))
      - (phy_b / (2.0 * phy_J)) * (phy_b / (2.0 * phy_J));
    spTu[i] = wnSq > 0 ? TWO_PI / sqrt(wnSq) : TWO_PI / phy_omegaN;

    spKp_PID[i] = 0.60 * spKu[i];
    spKi_PID[i] = spKp_PID[i] / (0.500 * spTu[i]);
    spKd_PID[i] = spKp_PID[i] * (0.125 * spTu[i]);
  }

  // Parameter fisik paten — slider J,b,Kpwm tidak diubah user
  slJ    = constrain(map(phy_J, 0.001, 0.010, 0, 1), 0, 1);
  slB    = constrain(map(phy_b, 0.00001, 0.001, 0, 1), 0, 1);
  slKpwm = constrain(map(phy_Kpwm, 0.01, 200.0, 0, 1), 0, 1);
  // Hanya Kp uji yang bisa diubah mahasiswa
  slKpT  = constrain(map(znKpTest, 0, ZN_KP_MAX, 0, 1), 0, 1);
  slTB   = constrain(map(phy_TB, 1000, 2000, 0, 1), 0, 1);

  recalcZNPhysics();
}

// ================================================================
//  RECALC ZN PHYSICS
// ================================================================
void recalcZNPhysics() {
  // Kp uji diambil dari slider
  znKpTest = map(slKpT, 0, 1, 0, ZN_KP_MAX);

  phy_omegaN = sqrt(phy_mgl / phy_J);
  phy_zeta   = phy_b / (2 * sqrt(phy_J * phy_mgl));

  // ── Ku & Tu per setpoint aktif (linearisasi di titik operasi θ_SP) ──
  // mgl_eff = mgl * cos(θ_SP) — makin jauh dari 0°, makin kecil gain gravitasi
  float sp_rad  = radians(znSimSP);
  float mgl_eff = phy_mgl * cos(sp_rad);
  znPhysKu = max(0.01, mgl_eff * 1000.0 / phy_Kpwm);

  float wnSqKu = (mgl_eff / phy_J + phy_Kpwm * znPhysKu / (1000.0 * phy_J))
    - (phy_b / (2.0 * phy_J)) * (phy_b / (2.0 * phy_J));
  znPhysTu = wnSqKu > 0 ? TWO_PI / sqrt(wnSqKu)
    : (phy_omegaN > 0 ? TWO_PI / phy_omegaN : 1.0);

  // ── Tabel ZN "Benar" — dari Ku & Tu per setpoint aktif ──
  znPhysKp_P   = 0.50 * znPhysKu;
  znPhysKi_P   = 0;
  znPhysKd_P   = 0;
  znPhysKp_PI  = 0.45 * znPhysKu;
  znPhysKi_PI  = znPhysKp_PI / (0.833 * znPhysTu);
  znPhysKd_PI  = 0;
  znPhysKp_PID = 0.60 * znPhysKu;
  znPhysKi_PID = znPhysKp_PID / (0.500 * znPhysTu);
  znPhysKd_PID = znPhysKp_PID * (0.125 * znPhysTu);

  // ── Nilai REAL-TIME dari slider (znKpTest) → ditampilkan real-time di tabel ──
  // Saat slider digeser, rt_Ku = znKpTest (mahasiswa "menduga" Ku dari grafik)
  // Tu-nya dihitung dari frekuensi osilasi saat Kp = znKpTest
  rt_Ku = znKpTest;
  float wnSqRT = (mgl_eff / phy_J + phy_Kpwm * rt_Ku / (1000.0 * phy_J))
    - (phy_b / (2.0 * phy_J)) * (phy_b / (2.0 * phy_J));
  rt_Tu = wnSqRT > 0 ? TWO_PI / sqrt(wnSqRT)
    : (phy_omegaN > 0 ? TWO_PI / phy_omegaN : 1.0);

  rt_Kp_P   = 0.50 * rt_Ku;
  rt_Ki_P   = 0;
  rt_Kd_P   = 0;
  rt_Kp_PI  = 0.45 * rt_Ku;
  rt_Ki_PI  = rt_Ku > 0 ? rt_Kp_PI / (0.833 * rt_Tu) : 0;
  rt_Kd_PI  = 0;
  rt_Kp_PID = 0.60 * rt_Ku;
  rt_Ki_PID = rt_Ku > 0 ? rt_Kp_PID / (0.500 * rt_Tu) : 0;
  rt_Kd_PID = rt_Ku > 0 ? rt_Kp_PID * (0.125 * rt_Tu) : 0;

  // ── Perbarui array per-setpoint saat setpoint aktif berubah ──
  for (int i = 0; i < SP_LIST.length; i++) {
    if (SP_LIST[i] == znSimSP) {
      spKu[i]      = znPhysKu;
      spTu[i]      = znPhysTu;
      spKp_PID[i]  = znPhysKp_PID;
      spKi_PID[i]  = znPhysKi_PID;
      spKd_PID[i]  = znPhysKd_PID;
      break;
    }
  }

  // ── Grafik osilasi P-only — menggunakan znKpTest dari slider ──
  float wnSqTest = (mgl_eff / phy_J + phy_Kpwm * znKpTest / (1000.0 * phy_J))
    - (phy_b / (2.0 * phy_J)) * (phy_b / (2.0 * phy_J));
  float tuSim = wnSqTest > 0 ? TWO_PI / sqrt(wnSqTest)
    : (phy_omegaN > 0 ? TWO_PI / phy_omegaN : 1.0);
  znPhysOscY = runOscSim(znKpTest, tuSim * 3, 500);

  // ── Grafik closed-loop — pakai Kp/Ki/Kd dari nilai real-time slider ──
  float useKp = (znPhysCtrl==0) ? rt_Kp_P  : (znPhysCtrl==1) ? rt_Kp_PI  : rt_Kp_PID;
  float useKi = (znPhysCtrl==0) ? rt_Ki_P  : (znPhysCtrl==1) ? rt_Ki_PI  : rt_Ki_PID;
  float useKd = (znPhysCtrl==0) ? rt_Kd_P  : (znPhysCtrl==1) ? rt_Kd_PI  : rt_Kd_PID;
  znPhysRespY = runPhysicsSim(useKp, useKi, useKd, 10, 500, znSimSP);

  calcPhysMetrics(znPhysRespY, 20.0, znSimSP);
}

// ================================================================
//  SIMULASI MODEL FISIKA
// ================================================================
float[] runPhysicsSim(float kp, float ki, float kd,
  float simTimeSec, int steps,
  float sp_deg) {
  float[] y    = new float[steps];
  float dt     = simTimeSec / steps;
  float theta  = 0;
  float dtheta = 0;
  float intErr = 0;
  float prevErr= 0;
  float dFilt  = 0;
  float sp_rad = radians(sp_deg);

  for (int i = 0; i < steps; i++) {
    float err  = sp_rad - theta;
    intErr    += err * dt;
    intErr     = constrain(intErr, radians(-100), radians(100));

    float deriv = (i > 0) ? (err - prevErr) / dt : 0;
    deriv = constrain(deriv, -50, 50);
    dFilt = 0.8*dFilt + 0.2*deriv;

    float pidOut = kp*degrees(err) + ki*degrees(intErr) + kd*degrees(dFilt);
    pidOut = constrain(pidOut, -300, 300);

    float tau_ctrl = phy_Kpwm * pidOut / 1000.0;
    float tau_grav = -phy_mgl * sin(theta);
    float tau_damp = -phy_b * dtheta;

    float ddtheta = (tau_ctrl + tau_grav + tau_damp) / phy_J;
    dtheta += ddtheta * dt;
    dtheta  = constrain(dtheta, -20, 20);
    theta  += dtheta * dt;
    theta   = constrain(theta, radians(-90), radians(90));

    y[i]    = degrees(theta);
    prevErr = err;
  }
  return y;
}

// ----------------------------------------------------------------
// runOscSim — simulasi P-only untuk cari Ku
//
// FIX 1: tau_ctrl tidak mengalikan phy_J (unit salah sebelumnya)
//         formula benar: tau_ctrl = Kpwm * kp * deg(err) / 1000
// FIX 2: setpoint = znSimSP (bukan 0) agar torsi kontrol bisa
//         melawan gravitasi dan terjadi osilasi di sekitar SP
// FIX 3: theta awal = SP + 2deg (gangguan dari setpoint)
// ----------------------------------------------------------------
// Helper: hitung akselerasi angular untuk runOscSim
float oscAccel(float theta, float dtheta, float sp, float kp) {
  float err      = sp - theta;
  float tau_ctrl = phy_Kpwm * (kp * degrees(err)) / 1000.0;
  float tau_grav = -phy_mgl * sin(theta);
  float tau_damp = -phy_b * dtheta;
  return (tau_ctrl + tau_grav + tau_damp) / phy_J;
}

float[] runOscSim(float kp, float simTimeSec, int steps) {
  float[] y    = new float[steps];
  float dt     = simTimeSec / steps;
  float sp     = radians(znSimSP);
  float theta  = sp + radians(2);   // gangguan awal +2° dari SP
  float dtheta = 0;

  for (int i = 0; i < steps; i++) {
    // ── Runge-Kutta orde 4 ──
    float k1_th  = dtheta;
    float k1_dth = oscAccel(theta, dtheta, sp, kp);

    float k2_th  = dtheta + 0.5*dt*k1_dth;
    float k2_dth = oscAccel(theta + 0.5*dt*k1_th, dtheta + 0.5*dt*k1_dth, sp, kp);

    float k3_th  = dtheta + 0.5*dt*k2_dth;
    float k3_dth = oscAccel(theta + 0.5*dt*k2_th, dtheta + 0.5*dt*k2_dth, sp, kp);

    float k4_th  = dtheta + dt*k3_dth;
    float k4_dth = oscAccel(theta + dt*k3_th, dtheta + dt*k3_dth, sp, kp);

    theta  += (dt/6.0) * (k1_th  + 2*k2_th  + 2*k3_th  + k4_th);
    dtheta += (dt/6.0) * (k1_dth + 2*k2_dth + 2*k3_dth + k4_dth);
    theta   = constrain(theta, radians(-90), radians(90));
    y[i]    = degrees(theta);
  }
  return y;
}

void calcPhysMetrics(float[] y, float simTime, float sp) {
  int n = y.length;
  float dt = simTime/n;
  float pk=y[0], pkT=0;
  float rt=-1, st=-1, os=0, sse=0, iaeVal=0;
  for (int i=1; i<n; i++) {
    float t = i*dt;
    iaeVal += abs(sp - y[i]) * dt;
    if (abs(y[i]) > abs(pk)) {
      pk=y[i];
      pkT=t;
    }
    if (rt < 0 && y[i] >= sp*0.9) rt = t;
  }
  os = max(0, (pk - sp) / max(0.001, abs(sp)) * 100);
  int lo = -1;
  for (int i=n-1; i>=0; i--) if (abs(y[i]-sp) > abs(sp)*0.05) {
    lo=i;
    break;
  }
  st  = lo < 0 ? 0 : (lo+1)*dt;
  sse = abs(sp - y[n-1]);
  znPhysRT=rt;
  znPhysST=st;
  znPhysOS=os;
  znPhysSSE=sse;
  znPhysIAE=iaeVal;
}

// ================================================================
//  MOUSE
// ================================================================
void mousePressed() {
  // ─── Panel serial overlay: tangkap semua klik ───
  if (showSerialPanel) {
    handleMouseSerialPanel();
    return;
  }

  // ─── Tab bar ───
  // Cek tombol Serial Config
  float scBtnW=110, scBtnH=28, scBtnX=width-245, scBtnY=(tabH-scBtnH)/2;
  if (mouseX>=scBtnX && mouseX<=scBtnX+scBtnW && mouseY>=scBtnY && mouseY<=scBtnY+scBtnH) {
    availablePorts = Serial.list(); // refresh saat panel dibuka
    showSerialPanel = true;
    return;
  }
  for (int i=0; i<pageLabels.length; i++) {
    float tx = 12 + i*(tabW+5);
    if (mouseX>=tx && mouseX<=tx+tabW && mouseY>=5 && mouseY<=tabH-2) {
      setActivePage(i);
      return;
    }
  }
  float my=mouseY-tabH-4, mx=mouseX;
  if      (activePage==1) handleMouseControl(mx, my);
  else if (activePage==2) handleMouseSimZN(mx, my);
  else if (activePage==3) handleMouseAutoTune(mx, my);
  else if (activePage==PAGE_CALIB) handleMouseKalibrasi(mx, my);
}

void handleMouseControl(float mx, float my) {
  if (calBusy()) return;   // kontrol dikunci selama kalibrasi berjalan
  if (isInside(mx, my, modeBtnX, modeBtnY, modeBtnW, modeBtnH)) {
    manualMode=!manualMode;
    systemStarted=false;
    stepActive=false;
    resetMetricsOnly();
    resetZNDetector();
    sendControlToArduino();
    return;
  }
  if (isInside(mx, my, startBtnX, startBtnY, startBtnW, startBtnH)) {
    systemStarted=!systemStarted;
    if (systemStarted)resetZNDetector();
    else stepActive=false;
    sendControlToArduino();
    return;
  }
  if (isInside(mx, my, resetBtnX, resetBtnY, resetBtnW, resetBtnH)) {
    resetSystemLocal();
    sendControlToArduino();
    return;
  }
  if (isInside(mx, my, autoBtnX, autoBtnY, autoBtnW, autoBtnH)) {
    autoGoActive=!autoGoActive;
    if (autoGoActive) {
      autoGoTarget=setpoint;
      autoGoState=1;
      autoGoStartMs=millis();
      autoGoSettleMs=0;
      autoGoPeak=sudut;
      systemStarted=true;
      sendControlToArduino();
    } else {
      autoGoState=0;
      autoGoSettleMs=0;
    }
    return;
  }
  float btnSize=20;
  float[] yPos={100, 160, 220, 280};
  for (int i=0; i<yPos.length; i++) {
    float startX=40+260;
    if (isInside(mx, my, startX, yPos[i]-btnSize/2, btnSize, btnSize)) applyFineTune(i, -0.001, -10);
    if (isInside(mx, my, startX+btnSize+5, yPos[i]-btnSize/2, btnSize, btnSize)) applyFineTune(i, 0.001, 10);
  }
  if (systemStarted) {
    for (int i=0; i<stepValues.length; i++) {
      float bx = btnX+i*(btnW+btnGap);
      if (isInside(mx, my, bx, btnY, btnW, btnH)) {
        startStepTest(stepValues[i]);
        break;
      }
    }
  }
}

// handleMouseSimZN — disederhanakan untuk mahasiswa
// Hanya: tombol setpoint, Kp uji slider, tipe kontrol, tombol apply
void handleMouseSimZN(float mx, float my) {
  float PW = 290;

  // ── Tombol setpoint (Langkah 1) — harus cocok dengan drawPageSimulasiZN ──
  float stepY = 34;
  float spY   = stepY + 20;
  float[] spOpts = {-10, -5, 0, 5, 10};
  float btnWsp = 50, btnHsp = 24, gapSP = 5;
  for (int i = 0; i < spOpts.length; i++) {
    float bx = 10 + i*(btnWsp+gapSP);
    if (isInside(mx, my, bx, spY, btnWsp, btnHsp)) {
      znSimSP = spOpts[i];
      recalcZNPhysics();
      return;
    }
  }

  // ── Slider Kp uji (Langkah 2) — koordinat ikut btnHsp baru ──
  float s2Y     = spY + btnHsp + 14;   // btnHsp sekarang 24
  float sliderX = 10, sliderY = s2Y + 22, sliderW = PW - 20;
  // Area klik diperluas ±28px agar lebih mudah disentuh
  if (mx >= sliderX && mx <= sliderX+sliderW && my >= sliderY-28 && my <= sliderY+28) {
    slKpT    = constrain((mx - sliderX) / sliderW, 0, 1);
    znKpTest = map(slKpT, 0, 1, 0, ZN_KP_MAX);
    recalcZNPhysics();
    return;
  }

  // ── Tipe kontrol (Langkah 3) ──
  float stBoxY = sliderY + 20;
  float s3Y = stBoxY + 38;
  float ctY = s3Y + 18;
  for (int i = 0; i < 3; i++) {
    float bx = 10 + i*93;
    if (isInside(mx, my, bx, ctY, 86, 32)) {
      znPhysCtrl = i;
      recalcZNPhysics();
      return;
    }
  }

  // ── Tombol Apply (Langkah 4) ──
  float resY = ctY + 44;
  float s4Y  = resY + 82;
  float apY  = s4Y + 18;
  float apX = 40, apW = PW-80, apH = 24;
  if (isInside(mx, my, apX, apY, apW, apH)) {
    if (serialConnected && escReady && !calBusy() && !calFirmwareActive()) {
      float useKp = (znPhysCtrl==0)?znPhysKp_P:(znPhysCtrl==1)?znPhysKp_PI:znPhysKp_PID;
      float useKi = (znPhysCtrl==0)?znPhysKi_P:(znPhysCtrl==1)?znPhysKi_PI:znPhysKi_PID;
      float useKd = (znPhysCtrl==0)?znPhysKd_P:(znPhysCtrl==1)?znPhysKd_PI:znPhysKd_PID;
      Kp = useKp;
      Ki = useKi;
      Kd = useKd;
      sP = constrain(map(Kp, 0, 15, 0, 1), 0, 1);
      sI = constrain(map(Ki, 0, 15, 0, 1), 0, 1);
      sD = constrain(map(Kd, 0, 10, 0, 1), 0, 1);
      throttleBase = phy_TB;
      manualMode   = false;
      sendControlToArduino();
      znPhysApplied = true;
      activePage    = 1;
    }
  }
}

void handleMouseAutoTune(float mx, float my) {
  float PX=18, PW=272, TBY=48+14+6*34+10;
  if (isInside(mx, my, PX, TBY, PW/2-4, 30)) {
    boolean r=(atState>0&&atState<7);
    if (r)stopAutoTune();
    else startAutoTune();
    return;
  }
  if (isInside(mx, my, PX+PW/2+4, TBY, PW/2-4, 30)) {
    stopAutoTune();
    atState=0;
    atLog.clear();
    atFoundKu=-1;
    atFoundTu=-1;
    atResultKp=-1;
    atResultKi=-1;
    atResultKd=-1;
    atRiseTime=-1;
    atSettleTime=-1;
    atOvershoot=0;
    atFinalAngle=0;
    atCurrentKpSweep=atKpStart;
    for (int i=0; i<atHist.length; i++) {
      atHist[i]=0;
      atHistSP[i]=0;
    }
  }
}

void mouseDragged() {
  userDragging=true;
  float my=mouseY-tabH-4, mx=mouseX;

  if (activePage==1) {
    if (!manualMode && mx>40 && mx<290) {
      if (my>80  && my<120) {
        sP=constrain((mx-40)/250.0, 0, 1);
        Kp=map(sP, 0, 1, 0, 15);
        resetZNDetector();
      }
      if (my>140 && my<180) {
        sI=constrain((mx-40)/250.0, 0, 1);
        Ki=map(sI, 0, 1, 0, 15);
        resetZNDetector();
      }
      if (my>200 && my<240) {
        sD=constrain((mx-40)/250.0, 0, 1);
        Kd=map(sD, 0, 1, 0, 10);
        resetZNDetector();
      }
    } else if (manualMode && mx>40 && mx<290 && my>80 && my<120) {
      sPWM=constrain((mx-40)/250.0, 0, 1);
      manualPWM=map(sPWM, 0, 1, 1000, 2000);
    }
    sendControlToArduino();
  }

  if (activePage==2) {
    // Slider Kp uji — koordinat harus cocok PERSIS dengan drawPageSimulasiZN
    float PW2      = 290;
    float sliderW2 = PW2 - 20;
    float stepY2   = 34;
    float spY2     = stepY2 + 20;
    float btnHsp2  = 24;            // DIUPDATE: sesuai btnHsp baru di draw
    float s2Y2     = spY2 + btnHsp2 + 14;
    float sliderY2 = s2Y2 + 22;
    if (mx >= 10 && mx <= 10+sliderW2 && my >= sliderY2-28 && my <= sliderY2+28) {
      slKpT    = constrain((mx-10) / sliderW2, 0, 1);
      znKpTest = map(slKpT, 0, 1, 0, ZN_KP_MAX);
      recalcZNPhysics();
    }
  }

  if (activePage==3) {
    float PX=18, PW=272, CFG_Y=48, SH=34;
    float[] cMin={-45, 0.1, 0.05, 5, 0.2, 0.5}, cMax={45, 5, 2, 60, 10, 10};
    for (int i=0; i<6; i++) {
      float CY=CFG_Y+18+i*SH+7;
      if (mx>=PX && mx<=PX+PW && my>=CY-12 && my<=CY+12) {
        setATConfig(i, cMin[i]+constrain((mx-PX)/PW, 0, 1)*(cMax[i]-cMin[i]));
        break;
      }
    }
  }
}

void mouseReleased() {
  userDragging=false;
  if (escReady && myPort!=null) {
    lastSendTime=0;
    sendControlToArduino();
  }
}

void mouseWheel(MouseEvent event) {
  float e=event.getCount(), my=mouseY-tabH-4, mx=mouseX;
  if (activePage==1 && mx>40 && mx<290) {
    if (!manualMode) {
      if (my>80  && my<120) {
        Kp=constrain(Kp-e*0.001, 0, 15);
        sP=map(Kp, 0, 15, 0, 1);
        resetZNDetector();
      }
      if (my>140 && my<180) {
        Ki=constrain(Ki-e*0.001, 0, 15);
        sI=map(Ki, 0, 15, 0, 1);
        resetZNDetector();
      }
      if (my>200 && my<240) {
        Kd=constrain(Kd-e*0.001, 0, 10);
        sD=map(Kd, 0, 10, 0, 1);
        resetZNDetector();
      }
    } else if (my>80 && my<120) {
      manualPWM=constrain(manualPWM-e, 1000, 2000);
      sPWM=map(manualPWM, 1000, 2000, 0, 1);
    }
    sendControlToArduino();
  }
  if (activePage==2) {
    // Scroll untuk Kp uji — koordinat cocok dengan draw
    float PW2=290, sliderW2=PW2-20;
    float stepY2=34, spY2=stepY2+20, btnHsp2=24;  // DIUPDATE: btnHsp baru
    float s2Y2=spY2+btnHsp2+14, sliderY2=s2Y2+22;
    if (mx>=10 && mx<=10+sliderW2 && my>=sliderY2-40 && my<=sliderY2+60) {
      float cur = map(slKpT, 0, 1, 0, ZN_KP_MAX);
      cur = constrain(cur - e*0.05, 0, ZN_KP_MAX);  // step lebih kecil untuk presisi
      slKpT    = cur / ZN_KP_MAX;
      znKpTest = cur;
      recalcZNPhysics();
    }
  }
  if (activePage==3) {
    float PX=18, PW=272, CFG_Y=48, SH=34;
    float[] cMin={-45, 0.1, 0.05, 5, 0.2, 0.5}, cMax={45, 5, 2, 60, 10, 10};
    float[] steps={0.5, 0.05, 0.01, 0.5, 0.1, 0.5};
    for (int i=0; i<6; i++) {
      float CY=CFG_Y+18+i*SH+7;
      if (mx>=PX && mx<=PX+PW && my>=CY-18 && my<=CY+18) {
        setATConfig(i, constrain(getATConfig(i)-e*steps[i], cMin[i], cMax[i]));
        break;
      }
    }
  }
}

// ================================================================
//  KEY
// ================================================================
void keyPressed() {
  if (key==ESC && showSerialPanel) {
    if (comSearchFocus) {
      comSearchFocus = false;
      key = 0;
    } else {
      showSerialPanel = false;
      key = 0;
    }
    return;
  }

  // ── Tangkap input keyboard untuk search field ──
  if (showSerialPanel && comSearchFocus) {
    if (key == BACKSPACE) {
      if (comSearchText.length() > 0)
        comSearchText = comSearchText.substring(0, comSearchText.length()-1);
    } else if (key == ENTER || key == RETURN) {
      // Enter → langsung connect dengan nama port yang diketik
      String cleanS = comSearchText.trim().toUpperCase();
      if (!cleanS.startsWith("COM") && cleanS.length() > 0) cleanS = "COM" + cleanS;
      if (cleanS.length() >= 4) {
        comSearchFocus = false;
        connectSerialManual(cleanS);
      }
    } else if (key == DELETE) {
      comSearchText = "";
    } else if (key >= ' ' && key <= '~') {
      // Hanya terima karakter yang masuk akal (angka, huruf, tanda)
      // dan batasi panjang ke 10 karakter
      if (comSearchText.length() < 10) {
        comSearchText += key;
      }
    }
    return; // blok shortcut lain saat sedang mengetik
  }

  if (key=='c'||key=='C') {
    availablePorts=Serial.list();
    showSerialPanel=!showSerialPanel;
    if (!showSerialPanel) comSearchFocus = false;
    return;
  }
  if (showSerialPanel) return;  // blok shortcut lain saat panel terbuka
  if (key=='1') setActivePage(0);
  if (key=='2') setActivePage(1);
  if (key=='3') setActivePage(2);
  if (key=='4') setActivePage(3);
  if (key=='5') setActivePage(PAGE_CALIB);
  if (keyCode==LEFT)  setActivePage(max(0, activePage-1));
  if (keyCode==RIGHT) setActivePage(min(pageLabels.length-1, activePage+1));
  if (key=='r'||key=='R') {
    if (!recordCSV) startCSVLogging();
    else stopCSVLogging();
  }
  if (key=='z'||key=='Z') autoZoom=!autoZoom;
}

// ================================================================
//  HELPER — Slider & Buttons
// ================================================================
void drawSlider(float x, float y, String label, float val, color c) {
  stroke(50);
  strokeWeight(4);
  line(x, y, x+250, y);
  fill(c);
  noStroke();
  ellipse(x+(val*250), y, 20, 20);
  fill(255);
  textSize(13);
  textAlign(LEFT);
  float cur = label.contains("Kp")?Kp : label.contains("Ki")?Ki : label.contains("Kd")?Kd : manualPWM;
  text(label+": "+nf(cur, 1, label.contains("PWM")?0:3), x, y-15);
}

void drawPlusMinusButtons(float x, float y) {
  float s=20, sx=x+260;
  fill(50);
  noStroke();
  rect(sx, y-s/2, s, s, 3);
  fill(255);
  textAlign(CENTER, CENTER);
  text("-", sx+s/2, y);
  fill(50);
  noStroke();
  rect(sx+s+5, y-s/2, s, s, 3);
  fill(255);
  text("+", sx+s+5+s/2, y);
  textAlign(LEFT);
}



void drawButton(float x, float y, float w, float h, String label, boolean active) {
  noStroke();
  fill(active?color(0, 150, 255):color(35));
  rect(x, y, w, h, 6);
  stroke(80);
  noFill();
  rect(x, y, w, h, 6);
  fill(255);
  textAlign(CENTER, CENTER);
  textSize(12);
  text(label, x+w/2, y+h/2-1);
  textAlign(LEFT);
}

void drawStepButtons() {
  for (int i=0; i<stepValues.length; i++) {
    float bx = btnX + i*(btnW+btnGap);
    drawButton(bx, btnY, btnW, btnH, stepLabels[i], setpoint==stepValues[i]);
  }
}

boolean isInside(float mx, float my, float x, float y, float w, float h) {
  return mx>=x && mx<=x+w && my>=y && my<=y+h;
}

void applyFineTune(int index, float stepPID, float stepPWM) {
  if (manualMode) {
    manualPWM=constrain(manualPWM+stepPWM, 1000, 2000);
    sPWM=map(manualPWM, 1000, 2000, 0, 1);
  } else {
    if      (index==0) {
      Kp=constrain(Kp+stepPID, 0, 15);
      sP=map(Kp, 0, 15, 0, 1);
    } else if (index==1) {
      Ki=constrain(Ki+stepPID, 0, 15);
      sI=map(Ki, 0, 15, 0, 1);
    } else if (index==2) {
      Kd=constrain(Kd+stepPID, 0, 10);
      sD=map(Kd, 0, 10, 0, 1);
    }
    // index==3 (Kff) dihapus — Kff tidak lagi ditampilkan
    resetZNDetector();
  }
  sendControlToArduino();
}

// ================================================================
//  ZN DETECTOR
// ================================================================
void resetZNDetector() {
  znPeakTimes.clear();
  znPeakValues.clear();
  znLastVal=Float.NaN;
  znLastSign=0;
  znTuEstimate=-1;
  znLastAmplitude=-1;
  znStatus="MENCARI...";
}

void updateZNDetector() {
  if (manualMode || !systemStarted) return;
  float now = millis()/1000.0;
  if (!Float.isNaN(znLastVal)) {
    float diff = sudut - znLastVal;
    int ns = znLastSign;
    if (diff > znNoiseThreshold) ns=1;
    else if (diff < -znNoiseThreshold) ns=-1;
    if (znLastSign!=0 && ns!=0 && ns!=znLastSign) {
      znPeakTimes.add(now);
      znPeakValues.add(znLastVal);
      evaluateZN();
    }
    znLastSign=ns;
  }
  znLastVal=sudut;
}

void evaluateZN() {
  int n = znPeakTimes.size();
  if (n < 3) {
    znStatus="MENCARI... ("+n+")";
    return;
  }
  int uc = min(6, n-1);
  float sum=0;
  for (int i=n-uc; i<n; i++) sum += (znPeakTimes.get(i)-znPeakTimes.get(i-1));
  znTuEstimate = (sum/uc)*2.0;
  znLastAmplitude = abs(znPeakValues.get(n-1)-znPeakValues.get(n-2));
  if (n >= 5) {
    float a1=abs(znPeakValues.get(n-1)-znPeakValues.get(n-2));
    float a2=abs(znPeakValues.get(n-2)-znPeakValues.get(n-3));
    float a3=abs(znPeakValues.get(n-3)-znPeakValues.get(n-4));
    float r  = a1/max(0.001, (a2+a3)/2);
    if      (r>1.15) znStatus="MEMBESAR - turunkan Kp";
    else if (r<0.85) znStatus="MEREDAM - naikkan Kp";
    else             znStatus="STABIL - Ku ditemukan!";
  } else {
    znStatus="MENGUMPULKAN... ("+n+")";
  }
}

void displayZNLivePanel(float x, float y) {
  fill(200);
  textAlign(LEFT);
  textSize(11);
  text("ZN LIVE (hardware)", x, y);
  fill(150);
  textSize(12);
  text("Kp now : "+nf(Kp, 1, 3), x, y+18);
  text("Tu     : "+(znTuEstimate>0?nf(znTuEstimate, 1, 3)+"s":"-"), x, y+34);
  text("Amp    : "+(znLastAmplitude>0?nf(znLastAmplitude, 1, 2)+"deg":"-"), x, y+50);
  text("Rev    : "+znPeakTimes.size(), x, y+66);
  color sc = znStatus.startsWith("STABIL")?color(80, 255, 120):znStatus.startsWith("MEMBESAR")?color(255, 90, 90):znStatus.startsWith("MEREDAM")?color(120, 180, 255):color(255, 200, 80);
  fill(sc);
  textSize(11);
  text(">> "+znStatus, x, y+82);
}

// ================================================================
//  STEP TEST
// ================================================================
void startStepTest(float newSP) {
  setpoint=newSP;
  initialValue=sudut;
  finalValue=newSP;
  stepStartMillis=millis();
  stepActive=true;
  resetMetricsOnly();
  resetZNDetector();
  for (int i=0; i<hSudut.length; i++) {
    hSudut[i]=sudut;
    hSetpoint[i]=setpoint;
    hOutput[i]=outputPID;
    hStep[i]=sudut;
    hTime[i]=0;
  }
  sendControlToArduino();
}

void resetMetricsOnly() {
  riseTime=-1;
  settlingTime=-1;
  overshoot=0;
  steadyStateError=0;
  peakTime=-1;
  peakValue=0;
  iae=0;
  ise=0;
  itae=0;
}

void analyzeStepResponse() {
  float delta=finalValue-initialValue;
  if (abs(delta)<0.0001)return;
  iae=0;
  ise=0;
  itae=0;
  peakValue=hStep[0];
  peakTime=hTime[0];
  boolean f10=false, f90=false;
  float t10=-1, t90=-1;
  for (int i=1; i<hStep.length; i++) {
    float yy=hStep[i], t=hTime[i], dt2=hTime[i]-hTime[i-1];
    if (dt2<0)dt2=0;
    iae+=abs(finalValue-yy)*dt2;
    ise+=(finalValue-yy)*(finalValue-yy)*dt2;
    itae+=t*abs(finalValue-yy)*dt2;
    if (!f10&&((delta>0&&yy>=initialValue+0.1*delta)||(delta<0&&yy<=initialValue+0.1*delta))) {
      t10=t;
      f10=true;
    }
    if (!f90&&((delta>0&&yy>=initialValue+0.9*delta)||(delta<0&&yy<=initialValue+0.9*delta))) {
      t90=t;
      f90=true;
    }
    if ((delta>0&&yy>peakValue)||(delta<0&&yy<peakValue)) {
      peakValue=yy;
      peakTime=t;
    }
  }
  if (t10>=0&&t90>=0) riseTime=t90-t10;
  overshoot=max(0, (delta>0?(peakValue-finalValue):finalValue-peakValue)/abs(delta))*100;
  int tl=30;
  float sm=0;
  int vc=0;
  for (int i=max(0, hStep.length-tl); i<hStep.length; i++) {
    sm+=hStep[i];
    vc++;
  }
  if (vc>0) steadyStateError=finalValue-sm/vc;
  int lo2=-1;
  for (int i=hStep.length-1; i>=0; i--) if (abs(hStep[i]-finalValue)>abs(delta)*tolerancePercent) {
    lo2=i;
    break;
  }
  settlingTime=lo2<0?hTime[0]:(lo2+1<hStep.length?hTime[lo2+1]:-1);
}

void displayMetrics(float x, float y) {
  fill(200);
  textAlign(LEFT);
  textSize(11);
  text("STEP METRICS", x, y);
  fill(160);
  textSize(12);
  text("Rise : "+(riseTime<0?"-":nf(riseTime, 1, 3)+"s"), x, y+18);
  text("Sett : "+(settlingTime<0?"-":nf(settlingTime, 1, 3)+"s"), x, y+34);
  text("OS   : "+nf(overshoot, 1, 2)+"%", x, y+50);
  text("SSE  : "+nf(steadyStateError, 1, 3)+"deg", x, y+66);
  text("Peak : "+nf(peakValue, 1, 3)+"deg @ "+nf(peakTime, 1, 3)+"s", x, y+82);
  text("IAE  : "+nf(iae, 1, 4), x, y+98);
  text("ISE  : "+nf(ise, 1, 4), x, y+114);
  text("ITAE : "+nf(itae, 1, 4), x, y+130);
}

// ================================================================
//  GRAPH HELPERS
// ================================================================
void renderGraph(float x, float y, float w, float h, float[] data, color c,
  String label, float minV, float maxV, float[] sec) {
  fill(25, 200);
  noStroke();
  rect(x, y, w, h, 10);
  fill(255, 150);
  textSize(11);
  textAlign(CENTER);
  text(label, x+w/2, y-8);
  stroke(255, 15);
  line(x, y+h/2, x+w, y+h/2);
  noFill();
  strokeWeight(2);
  if (sec!=null) {
    stroke(255, 0, 0, 100);
    beginShape();
    for (int i=0; i<500; i++) vertex(map(i, 0, 499, x, x+w), constrain(map(sec[i], minV, maxV, y+h, y), y, y+h));
    endShape();
  }
  stroke(c);
  beginShape();
  for (int i=0; i<500; i++) vertex(map(i, 0, 499, x, x+w), constrain(map(data[i], minV, maxV, y+h, y), y, y+h));
  endShape();
  textAlign(LEFT);
}

void drawStepResponseGraph(float x, float y, float w, float h) {
  pushStyle();
  fill(255, 150);
  textAlign(CENTER);
  textSize(11);
  text("Step response", x+w/2, y-8);
  fill(255);
  stroke(180);
  strokeWeight(1);
  rect(x, y, w, h, 8);
  stroke(235);
  for (int i=0; i<=5; i++) {
    float gy=map(i, 0, 5, y+h, y);
    line(x, gy, x+w, gy);
  }
  stroke(255, 0, 0, 150);
  float ty=map(setpoint, -45, 45, y+h, y);
  for (float i=x; i<x+w; i+=10)line(i, ty, i+5, ty);
  noFill();
  stroke(0, 114, 189);
  strokeWeight(2);
  beginShape();
  for (int i=0; i<hStep.length; i++) {
    float vx=map(i, 0, hStep.length-1, x, x+w);
    float vy=map(hStep[i], -45, 45, y+h, y);
    vertex(vx, constrain(vy, y, y+h));
  }
  endShape();
  popStyle();
}

// ================================================================
//  3D ARM & MOTOR
// ================================================================
void drawArmAndMotor() {
  stroke(80);
  fill(180);
  box(350, 12, 12);
  pushMatrix();
  translate(-170, -18, 0);
  fill(255, 120, 0);
  noStroke();
  drawCylinder(18, 35, 24);
  pushMatrix();
  translate(0, -25, 0);
  propAngle += map(outputPID, 1000, 2000, 0, 0.8);
  rotateY(propAngle);
  fill(80);
  box(110, 4, 15);
  popMatrix();
  popMatrix();
}

void drawCylinder(float r, float h, int detail) {
  float as = TWO_PI/detail;
  beginShape(QUAD_STRIP);
  for (int i=0; i<=detail; i++) {
    float cx=cos(i*as)*r, cz=sin(i*as)*r;
    vertex(cx, -h/2, cz);
    vertex(cx, h/2, cz);
  }
  endShape();
}


// ================================================================
//  SERIAL CONNECT WITH MANUAL PORT
// ================================================================
void connectSerialManual(String portName) {
  if (myPort != null) {
    try {
      myPort.stop();
    }
    catch(Exception e) {
    }
    myPort = null;
  }
  serialConnected = false;
  escReady = false;
  try {
    int baud = baudOptions[selectedBaudIndex];
    myPort = new Serial(this, portName, baud);
    myPort.bufferUntil('\n');
    serialConnected = true;
    connectTime     = millis();
    escReady        = false;
    showSerialPanel = false;
    manualPortName  = portName;
    serialMsg = "Terhubung: " + portName + " @ " + baud;
    calOnSerialOpened();
    delay(200);
    calSendHandshake();   // "SYNC" (firmware PID) atau "H" (tab Kalibrasi)
    println(serialMsg);
  }
  catch(Exception e) {
    serialMsg = "GAGAL: " + e.getMessage();
    serialConnected = false;
    println("Serial gagal: " + e.getMessage());
  }
}

// ================================================================
//  SERIAL CONNECT / DISCONNECT
// ================================================================
void connectSerial() {
  if (myPort != null) {
    try {
      myPort.stop();
    }
    catch(Exception e) {
    }
    myPort = null;
  }
  serialConnected = false;
  escReady = false;
  if (selectedPortIndex < 0 || selectedPortIndex >= availablePorts.length) {
    serialMsg = "Pilih port terlebih dahulu!";
    return;
  }
  try {
    int baud = baudOptions[selectedBaudIndex];
    myPort = new Serial(this, availablePorts[selectedPortIndex], baud);
    myPort.bufferUntil('\n');
    serialConnected = true;
    connectTime     = millis();
    escReady        = false;
    showSerialPanel = false;
    serialMsg = "Terhubung: "+availablePorts[selectedPortIndex]+" @ "+baud;
    calOnSerialOpened();
    delay(200);
    calSendHandshake();   // "SYNC" (firmware PID) atau "H" (tab Kalibrasi)
    println(serialMsg);
  }
  catch(Exception e) {
    serialMsg = "GAGAL: "+e.getMessage();
    serialConnected = false;
    println("Serial gagal: "+e.getMessage());
  }
}

void disconnectSerial() {
  if (myPort != null) {
    try {
      myPort.stop();
    }
    catch(Exception e) {
    }
    myPort = null;
  }
  serialConnected = false;
  escReady        = false;
  systemStarted   = false;
  serialMsg       = "Terputus";
  calOnSerialClosed();
}

// ================================================================
//  SERIAL CONFIG OVERLAY  (dengan fitur Search COM port)
// ================================================================
void drawSerialConfigOverlay() {
  // Panel ini muncul di semua tab, termasuk tab 0/1/3 yang memanggil lights().
  // lights() di P3D mendistorsi warna & posisi shape 2D → matikan sebelum render.
  noLights();
  hint(DISABLE_DEPTH_TEST);
  camera();   // reset kamera agar koordinat 2D absolut

  // ── Dim background ──
  fill(0, 0, 0, 170);
  noStroke();
  rect(0, 0, width, height);

  // ── Hitung tinggi panel dinamis ──
  int nPorts   = max(1, min(availablePorts.length, 4));
  float portH  = 28, portGap = 3;
  float bBtnH  = 30;
  float searchH = 36;   // tinggi kotak search
  float panW   = 440;
  float panH   = 52 + 20                         // header + label ports
    + nPorts*(portH+portGap) + 8      // daftar port
    + 20 + searchH + 10               // area search manual
    + 20 + bBtnH + 14                 // label baud + tombol baud
    + 50 + 30;                        // tombol connect + status
  float panX   = (width  - panW) / 2;
  float panY   = (height - panH) / 2;

  // ── Panel body ──
  fill(22);
  stroke(55);
  strokeWeight(1);
  rect(panX, panY, panW, panH, 12);

  // ── Header ──
  fill(0, 85, 185);
  noStroke();
  rect(panX, panY, panW, 40, 12, 12, 0, 0);
  fill(255);
  textAlign(CENTER, CENTER);
  textSize(13);
  text("⚙  Konfigurasi Port Serial", panX+panW/2, panY+20);

  // ── Tombol tutup (✕) ──
  fill(160, 45, 45);
  noStroke();
  rect(panX+panW-34, panY+8, 24, 24, 5);
  fill(255);
  textAlign(CENTER, CENTER);
  textSize(11);
  text("✕", panX+panW-22, panY+20);

  float secX = panX + 16;
  float listW = panW - 32;
  float curY  = panY + 52;

  // ── Label PORT & Tombol Refresh ──
  fill(130);
  noStroke();
  textAlign(LEFT, TOP);
  textSize(11);
  text("PORT YANG TERSEDIA", secX, curY);
  float rBtnW=84, rBtnH=20, rBtnX=panX+panW-rBtnW-16, rBtnY=curY;
  fill(35);
  stroke(65);
  strokeWeight(0.7);
  rect(rBtnX, rBtnY, rBtnW, rBtnH, 5);
  fill(140, 190, 255);
  noStroke();
  textAlign(CENTER, CENTER);
  textSize(10);
  text("↻ Refresh", rBtnX+rBtnW/2, rBtnY+rBtnH/2);
  curY += 20;

  // ── Daftar port terdeteksi (max 4) ──
  if (availablePorts.length == 0) {
    fill(28);
    stroke(45);
    rect(secX, curY, listW, portH, 6);
    fill(100);
    noStroke();
    textAlign(CENTER, CENTER);
    textSize(11);
    text("Tidak ada port terdeteksi — gunakan search di bawah", secX+listW/2, curY+portH/2);
    curY += portH + portGap;
  } else {
    for (int i = 0; i < min(availablePorts.length, 4); i++) {
      float py    = curY + i*(portH+portGap);
      boolean sel = (i == selectedPortIndex);
      fill(sel ? color(0, 75, 170) : color(30));
      stroke(sel ? color(0, 140, 255) : color(50));
      strokeWeight(sel?1.5:0.7);
      rect(secX, py, listW, portH, 6);
      fill(sel ? color(80, 200, 255) : color(55));
      noStroke();
      ellipse(secX+13, py+portH/2, 8, 8);
      fill(sel ? 255 : 160);
      textAlign(LEFT, CENTER);
      textSize(12);
      text(availablePorts[i], secX+26, py+portH/2);
      if (sel) {
        fill(color(80, 180, 255));
        textAlign(RIGHT, CENTER);
        textSize(10);
        text("✔ terpilih", secX+listW-10, py+portH/2);
      }
    }
    curY += min(availablePorts.length, 4)*(portH+portGap);
  }
  curY += 8;

  // ================================================================
  // ── SEARCH / MANUAL COM PORT ──
  // ================================================================
  fill(100);
  noStroke();
  textAlign(LEFT, TOP);
  textSize(11);
  text("CARI / KETIK NAMA PORT MANUAL  (contoh: COM17)", secX, curY);
  curY += 18;

  // Kotak input search
  float inpW  = listW - 100;
  float inpH  = searchH;
  boolean focused = comSearchFocus;
  fill(focused ? color(10, 25, 45) : color(28));
  stroke(focused ? color(0, 150, 255) : color(70));
  strokeWeight(focused ? 1.5 : 0.8);
  rect(secX, curY, inpW, inpH, 6);

  // Teks di dalam input
  String displayText = comSearchText.length() > 0 ? comSearchText : "";
  fill(comSearchText.length() > 0 ? 255 : 80);
  noStroke();
  textAlign(LEFT, CENTER);
  textSize(13);
  if (displayText.length() == 0 && !focused) {
    fill(70);
    text("Ketik nomor/nama port...", secX+10, curY+inpH/2);
  } else {
    fill(255);
    text(displayText + (focused && (frameCount%60)<30 ? "|" : ""), secX+10, curY+inpH/2);
  }

  // Tombol Search/Connect manual
  float sBtnX = secX + inpW + 6;
  float sBtnW = listW - inpW - 6;

  // Cek apakah input mengandung nama port valid
  String cleanSearch = comSearchText.trim().toUpperCase();
  if (!cleanSearch.startsWith("COM") && cleanSearch.length() > 0) {
    cleanSearch = "COM" + cleanSearch;
  }
  boolean searchReady = cleanSearch.length() >= 4; // minimal "COM1"

  fill(searchReady ? color(0, 110, 50) : color(30));
  stroke(searchReady ? color(0, 220, 100) : color(55));
  strokeWeight(searchReady ? 1.5 : 0.7);
  rect(sBtnX, curY, sBtnW, inpH, 6);
  fill(searchReady ? 255 : 80);
  noStroke();
  textAlign(CENTER, CENTER);
  textSize(11);
  text("▶ Hubungkan", sBtnX+sBtnW/2, curY+inpH/2);

  curY += inpH + 10;

  // ── Baudrate ──
  fill(130);
  noStroke();
  textAlign(LEFT, TOP);
  textSize(11);
  text("BAUDRATE", secX, curY);
  curY += 20;
  float bBtnW = (listW - 5*3) / 6;
  for (int i = 0; i < 6; i++) {
    float bx  = secX + i*(bBtnW+3);
    boolean s = (i == selectedBaudIndex);
    fill(s ? color(0, 90, 45) : color(30));
    stroke(s ? color(0, 195, 100) : color(55));
    strokeWeight(s?1.5:0.7);
    rect(bx, curY, bBtnW, bBtnH, 5);
    fill(s ? color(100, 255, 160) : 140);
    noStroke();
    textAlign(CENTER, CENTER);
    textSize(10);
    text(baudLabels[i], bx+bBtnW/2, curY+bBtnH/2);
  }
  curY += bBtnH + 16;

  // ── Tombol Hubungkan (dari daftar) / Putuskan & Tutup ──
  float cBtnW=(listW-10)/2, cBtnH=38;
  boolean canConn = selectedPortIndex >= 0 && selectedPortIndex < availablePorts.length;

  float cBtnX = secX;
  fill(serialConnected ? color(110, 20, 20) : canConn ? color(0, 100, 40) : color(28));
  stroke(serialConnected ? color(255, 80, 80) : canConn ? color(0, 200, 90) : color(50));
  strokeWeight(1);
  rect(cBtnX, curY, cBtnW, cBtnH, 8);
  fill(serialConnected ? color(255, 100, 100) : canConn ? 255 : 70);
  noStroke();
  textAlign(CENTER, CENTER);
  textSize(13);
  text(serialConnected ? "✕  Putuskan" : "▶  Hubungkan", cBtnX+cBtnW/2, curY+cBtnH/2);

  float tBtnX = secX + cBtnW + 10;
  fill(35);
  stroke(60);
  strokeWeight(0.8);
  rect(tBtnX, curY, cBtnW, cBtnH, 8);
  fill(140);
  noStroke();
  textAlign(CENTER, CENTER);
  textSize(13);
  text("Tutup", tBtnX+cBtnW/2, curY+cBtnH/2);

  curY += cBtnH + 10;

  // ── Status bar ──
  color sc = serialConnected ? color(80, 255, 120) : serialMsg.startsWith("GAGAL") ? color(255, 80, 80) : color(200, 180, 80);
  fill(sc);
  noStroke();
  textAlign(LEFT, TOP);
  textSize(10);
  text(serialMsg.length()>0 ? serialMsg : "Pilih port dari daftar, atau ketik manual lalu klik Hubungkan.", secX, curY);

  textAlign(LEFT);
  hint(ENABLE_DEPTH_TEST);  // kembalikan depth test
}

// ================================================================
//  HANDLER KLIK PADA SERIAL CONFIG OVERLAY
// ================================================================
void handleMouseSerialPanel() {
  // Hitung dimensi panel sama persis dengan drawSerialConfigOverlay
  int nPorts   = max(1, min(availablePorts.length, 4));
  float portH  = 28, portGap = 3;
  float bBtnH  = 30;
  float searchH = 36;
  float panW   = 440;
  float panH   = 52 + 20
    + nPorts*(portH+portGap) + 8
    + 20 + searchH + 10
    + 20 + bBtnH + 14
    + 50 + 30;
  float panX   = (width  - panW) / 2;
  float panY   = (height - panH) / 2;
  float secX   = panX + 16;
  float listW  = panW - 32;
  float curY   = panY + 52;

  // ── Tombol tutup ✕ ──
  if (mouseX >= panX+panW-34 && mouseX <= panX+panW-10 &&
    mouseY >= panY+8       && mouseY <= panY+32) {
    showSerialPanel = false;
    comSearchFocus  = false;
    return;
  }

  // ── Tombol Refresh ──
  float rBtnW=84, rBtnH=20, rBtnX=panX+panW-rBtnW-16, rBtnY=curY;
  if (mouseX >= rBtnX && mouseX <= rBtnX+rBtnW &&
    mouseY >= rBtnY && mouseY <= rBtnY+rBtnH) {
    availablePorts = Serial.list();
    if (selectedPortIndex >= availablePorts.length) selectedPortIndex = -1;
    serialMsg = availablePorts.length + " port ditemukan.";
    return;
  }
  curY += 20;

  // ── Pilih port dari daftar ──
  if (availablePorts.length == 0) {
    curY += portH + portGap;
  } else {
    for (int i = 0; i < min(availablePorts.length, 4); i++) {
      float py = curY + i*(portH+portGap);
      if (mouseX >= secX && mouseX <= secX+listW &&
        mouseY >= py    && mouseY <= py+portH) {
        selectedPortIndex = i;
        comSearchFocus    = false;
        // Salin nama port ke search box untuk konfirmasi visual
        comSearchText = availablePorts[i].replace("COM", "").replace("com", "");
        serialMsg = "Port dipilih: " + availablePorts[i];
        return;
      }
    }
    curY += min(availablePorts.length, 4)*(portH+portGap);
  }
  curY += 8;

  // ── Area search manual ──
  curY += 18; // lewati label
  float inpW = listW - 100;
  float inpH = searchH;

  // Klik kotak input → fokus
  if (mouseX >= secX && mouseX <= secX+inpW &&
    mouseY >= curY && mouseY <= curY+inpH) {
    comSearchFocus = true;
    return;
  } else {
    comSearchFocus = false;
  }

  // Tombol "▶ Hubungkan" manual
  float sBtnX = secX + inpW + 6;
  float sBtnW = listW - inpW - 6;
  String cleanSearch = comSearchText.trim().toUpperCase();
  if (!cleanSearch.startsWith("COM") && cleanSearch.length() > 0) cleanSearch = "COM" + cleanSearch;
  boolean searchReady = cleanSearch.length() >= 4;
  if (mouseX >= sBtnX && mouseX <= sBtnX+sBtnW &&
    mouseY >= curY   && mouseY <= curY+inpH && searchReady) {
    comSearchFocus = false;
    connectSerialManual(cleanSearch);
    return;
  }
  curY += inpH + 10;

  // ── Pilih baudrate ──
  curY += 20; // lewati label
  float bBtnW = (listW - 5*3) / 6;
  for (int i = 0; i < 6; i++) {
    float bx = secX + i*(bBtnW+3);
    if (mouseX >= bx && mouseX <= bx+bBtnW &&
      mouseY >= curY && mouseY <= curY+bBtnH) {
      selectedBaudIndex = i;
      serialMsg = "Baudrate: " + baudOptions[i];
      return;
    }
  }
  curY += bBtnH + 16;

  // ── Tombol Hubungkan (dari daftar) / Putuskan ──
  float cBtnW=(listW-10)/2, cBtnH=38;
  float cBtnX = secX;
  if (mouseX >= cBtnX && mouseX <= cBtnX+cBtnW &&
    mouseY >= curY   && mouseY <= curY+cBtnH) {
    if (serialConnected) disconnectSerial();
    else connectSerial();
    return;
  }

  // ── Tombol Tutup ──
  float tBtnX = secX + cBtnW + 10;
  if (mouseX >= tBtnX && mouseX <= tBtnX+cBtnW &&
    mouseY >= curY   && mouseY <= curY+cBtnH) {
    showSerialPanel = false;
    comSearchFocus  = false;
    return;
  }
}

// ================================================================
//  RESET
// ================================================================
void resetSystemLocal() {
  sP=0;
  sI=0;
  sD=0;
  sPWM=0;
  Kp=0;
  Ki=0;
  Kd=0;
  setpoint=0;
  outputPID=1000;
  manualPWM=1000;
  manualMode=false;
  systemStarted=false;
  waitingInitialSync=true;
  stepActive=false;
  escReady=false;
  znApplied=false;
  arduinoTB = 0;
  autoGoActive=false;
  autoGoState=0;
  autoGoSettleMs=0;
  resetMetricsOnly();
  resetZNDetector();
  for (int i=0; i<hSudut.length; i++) {
    hSudut[i]=0;
    hSetpoint[i]=0;
    hOutput[i]=1000;
    hStep[i]=0;
    hTime[i]=0;
  }
}

void updateHistory(float[] arr, float val) {
  System.arraycopy(arr, 1, arr, 0, arr.length-1);
  arr[arr.length-1] = val;
}

// ================================================================
//  AUTO-TUNE CONFIG HELPERS
// ================================================================
void setATConfig(int i, float v) {
  switch(i) {
  case 0:
    atTargetSP=v;
    break;
  case 1:
    atKpStart=v;
    break;
  case 2:
    atKpStep=v;
    break;
  case 3:
    atKpMax=v;
    break;
  case 4:
    atSettleBand=v;
    break;
  case 5:
    atSettleMs=(int)(v*1000);
    break;
  }
}
float getATConfig(int i) {
  switch(i) {
  case 0:
    return atTargetSP;
  case 1:
    return atKpStart;
  case 2:
    return atKpStep;
  case 3:
    return atKpMax;
  case 4:
    return atSettleBand;
  default:
    return atSettleMs/1000.0;
  }
}

// ================================================================
//  PHYSICS SLIDER HELPERS
// ================================================================
void setAdjSlider(int i, float v) {
  switch(i) {
  case 0:
    slJ=v;
    break;
  case 1:
    slB=v;
    break;
  case 2:
    slKpwm=v;
    break;
  case 3:
    slKpT=v;
    break;
  case 4:
    slTB=v;
    break;
  }
}
float getAdjSlider(int i) {
  switch(i) {
  case 0:
    return slJ;
  case 1:
    return slB;
  case 2:
    return slKpwm;
  case 3:
    return slKpT;
  default:
    return slTB;
  }
}

// ================================================================
//  CSV LOGGING
// ================================================================
void startCSVLogging() {
  if (recordCSV) return;
  String mt = manualMode ? "OPEN_LOOP" : "PID";
  csvFileName = "data_"+mt+"_"+year()+"_"+nf(month(), 2)+"_"+nf(day(), 2)+"_"+nf(hour(), 2)+nf(minute(), 2)+".csv";
  csvWriter = createWriter(csvFileName);
  csvWriter.println("time_s,sp,sudut,err,pwm,kp,ki,kd,mode,run,rise,settling,os,sse,iae,ise,itae,zn_tu,zn_amp,zn_status");
  csvStartMillis=millis();
  recordCSV=true;
  println("CSV: "+csvFileName);
}

void stopCSVLogging() {
  if (!recordCSV) return;
  recordCSV=false;
  if (csvWriter!=null) {
    csvWriter.flush();
    csvWriter.close();
    csvWriter=null;
  }
  println("CSV saved");
}

void logDataCSV() {
  if (!recordCSV || csvWriter==null) return;
  float t = (millis()-csvStartMillis)/1000.0;
  csvWriter.println(
    nf(t, 1, 3)+","+nf(setpoint, 1, 3)+","+nf(sudut, 1, 3)+","+nf(setpoint-sudut, 1, 3)+","+
    nf(outputPID, 1, 1)+","+nf(Kp, 1, 3)+","+nf(Ki, 1, 3)+","+nf(Kd, 1, 3)+","+
    (manualMode?"MANUAL":"PID")+","+(systemStarted?1:0)+","+
    nf(riseTime, 1, 3)+","+nf(settlingTime, 1, 3)+","+nf(overshoot, 1, 3)+","+nf(steadyStateError, 1, 3)+","+
    nf(iae, 1, 4)+","+nf(ise, 1, 4)+","+nf(itae, 1, 4)+","+
    nf(znTuEstimate, 1, 3)+","+nf(znLastAmplitude, 1, 3)+","+znStatus
    );
  csvWriter.flush();
}

void exit() {
  stopCSVLogging();
  super.exit();
}


// ============================================================
//  TAB KALIBRASI MPU6050  (bagian dari SkripsiFinalV6)
//
//  Bagian ini TIDAK punya setup()/draw()/serialEvent()/mousePressed()
//  sendiri. Semuanya dipanggil dari bagian utama (di atas):
//
//    setup()          -> calInit()
//    draw()           -> updateKalibrasi() + drawPageKalibrasi()
//    serialEvent()    -> calHandleLine() / calLogRaw()
//    mousePressed()   -> handleMouseKalibrasi()
//    connect/disconnect serial -> calOnSerialOpened()/calOnSerialClosed()
//
//  Port serial (myPort, serialConnected) DIPAKAI BERSAMA dengan
//  tab lain, jadi COM port dipilih lewat tombol Serial di tab bar.
//
//  Semua nama diberi awalan "cal" agar tidak bentrok dengan tab utama.
//
//  Cara pakai:
//   1. Upload arduino_cf_pid_v4_calib.ino (firmware gabungan PID + kalibrasi)
//   2. Sambungkan serial (tombol Serial di bar atas / tekan C)
//   3. Buka tab Kalibrasi, klik START CALIBRATION
//   4. Offset langsung dipakai PID; salin ke DEFAULT_OFFSET_* di sketch agar permanen
//   5. Pindah ke tab lain -> firmware otomatis kembali ke mode PID (tanpa upload ulang)
// ============================================================

// ===================== KONSTANTA =====================
final int CAL_W = 900;               // lebar "kanvas" virtual tab kalibrasi
final int CAL_H = 680;               // tinggi "kanvas" virtual tab kalibrasi
final int CAL_LOG_STORE   = 60;      // jumlah baris log yang disimpan
final int CAL_LOG_VISIBLE = 7;       // jumlah baris log yang muat di kartu
final int CAL_TIMEOUT_MS  = 20000;   // tanpa respons selama ini -> status direset
final int CAL_PID_FW_WINDOW_MS = 1500; // telemetri ANG: <1.5 s lalu = firmware PID aktif

// ===================== WARNA TEMA =====================
final int calBG      = 0xFF12141A;
final int calCARD    = 0xFF1C1F2A;
final int calACCENT  = 0xFF00A2FF;
final int calGREEN   = 0xFF3CDC78;
final int calWARN    = 0xFFFFBE32;
final int calRED     = 0xFFFF5050;
final int calTXT     = 0xFFF0F5FF;
final int calTXT2    = 0xFF8C9BB4;

// ===================== STATE =====================
PFont   calFont;
String  calStatus   = "READY";   // status dari firmware kalibrasi
int     calProgress = 0;         // 0-100
boolean calDone     = false;

int calOffAX = 0, calOffAY = 0, calOffAZ = 0;
int calOffGX = 0, calOffGY = 0, calOffGZ = 0;
boolean calHasOffset = false;

float calVerAX = 0, calVerAY = 0, calVerAZ = 0;
float calVerGX = 0, calVerGY = 0, calVerGZ = 0;
boolean calHasVerify = false;
boolean calVerifyOK  = false;

ArrayList<String> calLog = new ArrayList<String>();

float calSpin  = 0;
float calFlash = 0;

// Deteksi firmware yang sedang berjalan di Arduino
int calLastTelemetryMs = -100000;  // terakhir menerima "ANG:" (firmware PID)
int calLastCalLineMs   = -100000;  // terakhir menerima STATUS,/OFFSET,/VERIFY, (firmware kalibrasi)
int calLastHandshakeMs = -100000;  // terakhir mengirim "H" ulang (retry saat tab Kalibrasi terbuka)
int calActivityMs      = 0;        // untuk timeout saat kalibrasi berjalan

// Transform tab (dihitung tiap frame, dipakai juga oleh hit-test mouse)
float calS  = 1.0;
float calOX = 0;
float calOY = 0;

// Tombol (koordinat virtual 900x680)
float calBtnCalX = 30, calBtnCalY = 130, calBtnCalW = 200, calBtnCalH = 44;
float calBtnVerX = 250, calBtnVerY = 130, calBtnVerW = 140, calBtnVerH = 36;
float calBtnResX = 410, calBtnResY = 130, calBtnResW = 100, calBtnResH = 36;
boolean calHoverCal = false, calHoverVer = false, calHoverRes = false;

// ============================================================
//  INIT  (dipanggil dari setup() utama)
// ============================================================
void calInit() {
  calFont = createFont("Consolas", 13);
  calAddLog("Tab kalibrasi siap. Sambungkan serial lalu klik START CALIBRATION.");
}

// ============================================================
//  STATUS & DETEKSI FIRMWARE
// ============================================================
boolean calBusy() {
  return calStatus.equals("RUNNING") || calStatus.equals("WAITING")
    || calStatus.equals("VERIFYING");
}

// true bila Arduino sedang mengirim telemetri PID (firmware yang salah untuk kalibrasi)
boolean calPidFirmwareActive() {
  // Firmware gabungan berhenti kirim ANG: setelah menerima "H" dan membalas STATUS,
  // jadi baris kalibrasi yang lebih baru dari telemetri berarti mode kalibrasi aktif.
  return serialConnected && calLastTelemetryMs > calLastCalLineMs
    && (millis() - calLastTelemetryMs) < CAL_PID_FW_WINDOW_MS;
}

// true bila Arduino terdeteksi menjalankan firmware kalibrasi
// (sudah ada baris kalibrasi dan belum ada telemetri PID sesudahnya)
boolean calFirmwareActive() {
  return serialConnected && calLastCalLineMs > calLastTelemetryMs;
}

String calFwLabel() {
  if (!serialConnected)       return "-";
  if (calPidFirmwareActive()) return "PID (bukan kalibrasi)";
  if (calFirmwareActive())    return "KALIBRASI";
  return "belum terdeteksi";
}

String calEffStatus() {
  if (!serialConnected) return "DISCONNECTED";
  if (!calBusy() && calPidFirmwareActive()) return "WRONG_FW";
  return calStatus;
}

// ============================================================
//  HOOK DARI TAB UTAMA
// ============================================================
void calOnSerialOpened() {
  calStatus = "READY";
  if (!calDone) calProgress = 0;
  calLastTelemetryMs = -100000;
  calLastCalLineMs   = -100000;
  calAddLog(serialMsg);
}

void calOnSerialClosed() {
  calStatus = "READY";
  if (!calDone) calProgress = 0;
  calLastTelemetryMs = -100000;
  calLastCalLineMs   = -100000;
  calAddLog("Serial terputus.");
}

// Handshake setelah port dibuka: firmware PID memakai "SYNC", firmware kalibrasi "H".
void calSendHandshake() {
  if (myPort == null) return;
  if (activePage == PAGE_CALIB) myPort.write("H\n");
  else                          myPort.write("SYNC\n");
}

// Dipanggil saat pindah KE tab Kalibrasi (sebelum activePage berubah).
// Memastikan motor/PID berhenti dulu supaya sensor diam & tidak ada
// perintah PID yang tersisa saat Arduino menjalankan firmware kalibrasi.
void enterCalibrationPage() {
  boolean wasRunning = systemStarted || (atState > 0 && atState < 7);
  if (atState > 0 && atState < 7) stopAutoTune();
  autoGoActive    = false;
  autoGoState     = 0;
  autoGoSettleMs  = 0;
  stepActive      = false;
  systemStarted   = false;
  if (wasRunning) {
    lastSendTime = 0;
    sendControlToArduino();          // kirim RUN:0 SEBELUM tab berpindah
  }
  if (serialConnected && myPort != null) {
    myPort.write("H\n");             // firmware gabungan: pindah ke mode kalibrasi + lapor STATUS
  }
}

// Dipanggil saat meninggalkan tab Kalibrasi (sebelum activePage berubah).
// "SYNC" membuat firmware gabungan kembali ke mode PID dan langsung kirim telemetri.
void leaveCalibrationPage() {
  if (serialConnected && myPort != null) {
    myPort.write("SYNC\n");
  }
}

// Dipanggil tiap frame dari draw().
void updateKalibrasi() {
  // Arduino Nano/Uno ter-reset saat port serial dibuka (DTR), jadi "H" yang dikirim
  // sesaat setelah connect hilang di bootloader dan firmware gabungan tetap di mode PID.
  // Selama tab Kalibrasi terbuka dan masih terdeteksi telemetri PID, ulangi "H" tiap 1 detik.
  if (activePage == PAGE_CALIB && serialConnected && myPort != null
    && !calBusy() && calPidFirmwareActive()
    && millis() - calLastHandshakeMs > 1000) {
    calLastHandshakeMs = millis();
    myPort.write("H\n");
  }
  if (calBusy() && millis() - calActivityMs > CAL_TIMEOUT_MS) {
    calStatus = "READY";
    if (!calDone) calProgress = 0;
    calAddLog("ERROR: timeout, Arduino tidak merespons. Status direset.");
  }
}

// ============================================================
//  PARSER SERIAL  (dipanggil dari serialEvent() utama)
// ============================================================
// Mengembalikan true bila baris adalah protokol firmware kalibrasi.
boolean calHandleLine(String raw) {
  boolean isCal = raw.startsWith("STATUS,") || raw.startsWith("OFFSET,")
    || raw.startsWith("VERIFY,");
  if (!isCal) return false;

  calLastCalLineMs = millis();
  calActivityMs    = millis();
  calAddLog(raw);

  String[] parts = raw.split(",");

  if (raw.startsWith("STATUS,")) {
    if (parts.length >= 2) calStatus = parts[1].trim();
    for (String q : parts) {
      q = q.trim();
      if (q.startsWith("PROG:")) calProgress = int(q.substring(5));
    }
    if (calStatus.equals("DONE")) {
      calDone = true;
      calProgress = 100;
      if (myPort != null) myPort.write("P\n");
    }
    if (calStatus.equals("READY") && !calDone) calProgress = 0;
  }

  if (raw.startsWith("OFFSET,")) {
    for (String q : parts) {
      q = q.trim();
      if (q.startsWith("AX:")) calOffAX = int(q.substring(3));
      if (q.startsWith("AY:")) calOffAY = int(q.substring(3));
      if (q.startsWith("AZ:")) calOffAZ = int(q.substring(3));
      if (q.startsWith("GX:")) calOffGX = int(q.substring(3));
      if (q.startsWith("GY:")) calOffGY = int(q.substring(3));
      if (q.startsWith("GZ:")) calOffGZ = int(q.substring(3));
    }
    calHasOffset = true;
  }

  if (raw.startsWith("VERIFY,")) {
    for (String q : parts) {
      q = q.trim();
      if (q.startsWith("AX:")) calVerAX = float(q.substring(3));
      if (q.startsWith("AY:")) calVerAY = float(q.substring(3));
      if (q.startsWith("AZ:")) calVerAZ = float(q.substring(3));
      if (q.startsWith("GX:")) calVerGX = float(q.substring(3));
      if (q.startsWith("GY:")) calVerGY = float(q.substring(3));
      if (q.startsWith("GZ:")) calVerGZ = float(q.substring(3));
    }
    calHasVerify = true;
    calVerifyOK  = (abs(calVerAX) < 0.01 && abs(calVerAY) < 0.01 &&
      abs(calVerAZ - 1.0) < 0.01 &&
      abs(calVerGX) < 0.5 && abs(calVerGY) < 0.5 && abs(calVerGZ) < 0.5);
  }
  return true;
}

// Baris biasa dari firmware kalibrasi (mis. "Iterasi 3...") masuk ke log
// hanya saat tab Kalibrasi aktif atau kalibrasi sedang berjalan.
void calLogRaw(String raw) {
  if (activePage == PAGE_CALIB || calBusy()) {
    calActivityMs = millis();
    calAddLog(raw);
  }
}

void calAddLog(String msg) {
  String ts = hour() + ":" + nf(minute(), 2) + ":" + nf(second(), 2);
  calLog.add("[" + ts + "] " + msg);
  while (calLog.size() > CAL_LOG_STORE) calLog.remove(0);
}

// ============================================================
//  MOUSE  (dipanggil dari mousePressed() utama; my sudah dikurangi tabBar)
// ============================================================
void handleMouseKalibrasi(float mx, float my) {
  float lx = (mx - calOX) / calS;
  float ly = (my - calOY) / calS;

  boolean onCal = isInside(lx, ly, calBtnCalX, calBtnCalY, calBtnCalW, calBtnCalH);
  boolean onVer = isInside(lx, ly, calBtnVerX, calBtnVerY, calBtnVerW, calBtnVerH);
  boolean onRes = isInside(lx, ly, calBtnResX, calBtnResY, calBtnResW, calBtnResH);
  if (!(onCal || onVer || onRes)) return;

  if (!serialConnected || myPort == null) {
    calAddLog("Serial belum terhubung. Klik tombol Serial di bar atas (atau tekan C).");
    return;
  }
  if (calPidFirmwareActive()) {
    calAddLog("ERROR: Arduino masih mode PID. Tunggu 1-2 detik; jika berulang, upload arduino_cf_pid_v4_calib.ino.");
    return;
  }

  if (onCal && !calBusy()) {
    calProgress  = 0;
    calDone      = false;
    calHasOffset = false;
    calHasVerify = false;
    calActivityMs = millis();
    myPort.write("C\n");
    calAddLog("Perintah kalibrasi dikirim.");
  }

  if (onVer && calDone && !calBusy()) {
    calActivityMs = millis();
    myPort.write("V\n");
    calAddLog("Perintah verifikasi dikirim.");
  }

  if (onRes) {                       // RESET juga berfungsi sebagai abort
    myPort.write("R\n");
    calOffAX = calOffAY = calOffAZ = 0;
    calOffGX = calOffGY = calOffGZ = 0;
    calHasOffset  = false;
    calHasVerify  = false;
    calDone       = false;
    calProgress   = 0;
    calStatus     = "READY";
    calAddLog("Offset di-reset.");
  }
}

// ============================================================
//  HALAMAN KALIBRASI
// ============================================================
void drawPageKalibrasi() {
  hint(DISABLE_DEPTH_TEST);   // sama seperti tab Simulasi: P3D bisa menyembunyikan 2D
  pushStyle();

  float availH = height - tabH - 4;

  // Latar penuh tab (lebih gelap sedikit dari background utama)
  noStroke();
  fill(calBG);
  rect(0, 0, width, availH);

  // Skala & posisi: pas di jendela, diratakan ke tengah, tidak diperbesar
  calS  = max(0.3, min(1.0, min(width / (float)CAL_W, availH / (float)CAL_H)));
  calOX = (width - CAL_W * calS) / 2.0;
  calOY = 0;

  // Hover pakai koordinat lokal
  float lx = (mouseX - calOX) / calS;
  float ly = (mouseY - tabH - 4 - calOY) / calS;
  calHoverCal = isInside(lx, ly, calBtnCalX, calBtnCalY, calBtnCalW, calBtnCalH);
  calHoverVer = isInside(lx, ly, calBtnVerX, calBtnVerY, calBtnVerW, calBtnVerH);
  calHoverRes = isInside(lx, ly, calBtnResX, calBtnResY, calBtnResW, calBtnResH);

  pushMatrix();
  translate(calOX, calOY);
  scale(calS);

  textFont(calFont);
  strokeCap(ROUND);
  textAlign(LEFT, BASELINE);
  calSpin  += 0.04;
  calFlash  = (sin(frameCount * 0.1) + 1) / 2.0;

  calDrawHeader();
  calDrawWarning();
  calDrawControlButtons();
  calDrawStatusCard();
  calDrawProgressBar();
  calDrawOffsetCard();
  calDrawVerifyCard();
  calDrawLogPanel();
  calDrawFooter();

  popMatrix();
  popStyle();
  hint(ENABLE_DEPTH_TEST);
}

// ---------------- HEADER ----------------
void calDrawHeader() {
  noStroke();
  fill(calACCENT);
  textSize(22);
  textAlign(LEFT, TOP);
  text("MPU6050 CALIBRATION TOOL", 30, 22);

  fill(calTXT2);
  textSize(12);
  text("Firmware: arduino_cf_pid_v4_calib.ino  |  Port serial dipakai bersama tab lain", 30, 52);

  stroke(calACCENT, 80);
  strokeWeight(1);
  line(30, 68, CAL_W - 30, 68);
  noStroke();

  fill(serialConnected ? calGREEN : calRED);
  ellipse(CAL_W - 60, 40, 12, 12);
  fill(calTXT2);
  textSize(11);
  textAlign(RIGHT, CENTER);
  text(serialConnected ? "CONNECTED" : "DISCONNECTED", CAL_W - 72, 40);
  textSize(10);
  fill(calPidFirmwareActive() ? calWARN : calTXT2);
  text("Firmware terdeteksi: " + calFwLabel(), CAL_W - 30, 56);
  textAlign(LEFT, BASELINE);
}

// ---------------- BANNER PERINGATAN ----------------
void calDrawWarning() {
  if (!calPidFirmwareActive()) return;
  noStroke();
  fill(calWARN, 40);
  rect(30, 78, 840, 38, 8);
  stroke(calWARN, 140);
  strokeWeight(1);
  noFill();
  rect(30, 78, 840, 38, 8);
  noStroke();
  fill(calWARN);
  textSize(11);
  textAlign(LEFT, CENTER);
  text("Arduino masih mengirim telemetri PID, tombol kalibrasi dinonaktifkan sementara.",
    44, 90);
  text("Jika tidak hilang dalam 2 detik: upload arduino_cf_pid_v4_calib.ino lalu sambungkan ulang serial.", 44, 105);
  textAlign(LEFT, BASELINE);
}

// ---------------- TOMBOL ----------------
void calDrawControlButtons() {
  boolean wrongFW = calPidFirmwareActive();

  boolean canCal = serialConnected && !calBusy() && !wrongFW;
  calDrawBtn(calBtnCalX, calBtnCalY, calBtnCalW, calBtnCalH,
    "▶  START CALIBRATION",
    canCal ? calACCENT : color(50, 55, 70),
    calHoverCal && canCal);

  boolean canVer = serialConnected && calDone && !calBusy() && !wrongFW;
  calDrawBtn(calBtnVerX, calBtnVerY, calBtnVerW, calBtnVerH,
    "✔  VERIFY",
    canVer ? calGREEN : color(50, 55, 70),
    calHoverVer && canVer);

  boolean canReset = serialConnected && !wrongFW;
  calDrawBtn(calBtnResX, calBtnResY, calBtnResW, calBtnResH,
    "↺  RESET",
    canReset ? calWARN : color(50, 55, 70),
    calHoverRes && canReset);
}

void calDrawBtn(float x, float y, float w, float h, String lbl, color c, boolean hover) {
  noStroke();
  fill(hover ? lerpColor(c, color(255), 0.15) : c, hover ? 255 : 200);
  rect(x, y, w, h, 8);

  stroke(c, 100);
  strokeWeight(1);
  noFill();
  rect(x, y, w, h, 8);
  noStroke();

  fill(hover ? calTXT : color(200, 210, 230));
  textAlign(CENTER, CENTER);
  textSize(13);
  text(lbl, x + w / 2, y + h / 2);
  textAlign(LEFT, BASELINE);
}

// ---------------- KARTU STATUS ----------------
void calDrawStatusCard() {
  float cx = 30, cy = 190, cw = 530, ch = 60;
  calDrawCard(cx, cy, cw, ch);

  String st = calEffStatus();
  color sc = calStateColor(st);
  noStroke();
  fill(sc);
  textSize(13);
  textAlign(LEFT, TOP);
  text("STATUS : " + calFriendlyStatus(st), cx + 16, cy + 10);

  if (calBusy()) {
    noFill();
    stroke(sc, 180);
    strokeWeight(3);
    arc(cx + cw - 30, cy + ch / 2, 24, 24, calSpin, calSpin + TWO_PI * 0.7);
    noStroke();
  } else {
    fill(sc);
    textSize(20);
    textAlign(RIGHT, CENTER);
    text(calStatusIcon(st), cx + cw - 14, cy + ch / 2 + 2);
  }
  textAlign(LEFT, BASELINE);
}

color calStateColor(String st) {
  switch (st) {
  case "READY":
    return calACCENT;
  case "DONE":
  case "VERIFIED_OK":
    return calGREEN;
  case "RUNNING":
  case "WAITING":
  case "VERIFYING":
  case "VERIFIED_WARN":
  case "WRONG_FW":
    return calWARN;
  case "ERROR_MPU":
  case "ERROR_READ":
  case "DISCONNECTED":
    return calRED;
  default:
    return calTXT2;
  }
}

String calStatusIcon(String st) {
  switch (st) {
  case "READY":
    return "●";
  case "DONE":
  case "VERIFIED_OK":
    return "✓";
  case "VERIFIED_WARN":
  case "WRONG_FW":
    return "⚠";
  case "ERROR_MPU":
  case "ERROR_READ":
  case "DISCONNECTED":
    return "✕";
  default:
    return "●";
  }
}

String calFriendlyStatus(String st) {
  switch (st) {
  case "READY":
    return "Siap, klik START CALIBRATION";
  case "WAITING":
    return "Menunggu sensor stabil...";
  case "RUNNING":
    return "Kalibrasi berjalan... (" + calProgress + "%)";
  case "DONE":
    return "Kalibrasi selesai!";
  case "VERIFYING":
    return "Verifikasi...";
  case "VERIFIED_OK":
    return "Verifikasi LULUS ✓";
  case "VERIFIED_WARN":
    return "Verifikasi perlu diulang, sensor kurang stabil";
  case "ERROR_MPU":
    return "ERROR: MPU6050 tidak terdeteksi!";
  case "ERROR_READ":
    return "ERROR: Gagal membaca sensor!";
  case "DISCONNECTED":
    return "Serial belum terhubung (tombol Serial / tekan C)";
  case "WRONG_FW":
    return "Firmware PID aktif, bukan firmware kalibrasi";
  default:
    return st;
  }
}

// ---------------- PROGRESS BAR ----------------
void calDrawProgressBar() {
  float px = 30, py = 270, pw = 530, ph = 20;

  noStroke();
  fill(calCARD);
  rect(px, py, pw, ph, ph / 2);

  color barColor = calStatus.equals("VERIFIED_OK") ? calGREEN : calACCENT;
  float filled = pw * (calProgress / 100.0);

  if (filled > 2) {
    fill(barColor, calBusy() ? (int)(180 + 75 * calFlash) : 220);
    rect(px, py, filled, ph, ph / 2);
  }

  fill(calTXT);
  textSize(11);
  textAlign(CENTER, CENTER);
  text(calProgress + "%", px + pw / 2, py + ph / 2 + 1);
  textAlign(LEFT, BASELINE);
}

// ---------------- KARTU OFFSET ----------------
void calDrawOffsetCard() {
  float cx = 30, cy = 308, cw = 530, ch = 170;
  calDrawCard(cx, cy, cw, ch);

  noStroke();
  fill(calTXT2);
  textSize(12);
  textAlign(LEFT, BASELINE);
  text("OFFSET HASIL KALIBRASI", cx + 14, cy + 16);

  stroke(calACCENT, 40);
  line(cx + 14, cy + 24, cx + cw - 14, cy + 24);
  noStroke();

  if (!calHasOffset) {
    fill(calTXT2, 120);
    textSize(12);
    textAlign(CENTER, CENTER);
    text("Belum ada kalibrasi", cx + cw / 2, cy + ch / 2 + 10);
    textAlign(LEFT, BASELINE);
    return;
  }

  fill(calTXT2);
  textSize(11);
  float col1 = cx + 14, col2 = cx + 120;
  float col4 = cx + 290, col5 = cx + 390;
  float rowH = 22;
  float row1 = cy + 38;

  text("PARAMETER", col1, row1);
  text("OFFSET (LSB)", col2, row1);
  text("PARAMETER", col4, row1);
  text("OFFSET (LSB)", col5, row1);

  String[] names = {"AX (Accel X)", "AY (Accel Y)", "AZ (Accel Z)"};
  int[]    aOff  = {calOffAX, calOffAY, calOffAZ};
  String[] gnms  = {"GX (Gyro X)", "GY (Gyro Y)", "GZ (Gyro Z)"};
  int[]    gOff  = {calOffGX, calOffGY, calOffGZ};

  for (int i = 0; i < 3; i++) {
    float ry = row1 + (i + 1) * rowH;

    if (i % 2 == 0) {
      fill(255, 8);
      rect(cx + 8, ry - rowH + 5, cw - 16, rowH, 4);
    }

    fill(calACCENT);
    text(names[i], col1, ry);
    fill(calTXT);
    text(nf(aOff[i], 1), col2, ry);

    fill(calGREEN);
    text(gnms[i], col4, ry);
    fill(calTXT);
    text(nf(gOff[i], 1), col5, ry);
  }

  // Kode Arduino siap salin (dua baris agar muat di dalam kartu)
  float codeY = row1 + 3 * rowH + 10;
  fill(30, 35, 50);
  rect(cx + 8, codeY, cw - 16, 46, 6);
  fill(calGREEN);
  textSize(10.5);
  text("const int16_t OFFSET_AX=" + calOffAX + ", OFFSET_AY=" + calOffAY
    + ", OFFSET_AZ=" + calOffAZ + ",", cx + 14, codeY + 18);
  text("                OFFSET_GX=" + calOffGX + ", OFFSET_GY=" + calOffGY
    + ", OFFSET_GZ=" + calOffGZ + ";", cx + 14, codeY + 36);
}

// ---------------- KARTU VERIFIKASI ----------------
void calDrawVerifyCard() {
  float cx = 578, cy = 308, cw = 292, ch = 170;
  calDrawCard(cx, cy, cw, ch);

  noStroke();
  fill(calTXT2);
  textSize(12);
  textAlign(LEFT, BASELINE);
  text("VERIFIKASI OUTPUT SENSOR", cx + 14, cy + 16);
  stroke(calGREEN, 40);
  line(cx + 14, cy + 24, cx + cw - 14, cy + 24);
  noStroke();

  if (!calHasVerify) {
    fill(calTXT2, 120);
    textSize(12);
    textAlign(CENTER, CENTER);
    text("Belum diverifikasi", cx + cw / 2, cy + ch / 2 + 10);
    textAlign(LEFT, BASELINE);
    return;
  }

  float[] aVals = {calVerAX, calVerAY, calVerAZ - 1.0};  // target AZ = 1.0 g
  float[] gVals = {calVerGX, calVerGY, calVerGZ};
  String[] albl = {"AX (target 0g)", "AY (target 0g)", "AZ (target 1g)"};
  String[] glbl = {"GX (target 0°/s)", "GY (target 0°/s)", "GZ (target 0°/s)"};

  float rowH = 18;
  float row1 = cy + 38;

  fill(calTXT2);
  textSize(10);
  text("AKSELEROMETER  (satuan: g)", cx + 14, row1);

  for (int i = 0; i < 3; i++) {
    float ry = row1 + (i + 1) * rowH;
    boolean ok = abs(aVals[i]) < 0.01;
    fill(ok ? calGREEN : calWARN);
    text(albl[i] + " : " + nf(aVals[i], 1, 4) + (ok ? " ✓" : " ⚠"), cx + 14, ry);
  }

  float sepY = row1 + 4 * rowH + 2;
  fill(calTXT2);
  text("GIROSKOP  (satuan: °/s)", cx + 14, sepY);

  for (int i = 0; i < 3; i++) {
    float ry = sepY + (i + 1) * rowH;
    boolean ok = abs(gVals[i]) < 0.5;
    fill(ok ? calGREEN : calWARN);
    text(glbl[i] + " : " + nf(gVals[i], 1, 4) + (ok ? " ✓" : " ⚠"), cx + 14, ry);
  }
}

// ---------------- LOG ----------------
void calDrawLogPanel() {
  float cx = 30, cy = 498, cw = 840, ch = 142;
  calDrawCard(cx, cy, cw, ch);

  noStroke();
  fill(calTXT2);
  textSize(11);
  textAlign(LEFT, BASELINE);
  text("LOG", cx + 14, cy + 14);
  stroke(calTXT2, 30);
  line(cx + 14, cy + 20, cx + cw - 14, cy + 20);
  noStroke();

  textSize(11);
  float lineH = 15;
  int first = max(0, calLog.size() - CAL_LOG_VISIBLE);   // tampilkan baris TERBARU
  for (int i = first; i < calLog.size(); i++) {
    String ln = calLog.get(i);
    color lc = calTXT2;
    if (ln.contains("ERROR") || ln.contains("FAIL"))                                   lc = calRED;
    else if (ln.contains("BERHASIL") || ln.contains("DONE") || ln.contains("LULUS"))   lc = calGREEN;
    else if (ln.contains("Kalibrasi") || ln.contains("Iterasi"))                       lc = calWARN;
    else if (ln.contains("OFFSET"))                                                    lc = calACCENT;

    fill(lc, i == calLog.size() - 1 ? 255 : 170);
    text(ln, cx + 14, cy + 36 + (i - first) * lineH);
  }
}

// ---------------- FOOTER & HELPER ----------------
void calDrawFooter() {
  noStroke();
  fill(calTXT2, 80);
  textSize(10);
  textAlign(RIGHT, BOTTOM);
  text("MPU6050 Calibration Tool  |  Tab dari SkripsiFinalV6  |  FPS: " + int(frameRate),
    CAL_W - 14, CAL_H - 8);
  textAlign(LEFT, BASELINE);
}

void calDrawCard(float x, float y, float w, float h) {
  fill(calCARD);
  stroke(80, 90, 110, 60);
  strokeWeight(1);
  rect(x, y, w, h, 10);
  noStroke();
}
