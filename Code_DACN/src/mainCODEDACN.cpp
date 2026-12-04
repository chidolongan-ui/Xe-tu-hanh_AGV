#define BLYNK_TEMPLATE_ID "TMPL6qzHxMg89"
#define BLYNK_TEMPLATE_NAME "Xe tu hanh"
#define BLYNK_AUTH_TOKEN "D8Ko7OW_U_QEDFKwfbiPT6ws_FMifeL3"
#include <Arduino.h>
#include <WiFi.h>
#include <Wire.h>
#include <Preferences.h>
#include <esp_now.h>
#include <esp_system.h>
#include <BlynkSimpleEsp32.h> 
#include <math.h>
#include <stddef.h>
#include <string.h>

// ======================================================
// 1. WIFI - PIN - PWM
// ======================================================
const char* WIFI_NAME = "FL 4";
const char* WIFI_PASS = "66778899";
// Dong co phai
constexpr int ENA=14, IN1=27, IN2=26;
// Dong co trai
constexpr int ENB=32, IN3=25, IN4=33;
// Encoder va GY87
constexpr int ENC=34;
constexpr int SDA_PIN=21, SCL_PIN=22;
constexpr uint8_t MPU=0x68, HMC=0x1E;
// Sieu am: Truoc - Sau - Trai - Phai
// Kiem tra lai vi tri lap thuc te
const int TRIG[4]={17,13,18,4};
const int ECHO[4]={5,35,19,16};
// MANUAL
constexpr int MANUAL_PWM=200;
constexpr int MANUAL_TURN=215;
// AUTO CAMERA
constexpr int BASE_PWM=180;
constexpr int FORK_PWM=155;
constexpr int CURVE_PWM=150;
constexpr int END_PWM=145;
// LEARN
constexpr int TEACH_PWM=BASE_PWM;
constexpr int TEACH_TURN=MANUAL_TURN;
// Dong co
constexpr int AUTO_MAX=210;
constexpr int MIN_DRIVE_PWM=135;
constexpr int INNER_STOP_PWM=65;
constexpr int LEFT_TRIM=11;
constexpr int AUTO_PIVOT_PWM=165;
constexpr int AUTO_PIVOT_REVERSE=135;
// Tang giam toc
constexpr int MANUAL_RAMP=25;
constexpr int AUTO_RAMP=15;
constexpr int PWM_DOWN=35;
// PID camera
constexpr float KP=100;
constexpr float KI=5;
constexpr float KD=4;
constexpr float K_CURVE=45;
constexpr float K_GYRO=0.20f;
constexpr float K_HEADING=0.40f;
constexpr float GYRO_SIGN=1;
constexpr float I_LIMIT=12;
// Encoder
constexpr float COUNTS_PER_REV=0;
constexpr float TARGET_RPM=65;
constexpr float KP_SPEED=0.45f;
constexpr float KI_SPEED=0.50f;
// Khoang cach dung
constexpr int STOP_CM=5;
constexpr int RESUME_CM=8;
constexpr int SLOW_CM=20;
constexpr int APPROACH_PWM=145;
// false: camera chi canh bao va giam toc, sieu am quyet dinh dung 5 cm.
// true: camera co the yeu cau dung som hon 5 cm.
constexpr bool CAMERA_CAN_STOP=false;
constexpr uint32_t RESUME_DELAY_MS=1000;
constexpr uint32_t PAUSE_MAX_MS=120000;
constexpr uint32_t PAUSE_SETTLE_MS=400;
constexpr uint32_t PAUSE_COAST_TICKS=4, PAUSE_MOVE_TICKS=2;
constexpr float PAUSE_COAST_YAW=12.0f, PAUSE_MOVE_YAW=8.0f;
// Bo nho hoc sa ban
constexpr int MAX_STEPS=192;
constexpr uint32_t LEARN_STEP_PULSES=4;
constexpr uint32_t MIN_ROUTE_PULSES=8;
constexpr float TEACH_TURN_DEG=20.0f;
constexpr uint32_t TURN_JOIN_MS=1500;
constexpr uint32_t TURN_MIN_PULSES=2;
// Timeout
constexpr uint32_t CAM_TIMEOUT=200;
constexpr uint32_t SYNC_TIMEOUT=2500;
constexpr uint32_t LOST_TIMEOUT=1300;
constexpr uint32_t TEACH_LINK_TIMEOUT=2500;
constexpr uint32_t NETWORK_TIMEOUT=600;
constexpr uint32_t MANUAL_TIMEOUT=30000;
constexpr uint32_t STALL_TIMEOUT=1500;
constexpr uint32_t SONAR_INTERVAL=60;
constexpr uint32_t ECHO_TIMEOUT_US=25000;
// Flash
constexpr uint32_t NO_FORK=0xFFFFFFFFUL;
constexpr uint32_t MAP_MAGIC=0x41475638;
constexpr uint16_t MAP_VERSION=1;

// ======================================================
// 2. GIAO THUC ESP-NOW
// TUONG THICH ESP32-CAM V8

// ======================================================
// Nhan ca CAM V8 cu va CAM co ObstacleVision.h V8.4.
constexpr uint32_t VMAGIC_LEGACY=0x4C494E38;
constexpr uint32_t VMAGIC=0x4C494E39;
constexpr uint8_t FLAG_OBSTACLE=0x40;
constexpr uint32_t RMAGIC=0x52544538;
constexpr uint8_t FLAG_NEAR=1;
constexpr uint8_t FLAG_COMMIT=2;
constexpr uint8_t FLAG_LEFT=4;
constexpr uint8_t FLAG_RIGHT=8;
constexpr uint8_t FLAG_READY=16;
constexpr uint8_t FLAG_TARGET=32;
constexpr uint8_t FLAG_INVALID_LINE=128;
struct __attribute__((packed)) Vision {
  uint32_t magic,sequence,session;
  int16_t errorMilli,curveMilli;
  uint8_t detected,confidence,widthPx;
  uint8_t flags,zone,mode;
};
struct __attribute__((packed)) Command {
  uint32_t magic,sequence,session;
  uint8_t zone,mode,allowBranch;
};
static_assert(sizeof(Vision)==22,"Vision size");
static_assert(sizeof(Command)==15,"Command size");

// ======================================================
// 3. DU LIEU LO TRINH
// GIU NGUYEN FLASH V8 - V8.2
// ======================================================
struct __attribute__((packed)) Step {
  uint32_t tick;
  int16_t yaw10,error,curve;
  int8_t steer;
  uint8_t flags;
};
struct __attribute__((packed)) Route {
  uint32_t magic;
  uint16_t version,count;
  uint8_t zone;
  uint32_t total,forkTick;
  int16_t endYaw;
  Step steps[MAX_STEPS];
  uint32_t hash;
};
static_assert(sizeof(Step)==12,"Step size");
static_assert(sizeof(Route)==2327,"Route size");

// ======================================================
// 4. CAC CHE DO HOAT DONG
// ======================================================
enum Mode:uint8_t {
  IDLE=0,
  MANUAL=1,
  AUTO=2,       // AUTO CAMERA
  LEARN=3,
  AUTO_SAVE=4,  // AUTO BANG BANG SAVE
  SAVING=5
};
enum EventKind:uint8_t {
  EV_MANUAL=1,
  EV_ZONE,
  EV_AUTO,
  EV_LEARN,
  EV_SAVE,
  EV_DELETE,
  EV_AUTO_SAVE
};
struct Event {
  uint8_t kind,value;
  uint32_t epoch,stopSeq;
};
struct Link {
  bool online=false;
  bool stop=false;
  bool fault=false;
  uint32_t epoch=0;
  uint32_t beat=0;
  uint32_t stopSeq=0;
};
struct Motor {
  int a,b,ch,dir,pwm;
};
struct Sonar {
  int cm=-1;
  uint32_t at=0;
  uint8_t misses=0;
  bool valid=false;
};
struct IMU {
  float yaw=0;
  float gyro=0;
  float pitch=0;
  float roll=0;
  float heading=0;
  bool valid=false;
  bool compass=false;
  uint32_t at=0;
};
struct Cam {
  Vision p;
  uint32_t at,gap,count;
};
struct UI {
  uint32_t epoch,session,ticks,pulseRate;
  uint8_t zone,mode,wireMode,status;
  bool allowBranch,saved,emergency;
  uint16_t step;
  int pwmL,pwmR;
  float rpm;
};

// ======================================================
// 5. BIEN TOAN CUC
// ======================================================
portMUX_TYPE mux=portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE encMux=portMUX_INITIALIZER_UNLOCKED;
portMUX_TYPE echoMux=portMUX_INITIALIZER_UNLOCKED;
QueueHandle_t events=nullptr;
Preferences prefs;
Route maps[3]={};
Route draft={};
Route verifyMap={};
bool flashOK=false;
Link linkState;
UI ui={};
Cam cam={};
IMU imu;
Sonar sonar[4];
Motor motorR={IN1,IN2,0,0,0};
Motor motorL={IN3,IN4,1,0,0};
Mode mode=IDLE;
uint8_t zone=0;
uint8_t statusCode=0;
uint8_t manual=0;
uint8_t saveError=0;
bool emergency=false;
bool allowBranch=false;
bool teachReady=false;
bool autoReady=false;
bool committed=false;
bool movingStarted=false;
bool lineWarning=false;
// AUTO tam dung: giu session, encoder, yaw va moc bang SAVE.
bool obstaclePaused=false, pauseSettled=false, clearCounting=false;
bool safetyCameraSeen=false, cameraWarning=false;
uint8_t pauseMask=1, lastAutoMask=1;
uint32_t pauseAt=0, clearAt=0, pauseTicks=0, safetySyncAt=0;
float pauseYaw=0;
uint32_t session=0;
uint32_t seenEpoch=0;
uint32_t seenStopSeq=0;
uint32_t runAt=0;
uint32_t commandAt=0;
uint32_t saveAt=0;
uint32_t startTicks=0;
uint32_t teachLinkBadAt=0;
uint32_t badAt=0;
uint32_t goodSeq=0;
float startYaw=0;
uint16_t cursor=0;
int goodFrames=0;
// Khoang cach lay mau
uint32_t sampleStride=LEARN_STEP_PULSES;
// Moc re da hoc
uint32_t cameraFork=NO_FORK;
uint32_t manualFork=NO_FORK;
uint32_t turnTick=NO_FORK;
uint32_t turnLastAt=0;
float turnYaw=0;
// Encoder
volatile uint32_t encoderTicks=0;
uint32_t stallAt=0;
uint32_t stallTicks=0;
uint32_t rpmAt=0;
uint32_t rpmTicks=0;
uint32_t pulseRate=0;
float rpm=0;
float rpmDt=0;
float speedI=0;
float speedCorrection=0;
bool rpmFresh=false;
// PID
float lineI=0;
float lineD=0;
float prevError=0;
uint32_t pidAt=0;
uint32_t pidSeq=0;
bool pidReady=false;
// GY87
bool imuOK=false;
bool compassOK=false;
float gyroBias=0;
// ESP-NOW
uint8_t camMAC[6]={};
bool cameraKnown=false;
bool radioOK=false;
bool txPending=false;
uint32_t txPendingAt=0;
// Phan hoi nut Blynk
bool saveButtonRefresh=false;
uint8_t autoButtonRefresh=0;
uint32_t autoButtonAt=0;
uint32_t saveButtonAt=0;
// Sieu am
volatile int activeSonar=-1;
volatile uint32_t echoRise=0;
volatile uint32_t echoWidth=0;
volatile bool echoHighSeen=false;
volatile bool echoDone=false;

// ======================================================
// 6. SNAPSHOT DU LIEU
// ======================================================
Link getLink() {
  portENTER_CRITICAL(&mux);
  Link x=linkState;
  portEXIT_CRITICAL(&mux);
  return x;
}
Cam getCam() {
  portENTER_CRITICAL(&mux);
  Cam x=cam;
  portEXIT_CRITICAL(&mux);
  return x;
}
IMU getIMU() {
  portENTER_CRITICAL(&mux);
  IMU x=imu;
  portEXIT_CRITICAL(&mux);
  return x;
}
UI getUI() {
  portENTER_CRITICAL(&mux);
  UI x=ui;
  portEXIT_CRITICAL(&mux);
  return x;
}
bool networkGood() {
  Link l=getLink();
  return
    l.online &&
    !l.stop &&
    !l.fault &&
    millis()-l.beat<=NETWORK_TIMEOUT &&
    WiFi.status()==WL_CONNECTED;
}
bool motionAllowed() {
  Link l=getLink();
  return
    networkGood() &&
    l.epoch==seenEpoch &&
    l.stopSeq==seenStopSeq &&
    !emergency;
}

// ======================================================
// 7. ENCODER
// ======================================================
void IRAM_ATTR encoderISR() {
  portENTER_CRITICAL_ISR(&encMux);
  encoderTicks++;
  portEXIT_CRITICAL_ISR(&encMux);
}
uint32_t readTicks() {
  portENTER_CRITICAL(&encMux);
  uint32_t n=encoderTicks;
  portEXIT_CRITICAL(&encMux);
  return n;
}
uint32_t progressTicks() {
  return readTicks()-startTicks;
}
void updateRPM() {
  rpmFresh=false;
  uint32_t now=millis();
  uint32_t dt=now-rpmAt;
  if(dt<150)
    return;
  uint32_t n=readTicks();
  pulseRate=n-rpmTicks;
  rpmDt=dt*0.001f;
  if(COUNTS_PER_REV>0) {
    float m=
      60000.0f*pulseRate/
      (dt*COUNTS_PER_REV);
    rpm+=0.5f*(m-rpm);
  }
  rpmAt=now;
  rpmTicks=n;
  rpmFresh=true;
}

// ======================================================
// 8. KIEM TRA CAM BIEN
// ======================================================
bool imuFresh(const IMU& d) {
  return
    d.valid &&
    millis()-d.at<=100;
}
float relativeYaw(const IMU& d) {
  return d.yaw-startYaw;
}
float wrapAngle(float a) {
  while(a>180)
    a-=360;
  while(a< -180)
    a+=360;
  return a;
}
bool cameraFresh(
  const Cam& v,
  uint8_t wanted
) {
  return
    v.count &&
    millis()-v.at<=CAM_TIMEOUT &&
    v.p.session==session &&
    v.p.zone==zone &&
    v.p.mode==wanted &&
    (v.p.flags&FLAG_READY);
}
bool seesLine(const Cam& v) {
  return
    v.p.detected &&
    v.p.confidence>0;
}

// ======================================================
// 9. BO NHO FLASH
// ======================================================
const char* mapKey(uint8_t z) {
  return z==1?"routeA":
         z==2?"routeB":
              "routeC";
}
uint32_t routeHash(const Route& r) {
  const uint8_t* b=
    reinterpret_cast<const uint8_t*>(&r);
  uint32_t h=2166136261UL;
  for(size_t i=0;i<offsetof(Route,hash);i++) {
    h^=b[i];
    h*=16777619UL;
  }
  return h;
}
bool validRoute(
  const Route& r,
  uint8_t z
) {
  if(
    z<1 ||
    z>3 ||
    r.magic!=MAP_MAGIC ||
    r.version!=MAP_VERSION ||
    r.zone!=z ||
    r.count<3 ||
    r.count>MAX_STEPS ||
    r.total<MIN_ROUTE_PULSES ||
    r.hash!=routeHash(r)
  ) {
    return false;
  }
  if(
    r.steps[0].tick!=0 ||
    r.steps[r.count-1].tick!=r.total
  ) {
    return false;
  }
  for(int i=1;i<r.count;i++) {
    if(r.steps[i].tick<=r.steps[i-1].tick)
      return false;
  }
  if(
    z!=2 &&
    (
      r.forkTick==NO_FORK ||
      r.forkTick>=r.total
    )
  ) {
    return false;
  }
  return true;
}
bool hasMap(uint8_t z) {
  return
    z>=1 &&
    z<=3 &&
    maps[z-1].magic==MAP_MAGIC &&
    maps[z-1].count>=3;
}
bool readMap(
  uint8_t z,
  Route& r
) {
  memset(&r,0,sizeof(r));
  if(
    !flashOK ||
    prefs.getBytesLength(mapKey(z))!=sizeof(r)
  ) {
    return false;
  }
  if(
    prefs.getBytes(mapKey(z),&r,sizeof(r))!=sizeof(r) ||
    !validRoute(r,z)
  ) {
    memset(&r,0,sizeof(r));
    return false;
  }
  return true;
}
void loadMaps() {
  flashOK=prefs.begin("agv_v8",false);
  for(uint8_t z=1;z<=3;z++) {
    bool ok=readMap(z,maps[z-1]);
    Serial.printf(
      "[MAP] %c: %s | %u steps\n",
      'A'+z-1,
      ok?"SAVED":"EMPTY",
      unsigned(maps[z-1].count)
    );
  }
}
bool writeMap() {
  if(
    !flashOK ||
    !validRoute(draft,zone)
  ) {
    return false;
  }
  size_t n=prefs.putBytes(
    mapKey(zone),
    &draft,
    sizeof(draft)
  );
  // Doc lai Flash de xac nhan
  bool ok=
    n==sizeof(draft) &&
    readMap(zone,verifyMap) &&
    memcmp(
      &draft,
      &verifyMap,
      sizeof(draft)
    )==0;
  readMap(zone,maps[zone-1]);
  return ok;
}

// ======================================================
// 10. DIEU KHIEN DONG CO
// ======================================================
int signOf(int x) {
  return (x>0)-(x<0);
}
void wheel(
  Motor& m,
  int value,
  bool automatic
) {
  int dir=signOf(value);
  int target=constrain(abs(value),0,255);
  // Dung dong co
  if(!dir || !target) {
    ledcWrite(m.ch,0);
    digitalWrite(m.a,LOW);
    digitalWrite(m.b,LOW);
    m.dir=m.pwm=0;
    return;
  }
  // Giam toc truoc khi dao chieu
  if(m.dir && m.dir!=dir) {
    m.pwm=max(0,m.pwm-PWM_DOWN);
    ledcWrite(m.ch,m.pwm);
    if(!m.pwm) {
      digitalWrite(m.a,LOW);
      digitalWrite(m.b,LOW);
      m.dir=0;
    }
    return;
  }
  digitalWrite(m.a,dir<0);
  digitalWrite(m.b,dir>0);
  m.dir=dir;
  int ramp=
    automatic?AUTO_RAMP:MANUAL_RAMP;
  m.pwm=
    m.pwm<target
    ?min(target,m.pwm+ramp)
    :max(target,m.pwm-PWM_DOWN);
  ledcWrite(m.ch,m.pwm);
}
void resetPID() {
  lineI=lineD=prevError=0;
  pidAt=pidSeq=0;
  pidReady=false;
  speedI=speedCorrection=0;
}
void stopMotors() {
  wheel(motorR,0,false);
  wheel(motorL,0,false);
  stallAt=0;
  resetPID();
}
void cancelRun(uint8_t code) {
  stopMotors();
  mode=IDLE;
  manual=0;
  allowBranch=false;
  teachReady=false;
  autoReady=false;
  committed=false;
  lineWarning=false;
  teachLinkBadAt=0;
  badAt=0;
  goodFrames=0;
  saveError=0;
  statusCode=emergency?7:code;
  obstaclePaused=pauseSettled=clearCounting=safetyCameraSeen=false;
  cameraWarning=false;
  pauseAt=clearAt=0;
  lastAutoMask=pauseMask=1;
}

// ======================================================
// 11. KIEM TRA VAT CAN

// ======================================================
// Return 30..33: obstacle in relevant direction; 35: uncertain sonar.
// Confirm resume only from a new valid echo (no missed measurement).
int obstacleStatus(uint8_t mask, int threshold=STOP_CM, bool strict=false) {
  Sonar s[4];
  portENTER_CRITICAL(&mux);
  memcpy(s,sonar,sizeof(s));
  portEXIT_CRITICAL(&mux);
  uint32_t now=millis();
  bool invalid=false;
  for(int i=0;i<4;i++) {
    if(!(mask&(1U<<i))) continue;
    bool fresh=s[i].valid && now-s[i].at<=(i==0?300U:800U);
    if(fresh && s[i].cm<=threshold) return 30+i;
    if(!fresh || s[i].misses>=(strict?1:(i==0?3:2))) invalid=true;
  }
  return invalid?35:0;
}
bool imageObstacle(const Cam& v) {
  return cameraFresh(v,2) && v.p.magic==VMAGIC && (v.p.flags&FLAG_OBSTACLE);
}
void beginObstaclePause(uint8_t mask,uint8_t reason) {
  stopMotors();
  if(!obstaclePaused) {
    IMU d=getIMU();
    if(!imuFresh(d)){cancelRun(48);return;}
    obstaclePaused=true;
    pauseSettled=clearCounting=false;
    pauseAt=millis();
    pauseTicks=readTicks();
    pauseYaw=d.yaw;
    pauseMask=mask|1U;
    Serial.printf("[PAUSE] code=%u mask=%u ENC=%lu\n",unsigned(reason),unsigned(pauseMask),(unsigned long)pauseTicks);
  } else pauseMask|=mask;
  statusCode=reason;
}
bool drive(int right,int left,bool automatic) {
  if(!motionAllowed()){cancelRun(5);return false;}
  if(!right&&!left){stopMotors();return false;}
  uint8_t mask=15;
  if(right>=0 && left>=0) {
    mask=1;
    if(right>left+15) mask|=4;
    if(left>right+15) mask|=8;
  } else if(right<=0 && left<=0) {
    mask=2;
    if(abs(right-left)>15) mask|=12;
  }
  if((motorR.dir && signOf(right) && motorR.dir!=signOf(right)) ||
     (motorL.dir && signOf(left) && motorL.dir!=signOf(left))) mask=15;
  int block=obstacleStatus(mask);
  bool autoMode=mode==AUTO||mode==AUTO_SAVE;
  if(autoMode) {
    lastAutoMask=mask;
    Cam v=getCam();
    if(!cameraFresh(v,2)){cancelRun(3);return false;}
    bool warn=imageObstacle(v);
    if(block || (CAMERA_CAN_STOP && warn)) {
      beginObstaclePause(mask,block?uint8_t(block):56);
      return false;
    }
    // Giam PWM khi tien gan vat can, khong giam luc quay tai cho.
    // Giu ty le hai banh de khong thay doi huong qua lon.
    int near=obstacleStatus(mask,SLOW_CM);
    if(right>0 && left>0 && (warn || (near>=30 && near<=33))) {
      int top=max(right,left);
      if(top>APPROACH_PWM) {
        right=int(lroundf(float(right)*APPROACH_PWM/top));
        left=int(lroundf(float(left)*APPROACH_PWM/top));
        // Khong ep mot banh dang chay xuong duoi nguong dong co.
        if(right>=INNER_STOP_PWM && right<MIN_DRIVE_PWM) right=MIN_DRIVE_PWM;
        if(left>=INNER_STOP_PWM && left<MIN_DRIVE_PWM) left=MIN_DRIVE_PWM;
      }
    }
  } else if(block) {
    // MANUAL/LEARN: khong tu chay lai sau khi gap vat can.
    stopMotors();
    if(block==35 && !movingStarted && millis()-commandAt<1200) statusCode=36;
    else cancelRun(block);
    return false;
  }
  if(!motionAllowed()){cancelRun(5);return false;}
  if(right>=0 && left>0) left+=LEFT_TRIM;
  int limit=automatic?(mode==AUTO_SAVE?TEACH_TURN:AUTO_MAX):255;
  wheel(motorR,constrain(right,-limit,limit),automatic);
  wheel(motorL,constrain(left,-limit,limit),automatic);
  movingStarted=true;
  statusCode=mode==LEARN?40:mode==AUTO?1:mode==AUTO_SAVE?53:4;
  return true;
}

// ======================================================
// 12. BAO VE ENCODER
// ======================================================
bool encoderStalled() {
  if(motorR.pwm<MIN_DRIVE_PWM) {
    stallAt=0;
    return false;
  }
  uint32_t n=readTicks();
  uint32_t now=millis();
  if(!stallAt || n!=stallTicks) {
    stallAt=now;
    stallTicks=n;
  }
  return now-stallAt>=STALL_TIMEOUT;
}
int compensate(int x) {
  x=constrain(x,0,AUTO_MAX);
  return x<=INNER_STOP_PWM
    ?0
    :max(x,MIN_DRIVE_PWM);
}
int speedPI(int feed) {
  if(
    COUNTS_PER_REV<=0 ||
    feed<MIN_DRIVE_PWM
  ) {
    speedI=speedCorrection=0;
    return feed;
  }
  if(rpmFresh) {
    float e=
      TARGET_RPM*feed/BASE_PWM-rpm;
    speedI=constrain(
      speedI+KI_SPEED*e*rpmDt,
      -20.0f,
      20.0f
    );
    speedCorrection=constrain(
      KP_SPEED*e+speedI,
      -25.0f,
      25.0f
    );
  }
  return constrain(
    int(lroundf(feed+speedCorrection)),
    0,
    AUTO_MAX
  );
}

// ======================================================
// 13. SIEU AM
// ======================================================
void IRAM_ATTR echoISR(void* arg) {
  int i=int(
    reinterpret_cast<intptr_t>(arg)
  );
  portENTER_CRITICAL_ISR(&echoMux);
  if(activeSonar==i && !echoDone) {
    uint32_t now=micros();
    if(digitalRead(ECHO[i])) {
      echoRise=now;
      echoHighSeen=true;
    }
    else if(echoHighSeen) {
      echoWidth=now-echoRise;
      echoDone=true;
    }
  }
  portEXIT_CRITICAL_ISR(&echoMux);
}
void sonarTask(void*) {
  const int order[]={0,1,0,2,0,3};
  int k=0;
  for(;;) {
    uint32_t started=millis();
    int i=order[k];
    k=(k+1)%6;
    portENTER_CRITICAL(&echoMux);
    activeSonar=i;
    echoRise=echoWidth=0;
    echoHighSeen=echoDone=false;
    portEXIT_CRITICAL(&echoMux);
    digitalWrite(TRIG[i],LOW);
    delayMicroseconds(3);
    digitalWrite(TRIG[i],HIGH);
    delayMicroseconds(10);
    digitalWrite(TRIG[i],LOW);
    uint32_t us=micros();
    while(micros()-us<ECHO_TIMEOUT_US) {
      portENTER_CRITICAL(&echoMux);
      bool done=echoDone;
      portEXIT_CRITICAL(&echoMux);
      if(done)
        break;
      vTaskDelay(1);
    }
    portENTER_CRITICAL(&echoMux);
    bool done=echoDone;
    uint32_t width=echoWidth;
    activeSonar=-1;
    portEXIT_CRITICAL(&echoMux);
    portENTER_CRITICAL(&mux);
    if(
      done &&
      width &&
      width<=ECHO_TIMEOUT_US
    ) {
      sonar[i].cm=max(1,int(width/58));
      sonar[i].at=millis();
      sonar[i].valid=true;
      sonar[i].misses=0;
    }
    else if(sonar[i].misses<255) {
      sonar[i].misses++;
    }
    portEXIT_CRITICAL(&mux);
    uint32_t dt=millis()-started;
    TickType_t wait=
      dt<SONAR_INTERVAL
      ?pdMS_TO_TICKS(SONAR_INTERVAL-dt)
      :1;
    vTaskDelay(wait?wait:1);
  }
}

// ======================================================
// 14. GY87 - I2C
// ======================================================
bool writeReg(
  uint8_t a,
  uint8_t r,
  uint8_t v
) {
  Wire.beginTransmission(a);
  Wire.write(r);
  Wire.write(v);
  return Wire.endTransmission()==0;
}
bool readRegs(
  uint8_t a,
  uint8_t r,
  uint8_t* b,
  uint8_t n
) {
  Wire.beginTransmission(a);
  Wire.write(r);
  if(Wire.endTransmission(false)!=0)
    return false;
  if(Wire.requestFrom(a,n)!=n)
    return false;
  for(int i=0;i<n;i++)
    b[i]=Wire.read();
  return true;
}
int16_t wordS(const uint8_t* b) {
  return int16_t(
    (uint16_t(b[0])<<8)|b[1]
  );
}

// ======================================================
// 15. KHOI TAO MPU6050 - HMC5883L
// ======================================================
void initIMU() {
  Wire.begin(SDA_PIN,SCL_PIN);
  Wire.setClock(100000);
  Wire.setTimeOut(5);
  if(
    !writeReg(MPU,0x6B,1) ||
    !writeReg(MPU,0x1A,3) ||
    !writeReg(MPU,0x1B,0) ||
    !writeReg(MPU,0x1C,0)
  ) {
    Serial.println("[MPU] ERROR");
    return;
  }
  delay(150);
  Serial.println("[MPU] Giu xe dung yen");
  int32_t sum=0;
  int good=0;
  for(int i=0;i<250;i++) {
    uint8_t b[2];
    if(readRegs(MPU,0x47,b,2)) {
      sum+=wordS(b);
      good++;
    }
    delay(5);
  }
  imuOK=good>=200;
  if(imuOK)
    gyroBias=float(sum)/good;
  // I2C bypass
  writeReg(MPU,0x6A,0);
  writeReg(MPU,0x37,2);
  uint8_t id[3];
  if(
    readRegs(HMC,0x0A,id,3) &&
    memcmp(id,"H43",3)==0
  ) {
    compassOK=
      writeReg(HMC,0,0x70) &&
      writeReg(HMC,1,0x20) &&
      writeReg(HMC,2,0);
  }
  Serial.printf(
    "[MPU] %s | [HMC] %s\n",
    imuOK?"OK":"ERROR",
    compassOK?"OK":"NOT FOUND"
  );
}

// ======================================================
// 16. TASK DOC GY87
// ======================================================
void imuTask(void*) {
  IMU d;
  uint32_t last=millis();
  uint32_t magAt=0;
  for(;;) {
    uint32_t now=millis();
    float dt=constrain(
      (now-last)*0.001f,
      0.005f,
      0.10f
    );
    last=now;
    uint8_t b[14];
    d.valid=
      imuOK &&
      readRegs(MPU,0x3B,b,14);
    if(d.valid) {
      float ax=wordS(b);
      float ay=wordS(b+2);
      float az=wordS(b+4);
      float g=
        GYRO_SIGN*
        (wordS(b+12)-gyroBias)/131.0f;
      d.gyro+=0.25f*(g-d.gyro);
      d.yaw+=d.gyro*dt;
      d.pitch+=0.1f*(
        atan2f(
          -ax,
          sqrtf(ay*ay+az*az)
        )*RAD_TO_DEG-d.pitch
      );
      d.roll+=0.1f*(
        atan2f(ay,az)*RAD_TO_DEG-d.roll
      );
    } else {
      d.gyro=0;
    }
    if(compassOK && now-magAt>=250) {
      magAt=now;
      uint8_t h[6];
      d.compass=readRegs(HMC,3,h,6);
      if(d.compass) {
        int16_t x=wordS(h);
        int16_t y=wordS(h+4);
        d.compass=x!=-4096 && y!=-4096;
        if(d.compass) {
          d.heading=
            atan2f(
              float(y),
              float(x)
            )*RAD_TO_DEG;
          if(d.heading<0)
            d.heading+=360;
        }
      }
    }
    d.at=millis();
    portENTER_CRITICAL(&mux);
    imu=d;
    portEXIT_CRITICAL(&mux);
    vTaskDelay(pdMS_TO_TICKS(20));
  }
}

// ======================================================
// 17. ESP-NOW NHAN CAMERA
// ======================================================
void onVision(
  const uint8_t* mac,
  const uint8_t* bytes,
  int len
) {
  if(len!=int(sizeof(Vision)))
    return;
  Vision p;
  memcpy(&p,bytes,sizeof(p));
  if(
    (p.magic!=VMAGIC && p.magic!=VMAGIC_LEGACY) ||
    p.zone>3 ||
    p.mode>2 ||
    p.detected>1 ||
    p.confidence>99 ||
    p.widthPx>160 ||
    abs(int(p.errorMilli))>1000 ||
    abs(int(p.curveMilli))>1000
  ) {
    return;
  }
  portENTER_CRITICAL(&mux);
  uint32_t now=millis();
  if(!cameraKnown) {
    memcpy(camMAC,mac,6);
    cameraKnown=true;
  }
  if(memcmp(camMAC,mac,6)==0) {
    bool same=
      cam.count &&
      p.session==cam.p.session &&
      p.mode==cam.p.mode;
    if(
      !same ||
      int32_t(p.sequence-cam.p.sequence)>0 ||
      now-cam.at>500
    ) {
      cam.gap=
        cam.count?now-cam.at:0;
      cam.p=p;
      cam.at=now;
      cam.count++;
    }
  }
  portEXIT_CRITICAL(&mux);
}
void onSent(
  const uint8_t*,
  esp_now_send_status_t
) {
  portENTER_CRITICAL(&mux);
  txPending=false;
  portEXIT_CRITICAL(&mux);
}

// ======================================================
// 18. ESP-NOW GUI LENH
// ======================================================
void radioLoop() {
  static uint32_t initAt=0;
  static uint32_t txAt=0;
  static uint32_t seq=0;
  uint32_t now=millis();
  if(WiFi.status()!=WL_CONNECTED)
    return;
  portENTER_CRITICAL(&mux);
  bool stuck=
    radioOK &&
    txPending &&
    millis()-txPendingAt>1000;
  portEXIT_CRITICAL(&mux);
  if(stuck) {
    esp_now_deinit();
    radioOK=false;
    portENTER_CRITICAL(&mux);
    txPending=false;
    portEXIT_CRITICAL(&mux);
    initAt=now;
  }
  if(!radioOK && now-initAt>=1000) {
    initAt=now;
    if(esp_now_init()==ESP_OK) {
      radioOK=
        esp_now_register_recv_cb(onVision)==ESP_OK &&
        esp_now_register_send_cb(onSent)==ESP_OK;
      if(!radioOK)
        esp_now_deinit();
      else
        Serial.println("[ESP-NOW] OK");
    }
  }
  if(!radioOK || now-txAt<40)
    return;
  uint8_t mac[6];
  portENTER_CRITICAL(&mux);
  bool known=cameraKnown;
  bool busy=txPending;
  memcpy(mac,camMAC,6);
  portEXIT_CRITICAL(&mux);
  if(!known || busy)
    return;
  if(!esp_now_is_peer_exist(mac)) {
    esp_now_peer_info_t p={};
    memcpy(p.peer_addr,mac,6);
    p.channel=0;
    p.ifidx=WIFI_IF_STA;
    p.encrypt=false;
    if(esp_now_add_peer(&p)!=ESP_OK)
      return;
  }
  UI u=getUI();
  Link l=getLink();
  bool allowed=
    networkGood() &&
    u.epoch==l.epoch &&
    !u.emergency;
  Command c={
    RMAGIC,
    ++seq,
    u.session,
    u.zone,
    uint8_t(allowed?u.wireMode:0),
    uint8_t(allowed&&u.allowBranch)
  };
  txAt=now;
  portENTER_CRITICAL(&mux);
  txPending=true;
  txPendingAt=millis();
  portEXIT_CRITICAL(&mux);
  if(
    esp_now_send(
      mac,
      reinterpret_cast<const uint8_t*>(&c),
      sizeof(c)
    )!=ESP_OK
  ) {
    portENTER_CRITICAL(&mux);
    txPending=false;
    portEXIT_CRITICAL(&mux);
  }
}

// ======================================================
// 19. TU GIAM MAT DO BANG HOC
// ======================================================
void compactDraft() {
  // Giu moc HOME va moc moi nhat
  // Bo xen ke cac moc giua
  int old=draft.count;
  int w=1;
  for(int i=2;i<old-1;i+=2)
    draft.steps[w++]=draft.steps[i];
  draft.steps[w++]=draft.steps[old-1];
  draft.count=w;
  if(sampleStride<0x40000000UL)
    sampleStride*=2;
  Serial.printf(
    "[LEARN] Giam mat do: %u moc, stride=%lu\n",
    unsigned(draft.count),
    (unsigned long)sampleStride
  );
}

// ======================================================
// 20. GHI MOC LO TRINH
// ======================================================
bool recordStep(
  const Cam& v,
  const IMU& d,
  bool finalStep
) {
  uint32_t n=progressTicks();
  float y=relativeYaw(d)*10.0f;
  if(!isfinite(y) || fabsf(y)>32000)
    return false;
  if(
    draft.count &&
    !finalStep &&
    n-draft.steps[draft.count-1].tick<sampleStride
  ) {
    return true;
  }
  Step p={};
  p.tick=n;
  p.yaw10=int16_t(lroundf(y));
  p.flags=uint8_t(v.p.flags & ~FLAG_OBSTACLE);
  // Camera mat vach van ghi encoder va yaw
  if(seesLine(v)) {
    p.error=v.p.errorMilli;
    p.curve=v.p.curveMilli;
  } else {
    p.flags|=FLAG_INVALID_LINE;
  }
  // Ghi lai huong dieu khien
  p.steer=int8_t(
    constrain(
      (
        motorL.dir*motorL.pwm-
        motorR.dir*motorR.pwm
      )/4,
      -127,
      127
    )
  );
  // Cap nhat moc tai cung vi tri
  if(
    draft.count &&
    draft.steps[draft.count-1].tick==n
  ) {
    if(finalStep) {
      if(!motorR.pwm && !motorL.pwm)
        p.steer=draft.steps[draft.count-1].steer;
      draft.steps[draft.count-1]=p;
    }
    return true;
  }
  // Bo nho day thi tu giam mat do
  if(draft.count>=MAX_STEPS)
    compactDraft();
  draft.steps[draft.count++]=p;
  return true;
}

// ======================================================
// 21. BAT DAU LEARN
// ======================================================
void startLearning() {
  if(mode!=IDLE || emergency)
    return;
  if(zone<1 || zone>3) {
    statusCode=20;
    return;
  }
  if(!flashOK) {
    statusCode=45;
    return;
  }
  IMU d=getIMU();
  if(!imuFresh(d)) {
    statusCode=48;
    return;
  }
  stopMotors();
  memset(&draft,0,sizeof(draft));
  draft.magic=MAP_MAGIC;
  draft.version=MAP_VERSION;
  draft.zone=zone;
  draft.forkTick=NO_FORK;
  cameraFork=NO_FORK;
  manualFork=NO_FORK;
  turnTick=NO_FORK;
  turnLastAt=0;
  sampleStride=LEARN_STEP_PULSES;
  if(++session==0)
    ++session;
  startTicks=readTicks();
  startYaw=d.yaw;
  runAt=commandAt=millis();
  manual=0;
  cursor=0;
  saveError=0;
  teachReady=false;
  committed=false;
  movingStarted=false;
  lineWarning=false;
  teachLinkBadAt=0;
  allowBranch=zone!=2;
  mode=LEARN;
  statusCode=40;
  Serial.printf(
    "[LEARN] Kho %c - Cho camera dong bo\n",
    'A'+zone-1
  );
}

// ======================================================
// 22. MANUAL VA LEARN
// ======================================================
void manualDrive(bool teaching) {
  if(!manual) {
    stopMotors();
    if(teaching)
      statusCode=saveError?saveError:40;
    return;
  }
  if(millis()-commandAt>=MANUAL_TIMEOUT) {
    cancelRun(25);
    return;
  }
  int p=
    teaching?TEACH_PWM:MANUAL_PWM;
  int t=
    teaching?TEACH_TURN:MANUAL_TURN;
  switch(manual) {
    case 1:
      // Tien
      drive(p,p,false);
      break;
    case 2:
      // Lui
      if(teaching) {
        manual=0;
        stopMotors();
      } else {
        drive(-p,-p,false);
      }
      break;
    case 3:
      // Quay trai
      drive(t,-t,false);
      break;
    case 4:
      // Quay phai
      drive(-t,t,false);
      break;
  }
}

// ======================================================
// 23. HOC VI TRI RE KHO A/C
// ======================================================
void learnFork(
  const Cam& v,
  const IMU& d
) {
  if(zone==2)
    return;
  uint32_t now=millis();
  uint32_t n=progressTicks();
  float y=relativeYaw(d);
  // Nhan nhanh bang camera
  if(
    cameraFork==NO_FORK &&
    seesLine(v) &&
    (v.p.flags&FLAG_COMMIT)
  ) {
    cameraFork=n;
    Serial.printf(
      "[LEARN] CAM fork=%lu\n",
      (unsigned long)n
    );
  }
  if(manualFork!=NO_FORK)
    return;
  // A re trai, C re phai
  uint8_t expected=zone==1?3:4;
  if(manual==expected) {
    if(
      turnTick==NO_FORK ||
      now-turnLastAt>TURN_JOIN_MS
    ) {
      turnTick=n;
      turnYaw=y;
    }
    turnLastAt=now;
  }
  else if(
    manual>=3 ||
    now-turnLastAt>TURN_JOIN_MS
  ) {
    turnTick=NO_FORK;
    return;
  }
  // Xac nhan xe da quay that
  if(
    turnTick!=NO_FORK &&
    n-turnTick>=TURN_MIN_PULSES &&
    fabsf(y-turnYaw)>=TEACH_TURN_DEG
  ) {
    manualFork=turnTick;
    Serial.printf(
      "[LEARN] MANUAL fork=%lu YawDelta=%.1f\n",
      (unsigned long)manualFork,
      y-turnYaw
    );
  }
}

// ======================================================
// 24. LEARN LOOP
// ======================================================
void learnLoop() {
  Cam v=getCam();
  IMU d=getIMU();
  bool cameraOK=cameraFresh(v,1);
  bool gyroOK=imuFresh(d);
  bool lineOK=seesLine(v);
  // Dong bo truoc khi hoc
  if(!teachReady) {
    stopMotors();
    manual=0;
    if(
      cameraOK &&
      gyroOK &&
      lineOK &&
      v.p.confidence>=66
    ) {
      teachReady=true;
      startTicks=readTicks();
      startYaw=d.yaw;
      if(!recordStep(v,d,true)) {
        cancelRun(47);
        return;
      }
      Serial.println(
        "[LEARN] San sang lai xe"
      );
    }
    else if(millis()-runAt>=SYNC_TIMEOUT) {
      cancelRun(gyroOK?47:48);
    }
    return;
  }
  // Loi IMU
  if(!gyroOK) {
    cancelRun(48);
    Serial.println("[LEARN] Loi MPU6050");
    return;
  }
  // Mat ket noi camera
  if(!cameraOK) {
    stopMotors();
    manual=0;
    if(!teachLinkBadAt) {
      teachLinkBadAt=millis();
      Serial.println(
        "[LEARN] Mat CAM - tam dung"
      );
    }
    statusCode=3;
    if(
      millis()-teachLinkBadAt>=
      TEACH_LINK_TIMEOUT
    ) {
      cancelRun(3);
    }
    return;
  }
  // Ket noi lai camera
  if(teachLinkBadAt) {
    teachLinkBadAt=0;
    manual=0;
    turnTick=NO_FORK;
    Serial.println(
      "[LEARN] CAM OK - nhan lai nut"
    );
  }
  // Mat vach khi queo van cho hoc
  if(!lineOK && !lineWarning) {
    lineWarning=true;
    Serial.println(
      "[LEARN] Mat vach - van ghi encoder/yaw"
    );
  }
  if(lineOK && lineWarning) {
    lineWarning=false;
    Serial.println(
      "[LEARN] Da nhan lai vach"
    );
  }
  // Ghi vi tri re
  learnFork(v,d);
  // Ghi lo trinh
  if(!recordStep(v,d,false)) {
    cancelRun(47);
    return;
  }
  // Dieu khien bang tay
  manualDrive(true);
  // Bao ve dong co
  if(mode==LEARN && encoderStalled()) {
    cancelRun(23);
    Serial.println(
      "[LEARN] Encoder khong co xung"
    );
  }
}

// ======================================================
// 25. BAO LOI SAVE
// KHONG HUY LEARN
// ======================================================
void failSave(
  uint8_t code,
  const char* reason
) {
  stopMotors();
  manual=0;
  mode=LEARN;
  saveError=statusCode=code;
  Serial.printf(
    "[SAVE] FAIL %u: %s\n",
    unsigned(code),
    reason
  );
}

// ======================================================
// 26. YEU CAU SAVE
// ======================================================
void requestSave() {
  if(mode!=LEARN)
    return;
  if(
    !teachReady ||
    manual ||
    motorR.pwm ||
    motorL.pwm
  ) {
    failSave(
      51,
      "Tha nut va dung xe truoc"
    );
    return;
  }
  stopMotors();
  saveError=0;
  mode=SAVING;
  statusCode=41;
  saveAt=millis();
  Serial.println("[SAVE] Dang luu...");
}

// ======================================================
// 27. SAVE LOOP
// ======================================================
void saveLoop() {
  stopMotors();
  if(millis()-saveAt<800)
    return;
  Cam v=getCam();
  IMU d=getIMU();
  if(!cameraFresh(v,1)) {
    failSave(3,"Camera mat ket noi");
    return;
  }
  if(!imuFresh(d)) {
    failSave(48,"IMU khong hop le");
    return;
  }
  // Khong bat buoc thay vach tai dich
  if(!recordStep(v,d,true)) {
    failSave(47,"Moc cuoi khong hop le");
    return;
  }
  draft.total=
    draft.steps[draft.count-1].tick;
  draft.endYaw=
    draft.steps[draft.count-1].yaw10;
  if(
    draft.count<3 ||
    draft.total<MIN_ROUTE_PULSES
  ) {
    failSave(
      50,
      "Thieu moc hoac xung encoder"
    );
    return;
  }
  draft.forkTick=NO_FORK;
  if(zone!=2) {
    uint32_t tolerance=draft.total/12;
    if(tolerance<8)
      tolerance=8;
    // Uu tien moc quay thu cong
    if(manualFork!=NO_FORK) {
      draft.forkTick=manualFork;
      if(cameraFork!=NO_FORK) {
        uint32_t diff=
          cameraFork>manualFork
          ?cameraFork-manualFork
          :manualFork-cameraFork;
        if(diff<=tolerance)
          draft.forkTick=cameraFork;
      }
    }
    else if(cameraFork!=NO_FORK) {
      draft.forkTick=cameraFork;
    }
    if(
      draft.forkTick==NO_FORK ||
      draft.forkTick>=draft.total
    ) {
      failSave(
        49,
        "Chua co moc re A/C; can re dung huong >=20 do"
      );
      return;
    }
  }
  // Xoa du lieu thua
  for(int i=draft.count;i<MAX_STEPS;i++)
    draft.steps[i]=Step{};
  draft.hash=routeHash(draft);
  if(!validRoute(draft,zone)) {
    failSave(47,"Lo trinh khong hop le");
    return;
  }
  if(!motionAllowed()) {
    cancelRun(5);
    return;
  }
  if(!writeMap()) {
    failSave(45,"FLASH ERROR");
    return;
  }
  Serial.printf(
    "[SAVE] OK Kho %c | %u moc | %lu xung | fork=%lu | lineEnd=%u\n",
    'A'+zone-1,
    unsigned(draft.count),
    (unsigned long)draft.total,
    (unsigned long)draft.forkTick,
    unsigned(seesLine(v))
  );
  cancelRun(42);
}

// ======================================================
// 28. XOA LO TRINH
// ======================================================
void deleteMap() {
  if(mode!=IDLE || emergency)
    return;
  if(zone<1 || zone>3) {
    statusCode=20;
    return;
  }
  stopMotors();
  if(!flashOK) {
    statusCode=45;
    return;
  }
  const char* k=mapKey(zone);
  if(
    (!prefs.isKey(k) || prefs.remove(k)) &&
    !prefs.isKey(k)
  ) {
    memset(
      &maps[zone-1],
      0,
      sizeof(Route)
    );
    cursor=0;
    statusCode=43;
  } else {
    readMap(zone,maps[zone-1]);
    statusCode=45;
  }
}

// ======================================================
// 29. THONG SO HAI CHE DO AUTO

// ======================================================
// V16 = AUTO CAMERA
// V46 = AUTO SAVE
constexpr uint32_t AUTO_RUN_TIMEOUT=120000;
constexpr uint32_t PIVOT_TIMEOUT=4000;
// AUTO SAVE
constexpr int SAVE_PWM=BASE_PWM;
constexpr int SAVE_TURN_PWM=TEACH_TURN;
constexpr int PIVOT_STEER=60;
// PID yaw
constexpr float SAVE_YAW_KP=2.2f;
constexpr float SAVE_YAW_KD=0.30f;
constexpr float PIVOT_YAW_TOL=7.0f;
constexpr float SAVE_END_YAW_TOL=20.0f;
// +1: Yaw tang khi re trai
// Tu suy ra tu bang hoc neu co du lieu
constexpr int DEFAULT_YAW_LEFT_SIGN=1;
uint32_t replayRawBase=0;
uint32_t replayMapBase=0;
uint32_t pivotRawStart=0;
uint32_t pivotAt=0;
uint32_t pivotExpected=0;
uint16_t pivotEnd=0;
float pivotTargetYaw=0;
float pivotInitialError=0;
int replayYawLeftSign=DEFAULT_YAW_LEFT_SIGN;
bool pivotActive=false;

// ======================================================
// 30. XAC DINH DAU GOC YAW
// ======================================================
int yawSignFromRoute(const Route& r) {
  float evidence=0;
  for(int i=1;i<r.count;i++) {
    int steer=r.steps[i].steer;
    float delta=
      (
        r.steps[i].yaw10-
        r.steps[i-1].yaw10
      )/10.0f;
    if(
      abs(steer)>=PIVOT_STEER &&
      fabsf(delta)>=2.0f
    ) {
      evidence-=signOf(steer)*delta;
    }
  }
  return
    fabsf(evidence)>=10.0f
    ?(evidence>0?1:-1)
    :DEFAULT_YAW_LEFT_SIGN;
}

// ======================================================
// 31. BAT DAU AUTO
// ======================================================
void startAuto(bool fromSave) {
  if(mode!=IDLE || emergency)
    return;
  // Phai chon kho
  if(zone<1 || zone>3) {
    statusCode=20;
    return;
  }
  // Chi AUTO SAVE moi can bang da hoc
  if(fromSave && !hasMap(zone)) {
    statusCode=44;
    return;
  }
  IMU d=getIMU();
  // AUTO SAVE bat buoc IMU
  if(fromSave && !imuFresh(d)) {
    statusCode=48;
    return;
  }
  stopMotors();
  if(++session==0)
    ++session;
  startTicks=readTicks();
  startYaw=d.yaw;
  runAt=commandAt=millis();
  autoReady=false;
  committed=false;
  movingStarted=false;
  allowBranch=!fromSave && zone!=2;
  goodFrames=0;
  goodSeq=0;
  badAt=0;
  cursor=0;
  manual=0;
  pivotActive=false;
  replayRawBase=0;
  replayMapBase=0;
  obstaclePaused=pauseSettled=clearCounting=safetyCameraSeen=false;
  cameraWarning=false;
  lastAutoMask=pauseMask=1;
  safetySyncAt=millis();
  // ==========================================
  // AUTO SAVE
  // ==========================================
  if(fromSave) {
    replayRawBase=startTicks;
    replayYawLeftSign=
      yawSignFromRoute(maps[zone-1]);
    mode=AUTO_SAVE;
    statusCode=10;
  }
  // ==========================================
  // AUTO CAMERA
  // ==========================================
  else {
    mode=AUTO;
    statusCode=10;
  }
  Serial.printf(
    "[AUTO %s] Kho %c\n",
    fromSave?"SAVE":"CAMERA",
    'A'+zone-1
  );
}

// ======================================================
// 32. AUTO CAMERA
// KHONG CAN LEARN - KHONG DOC BANG SAVE

// ======================================================
// ===== V8.4.1: KIEM TRA VAT CAN TRUOC KHI XU LY VACH VA BANG SAVE =====
bool autoSafetyGate() {
  uint32_t now=millis();
  if(!motionAllowed()){cancelRun(5);return false;}
  Cam v=getCam();
  if(!cameraFresh(v,2)) {
    stopMotors();
    if(!safetyCameraSeen && now-safetySyncAt<SYNC_TIMEOUT){statusCode=10;return false;}
    cancelRun(3);return false;
  }
  if(!safetyCameraSeen) {
    safetyCameraSeen=true;
    runAt=commandAt=now;
    Serial.printf("[CAM] %s\n",v.p.magic==VMAGIC?"Obstacle module OK":"V8 legacy - sonar only");
  }
  bool warn=imageObstacle(v);
  if(warn!=cameraWarning) {
    cameraWarning=warn;
    Serial.printf("[CAM] Obstacle warning=%u\n",unsigned(warn));
  }
  bool cameraBlock=CAMERA_CAN_STOP && warn;
  if(!obstaclePaused) {
    int block=obstacleStatus(lastAutoMask);
    if(block || cameraBlock) {
      beginObstaclePause(lastAutoMask,block?uint8_t(block):56);
      return false;
    }
    return true;
  }
  stopMotors();
  IMU d=getIMU();
  if(!imuFresh(d)){cancelRun(48);return false;}
  if(now-pauseAt>=PAUSE_MAX_MS){cancelRun(58);return false;}
  uint32_t moved=readTicks()-pauseTicks;
  float yawMove=fabsf(d.yaw-pauseYaw);
  if(!pauseSettled) {
    if(moved>PAUSE_COAST_TICKS || yawMove>PAUSE_COAST_YAW){cancelRun(59);return false;}
    if(now-pauseAt<PAUSE_SETTLE_MS)return false;
    pauseSettled=true;
    pauseTicks=readTicks();pauseYaw=d.yaw;
  } else if(moved>PAUSE_MOVE_TICKS || yawMove>PAUSE_MOVE_YAW) {
    cancelRun(59);return false;
  }
  int block=obstacleStatus(pauseMask,STOP_CM,true);
  if(block || cameraBlock) {
    clearCounting=false;
    statusCode=block?uint8_t(block):56;
    return false;
  }
  // Can echo hop le >=8cm trong 1s; neu mat echo thi khong chay lai.
  if(obstacleStatus(pauseMask,RESUME_CM-1,true)) {
    clearCounting=false;statusCode=57;return false;
  }
  if(mode==AUTO && (!seesLine(v) || v.p.confidence<66 ||
       (committed && !(v.p.flags&FLAG_COMMIT)))) {
    clearCounting=false;statusCode=2;return false;
  }
  if(!clearCounting){clearCounting=true;clearAt=now;}
  statusCode=57;
  if(now-clearAt<RESUME_DELAY_MS)return false;
  // Dung timeout chay/quay trong thoi gian cho; khong reset moc HOME.
  uint32_t waited=now-pauseAt;
  runAt+=waited;
  if(mode==AUTO_SAVE && pivotActive)pivotAt+=waited;
  commandAt=now;badAt=0;goodFrames=0;goodSeq=v.p.sequence;
  obstaclePaused=pauseSettled=clearCounting=false;
  statusCode=mode==AUTO_SAVE?53:(autoReady?1:10);
  Serial.printf("[RESUME] MODE=%u step=%u waited=%lu ms\n",unsigned(mode),unsigned(cursor+1),(unsigned long)waited);
  return false; // chu ky sau tinh lai PWM, khong phat lenh cu.
}
void autoCameraLoop() {
  Cam v=getCam();
  IMU d=getIMU();
  uint32_t now=millis();
  // Gioi han thoi gian AUTO
  if(now-runAt>=AUTO_RUN_TIMEOUT) {
    cancelRun(55);
    return;
  }
  bool fresh=cameraFresh(v,2);
  bool sees=fresh && seesLine(v);
  // A/C cho phep camera chon nhanh
  // B luon di thang
  allowBranch=zone!=2;
  // ==========================================
  // DONG BO CAMERA
  // ==========================================
  if(!autoReady) {
    stopMotors();
    if(sees && v.p.confidence>=66) {
      if(v.p.sequence!=goodSeq) {
        goodSeq=v.p.sequence;
        goodFrames++;
      }
    } else {
      goodFrames=0;
    }
    if(goodFrames>=3) {
      autoReady=true;
      commandAt=now;
      goodFrames=0;
      Serial.println(
        "[AUTO CAMERA] Ready"
      );
    }
    else if(now-runAt>=SYNC_TIMEOUT) {
      cancelRun(3);
    }
    return;
  }
  // ==========================================
  // CAMERA MAT VACH
  // ==========================================
  if(!sees) {
    stopMotors();
    if(!badAt) {
      badAt=now;
      goodSeq=v.p.sequence;
    }
    goodFrames=0;
    statusCode=fresh?2:3;
    if(now-badAt>=LOST_TIMEOUT)
      cancelRun(statusCode);
    return;
  }
  // ==========================================
  // XAC NHAN BAT LAI VACH
  // ==========================================
  if(badAt) {
    stopMotors();
    if(now-badAt>=LOST_TIMEOUT) {
      cancelRun(2);
      return;
    }
    if(v.p.sequence!=goodSeq) {
      goodSeq=v.p.sequence;
      goodFrames=
        v.p.confidence>=66
        ?goodFrames+1
        :0;
    }
    if(goodFrames<3)
      return;
    badAt=0;
    goodFrames=0;
  }
  // ==========================================
  // XAC NHAN NHANH A/C
  // ==========================================
  if(v.p.flags&FLAG_COMMIT) {
    if(zone==2) {
      cancelRun(24);
      return;
    }
    committed=true;
  }
  if(
    committed &&
    !(v.p.flags&FLAG_COMMIT)
  ) {
    cancelRun(3);
    return;
  }
  bool nearFork=v.p.flags&FLAG_NEAR;
  bool slowCam=
    millis()-v.at>120 ||
    v.gap>100;
  float error=
    v.p.errorMilli/1000.0f;
  float curve=
    v.p.curveMilli/1000.0f;
  // ==========================================
  // PID CAMERA
  // ==========================================
  if(!pidReady || v.p.sequence!=pidSeq) {
    float dt=
      pidReady
      ?constrain(
        (v.at-pidAt)*0.001f,
        0.005f,
        0.20f
      )
      :0.02f;
    if(pidReady) {
      float slope=constrain(
        (error-prevError)/dt,
        -3.0f,
        3.0f
      );
      lineD+=0.25f*(slope-lineD);
    } else {
      lineD=0;
    }
    if(
      fabsf(error)<0.35f &&
      !nearFork &&
      v.p.confidence>=66
    ) {
      lineI=constrain(
        lineI+KI*error*dt,
        -I_LIMIT,
        I_LIMIT
      );
    } else {
      lineI*=0.95f;
    }
    pidAt=v.at;
    pidSeq=v.p.sequence;
    prevError=error;
    pidReady=true;
  }
  float gyro=
    imuFresh(d)?d.gyro:0.0f;
  float turn=constrain(
    KP*error+
    lineI+
    KD*lineD+
    K_CURVE*curve+
    K_GYRO*gyro,
    -180.0f,
    180.0f
  );
  // ==========================================
  // TOC DO CAMERA
  // ==========================================
  int base=constrain(
    BASE_PWM-
    int(25*fabsf(error))-
    int(25*fabsf(curve)),
    CURVE_PWM,
    BASE_PWM
  );
  if(nearFork)
    base=min(base,FORK_PWM);
  if(slowCam || v.p.confidence<66)
    base=min(base,END_PWM);
  int right,left;
  // ==========================================
  // QUAY GOC GAT
  // ==========================================
  bool sharp=
    committed &&
    !slowCam &&
    v.p.confidence>=66 &&
    fabsf(error+0.65f*curve)>=0.75f &&
    fabsf(turn)>=120;
  if(sharp) {
    // Tang luc quay len 210
    right=
      turn>0?-AUTO_MAX:AUTO_MAX;
    left=-right;
    speedI=speedCorrection=0;
  }
  else {
    right=constrain(
      int(lroundf(base-turn)),
      0,
      AUTO_MAX
    );
    left=constrain(
      int(lroundf(base+turn)),
      0,
      AUTO_MAX
    );
    if(
      !slowCam &&
      !nearFork &&
      fabsf(turn)<35
    ) {
      right=speedPI(right);
    } else {
      speedI=speedCorrection=0;
    }
    int lim=min(AUTO_MAX,base+30);
    if(slowCam)
      lim=min(lim,165);
    right=min(
      compensate(right),
      lim
    );
    left=min(
      compensate(left),
      max(0,lim-LEFT_TRIM)
    );
  }
  // Xuat PWM
  if(
    drive(right,left,true) &&
    encoderStalled()
  ) {
    cancelRun(23);
  }
}

// ======================================================
// 33. VI TRI AUTO SAVE
// ======================================================
uint32_t replayPosition() {
  uint32_t delta=
    readTicks()-replayRawBase;
  return
    delta>0xFFFFFFFFUL-replayMapBase
    ?0xFFFFFFFFUL
    :replayMapBase+delta;
}

// ======================================================
// 34. NOI SUY GOC YAW THEO BANG SAVE
// ======================================================
float referenceYaw(
  const Route& r,
  uint32_t n
) {
  if(cursor>=r.count-1)
    return r.endYaw/10.0f;
  const Step& a=r.steps[cursor];
  const Step& b=r.steps[cursor+1];
  float t=constrain(
    float(n>=a.tick?n-a.tick:0)/
    float(b.tick-a.tick),
    0.0f,
    1.0f
  );
  return (
    a.yaw10+
    t*(b.yaw10-a.yaw10)
  )/10.0f;
}

// ======================================================
// 35. PHAT HIEN DOAN QUAY DA HOC
// ======================================================
bool startReplayPivot(
  const Route& r,
  uint32_t n,
  float yaw
) {
  if(cursor+1>=r.count)
    return false;
  int steer=r.steps[cursor+1].steer;
  if(abs(steer)<PIVOT_STEER)
    return false;
  int dir=signOf(steer);
  uint16_t j=cursor+1;
  // Tim diem ket thuc doan quay
  while(
    j+1<r.count &&
    abs(int(r.steps[j+1].steer))>=PIVOT_STEER &&
    signOf(r.steps[j+1].steer)==dir
  ) {
    j++;
  }
  float target=
    r.steps[j].yaw10/10.0f;
  float learnedDelta=
    target-r.steps[cursor].yaw10/10.0f;
  // Kiem tra goc quay va chieu quay
  if(
    fabsf(learnedDelta)<8.0f ||
    signOf(int(lroundf(learnedDelta)))!=
    -dir*replayYawLeftSign
  ) {
    return false;
  }
  if(r.steps[j].tick<=n)
    return false;
  stopMotors();
  pivotEnd=j;
  pivotTargetYaw=target;
  pivotRawStart=readTicks();
  pivotExpected=r.steps[j].tick-n;
  pivotAt=millis();
  pivotInitialError=fabsf(target-yaw);
  pivotActive=true;
  Serial.printf(
    "[AUTO SAVE] Pivot step=%u targetYaw=%.1f ticks=%lu\n",
    unsigned(j+1),
    target,
    (unsigned long)pivotExpected
  );
  return true;
}

// ======================================================
// 36. QUAY THEO GOC YAW DA HOC
// ======================================================
void replayPivotLoop(
  const Route& r,
  const IMU& d
) {
  float error=
    pivotTargetYaw-relativeYaw(d);
  uint32_t used=
    readTicks()-pivotRawStart;
  uint32_t tolerance=
    pivotExpected/3+3;
  // Bao ve khi quay qua lau hoac qua xa
  if(
    millis()-pivotAt>=PIVOT_TIMEOUT ||
    used>pivotExpected+tolerance ||
    fabsf(error)>pivotInitialError+20.0f
  ) {
    cancelRun(54);
    return;
  }
  // Da quay dung goc da hoc
  if(fabsf(error)<=PIVOT_YAW_TOL) {
    stopMotors();
    uint32_t diff=
      used>pivotExpected
      ?used-pivotExpected
      :pivotExpected-used;
    // Kiem tra them encoder
    if(diff>tolerance) {
      cancelRun(54);
      return;
    }
    // Can chinh moc sau khi quay
    replayRawBase=readTicks();
    replayMapBase=r.steps[pivotEnd].tick;
    cursor=pivotEnd;
    pivotActive=false;
    Serial.printf(
      "[AUTO SAVE] Pivot OK step=%u\n",
      unsigned(cursor+1)
    );
    return;
  }
  // Chieu quay theo sai so yaw
  int dir=
    error*replayYawLeftSign>0?1:-1;
  if(
    drive(
      dir*SAVE_TURN_PWM,
      -dir*SAVE_TURN_PWM,
      true
    ) &&
    encoderStalled()
  ) {
    cancelRun(23);
  }
}

// ======================================================
// 37. AUTO SAVE
// CHI DUNG BANG SAVE + ENCODER + MPU6050
// ======================================================
void autoSaveLoop() {
  // Kiem tra bang da hoc
  if(!hasMap(zone)) {
    cancelRun(44);
    return;
  }
  const Route& r=maps[zone-1];
  IMU d=getIMU();
  // Kiem tra MPU6050
  if(!imuFresh(d)) {
    cancelRun(48);
    return;
  }
  // Gioi han thoi gian AUTO
  if(millis()-runAt>=AUTO_RUN_TIMEOUT) {
    cancelRun(55);
    return;
  }
  // ==========================================
  // DANG QUAY
  // ==========================================
  if(pivotActive) {
    replayPivotLoop(r,d);
    return;
  }
  // ==========================================
  // XAC DINH VI TRI HIEN TAI
  // ==========================================
  uint32_t n=replayPosition();
  float yaw=relativeYaw(d);
  while(
    cursor+1<r.count &&
    r.steps[cursor+1].tick<=n
  ) {
    cursor++;
  }
  // ==========================================
  // DA TOI MOC DICH
  // ==========================================
  if(n>=r.total) {
    cursor=r.count-1;
    bool ok=
      fabsf(
        r.endYaw/10.0f-yaw
      )<=SAVE_END_YAW_TOL;
    cancelRun(ok?19:52);
    return;
  }
  // ==========================================
  // GOC YAW THAM CHIEU
  // ==========================================
  float ref=referenceYaw(r,n);
  float err=ref-yaw;
  // Sai lech qua lon
  if(fabsf(err)>45.0f) {
    cancelRun(54);
    return;
  }
  // ==========================================
  // KIEM TRA DOAN QUAY
  // ==========================================
  if(startReplayPivot(r,n,yaw)) {
    replayPivotLoop(r,d);
    return;
  }
  // ==========================================
  // TOC DO AUTO SAVE
  // ==========================================
  int base=SAVE_PWM;
  uint32_t endWindow=r.total/10;
  if(endWindow<4)
    endWindow=4;
  // Giam toc gan dich
  if(r.total-n<=endWindow)
    base=END_PWM;
  // Giam toc truoc doan cong
  if(
    cursor+1<r.count &&
    fabsf(
      r.steps[cursor+1].yaw10/10.0f-ref
    )>10.0f
  ) {
    base=min(base,CURVE_PWM);
  }
  // ==========================================
  // PID GOC YAW
  // KHONG SU DUNG CAMERA DE DIEU HUONG
  // ==========================================
  float turn=constrain(
    -replayYawLeftSign*
    (
      SAVE_YAW_KP*err-
      SAVE_YAW_KD*d.gyro
    ),
    -65.0f,
    65.0f
  );
  int right=constrain(
    int(lroundf(base-turn)),
    MIN_DRIVE_PWM,
    AUTO_MAX
  );
  int left=constrain(
    int(lroundf(base+turn)),
    MIN_DRIVE_PWM,
    AUTO_MAX-LEFT_TRIM
  );
  // ==========================================
  // XUAT PWM
  // ==========================================
  if(
    drive(right,left,true) &&
    encoderStalled()
  ) {
    cancelRun(23);
  }
}

// ======================================================
// 38. BLYNK - HANG DOI LENH
// ======================================================
void pushEvent(
  uint8_t kind,
  uint8_t value
) {
  Link l=getLink();
  if(!l.online || !events)
    return;
  Event e={
    kind,
    value,
    l.epoch,
    l.stopSeq
  };
  if(xQueueSend(events,&e,0)!=pdTRUE) {
    portENTER_CRITICAL(&mux);
    linkState.fault=true;
    portEXIT_CRITICAL(&mux);
  }
}

// ======================================================
// 39. BLYNK MANUAL

// ======================================================
// Tien
BLYNK_WRITE(V1) {
  pushEvent(
    EV_MANUAL,
    1|(param.asInt()?128:0)
  );
}
// Lui
BLYNK_WRITE(V2) {
  pushEvent(
    EV_MANUAL,
    2|(param.asInt()?128:0)
  );
}
// Trai
BLYNK_WRITE(V3) {
  pushEvent(
    EV_MANUAL,
    3|(param.asInt()?128:0)
  );
}
// Phai
BLYNK_WRITE(V4) {
  pushEvent(
    EV_MANUAL,
    4|(param.asInt()?128:0)
  );
}

// ======================================================
// 40. BLYNK CHON KHO

// ======================================================
// Kho A
BLYNK_WRITE(V40) {
  if(param.asInt())
    pushEvent(EV_ZONE,1);
}
// Kho B
BLYNK_WRITE(V41) {
  if(param.asInt())
    pushEvent(EV_ZONE,2);
}
// Kho C
BLYNK_WRITE(V42) {
  if(param.asInt())
    pushEvent(EV_ZONE,3);
}

// ======================================================
// 41. BLYNK HAI CHE DO AUTO

// ======================================================
// AUTO CAMERA
BLYNK_WRITE(V16) {
  pushEvent(
    EV_AUTO,
    param.asInt()!=0
  );
  autoButtonRefresh|=1;
  autoButtonAt=millis();
}
// AUTO SAVE
BLYNK_WRITE(V46) {
  pushEvent(
    EV_AUTO_SAVE,
    param.asInt()!=0
  );
  autoButtonRefresh|=2;
  autoButtonAt=millis();
}

// ======================================================
// 42. BLYNK LEARN - SAVE - DEL

// ======================================================
// LEARN
BLYNK_WRITE(V43) {
  pushEvent(
    EV_LEARN,
    param.asInt()!=0
  );
}
// SAVE
BLYNK_WRITE(V44) {
  if(param.asInt()) {
    pushEvent(EV_SAVE,1);
    saveButtonRefresh=true;
    saveButtonAt=millis();
  }
}
// DEL
BLYNK_WRITE(V45) {
  if(param.asInt())
    pushEvent(EV_DELETE,1);
}

// ======================================================
// 43. BLYNK STOP
// ======================================================
BLYNK_WRITE(V63) {
  bool p=param.asInt()!=0;
  portENTER_CRITICAL(&mux);
  if(p && !linkState.stop)
    linkState.stopSeq++;
  linkState.stop=p;
  portEXIT_CRITICAL(&mux);
}
BLYNK_CONNECTED() {
  portENTER_CRITICAL(&mux);
  linkState.epoch++;
  linkState.online=true;
  linkState.beat=millis();
  linkState.fault=false;
  portEXIT_CRITICAL(&mux);
  Serial.println("[BLYNK] CONNECTED");
}

// ======================================================
// 44. GHI MOC KHI DOI THAO TAC LAI
// ======================================================
void captureTeachBoundary() {
  if(
    mode!=LEARN ||
    !teachReady ||
    (!motorR.pwm && !motorL.pwm)
  ) {
    return;
  }
  Cam v=getCam();
  IMU d=getIMU();
  if(
    cameraFresh(v,1) &&
    imuFresh(d)
  ) {
    recordStep(v,d,true);
  }
}

// ======================================================
// 45. XU LY LENH BLYNK
// ======================================================
void processEvents() {
  Event e;
  for(
    int i=0;
    i<32 &&
    xQueueReceive(events,&e,0)==pdTRUE;
    i++
  ) {
    Link l=getLink();
    if(
      e.epoch!=l.epoch ||
      e.stopSeq!=l.stopSeq ||
      !motionAllowed()
    ) {
      continue;
    }
    switch(e.kind) {
      // ======================================
      // CHON KHO
      // ======================================
      case EV_ZONE:
        if(
          mode==IDLE &&
          e.value>=1 &&
          e.value<=3
        ) {
          zone=e.value;
          cursor=0;
          statusCode=hasMap(zone)?42:44;
          Serial.printf(
            "[ZONE] %c\n",
            'A'+zone-1
          );
        }
        break;
      // ======================================
      // MANUAL VA LEARN
      // ======================================
      case EV_MANUAL: {
        bool pressed=e.value&128;
        uint8_t cmd=e.value&127;
        if(
          mode!=IDLE &&
          mode!=MANUAL &&
          mode!=LEARN
        ) {
          break;
        }
        if(pressed) {
          if(
            mode==LEARN &&
            (!teachReady || teachLinkBadAt)
          ) {
            break;
          }
          if(mode==LEARN && cmd==2) {
            manual=0;
            stopMotors();
            Serial.println(
              "[LEARN] Khong duoc lui"
            );
            break;
          }
          saveError=0;
          if(manual!=cmd) {
            captureTeachBoundary();
            manual=cmd;
            commandAt=millis();
            movingStarted=false;
          }
          if(mode==IDLE)
            mode=MANUAL;
        }
        else if(manual==cmd) {
          captureTeachBoundary();
          manual=0;
          stopMotors();
          if(mode==MANUAL)
            cancelRun(0);
        }
        break;
      }
      // ======================================
      // AUTO CAMERA
      // ======================================
      case EV_AUTO:
        if(e.value)
          startAuto(false);
        else if(mode==AUTO)
          cancelRun(0);
        break;
      // ======================================
      // AUTO SAVE
      // ======================================
      case EV_AUTO_SAVE:
        if(e.value)
          startAuto(true);
        else if(mode==AUTO_SAVE)
          cancelRun(0);
        break;
      // ======================================
      // LEARN
      // ======================================
      case EV_LEARN:
        if(e.value)
          startLearning();
        else if(
          mode==LEARN ||
          mode==SAVING
        ) {
          cancelRun(0);
        }
        break;
      // ======================================
      // SAVE
      // ======================================
      case EV_SAVE:
        requestSave();
        break;
      // ======================================
      // DELETE
      // ======================================
      case EV_DELETE:
        deleteMap();
        break;
    }
  }
}

// ======================================================
// 46. CAP NHAT TRANG THAI GIAO DIEN
// ======================================================
void publishUI() {
  UI u={};
  u.epoch=seenEpoch;
  u.session=session;
  u.zone=zone;
  // 0 IDLE
  // 1 MANUAL
  // 2 AUTO CAMERA
  // 3 LEARN
  // 4 AUTO SAVE
  u.mode=
    mode==SAVING
    ?uint8_t(LEARN)
    :uint8_t(mode);
  // Camera hoat dong trong AUTO CAMERA, AUTO SAVE (giam sat) va LEARN.
  u.wireMode=
    (mode==AUTO || mode==AUTO_SAVE)?2:
    (mode==LEARN || mode==SAVING)?1:0;
  u.status=statusCode;
  u.allowBranch=allowBranch;
  u.saved=
    hasMap(zone) &&
    mode!=LEARN &&
    mode!=SAVING;
  u.emergency=emergency;
  if(mode==LEARN || mode==SAVING) {
    u.step=draft.count;
  }
  else if(mode==AUTO) {
    u.step=0;
  }
  else if(
    mode==AUTO_SAVE ||
    statusCode==19 ||
    statusCode==52
  ) {
    u.step=cursor+1;
  }
  else if(hasMap(zone)) {
    u.step=maps[zone-1].count;
  }
  u.pwmL=motorL.pwm;
  u.pwmR=motorR.pwm;
  u.ticks=readTicks();
  u.pulseRate=pulseRate;
  u.rpm=rpm;
  portENTER_CRITICAL(&mux);
  ui=u;
  portEXIT_CRITICAL(&mux);
}

// ======================================================
// 47. TELEMETRY BLYNK
// ======================================================
void telemetry() {
  static uint32_t last=0;
  static uint32_t oldEpoch=0xFFFFFFFFUL;
  static int sent[6]={
    -1,-1,-1,-1,-1,-1
  };
  static unsigned slot=0;
  uint32_t now=millis();
  if(now-last<150)
    return;
  last=now;
  UI u=getUI();
  Link l=getLink();
  IMU d=getIMU();
  Cam v=getCam();
  if(oldEpoch!=l.epoch) {
    oldEpoch=l.epoch;
    for(int& x:sent)
      x=-1;
  }
  // Phan hoi SAVE
  if(
    saveButtonRefresh &&
    millis()-saveButtonAt>=200
  ) {
    saveButtonRefresh=false;
    sent[2]=-1;
  }
  // Phan hoi 2 nut AUTO
  if(
    autoButtonRefresh &&
    millis()-autoButtonAt>=200
  ) {
    if(autoButtonRefresh&1)
      sent[3]=-1;
    if(autoButtonRefresh&2)
      sent[5]=-1;
    autoButtonRefresh=0;
  }
  bool current=
    u.epoch==l.epoch &&
    !l.fault;
  int vals[6]={
    current?u.status:0,
    current&&u.mode==LEARN,
    current&&u.saved,
    current&&u.mode==AUTO,
    l.stop,
    current&&u.mode==AUTO_SAVE
  };
  const int pins[6]={
    V54,
    V43,
    V44,
    V16,
    V63,
    V46
  };
  // Uu tien gui trang thai thay doi
  for(int i=0;i<6;i++) {
    if(sent[i]!=vals[i]) {
      sent[i]=vals[i];
      Blynk.virtualWrite(
        pins[i],
        vals[i]
      );
      return;
    }
  }
  // Tuoi du lieu camera
  uint32_t age=
    v.count
    ?uint32_t(millis()-v.at)
    :9999;
  if(age>9999)
    age=9999;
  bool live=
    v.count &&
    age<=CAM_TIMEOUT;
  switch(slot++%25) {
    // PWM trai
    case 0:
      Blynk.virtualWrite(V22,u.pwmL);
      break;
    // PWM phai
    case 1:
      Blynk.virtualWrite(V23,u.pwmR);
      break;
    // Buoc duong
    case 2:
      Blynk.virtualWrite(V62,u.step);
      break;
    // Xung encoder
    case 3:
      Blynk.virtualWrite(V21,u.pulseRate);
      break;
    // Tong xung encoder
    case 4:
      Blynk.virtualWrite(V27,u.ticks);
      break;
    // Kho dang chon
    case 5:
      Blynk.virtualWrite(V60,u.zone);
      break;
    // Che do
    case 6:
      Blynk.virtualWrite(V61,u.mode);
      break;
    // LEARN
    case 7:
      Blynk.virtualWrite(V43,vals[1]);
      break;
    // SAVE
    case 8:
      Blynk.virtualWrite(V44,vals[2]);
      break;
    // AUTO CAMERA
    case 9:
      Blynk.virtualWrite(V16,vals[3]);
      break;
    // STOP
    case 10:
      Blynk.virtualWrite(V63,vals[4]);
      break;
    // Yaw
    case 11:
      Blynk.virtualWrite(
        V11,
        fmodf(
          fmodf(d.yaw,360.0f)+360.0f,
          360.0f
        )
      );
      break;
    // Pitch
    case 12:
      Blynk.virtualWrite(V12,d.pitch);
      break;
    // Roll
    case 13:
      Blynk.virtualWrite(V13,d.roll);
      break;
    // Sai so camera
    case 14:
      Blynk.virtualWrite(
        V50,
        live?v.p.errorMilli:0
      );
      break;
    // Nhan dien vach
    case 15:
      Blynk.virtualWrite(
        V51,
        live?v.p.detected:0
      );
      break;
    // Do rong vach
    case 16:
      Blynk.virtualWrite(
        V52,
        live?v.p.widthPx:0
      );
      break;
    // Do tin cay
    case 17:
      Blynk.virtualWrite(
        V53,
        live?v.p.confidence:0
      );
      break;
    // Tong goi camera
    case 18:
      Blynk.virtualWrite(V55,v.count);
      break;
    // Do cong camera
    case 19:
      Blynk.virtualWrite(
        V57,
        live?v.p.curveMilli:0
      );
      break;
    // Tuoi camera
    case 20:
      Blynk.virtualWrite(V58,age);
      break;
    // WiFi channel
    case 21:
      Blynk.virtualWrite(
        V59,
        WiFi.channel()
      );
      break;
    // RPM muc tieu
    case 22:
      Blynk.virtualWrite(
        V24,
        COUNTS_PER_REV>0 &&
        u.mode==AUTO
        ?TARGET_RPM
        :0
      );
      break;
    // Trang thai
    case 23:
      Blynk.virtualWrite(V54,vals[0]);
      break;
    // AUTO SAVE
    case 24:
      Blynk.virtualWrite(V46,vals[5]);
      break;
  }
}

// ======================================================
// 48. WIFI VA BLYNK TASK
// ======================================================
void markOffline() {
  portENTER_CRITICAL(&mux);
  if(linkState.online) {
    linkState.online=false;
    linkState.epoch++;
  }
  portEXIT_CRITICAL(&mux);
}
void networkTask(void*) {
  uint32_t wifiAt=0;
  uint32_t blynkAt=0;
  bool macSent=false;
  Blynk.config(BLYNK_AUTH_TOKEN);
  for(;;) {
    uint32_t now=millis();
    // Mat ket noi WIFI
    if(WiFi.status()!=WL_CONNECTED) {
      markOffline();
      macSent=false;
      if(now-wifiAt>=5000) {
        wifiAt=now;
        WiFi.reconnect();
      }
    }
    else {
      // Ket noi Blynk
      if(Blynk.connected()) {
        Blynk.run();
      }
      else {
        markOffline();
        macSent=false;
        if(now-blynkAt>=3000) {
          blynkAt=now;
          Blynk.connect(250);
        }
      }
      if(Blynk.connected()) {
        portENTER_CRITICAL(&mux);
        linkState.online=true;
        linkState.beat=millis();
        portEXIT_CRITICAL(&mux);
        if(!macSent) {
          macSent=true;
          Blynk.virtualWrite(
            V56,
            WiFi.macAddress()
          );
        }
        telemetry();
      }
      else {
        markOffline();
      }
      radioLoop();
    }
    TickType_t t=pdMS_TO_TICKS(5);
    vTaskDelay(t?t:1);
  }
}

// ======================================================
// 49. SERIAL DEBUG
// ======================================================
void printDebug() {
  Cam v=getCam();
  IMU d=getIMU();
  Sonar s[4];
  portENTER_CRITICAL(&mux);
  memcpy(s,sonar,sizeof(s));
  portEXIT_CRITICAL(&mux);
  Serial.printf(
    "MODE=%u STATUS=%u ZONE=%u STEP=%u ENC=%lu YAW=%.1f LINE=%u CONF=%u\n",
    unsigned(mode),
    unsigned(statusCode),
    unsigned(zone),
    unsigned(getUI().step),
    (unsigned long)readTicks(),
    d.yaw,
    unsigned(v.p.detected),
    unsigned(v.p.confidence)
  );
  Serial.printf("CAM_OBSTACLE=%u PAUSED=%u CAM_VERSION=%s\n",unsigned(cameraWarning),unsigned(obstaclePaused),v.p.magic==VMAGIC?"V8.4":"V8/unknown");
  Serial.printf(
    "FORK CAM=%lu MANUAL=%lu STRIDE=%lu\n",
    (unsigned long)cameraFork,
    (unsigned long)manualFork,
    (unsigned long)sampleStride
  );
  for(int i=0;i<4;i++) {
    Serial.printf(
      "SONAR[%d]=%d cm miss=%u\n",
      i,
      s[i].cm,
      unsigned(s[i].misses)
    );
  }
  for(uint8_t z=1;z<=3;z++) {
    Serial.printf(
      "MAP %c: %s | %u moc\n",
      'A'+z-1,
      hasMap(z)?"SAVED":"EMPTY",
      unsigned(maps[z-1].count)
    );
  }
}

// ======================================================
// 50. SETUP
// ======================================================
void setup() {
  Serial.begin(115200);
  Serial.println(
    "===== AGV V8.4.1 DUAL AUTO 5CM ====="
  );
  // Dong co
  pinMode(IN1,OUTPUT);
  pinMode(IN2,OUTPUT);
  pinMode(IN3,OUTPUT);
  pinMode(IN4,OUTPUT);
  digitalWrite(IN1,LOW);
  digitalWrite(IN2,LOW);
  digitalWrite(IN3,LOW);
  digitalWrite(IN4,LOW);
  ledcSetup(0,5000,8);
  ledcSetup(1,5000,8);
  ledcAttachPin(ENA,0);
  ledcAttachPin(ENB,1);
  stopMotors();
  // Encoder
  pinMode(ENC,INPUT);
  attachInterrupt(
    digitalPinToInterrupt(ENC),
    encoderISR,
    FALLING
  );
  // Bon sieu am
  for(int i=0;i<4;i++) {
    pinMode(TRIG[i],OUTPUT);
    digitalWrite(TRIG[i],LOW);
    pinMode(ECHO[i],INPUT);
    attachInterruptArg(
      digitalPinToInterrupt(ECHO[i]),
      echoISR,
      reinterpret_cast<void*>(
        static_cast<intptr_t>(i)
      ),
      CHANGE
    );
  }
  // Khoi tao GY87
  initIMU();
  // Doc bang lo trinh
  loadMaps();
  session=esp_random()|1U;
  rpmAt=millis();
  rpmTicks=readTicks();
  // Hang doi
  events=xQueueCreate(
    32,
    sizeof(Event)
  );
  if(!events) {
    Serial.println("[ERROR] Queue");
    for(;;)
      delay(1000);
  }
  // WIFI STA
  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);
  WiFi.setAutoReconnect(true);
  Serial.print("MAIN MAC: ");
  Serial.println(WiFi.macAddress());
  WiFi.begin(
    WIFI_NAME,
    WIFI_PASS
  );
  // Sieu am core 1
  bool a=xTaskCreatePinnedToCore(
    sonarTask,
    "Sonar",
    4096,
    nullptr,
    1,
    nullptr,
    1
  )==pdPASS;
  // IMU core 1
  bool b=xTaskCreatePinnedToCore(
    imuTask,
    "IMU",
    4096,
    nullptr,
    1,
    nullptr,
    1
  )==pdPASS;
  publishUI();
  // WIFI BLYNK ESP-NOW core 0
  bool c=xTaskCreatePinnedToCore(
    networkTask,
    "Network",
    8192,
    nullptr,
    1,
    nullptr,
    0
  )==pdPASS;
  if(!a || !b || !c) {
    stopMotors();
    Serial.println(
      "[ERROR] Task initialization"
    );
    for(;;)
      delay(1000);
  }
  Serial.println("[SYSTEM] READY");
}

// ======================================================
// 51. CHUONG TRINH CHINH
// ======================================================
void loop() {
  static int old=-1;
  static uint32_t printAt=0;
  Link l=getLink();
  emergency=l.stop;
  // Ket noi lai
  if(l.epoch!=seenEpoch) {
    seenEpoch=l.epoch;
    cancelRun(
      emergency
      ?7
      :l.online?0:5
    );
  }
  // Dung khan cap
  if(l.stopSeq!=seenStopSeq) {
    seenStopSeq=l.stopSeq;
    cancelRun(7);
  }
  if(emergency) {
    cancelRun(7);
  }
  // Mat ket noi mang
  else if(!networkGood()) {
    if(mode!=IDLE)
      cancelRun(5);
    stopMotors();
  }
  else {
    if(statusCode==7)
      statusCode=0;
    processEvents();
    updateRPM();
    switch(mode) {
      // ======================================
      // IDLE
      // ======================================
      case IDLE:
        stopMotors();
        break;
      // ======================================
      // MANUAL
      // ======================================
      case MANUAL:
        manualDrive(false);
        break;
      // ======================================
      // LEARN
      // ======================================
      case LEARN:
        learnLoop();
        break;
      // ======================================
      // SAVE
      // ======================================
      case SAVING:
        saveLoop();
        break;
      // ======================================
      // AUTO CAMERA
      // ======================================
      case AUTO:
        if(autoSafetyGate()) autoCameraLoop();
        break;
      // ======================================
      // AUTO SAVE
      // ======================================
      case AUTO_SAVE:
        if(autoSafetyGate()) autoSaveLoop();
        break;
    }
  }
  // Cap nhat trang thai
  publishUI();
  // In thay doi trang thai
  if(old!=statusCode) {
    old=statusCode;
    Serial.printf(
      "[STATE] V54=%u\n",
      unsigned(statusCode)
    );
  }
  // Debug
  if(
    (
      mode==LEARN ||
      mode==AUTO ||
      mode==AUTO_SAVE
    )
    &&
    millis()-printAt>=1000
  ) {
    printAt=millis();
    Cam v=getCam();
    Serial.printf(
      "[RUN] MODE=%u STEP=%u ENC=%lu LINE=%u PWM_L=%d PWM_R=%d\n",
      unsigned(mode),
      unsigned(getUI().step),
      (unsigned long)progressTicks(),
      unsigned(v.p.detected),
      motorL.pwm,
      motorR.pwm
    );
  }
  // Nhan T tren Serial Monitor
  if(Serial.available()) {
    char c=Serial.read();
    if(
      (c=='T' || c=='t') &&
      (
        mode==IDLE ||
        (mode==LEARN && !manual)
      )
    ) {
      printDebug();
    }
  }
  delay(10);
}

