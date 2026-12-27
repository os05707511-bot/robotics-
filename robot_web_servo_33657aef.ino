

#include <WiFi.h>
#include <WebServer.h>
#include <ESP32Servo.h>         


const char* AP_SSID = "OmarRobot";
const char* AP_PASS = "12345678";


#define PIN_ENA 25    
#define PIN_IN1 26   
#define PIN_IN2 27
#define PIN_IN3 13
#define PIN_IN4 14
#define PIN_ENB 33    


#define PIN_TRIG 5   
#define PIN_ECHO 18   


#define PIN_SERVO 4   


#define PWM_FREQ 1000
#define PWM_RES  8
#define CH_ENA   2
#define CH_ENB   3

const int SERVO_CENTER = 90;
const int SERVO_LEFT   = 150;   
const int SERVO_RIGHT  = 30;    
const int SERVO_WAIT   = 320;  
// ===== إعدادات الوضع التلقائي =====
const int   STOP_DIST  = 20;    // أقرب من 20 سم = عائق: نوقف ونفحص
const int   AUTO_SPEED = 60;    // سرعة الوضع التلقائي بالنسبة المئوية
const int   TURN_MS    = 450;   // مدة اللف ناحية الطريق الأوسع (مللي ثانية)
const float CLEAR_DIST = 400;   // لو مفيش صدى (-1) بنعتبر الطريق فاضي 4 متر

// ===== متغيرات الحالة =====
WebServer server(80);
Servo scanServo;              
int  speedPercent = 70;
char lastCmd      = 's';
unsigned long lastCmdMs = 0;
const unsigned long WATCHDOG_MS = 1500;

bool  autoMode   = false;        // الوضع الحالي: تلقائي ولا يدوي
float lastDist   = -1;           // آخر قراءة مسافة بالسنتيمتر
int   servoAngle = SERVO_CENTER; // آخر زاوية وقف عليها السيرفو (للعرض في الصفحة)

// حالات الوضع التلقائي
enum AutoState { A_FORWARD, A_STOP, A_SWEEP, A_TURN };
AutoState aState = A_FORWARD;
unsigned long aStart = 0;        // وقت بداية الحالة الحالية
int   sweepStep  = 0;            // خطوة المسح الحالية: 0 شمال / 1 نص / 2 يمين
float distLeft   = -1;           // قراءة الشمال
float distCenter = -1;           // قراءة النص
float distRight  = -1;           // قراءة اليمين

void pwmInit(uint8_t pin, uint8_t ch) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  ledcAttachChannel(pin, PWM_FREQ, PWM_RES, ch);   // core 3.x: بنحدد القناة بنفسنا
#else
  ledcSetup(ch, PWM_FREQ, PWM_RES);                // core 2.x: إعداد القناة
  ledcAttachPin(pin, ch);                          // ربط الرجل بالقناة
#endif
}

void pwmSet(uint8_t pin, uint8_t ch, int duty) {
#if defined(ESP_ARDUINO_VERSION_MAJOR) && (ESP_ARDUINO_VERSION_MAJOR >= 3)
  (void)ch;
  ledcWrite(pin, duty);        // core 3.x: بيكتب بالرجل
#else
  (void)pin;
  ledcWrite(ch, duty);         // core 2.x: بيكتب بالقناة
#endif
}

void setWheel(uint8_t inA, uint8_t inB, uint8_t pin, uint8_t ch, int speed) {
  int mag = abs(speed);
  if (mag > 255) mag = 255;

  if (speed > 0) {                      // قدام
    digitalWrite(inA, HIGH);
    digitalWrite(inB, LOW);
  } else if (speed < 0) {               // ورا
    digitalWrite(inA, LOW);
    digitalWrite(inB, HIGH);
  } else {                              // وقوف
    digitalWrite(inA, LOW);
    digitalWrite(inB, LOW);
  }
  pwmSet(pin, ch, mag);                 // السرعة = نسبة التشغيل
}

/* ------------------------------------------------------------
   تنفيذ أمر: f قدام / b ورا / l شمال / r يمين / s وقوف
   اللف بيبقى بموتور قدام والتاني ورا (زي ما هو في النسخة القديمة)
   ------------------------------------------------------------ */
void applyCmd(char c, int percent) {
  int pwm = (percent * 255) / 100;

  switch (c) {
    case 'f':
      setWheel(PIN_IN1, PIN_IN2, PIN_ENA, CH_ENA,  pwm);
      setWheel(PIN_IN3, PIN_IN4, PIN_ENB, CH_ENB,  pwm);
      break;
    case 'b':
      setWheel(PIN_IN1, PIN_IN2, PIN_ENA, CH_ENA, -pwm);
      setWheel(PIN_IN3, PIN_IN4, PIN_ENB, CH_ENB, -pwm);
      break;
    case 'l':
      setWheel(PIN_IN1, PIN_IN2, PIN_ENA, CH_ENA, -pwm);
      setWheel(PIN_IN3, PIN_IN4, PIN_ENB, CH_ENB,  pwm);
      break;
    case 'r':
      setWheel(PIN_IN1, PIN_IN2, PIN_ENA, CH_ENA,  pwm);
      setWheel(PIN_IN3, PIN_IN4, PIN_ENB, CH_ENB, -pwm);
      break;
    default:
      setWheel(PIN_IN1, PIN_IN2, PIN_ENA, CH_ENA, 0);
      setWheel(PIN_IN3, PIN_IN4, PIN_ENB, CH_ENB, 0);
      break;
  }
}

/* ------------------------------------------------------------
   قراءة المسافة من HC-SR04 بالسنتيمتر
   بنبعت نبضة 10 ميكروثانية على TRIG
   بنقيس مدة النبضة الراجعة على ECHO
   الصوت بيمشي 58 ميكروثانية كل سنتيمتر (رايح جاي)
   ------------------------------------------------------------ */
float readDistanceCm() {
  digitalWrite(PIN_TRIG, LOW);
  delayMicroseconds(2);
  digitalWrite(PIN_TRIG, HIGH);        // بداية النبضة
  delayMicroseconds(10);
  digitalWrite(PIN_TRIG, LOW);         // نهاية النبضة

  unsigned long dur = pulseIn(PIN_ECHO, HIGH, 25000);  // أقصى انتظار 25 مللي ثانية
  if (dur == 0) return -1;             // مفيش صدى: حاجة بعيدة أو السلك مفصول
  return dur / 58.0;                   // تحويل المدة لمسافة
}

/* ------------------------------------------------------------
   تحريك السيرفو لزاوية معينة
   بنحفظ الزاوية في متغير عشان الصفحة تعرضها
   ------------------------------------------------------------ */
void servoWrite(int angle) {
  servoAngle = angle;
  scanServo.write(angle);
}

/* ------------------------------------------------------------
   تغيير الوضع: تلقائي أو يدوي
   بنوقف العربية الأول دايماً عشان الأمان
   وبنرجّع السيرفو للنص عشان يبقى شايف لقدام
   ------------------------------------------------------------ */
void setMode(bool autoOn) {
  autoMode = autoOn;
  applyCmd('s', 0);
  lastCmd = 's';
  lastCmdMs = millis();
  aState = A_FORWARD;                  // نرجع لأول حالة
  sweepStep = 0;
  servoWrite(SERVO_CENTER);
  Serial.print("Mode: ");
  Serial.println(autoOn ? "AUTO" : "MANUAL");
}

/* ------------------------------------------------------------
   القرار: نقارن قراءة الشمال بقراءة اليمين ونلف ناحية الأوسع
   لو القراءة -1 (مفيش صدى) معناها الطريق فاضي: بناخدها 400 سم
   ------------------------------------------------------------ */
void decideTurn() {
  float l = (distLeft  > 0) ? distLeft  : CLEAR_DIST;
  float r = (distRight > 0) ? distRight : CLEAR_DIST;

  Serial.print("Scan -> L="); Serial.print(distLeft);
  Serial.print(" C=");        Serial.print(distCenter);
  Serial.print(" R=");        Serial.println(distRight);

  if (l >= r) {                         // الشمال أوسع أو متساوي
    applyCmd('l', AUTO_SPEED);
    Serial.println("Decision: turn LEFT");
  } else {                              // اليمين أوسع
    applyCmd('r', AUTO_SPEED);
    Serial.println("Decision: turn RIGHT");
  }
}

/* ------------------------------------------------------------
   الوضع التلقائي: بيدور على 4 حالات
   A_FORWARD الطريق فاضي | A_STOP وقف | A_SWEEP بيمسح | A_TURN بيلف
   من غير delay عشان صفحة الويب تفضل شغالة طول الوقت
   كل حالة ليها وقت بداية، وبنقارن millis() بيه
   ------------------------------------------------------------ */
void autoLoop() {
  unsigned long now = millis();

  switch (aState) {

    case A_FORWARD:
      // الحساس قدام: لو فيه حاجة أقرب من 20 سم نوقف
      if (lastDist > 0 && lastDist < STOP_DIST) {
        applyCmd('s', 0);               // وقف فوراً
        servoWrite(SERVO_CENTER);       // السيرفو للنص الأول
        aState = A_STOP;
        aStart = now;
        Serial.print("Obstacle at "); Serial.print(lastDist); Serial.println(" cm -> STOP + scan");
      } else {
        applyCmd('f', AUTO_SPEED);      // الطريق فاضي: يكمل
      }
      break;

    case A_STOP:
      // بنستنى السيرفو يوصل النص ويثبت
      if (now - aStart >= SERVO_WAIT) {
        servoWrite(SERVO_LEFT);         // نلفه شمال
        aState = A_SWEEP;
        sweepStep = 0;
        aStart = now;
      }
      break;

    case A_SWEEP:
      // كل خطوة: نستنى SERVO_WAIT لحد ما السيرفو يثبت، بعدين نقرا
      if (now - aStart >= SERVO_WAIT) {
        aStart = now;
        if (sweepStep == 0) {           // قراءة الشمال
          distLeft = readDistanceCm();
          servoWrite(SERVO_CENTER);     // نرجع للنص
          sweepStep = 1;
        } else if (sweepStep == 1) {    // قراءة النص
          distCenter = readDistanceCm();
          servoWrite(SERVO_RIGHT);      // نروح يمين
          sweepStep = 2;
        } else {                        // قراءة اليمين
          distRight = readDistanceCm();
          decideTurn();                 // نقارن ونلف
          aState = A_TURN;
          aStart = now;
        }
      }
      break;

    case A_TURN:
      // بنلف مدة TURN_MS وبعدها نكمل قدام
      if (now - aStart >= TURN_MS) {
        servoWrite(SERVO_CENTER);       // السيرفو يرجع يبص لقدام
        aState = A_FORWARD;
        applyCmd('f', AUTO_SPEED);
      }
      break;
  }
}

/* ------------------------------------------------------------
   صفحة التحكم (HTML) — نفس الصفحة القديمة
   + سطر تحت بيعرض المسافة وزاوية السيرفو والوضع
   ------------------------------------------------------------ */
const char INDEX_HTML[] PROGMEM = R"rawliteral(
<!DOCTYPE html>
<html lang="ar" dir="rtl">
<head>
<meta charset="utf-8">
<meta name="viewport" content="width=device-width,initial-scale=1,maximum-scale=1,user-scalable=no">
<title>عربية ESP32</title>
<style>
*{box-sizing:border-box;-webkit-tap-highlight-color:transparent}
body{margin:0;font-family:system-ui,-apple-system,"Segoe UI",Tahoma,sans-serif;background:#0f172a;color:#e2e8f0;
display:flex;flex-direction:column;align-items:center;justify-content:center;min-height:100vh;padding:14px;
touch-action:manipulation;user-select:none}
h1{font-size:20px;margin:0 0 4px;font-weight:700}
.sub{font-size:13px;color:#94a3b8;margin-bottom:14px;text-align:center}
.pad{display:grid;grid-template-columns:repeat(3,84px);grid-template-rows:repeat(3,84px);gap:10px}
button{border:0;border-radius:18px;background:#1e293b;color:#e2e8f0;font-size:26px;font-weight:700;
box-shadow:0 2px 0 #0b1220;cursor:pointer}
button:active{background:#38bdf8;color:#04212f}
.up{grid-area:1/2}.left{grid-area:2/1}.stop{grid-area:2/2}.right{grid-area:2/3}.down{grid-area:3/2}
.stop{background:#7f1d1d;font-size:16px}
.bar{display:flex;gap:10px;align-items:center;margin-top:18px}
#modeBtn{padding:12px 18px;border-radius:14px;font-size:15px;background:#164e63;color:#e0f2fe}
#modeBtn.auto{background:#065f46;color:#d1fae5}
#dist{font-size:15px;color:#94a3b8;min-width:90px;text-align:center}
.info{display:flex;gap:14px;align-items:center;margin-top:12px;font-size:14px;color:#94a3b8}
#scan{color:#fbbf24;visibility:hidden}
.spd{width:270px;margin-top:16px}
.row{display:flex;justify-content:space-between;font-size:14px;color:#94a3b8;margin-bottom:6px}
input[type=range]{width:100%;height:32px}
</style>
</head>
<body>
<h1>عربية ESP32</h1>
<div class="sub">اضغط على السهم — لما تسيب الزرار العربية تقف</div>
<div class="pad">
<button class="up" onpointerdown="press('f')" onpointerup="release()" onpointerleave="release()" onpointercancel="release()">&#9650;</button>
<button class="left" onpointerdown="press('l')" onpointerup="release()" onpointerleave="release()" onpointercancel="release()">&#9664;</button>
<button class="stop" onclick="press('s');release()">STOP</button>
<button class="right" onpointerdown="press('r')" onpointerup="release()" onpointerleave="release()" onpointercancel="release()">&#9654;</button>
<button class="down" onpointerdown="press('b')" onpointerup="release()" onpointerleave="release()" onpointercancel="release()">&#9660;</button>
</div>
<div class="bar">
<button id="modeBtn" onclick="toggleMode()">الوضع: يدوي</button>
<div id="dist">-- سم</div>
</div>
<div class="info">
<span id="ang">السيرفو 90&deg;</span>
<span id="scan">بيفحص الطريق...</span>
</div>
<div class="spd">
<div class="row"><span>السرعة</span><span id="sv">70%</span></div>
<input id="sl" type="range" min="0" max="100" value="70" oninput="setSpeed(this.value)">
</div>
<script>
var held=null,spd=70,hb=null,auto=false;
function send(q){fetch('/cmd?'+q).catch(function(){});}
function press(d){if(auto)setAuto(false);held=d;send('d='+d+'&s='+spd);clearInterval(hb);
hb=setInterval(function(){if(held)send('d='+held+'&s='+spd);},400);}
function release(){if(!held)return;held=null;clearInterval(hb);send('d=s&s='+spd);}
function setSpeed(v){spd=parseInt(v,10);document.getElementById('sv').textContent=v+'%';
if(held)send('d='+held+'&s='+spd);}
function setAuto(on){auto=on;fetch('/mode?m='+(on?'auto':'manual')).catch(function(){});
var b=document.getElementById('modeBtn');b.textContent='الوضع: '+(on?'تلقائي':'يدوي');
b.className=on?'auto':'';}
function toggleMode(){setAuto(!auto);}
setInterval(function(){fetch('/dist').then(function(r){return r.json();}).then(function(j){
document.getElementById('dist').textContent=(j.d>0?j.d.toFixed(0):'--')+' سم';
document.getElementById('ang').textContent='السيرفو '+j.ang+'\u00B0';
document.getElementById('scan').style.visibility=j.scan?'visible':'hidden';
if(!!j.auto!==auto){auto=!!j.auto;var b=document.getElementById('modeBtn');
b.textContent='الوضع: '+(auto?'تلقائي':'يدوي');b.className=auto?'auto':'';}}).catch(function(){});},700);
</script>
</body>
</html>
)rawliteral";

/* ------------------------------------------------------------
   معالج الصفحة الرئيسية
   ------------------------------------------------------------ */
void handleRoot() {
  server.send_P(200, "text/html; charset=utf-8", INDEX_HTML);
}

/* ------------------------------------------------------------
   معالج الأوامر: /cmd?d=f&s=70
   أي أمر حركة وهو في الوضع التلقائي بيرجعه يدوي
   ------------------------------------------------------------ */
void handleCmd() {
  String d = server.arg("d");
  if (server.hasArg("s")) {
    int s = server.arg("s").toInt();
    if (s >= 0 && s <= 100) speedPercent = s;
  }
  char c = (d.length() > 0) ? d[0] : 's';
  if (c != 'f' && c != 'b' && c != 'l' && c != 'r' && c != 's') c = 's';

  if (autoMode) setMode(false);        // التحكم اليدوي بياخد الأولوية

  lastCmd   = c;
  lastCmdMs = millis();
  applyCmd(c, speedPercent);
  server.send(200, "text/plain", "ok");
}

/* ------------------------------------------------------------
   معالج الوضع: /mode?m=auto أو /mode?m=manual
   ------------------------------------------------------------ */
void handleMode() {
  String m = server.arg("m");
  setMode(m == "auto" || m == "1");
  server.send(200, "text/plain", "ok");
}

/* ------------------------------------------------------------
   معالج الحالة: بيرجع JSON للصفحة
   d = المسافة | ang = زاوية السيرفو | scan = بيمسح دلوقتي | auto = الوضع
   الصفحة بتقراه كل 0.7 ثانية
   ------------------------------------------------------------ */
void handleDist() {
  String j = "{\"d\":";
  j += String(lastDist, 1);
  j += ",\"ang\":";
  j += String(servoAngle);
  j += ",\"scan\":";
  j += ((autoMode && aState == A_SWEEP) ? "1" : "0");
  j += ",\"auto\":";
  j += (autoMode ? "1" : "0");
  j += "}";
  server.send(200, "application/json", j);
}

/* ------------------------------------------------------------
   أوامر السيريال: نفس الحروف + a لتشغيل/إيقاف التلقائي
   مفيدة لو مفيش موبايل جنبك
   ------------------------------------------------------------ */
void handleSerial() {
  while (Serial.available()) {
    char c = Serial.read();
    if (c == '\n' || c == '\r') continue;
    if (c >= '0' && c <= '9') {
      speedPercent = (c - '0') * 10;
      Serial.print("Speed: "); Serial.print(speedPercent); Serial.println("%");
      if (!autoMode) applyCmd(lastCmd, speedPercent);
    } else {
      c = tolower(c);
      if (c == 'a') {                       // تبديل الوضع
        setMode(!autoMode);
      } else if (c == 'f' || c == 'b' || c == 'l' || c == 'r' || c == 's') {
        if (autoMode) setMode(false);
        lastCmd = c;
        lastCmdMs = millis();
        applyCmd(c, speedPercent);
        Serial.print("CMD: "); Serial.println(c);
      }
    }
  }
}

/* ============================================================
   setup — بيتنفذ مرة واحدة عند التشغيل
   ============================================================ */
void setup() {
  Serial.begin(115200);
  delay(300);

  // ===== السيرفو =====
  // بنعمله attach الأول قبل الـ PWM بتاع الموتورات
  scanServo.setPeriodHertz(50);                 // السيرفو بيشتغل على 50 هرتز
  int servoCh = scanServo.attach(PIN_SERVO, 500, 2400);   // 500..2400 ميكروثانية
  scanServo.write(SERVO_CENTER);                // يبدأ من النص
  Serial.print("Servo channel: "); Serial.println(servoCh);

  // ===== أرجل الموتورات =====
  pinMode(PIN_IN1, OUTPUT);
  pinMode(PIN_IN2, OUTPUT);
  pinMode(PIN_IN3, OUTPUT);
  pinMode(PIN_IN4, OUTPUT);
  digitalWrite(PIN_IN1, LOW);
  digitalWrite(PIN_IN2, LOW);
  digitalWrite(PIN_IN3, LOW);
  digitalWrite(PIN_IN4, LOW);

  pwmInit(PIN_ENA, CH_ENA);
  pwmInit(PIN_ENB, CH_ENB);
  pwmSet(PIN_ENA, CH_ENA, 0);
  pwmSet(PIN_ENB, CH_ENB, 0);

  // ===== أرجل الحساس =====
  pinMode(PIN_TRIG, OUTPUT);
  pinMode(PIN_ECHO, INPUT);
  digitalWrite(PIN_TRIG, LOW);

  // ===== الشبكة: البورد بيعمل شبكة بنفسه =====
  WiFi.mode(WIFI_AP);
  bool ok = WiFi.softAP(AP_SSID, AP_PASS);
  Serial.println();
  if (!ok) {
    Serial.println("!! الشبكة ما اشتغلتش — اعمل ريستارت للبورد");
  } else {
    Serial.print("WiFi: "); Serial.println(AP_SSID);
    Serial.print("Password: "); Serial.println(AP_PASS);
    Serial.print("IP: http://"); Serial.println(WiFi.softAPIP());
  }

  // ===== السيرفر =====
  server.on("/", handleRoot);
  server.on("/cmd", handleCmd);
  server.on("/mode", handleMode);
  server.on("/dist", handleDist);
  server.begin();
  Serial.println("Server started");
}

/* ============================================================
   loop — بيلف على طول
   ترتيبه مهم: نخدم الصفحة الأول، وبعدين نقرا المسافة،
   وبعدين نشغّل الوضع التلقائي أو الووتش دوج اليدوي
   ============================================================ */
void loop() {
  server.handleClient();
  handleSerial();

  // ===== بنقرا المسافة كل 60 مللي ثانية على الأقل =====
  // في الوضعين، عشان الصفحة تعرض المسافة دايماً
  static unsigned long lastRead = 0;
  if (millis() - lastRead > 60) {
    lastRead = millis();
    lastDist = readDistanceCm();
  }

  if (autoMode) {
    autoLoop();                       // التلقائي بيدير الموتورات بنفسه
  } else if (lastCmd != 's' && (millis() - lastCmdMs > WATCHDOG_MS)) {
    lastCmd = 's';                    // ووتش دوج الوضع اليدوي
    applyCmd('s', 0);
    Serial.println("Watchdog: stop");
  }
}
