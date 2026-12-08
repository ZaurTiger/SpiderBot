#include <Wire.h>
#include <Adafruit_PWMServoDriver.h>
#include <WiFi.h>
#include <WebServer.h>
#include <HTTPClient.h>
#include <atomic>
#include <math.h>
#include <stdint.h>
// Wi-Fi credentials: copy secrets.h.example to secrets.h and set your own values
#include "secrets.h"

// Sesame Robot motion adaptation
// Original project:
// https://github.com/dorianborian/sesame-robot
// Apache-2.0
// Original walking sequence: @SAIREOUS
// Original author: Dorian Todd. Licensed under Apache-2.0.
// Modified by the SpiderRobot team (see NOTICE): PCA9685 driver, new web UI,
// ESP32-CAM auto-discovery, 7-servo mode, adapted motion conversion.

// ========================================
// ORIGINAL SESAME MOVEMENTS
// ========================================

const int sesameStand[8] = {
  135,45,45,135,0,180,0,180
};

const uint8_t forwardFrames[5][8] = {
  {135,45,45,135,0,143,0,148},
  {170,18,78,106,0,143,0,148},
  {170,18,78,106,42,171,38,176},
  {102,76,10,164,42,171,38,176},
  {102,76,10,164,14,143,10,148}
};

const uint8_t backwardFrames[5][8] = {
  {135,45,45,135,0,143,0,148},
  {102,76,10,164,0,143,0,148},
  {102,76,10,164,42,171,38,176},
  {170,18,78,106,42,171,38,176},
  {170,18,78,106,14,143,10,148}
};

const uint8_t leftFrames[5][8] = {
  {135,45,45,135,0,143,0,148},
  {166,18,12,160,0,143,0,148},
  {166,18,12,160,42,171,38,176},
  {102,76,78,106,42,171,38,176},
  {102,76,78,106,14,143,10,148}
};

const uint8_t rightFrames[5][8] = {
  {135,45,45,135,0,143,0,148},
  {102,76,78,106,0,143,0,148},
  {102,76,78,106,42,171,38,176},
  {170,18,10,164,42,171,38,176},
  {170,18,10,164,14,143,10,148}
};

const uint8_t danceFrames[3][8] = {
  {90,90,90,90,160,160,10,10},
  {90,90,90,90,115,115,10,10},
  {90,90,90,90,160,160,65,65}
};

// ========================================
// ROBOT SETTINGS
// ========================================

Adafruit_PWMServoDriver pwm(0x40);
WebServer server(80);

const int channel[8] = {
  0,1,2,3,4,5,7,8
};

// CH1 disconnected

const int signJoint[8] = {
  1,0,-1,-1,1,-1,-1,-1
};

const int neutral[8] = {
  1500,1500,1500,1375,
  1500,1500,1500,1500
};

const int safeMinus[8] = {
  200,0,200,250,200,250,200,250
};

const int safePlus[8] = {
  200,0,200,250,200,250,200,250
};

const int travel[8] = {
  200,0,200,250,200,250,200,250
};

const int STAND_BEND = 50;

int standPulse(int j) {

  if(j % 2 == 0 || signJoint[j] == 0)
    return neutral[j];

  int limit = signJoint[j] > 0
    ? safePlus[j]
    : safeMinus[j];

  return neutral[j] +
    signJoint[j] * min(STAND_BEND, limit);
}

const int toJoint[8] = {
  2,6,0,4,7,3,1,5
};

const int sourceSign[8] = {
  1,1,-1,-1,1,-1,1,-1
};

const int WALK_CYCLES = 4;

const int HIP_MS = 450;
const int KNEE_MS = 400;
const int DANCE_MS = 600;
const int ARM_MS = 300;

const unsigned long HOLD_MS = 60000;

// ========================================
// ROBOT STATE
// ========================================

enum State {
  IDLE,
  ARMING,
  MOTION,
  RETURNING
};

State state = IDLE;

bool ready = false;
bool armed = false;
bool moving = false;

int pos[8];
int origin[8];
int goal[8];

int armIndex = 0;
int frame = 0;
int cycles = 0;
int swapStage = 0;

int duration = 500;
int returnStage = 0;

unsigned long start = 0;
unsigned long lastTick = 0;
unsigned long lastArm = 0;
unsigned long idleAt = 0;

String action = "";
String pending = "";
String lastWalk = "";

String message = "Ready: outputs off";

const uint8_t (*walkFrames)[8] = forwardFrames;

// ========================================
// AUTOMATIC CAMERA DISCOVERY
// ========================================

std::atomic<int> cameraHost(0);

bool isCamera(int host) {

  WiFiClient client;
  HTTPClient http;

  http.setConnectTimeout(220);
  http.setTimeout(550);

  String url =
    String("http://192.168.4.") +
    String(host) +
    "/status";

  if(!http.begin(client, url))
    return false;

  int code = http.GET();

  bool ok = false;

  if(code == 200) {

    String body = http.getString();

    ok =
      body.indexOf("\"framesize\"") >= 0 &&
      body.indexOf("\"quality\"") >= 0;
  }

  http.end();

  return ok;
}

void cameraTask(void *arg) {

  int last = 0;
  int misses = 0;

  const int preferred[] = {
    2,3,4,5,6,7,8,9,10,200
  };

  for(;;) {

    if(last && isCamera(last)) {

      cameraHost.store(last);
      misses = 0;

      vTaskDelay(pdMS_TO_TICKS(3500));

      continue;
    }

    if(last && ++misses < 2) {

      vTaskDelay(pdMS_TO_TICKS(1000));

      continue;
    }

    cameraHost.store(0);

    last = 0;
    misses = 0;

    for(int h : preferred) {

      if(isCamera(h)) {

        last = h;
        break;
      }

      vTaskDelay(pdMS_TO_TICKS(20));
    }

    if(!last) {

      for(int h = 11; h <= 254; h++) {

        if(h == 200)
          continue;

        if(isCamera(h)) {

          last = h;
          break;
        }

        vTaskDelay(pdMS_TO_TICKS(20));
      }
    }

    if(last)
      cameraHost.store(last);

    vTaskDelay(
      pdMS_TO_TICKS(last ? 3000 : 700)
    );
  }
}

// ========================================
// WEBSITE
// ========================================

const char PAGE[] = R"HTML(

<!doctype html>
<html lang="en">

<head>

<meta charset="utf-8">

<meta name="viewport"
content="width=device-width,initial-scale=1">

<title>Sesame Spider</title>

<style>

:root {
  color-scheme:dark;
  --bg:#080e18;
  --panel:#111c2c;
  --line:#26364a;
  --muted:#9aadc2;
  --accent:#48d9bd;
}

* {
  box-sizing:border-box;
}

body {
  margin:0;
  background:radial-gradient(
    ellipse at top,
    #183047 0,
    var(--bg) 55%
  );
  color:#f2f7fc;
  font:15px system-ui,-apple-system,sans-serif;
  min-height:100vh;
}

main {
  max-width:1050px;
  margin:auto;
  padding:24px 16px;
}

header {
  display:flex;
  align-items:center;
  justify-content:space-between;
  gap:12px;
  margin-bottom:24px;
}

.brand {
  display:flex;
  align-items:center;
  gap:12px;
}

.logo {
  display:grid;
  place-items:center;
  width:46px;
  height:46px;
  background:#143c40;
  border:1px solid #267b70;
  border-radius:14px;
  color:var(--accent);
  font-size:25px;
}

h1 {
  font-size:25px;
  letter-spacing:-1px;
  margin:0;
}

small,.muted {
  color:var(--muted);
}

.tag {
  font-size:11px;
  letter-spacing:1.3px;
  text-transform:uppercase;
  color:var(--muted);
}

.status {
  display:flex;
  align-items:center;
  gap:7px;
  font-size:12px;
  white-space:nowrap;
}

.dot {
  width:8px;
  height:8px;
  border-radius:50%;
  background:#f0b65e;
}

.dot.ok {
  background:var(--accent);
}

.layout {
  display:grid;
  grid-template-columns:1.45fr 1fr;
  gap:16px;
}

.panel {
  background:var(--panel);
  border:1px solid var(--line);
  border-radius:20px;
  padding:16px;
  min-width:0;
}

.head {
  display:flex;
  align-items:center;
  justify-content:space-between;
  gap:8px;
  margin-bottom:14px;
}

h2 {
  font-size:17px;
  margin:0;
}

.feed {
  aspect-ratio:4/3;
  background:#050910;
  border:1px solid #223249;
  border-radius:12px;
  position:relative;
  overflow:hidden;
  display:grid;
  place-items:center;
}

.feed img {
  position:absolute;
  width:100%;
  height:100%;
  object-fit:contain;
}

.feed img:not([src]) {
  display:none;
}

.placeholder {
  color:var(--muted);
  text-align:center;
  padding:16px;
}

.camtag {
  position:absolute;
  top:10px;
  left:10px;
  background:#08131bda;
  color:#a8f1df;
  padding:6px 9px;
  border-radius:8px;
  font-size:11px;
  letter-spacing:1px;
}

.caption {
  display:flex;
  justify-content:space-between;
  gap:10px;
  margin-top:12px;
  font-size:12px;
  color:var(--muted);
}

button {
  font:inherit;
  cursor:pointer;
  touch-action:manipulation;
  border:1px solid #36516c;
  color:#f3f8fc;
  background:#20364d;
  border-radius:13px;
  min-height:52px;
  transition:background .15s,transform .1s;
}

button:active {
  transform:scale(.96);
  background:#31516c;
}

button:focus-visible {
  outline:2px solid var(--accent);
}

button:disabled {
  opacity:.45;
  cursor:not-allowed;
}

.mini {
  min-height:32px;
  padding:5px 10px;
  font-size:12px;
  background:transparent;
}

.pad {
  display:grid;
  grid-template-columns:repeat(3,1fr);
  gap:9px;
  max-width:330px;
  margin:18px auto;
}

.arrow {
  font-size:30px;
  min-height:74px;
}

.stop {
  background:#a92d3c;
  border-color:#d14b57;
  font-weight:800;
  font-size:15px;
}

.actions {
  display:grid;
  grid-template-columns:1fr 1fr;
  gap:9px;
  margin:20px 0;
}

.dance {
  background:#53378a;
  border-color:#7958bd;
}

.center {
  background:#164b49;
  border-color:#297a70;
}

.readout {
  border-top:1px solid var(--line);
  padding-top:14px;
  min-height:80px;
  overflow-wrap:anywhere;
}

.readout p {
  margin:6px 0;
  color:#d5e2ef;
  font-size:13px;
}

footer {
  margin-top:16px;
  text-align:center;
  color:var(--muted);
  font-size:12px;
}

@media(max-width:720px) {

  main {
    padding:16px 12px;
  }

  .layout {
    grid-template-columns:1fr;
    gap:12px;
  }

  header {
    margin-bottom:16px;
  }

  .panel {
    padding:13px;
  }

  .feed {
    aspect-ratio:4/3;
    max-height:43vh;
  }

  .pad {
    margin:12px auto;
  }

  .arrow {
    min-height:62px;
  }

  .actions {
    margin:12px 0;
  }
}

</style>

</head>

<body>

<main>

<header>

  <div class="brand">

    <div class="logo">✳</div>

    <div>
      <div class="tag">IoT Robotics / V6</div>
      <h1>Sesame Spider</h1>
    </div>

  </div>

  <div class="status">

    <span class="dot" id="dot"></span>
    <span id="link">Connecting</span>

  </div>

</header>

<div class="layout">

<section class="panel">

  <div class="head">

    <h2>Camera feed</h2>

    <div>

      <button class="mini"
      id="mode"
      onclick="toggleMode()">
        MJPEG
      </button>

      <button class="mini"
      onclick="restartVideo()">
        Reconnect
      </button>

    </div>

  </div>

  <div class="feed">

    <div class="placeholder" id="camHint">
      Connecting to ESP32-CAM...
    </div>

    <img id="video" alt="">

    <span class="camtag">
      FPV / OV2640
    </span>

  </div>

  <div class="caption">

    <span>Automatic video connection</span>
    <span id="camAddr">Searching...</span>

  </div>

</section>

<section class="panel">

  <div class="head">

    <h2>Motion control</h2>
    <small>7 active joints</small>

  </div>

  <div class="pad">

    <span></span>

    <button class="arrow move"
    onclick="cmd('forward')">
      ↑
    </button>

    <span></span>

    <button class="arrow move"
    onclick="cmd('left')">
      ←
    </button>

    <button class="stop"
    onclick="cmd('stop')">
      STOP
    </button>

    <button class="arrow move"
    onclick="cmd('right')">
      →
    </button>

    <span></span>

    <button class="arrow move"
    onclick="cmd('backward')">
      ↓
    </button>

    <span></span>

  </div>

  <div class="actions">

    <button class="center move"
    onclick="cmd('center')">
      ◎ CENTER
    </button>

    <button class="dance move"
    onclick="cmd('dance')">
      ♪ DANCE
    </button>

  </div>

  <div class="readout">

    <div class="tag">Robot status</div>

    <p id="status">Connecting...</p>

    <p id="reply"></p>

  </div>

</section>

</div>

<footer>
  SpiderRobot · Local Wi-Fi · CH1 disconnected
</footer>

</main>

<script>

const $ = id => document.getElementById(id);

let host = '';
let generation = 0;
let timer = 0;
let streamMode = false;
let lastFrame = 0;

const video = $('video');

function clearVideo() {

  generation++;

  clearTimeout(timer);

  video.onload = null;
  video.onerror = null;

  video.removeAttribute('src');
}

function startVideo() {

  clearVideo();

  if(!host)
    return;

  const g = generation;

  $('camAddr').textContent = host;

  function frame() {

    if(g !== generation)
      return;

    $('camHint').textContent =
      'Connecting to camera...';

    let settled = false;

    function fail() {

      if(settled || g !== generation)
        return;

      settled = true;

      clearTimeout(timer);

      video.removeAttribute('src');

      $('camHint').textContent =
        'Reconnecting...';

      if(streamMode) {

        streamMode = false;

        $('mode').textContent = 'MJPEG';

        startVideo();

      } else {

        timer = setTimeout(frame,1000);
      }
    }

    video.onerror = fail;

    video.onload = () => {

      if(settled || g !== generation)
        return;

      settled = true;

      clearTimeout(timer);

      lastFrame = Date.now();

      $('camAddr').textContent =
        host +
        (streamMode
          ? ' · MJPEG'
          : ' · Live frames');

      if(!streamMode)
        timer = setTimeout(frame,180);
    };

    timer = setTimeout(
      fail,
      streamMode ? 6500 : 4000
    );

    video.src =
      'http://' + host +
      (streamMode
        ? ':81/stream'
        : '/capture') +
      '?t=' + Date.now();
  }

  frame();
}

function toggleMode() {

  streamMode = !streamMode;

  $('mode').textContent =
    streamMode ? 'Frames' : 'MJPEG';

  startVideo();
}

function restartVideo() {

  startVideo();
}

async function cameraPoll() {

  try {

    let r = await fetch(
      '/camera',
      {cache:'no-store'}
    );

    let ip = (await r.text()).trim();

    if(ip !== host) {

      host = ip;
      lastFrame = 0;

      if(host) {

        startVideo();

      } else {

        clearVideo();

        $('camAddr').textContent =
          'Searching...';

        $('camHint').textContent =
          'Looking for ESP32-CAM...';
      }
    }

  } catch(e) {}

  setTimeout(cameraPoll,1500);
}

cameraPoll();

async function cmd(s) {

  try {

    let r = await fetch(
      '/cmd?dir=' + s,
      {cache:'no-store'}
    );

    $('reply').textContent =
      await r.text();

  } catch(e) {

    $('reply').textContent =
      'Connection lost';
  }
}

async function poll() {

  try {

    let r = await fetch(
      '/status',
      {cache:'no-store'}
    );

    let t = await r.text();

    $('status').textContent = t;

    let good =
      r.ok &&
      !/not found|unavailable|init failed/i.test(t);

    $('dot').classList.toggle('ok',good);

    $('link').textContent =
      good ? 'Connected' : 'PCA error';

    document.querySelectorAll('.move')
      .forEach(b => b.disabled = !good);

  } catch(e) {

    $('status').textContent =
      'Connection lost';

    $('link').textContent =
      'Offline';

    $('dot').classList.remove('ok');

    document.querySelectorAll('.move')
      .forEach(b => b.disabled = true);
  }

  setTimeout(poll,600);
}

poll();

</script>

</body>
</html>

)HTML";

// ========================================
// SERVO CONTROL
// ========================================

void report(const String &s) {

  message = s;
  Serial.println(s);
}

int bounded(int j,int p) {

  return constrain(
    p,
    neutral[j] - safeMinus[j],
    neutral[j] + safePlus[j]
  );
}

void writeJoint(int j,int p) {

  // Disabled broken servo CH1
  if(j == 1)
    return;

  pwm.writeMicroseconds(
    channel[j],
    bounded(j,p)
  );
}

void releaseAll() {

  if(!ready)
    return;

  for(int j = 0; j < 8; j++) {

    pwm.setPWM(
      channel[j],
      0,
      4096
    );
  }
}

void off(const String &s) {

  releaseAll();

  state = IDLE;
  armed = false;
  moving = false;

  pending = "";
  action = "";
  lastWalk = "";

  for(int j = 0; j < 8; j++) {

    pos[j] = neutral[j];
    goal[j] = neutral[j];
  }

  report(s);
}

void holdTargets() {

  for(int j = 0; j < 8; j++)
    goal[j] = pos[j];
}

void beginMove(int ms) {

  for(int j = 0; j < 8; j++) {

    goal[j] = bounded(j,goal[j]);

    origin[j] = pos[j];
  }

  duration = ms;
  start = millis();
  moving = true;
}

// ========================================
// SESAME MOVEMENT CONVERSION
// ========================================

int convert(int i,int angle,bool dance) {

  int j = toJoint[i];

  if(j % 2 && !dance) {

    int lift =
      (angle - sesameStand[i]) *
      sourceSign[i];

    if(lift < 20)
      return standPulse(j);

    return bounded(
      j,
      neutral[j] +
      signJoint[j] * travel[j]
    );
  }

  int divisor = dance
    ? ((j % 2) ? 180 : 45)
    : ((j % 2) ? 42 : 35);

  int delta = (int)roundf(

    (angle - sesameStand[i]) *
    sourceSign[i] *
    signJoint[j] *
    travel[j] /
    float(divisor)

  );

  return bounded(
    j,
    (j % 2 ? standPulse(j) : neutral[j])
    + delta
  );
}

void fullFrame(const uint8_t *f,bool dance) {

  for(int i = 0; i < 8; i++) {

    int j = toJoint[i];

    goal[j] = convert(i,f[i],dance);
  }
}

void finishMotion() {

  state = RETURNING;
  returnStage = 0;

  holdTargets();

  for(int j = 1; j < 8; j += 2)
    goal[j] = standPulse(j);

  beginMove(KNEE_MS);

  report("Finishing: lower legs");
}

// ========================================
// WALKING
// ========================================

void planWalk() {

  holdTargets();

  if(frame == 2 || frame == 4) {

    if(swapStage == 0) {

      for(int i = 0; i < 8; i++) {

        int j = toJoint[i];

        if(j % 2)
          goal[j] = standPulse(j);
      }

    } else {

      fullFrame(
        walkFrames[frame],
        false
      );
    }

  } else {

    fullFrame(
      walkFrames[frame],
      false
    );
  }

  beginMove(
    (frame == 1 || frame == 3)
    ? HIP_MS
    : KNEE_MS
  );

  report(
    action +
    String(" | frame ") +
    String(frame + 1) +
    String(" | cycle ") +
    String(cycles + 1)
  );
}

// ========================================
// DANCE
// ========================================

void planDance() {

  holdTargets();

  fullFrame(
    danceFrames[frame],
    true
  );

  beginMove(DANCE_MS);

  report(
    String("Dance on stand | frame ") +
    String(frame + 1)
  );
}

void startAction(const String &s) {

  bool continuing =
    armed &&
    s != "dance" &&
    lastWalk == s;

  action = s;

  frame = continuing ? 1 : 0;

  cycles = 0;
  swapStage = 0;

  state = MOTION;

  lastWalk = s;

  if(s == "dance") {

    planDance();
    return;
  }

  if(s == "forward")
    walkFrames = forwardFrames;

  else if(s == "backward")
    walkFrames = backwardFrames;

  else if(s == "left")
    walkFrames = leftFrames;

  else
    walkFrames = rightFrames;

  planWalk();
}

// ========================================
// CENTERING
// ========================================

void arm(const String &s) {

  off("Preparing: support body");

  pending = s;
  state = ARMING;
  armIndex = 0;

  lastArm = millis() - ARM_MS;
}

void updateArm() {

  if(state != ARMING)
    return;

  if(millis() - lastArm < ARM_MS)
    return;

  lastArm = millis();

  if(armIndex < 8) {

    pos[armIndex] =
      standPulse(armIndex);

    goal[armIndex] =
      standPulse(armIndex);

    writeJoint(
      armIndex,
      pos[armIndex]
    );

    armIndex++;

    return;
  }

  armed = true;
  state = IDLE;
  idleAt = millis();

  String s = pending;

  pending = "";

  if(s == "center")
    report("Centered - holding pose");

  else
    startAction(s);
}

// ========================================
// MOVEMENT FRAME PROCESSING
// ========================================

void nextFrame() {

  if(state == RETURNING) {

    state = IDLE;

    idleAt = millis();

    report("Finished - holding pose");

    return;
  }

  if(state != MOTION)
    return;

  if(action == "dance") {

    if(frame == 0) {

      frame = 1;

    } else if(frame == 1) {

      frame = 2;

    } else {

      if(++cycles >= 5) {

        finishMotion();
        return;
      }

      frame = 1;
    }

    planDance();

    return;
  }

  if(
    (frame == 2 || frame == 4) &&
    swapStage == 0
  ) {

    swapStage = 1;

    planWalk();

    return;
  }

  swapStage = 0;

  frame++;

  if(frame >= 5) {

    if(++cycles >= WALK_CYCLES) {

      finishMotion();

      return;
    }

    frame = 1;
  }

  planWalk();
}

void updateMotion() {

  if(!moving)
    return;

  unsigned long now = millis();

  if(now - lastTick < 20)
    return;

  lastTick = now;

  float t =
    float(now - start) / duration;

  if(t > 1)
    t = 1;

  float f = t * t * (3 - 2 * t);

  for(int j = 0; j < 8; j++) {

    int p = (int)roundf(

      origin[j] +
      (goal[j] - origin[j]) * f

    );

    if(p != pos[j]) {

      pos[j] = p;

      writeJoint(j,p);
    }
  }

  if(t >= 1) {

    moving = false;

    nextFrame();
  }
}

// ========================================
// WEB COMMANDS
// ========================================

void reply(int code,const String &s) {

  server.send(
    code,
    "text/plain",
    s
  );
}

void command() {

  String s = server.arg("dir");

  if(s == "stop") {

    off("STOP - PWM off");

    reply(200,message);

    return;
  }

  if(!ready) {

    reply(
      503,
      "PCA9685 unavailable"
    );

    return;
  }

  if(
    s != "forward" &&
    s != "backward" &&
    s != "left" &&
    s != "right" &&
    s != "center" &&
    s != "dance"
  ) {

    reply(
      400,
      "Unknown command"
    );

    return;
  }

  if(state != IDLE) {

    reply(
      409,
      "Busy - use STOP or see live status"
    );

    return;
  }

  if(s == "center" || !armed)
    arm(s);

  else
    startAction(s);

  reply(200,message);
}

// ========================================
// SETUP
// ========================================

void setup() {

  Serial.begin(115200);

  Wire.begin(21,22);

  Wire.beginTransmission(0x40);

  ready = (Wire.endTransmission() == 0);

  if(ready) {

    ready = pwm.begin();

    if(ready) {

      pwm.setPWMFreq(50);

      delay(100);

      off("Ready - PWM off");
    }
  }

  if(!ready)
    report("PCA9685 not found / init failed");

  WiFi.mode(WIFI_AP);

  // Wi-Fi credentials live in secrets.h (not committed to git)
  WiFi.softAP(
    WIFI_SSID,
    WIFI_PASS
  );

  server.on("/",[]() {

    server.send(
      200,
      "text/html",
      PAGE
    );
  });

  server.on("/cmd",command);

  server.on("/status",[]() {

    reply(200,message);
  });

  // Return automatically detected camera IP

  server.on("/camera",[]() {

    int h = cameraHost.load();

    reply(

      200,

      h
        ? String("192.168.4.") + String(h)
        : String("")

    );
  });

  server.begin();

  // Camera detection runs independently
  // from the motor control loop.

  xTaskCreate(
    cameraTask,
    "cameraFinder",
    6144,
    nullptr,
    1,
    nullptr
  );

  Serial.println("====================");

  Serial.println("SESAME SPIDER V6");

  Serial.println("Automatic camera discovery");

  Serial.println(WiFi.softAPIP());

  Serial.println("====================");
}

// ========================================
// MAIN LOOP
// ========================================

void loop() {

  server.handleClient();

  if(ready) {

    updateArm();

    updateMotion();

    if(
      state == IDLE &&
      armed &&
      millis() - idleAt >= HOLD_MS
    ) {

      off("Idle timeout - PWM off");
    }
  }

  delay(2);
}