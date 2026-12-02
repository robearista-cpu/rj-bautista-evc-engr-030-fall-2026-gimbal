// Two-axis analog stick on the host ESP32-C3 Super Mini.
#include "ControllerBleTransport.h"
#include "ViewerTelemetry.h"
#include <esp_system.h>
#include <math.h>

constexpr uint8_t PIN_X = 0, PIN_Y = 1, PIN_SW = 3;
constexpr bool REVERSE_PAN = false, REVERSE_TILT = false;
constexpr float DEAD_ZONE = 0.10f;
constexpr float PAN_SPEED = 60.0f, TILT_SPEED = 90.0f; // nominal degrees/second at full stick
constexpr int ADC_MAX = 4095;

ControllerBleTransport ble;
ViewerTelemetry viewer;
int centerX, centerY;
bool centering, sawCenter, moving, haveReply, buttonDown;
float panTarget = SERVO_CENTER, tiltTarget = SERVO_CENTER;
StatusPacket reply{};
uint32_t generation, session, sequence, lastReplyMs, connectedAt, lastTick, firstHoldSequence;
uint32_t firstCenterSequence;

bool calibrateCenter() {
  int lowX=ADC_MAX, highX=0, lowY=ADC_MAX, highY=0;
  long totalX=0, totalY=0;
  for (int i=0; i<64; ++i) {
    int x=analogRead(PIN_X), y=analogRead(PIN_Y);
    lowX=min(lowX,x); highX=max(highX,x); lowY=min(lowY,y); highY=max(highY,y);
    totalX+=x; totalY+=y;
    delay(5);
  }
  centerX=totalX/64; centerY=totalY/64;
  return lowX>400 && highX<ADC_MAX-400 && lowY>400 && highY<ADC_MAX-400 &&
         highX-lowX<200 && highY-lowY<200;
}

float stickAxis(int pin, int center, bool reversed) {
  int sum=0;
  for (int i=0; i<4; ++i) sum+=analogRead(pin);
  const float offset=sum/4.0f-center;
  const float fraction=offset/(offset>=0 ? ADC_MAX-center : center);
  return reversed ? -fraction : fraction;
}

float steeringRate(float fraction) {
  const float travel=fabsf(fraction);
  if (travel<=DEAD_ZONE) return 0;
  return copysignf((travel-DEAD_ZONE)/(1-DEAD_ZONE),fraction);
}

StickReading stickReading(float axisX, float axisY) {
  return {STICK_TAG,int8_t(lroundf(100*axisX)),int8_t(lroundf(100*axisY)),
          uint8_t((buttonDown?STICK_DOWN:0) | (centering?STICK_CENTERING:0))};
}

float advance(float target, float delta, float low, float high) {
  // A previous pan endpoint test may have left the receiver outside the normal
  // range. Only permit inward movement there, without jumping to an endpoint.
  const float floor=fminf(target,low), ceiling=fmaxf(target,high);
  return fminf(ceiling,fmaxf(floor,target+delta));
}

bool buttonPressed() {
  static bool last=HIGH, stable=HIGH;
  static uint32_t changed;
  const bool level=digitalRead(PIN_SW);
  if (level!=last) { last=level; changed=millis(); }
  if (stable!=level && millis()-changed>=30) {
    stable=level;
    buttonDown=stable==LOW;
    return buttonDown;
  }
  return false;
}

void setup() {
  Serial.begin(115200);
  pinMode(PIN_SW, INPUT_PULLUP);
  analogReadResolution(12);
  analogSetPinAttenuation(PIN_X, ADC_11db);
  analogSetPinAttenuation(PIN_Y, ADC_11db);
  delay(500);
  while (!calibrateCenter()) {
    Serial.println("Waiting for a steady centered thumbstick on GPIO0/GPIO1.");
    delay(300);
  }
  Serial.printf("Stick centered at %d/%d. Searching for the gimbal.\n",centerX,centerY);
  if (!ble.begin()) {
    Serial.println("BLE initialization failed. Reset the host to retry.");
    while (true) delay(500);
  }
  if (!viewer.begin()) Serial.println("Viewer service failed to start.");
}

void loop() {
  const bool clicked=buttonPressed();
  if (!ble.poll()) {
    centering=false;
    viewer.publish(millis(),false,false,reply,
        stickReading(stickAxis(PIN_X,centerX,REVERSE_PAN),stickAxis(PIN_Y,centerY,REVERSE_TILT)));
    delay(4); return;
  }
  if (generation!=ble.connectionId()) {
    generation=ble.connectionId(); session=esp_random(); sequence=0;
    sawCenter=false; moving=false; centering=false; haveReply=false; firstHoldSequence=1;
    connectedAt=millis();
  }
  ReceivedStatus received;
  while (ble.receive(received)) {
    if (received.packet.session!=session ||
        (haveReply && int32_t(received.packet.sequence-reply.sequence)<=0)) continue;
    reply=received.packet; lastReplyMs=received.receivedAt; haveReply=true;
  }
  const uint32_t now=millis();
  if (now-(haveReply ? lastReplyMs : connectedAt)>2000) {
    ble.disconnect();
    return;
  }
  const bool usable=haveReply && now-lastReplyMs<LINK_TIMEOUT_MS && !(reply.flags & STATUS_LOCAL);
  if (clicked && usable) {
    centering=true; moving=false; sawCenter=false;
    firstCenterSequence=sequence+1;
  }
  if (!usable) centering=false;
  if (centering && int32_t(reply.sequence-firstCenterSequence)>=0 &&
      (reply.flags & STATUS_ACTIVE) && reply.pan==SERVO_CENTER && reply.tilt==SERVO_CENTER) {
    centering=false;
    firstHoldSequence=sequence+1;
  }
  const uint32_t elapsed=now-lastTick;
  if (elapsed<SEND_PERIOD_MS) { delay(1); return; }
  lastTick=now;
  const float axisX=stickAxis(PIN_X,centerX,REVERSE_PAN);
  const float axisY=stickAxis(PIN_Y,centerY,REVERSE_TILT);
  const float x=steeringRate(axisX), y=steeringRate(axisY);
  const bool neutral=(x==0 && y==0);
  if (!usable || centering) sawCenter=false;
  else if (neutral) sawCenter=true;

  if (!sawCenter || neutral) {
    if (moving) firstHoldSequence=sequence+1;
    moving=false;
  } else if (!moving && !(reply.flags & STATUS_ACTIVE) &&
             int32_t(reply.sequence-firstHoldSequence)>=0) {
    panTarget=reply.pan; tiltTarget=reply.tilt;
    moving=true;
  }

  uint8_t flags=0;
  if (centering) {
    panTarget=tiltTarget=SERVO_CENTER;
    flags=COMMAND_ENABLE;
  } else if (moving) {
    const float dt=min(elapsed,uint32_t(40))*0.001f;
    panTarget=advance(panTarget,x*PAN_SPEED*dt,SERVO_MIN_DEG,SERVO_MAX_DEG);
    tiltTarget=advance(tiltTarget,y*TILT_SPEED*dt,TEST_MIN_DEG,TEST_MAX_DEG);
    flags=COMMAND_ENABLE;
  } else if (haveReply) {
    panTarget=reply.pan; tiltTarget=reply.tilt;
  }
  int16_t pan=lroundf(panTarget), tilt=lroundf(tiltTarget);
  if (pan<0 || pan>180 || tilt<0 || tilt>180) flags|=COMMAND_EXTENDED;
  ThumbCommand cmd={{PACKET_MAGIC,PROTOCOL_VERSION,flags,session,++sequence,pan,tilt},
                    stickReading(axisX,axisY)};
  ble.send(cmd);
  viewer.publish(now,ble.connected(),haveReply && now-lastReplyMs<LINK_TIMEOUT_MS,reply,cmd.stick);

  static uint32_t lastLog;
  if (Serial && now-lastLog>=500) {
    lastLog=now;
    const char *mode=!usable ? "WAITING FOR REMOTE" : centering ? "CENTERING" :
                     !sawCenter ? "CENTER STICK" : moving ? "MOVING" : "HOLD";
    Serial.printf("%s  stick %.2f / %.2f  target %d / %d\n",mode,x,y,pan,tilt);
  }
  delay(1);
}
