// Head-mounted ESP32-C3. BNO085 UART-RVC TX/SDA -> GPIO4. USB CDC is independent.
#include "ControllerBleTransport.h"
#include <esp_system.h>
#include <math.h>

constexpr int IMU_RX = 4, UNUSED_UART_TX = 5, BUTTON = 3;
constexpr int PAN_FORWARD = 90, TILT_FORWARD = 90;
constexpr float PAN_GAIN = 1.0f, TILT_GAIN = 1.0f;  // negate to reverse an axis
constexpr float RAD = PI / 180.0f;
constexpr uint32_t IMU_TIMEOUT = 150;
ControllerBleTransport ble;
HeadSample sample = {PACKET_MAGIC, PROTOCOL_VERSION};
bool bleReady, haveSample, haveStatus, armed, released;
uint8_t windowBytes[19], used, lastIndex;
uint32_t session, seq, generation, connectedAt, lastStatus, lastSequence, lastSend, lastHeadSend;
int pan = PAN_FORWARD, tilt = TILT_FORWARD;
float neutral[3][3];
float unwrappedYaw, lastAzimuth;

int16_t littleSigned(const uint8_t *p) { return int16_t(p[0] | (uint16_t(p[1]) << 8)); }

void consume(uint8_t b) {
  windowBytes[used++] = b;
  if (used < 19) return;
  uint8_t sum = 0;
  for (int i=2; i<18; ++i) sum += windowBytes[i];
  if (windowBytes[0] != 0xAA || windowBytes[1] != 0xAA || sum != windowBytes[18]) {
    memmove(windowBytes, windowBytes+1, 18); used = 18; return;
  }
  used = 0;
  if (haveSample && lastIndex == windowBytes[2]) return;
  const int y = littleSigned(windowBytes+3), p = littleSigned(windowBytes+5), r = littleSigned(windowBytes+7);
  if (abs(y)>18000 || abs(p)>9000 || abs(r)>18000) return;
  lastIndex = windowBytes[2]; haveSample = true;
  sample.sampleMs = millis(); sample.yaw = y; sample.pitch = p; sample.roll = r;
  sample.ax = littleSigned(windowBytes+9); sample.ay = littleSigned(windowBytes+11);
  sample.az = littleSigned(windowBytes+13);
}

// Columns of the neutral orientation are forward, left, up in world coordinates.
// Positive user pitch points up. Rotate those axes by roll to allow a tilted neutral pose.
void captureNeutral() {
  unwrappedYaw = lastAzimuth = 0;
  float y=sample.yaw*.01f*RAD, p=sample.pitch*.01f*RAD, r=sample.roll*.01f*RAD;
  float cy=cosf(y), sy=sinf(y), cp=cosf(p), sp=sinf(p), cr=cosf(r), sr=sinf(r);
  float f[3]={cy*cp,sy*cp,sp}, left[3]={-sy,cy,0}, up[3]={-cy*sp,-sy*sp,cp};
  for(int j=0;j<3;j++) {
    neutral[0][j]=f[j]; neutral[1][j]=cr*left[j]+sr*up[j]; neutral[2][j]=cr*up[j]-sr*left[j];
  }
}

void track() {
  float y=sample.yaw*.01f*RAD, p=sample.pitch*.01f*RAD;
  float f[3]={cosf(y)*cosf(p),sinf(y)*cosf(p),sinf(p)}, local[3]={};
  for(int a=0;a<3;a++) for(int j=0;j<3;j++) local[a]+=neutral[a][j]*f[j];
  float horizontal = hypotf(local[0],local[1]);
  if(horizontal>0.02f) {
    const float azimuth = atan2f(local[1],local[0])/RAD;
    unwrappedYaw += remainderf(azimuth-lastAzimuth,360.0f);
    lastAzimuth = azimuth;
    pan = constrain(lroundf(PAN_FORWARD+PAN_GAIN*unwrappedYaw),0L,180L);
  }
  tilt = constrain(lroundf(TILT_FORWARD+TILT_GAIN*atan2f(local[2],horizontal)/RAD),-90L,270L);
}
bool freshImu() { return haveSample && millis()-sample.sampleMs < IMU_TIMEOUT; }
bool freshReceiver() { return ble.connected() && haveStatus && millis()-lastStatus < LINK_TIMEOUT_MS; }

void action(uint8_t key) {
  if (key == 'x' || key == 'v') { armed=false; if(key=='v') released=true; }
  if (key == 'i' && freshImu() && freshReceiver()) {
    captureNeutral(); pan=PAN_FORWARD; tilt=TILT_FORWARD; armed=true; released=false;
  }
}
void button() {
  static bool previous=HIGH, stable=HIGH;
  static uint32_t changed;
  bool level=digitalRead(BUTTON);
  if (level!=previous) { previous=level; changed=millis(); }
  if (level!=stable && millis()-changed>=30) {
    stable=level;
    if (stable==LOW) action(armed?'x':'i');
  }
}
void setup() {
  Serial.begin(115200); Serial1.begin(115200,SERIAL_8N1,IMU_RX,UNUSED_UART_TX);
  pinMode(BUTTON, INPUT_PULLUP);
  bleReady=ble.begin(); session=esp_random();
  Serial.println("BNO085 head: i = face forward/track, x = hold, v = release");
}
void loop() {
  if (!freshImu() || !freshReceiver()) armed=false;
  if (bleReady) ble.poll();
  if (generation != ble.connectionId()) {
    generation=ble.connectionId(); connectedAt=millis(); haveStatus=false; armed=false;
    // Discard samples queued during discovery. Wait for a new RVC frame.
    while (Serial1.available()) Serial1.read();
    haveSample=false; used=0;
  }
  while(Serial1.available()) consume(uint8_t(Serial1.read()));
  ReceivedStatus s;
  while(ble.receive(s)) {
    if(s.packet.session==session && (!haveStatus || int32_t(s.packet.sequence-lastSequence)>0)) {
      lastSequence=s.packet.sequence; haveStatus=true; lastStatus=s.receivedAt;
    }
  }
  if (!freshImu() || !freshReceiver()) armed=false;
  uint8_t key;
  while(ble.remoteKey(key)) action(key);
  while(Serial.available()) action(Serial.read());
  button();
  if (armed) track();
  uint32_t now=millis();
  if (ble.connected() && now-lastSend>=SEND_PERIOD_MS) {
    lastSend=now;
    uint8_t flags=released?COMMAND_RELEASE:(armed?COMMAND_ENABLE:0);
    if (tilt<0 || tilt>180) flags|=COMMAND_EXTENDED;
    ControlPacket cmd={PACKET_MAGIC,PROTOCOL_VERSION,flags,session,++seq,int16_t(pan),int16_t(tilt)};
    ble.send(cmd);
  }
  if (ble.connected() && now-lastHeadSend>=50) {
    lastHeadSend=now; sample.flags=(freshImu()?1:0)|(armed?2:0);
    if(!ble.sendHead(sample)) ble.disconnect();
  }
  if (ble.connected() && now-(haveStatus?lastStatus:connectedAt)>2000) ble.disconnect();
  delay(1);
}
