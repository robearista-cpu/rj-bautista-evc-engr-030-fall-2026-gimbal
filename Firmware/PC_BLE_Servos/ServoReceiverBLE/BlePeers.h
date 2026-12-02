#pragma once
#include <atomic>
#include <stdint.h>

// BLE callbacks serialize role changes. The servo loop reads atomic snapshots.
struct BlePeers {
  static constexpr uint16_t NONE=0xffff;
  std::atomic<uint16_t> head{NONE}, pc{NONE};
  std::atomic<uint32_t> headEpoch{0}, pcEpoch{0};
  bool headConnected() const { return head.load()!=NONE; }
  bool claimHead(uint16_t handle) {
    if (handle==NONE || pc.load()==handle) return false;
    if (head.load()==handle) return true;
    if (head.load()!=NONE) return false;
    headEpoch.fetch_add(1); head.store(handle); return true;
  }
  bool claimPc(uint16_t handle) {
    if (handle==NONE || head.load()==handle) return false;
    if (pc.load()==handle) return true;
    if (pc.load()!=NONE) return false;
    pcEpoch.fetch_add(1); pc.store(handle); return true;
  }
  void disconnect(uint16_t handle) {
    if (head.load()==handle) { head.store(NONE); headEpoch.fetch_add(1); }
    if (pc.load()==handle) { pc.store(NONE); pcEpoch.fetch_add(1); }
  }
};

// Each input source has its own line buffer; fragments never cross connections.
class PcLineBuffer {
 public:
  char text[128]{};
  bool feed(char c) {
    if (c=='\r') return false;
    if (c=='\n') {
      text[length]='\0';
      const bool ready=!overflow && length>0;
      length=0; overflow=false; return ready;
    }
    if (c<32 || c>126 || length>=sizeof(text)-1) overflow=true;
    if (!overflow) text[length++]=c;
    return false;
  }
  void reset() { length=0; overflow=false; }
 private:
  unsigned length=0;
  bool overflow=false;
};
