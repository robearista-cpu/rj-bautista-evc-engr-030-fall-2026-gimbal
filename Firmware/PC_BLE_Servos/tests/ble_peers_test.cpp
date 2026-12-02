#include "../ServoReceiverBLE/BlePeers.h"
#include <cassert>
#include <cstring>
#include <cstdio>
int main() {
  BlePeers peers;
  assert(peers.claimHead(1));
  const auto headEpoch=peers.headEpoch.load();
  assert(peers.claimPc(2));
  assert(!peers.claimHead(2) && !peers.claimPc(1));
  assert(!peers.claimPc(3) && !peers.claimHead(3));
  peers.disconnect(2);
  assert(peers.headConnected() && peers.headEpoch.load()==headEpoch);
  assert(peers.claimPc(2)); // A reused BLE handle has a fresh PC epoch.
  assert(peers.pcEpoch.load()==3);
  peers.disconnect(1);
  assert(!peers.headConnected() && peers.pc.load()==2);
  assert(peers.claimHead(3));
  assert(peers.headEpoch.load()==headEpoch+2);
  PcLineBuffer line;
  for (char c: "@S,3,123,1,5,0,0,0,0") if (c) assert(!line.feed(c));
  assert(!line.feed('\r'));
  assert(line.feed('\n'));
  assert(!strcmp(line.text,"@S,3,123,1,5,0,0,0,0"));
  for (int i=0;i<200;++i) assert(!line.feed('x'));
  assert(!line.feed('\n')); // An overlong command is discarded as a unit.
  assert(!line.feed('i')); assert(line.feed('\n')); assert(!strcmp(line.text,"i"));
  line.feed('@'); line.feed('S'); line.reset();
  assert(!line.feed('\n'));
  std::puts("BLE peer isolation and chunked command framing passed");
}
