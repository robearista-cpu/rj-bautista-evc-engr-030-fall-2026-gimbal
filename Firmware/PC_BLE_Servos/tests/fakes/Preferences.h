#pragma once
#include <map>
#include <string>
#include <vector>
#include <cstring>
#include <cstdint>

class Preferences {
 public:
  inline static bool failWrites=false;
  inline static unsigned writes=0;
  bool begin(const char *, bool) { return true; }
  void end() {}
  size_t getBytesLength(const char *key) { return data[key].size(); }
  size_t getBytes(const char *key, void *destination, size_t size) {
    if (data[key].size()!=size) return 0;
    memcpy(destination,data[key].data(),size); return size;
  }
  size_t putBytes(const char *key, const void *source, size_t size) {
    if (failWrites) return 0;
    const auto *bytes=static_cast<const uint8_t *>(source);
    data[key]=std::vector<uint8_t>(bytes,bytes+size); ++writes; return size;
  }
 private:
  inline static std::map<std::string,std::vector<uint8_t>> data;
};
