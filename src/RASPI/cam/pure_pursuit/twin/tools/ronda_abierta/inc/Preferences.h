#pragma once
// Stub para el gemelo: sin NVS (no hay tabla de calibración de ToF guardada).
#include <cstddef>
class Preferences {
 public:
  bool begin(const char *, bool = false) { return false; }
  void end() {}
  size_t getBytesLength(const char *) { return 0; }
  size_t getBytes(const char *, void *, size_t) { return 0; }
  size_t putBytes(const char *, const void *, size_t) { return 0; }
  bool remove(const char *) { return false; }
  unsigned char getUChar(const char *, unsigned char d = 0) { return d; }
  size_t putUChar(const char *, unsigned char) { return 0; }
};
