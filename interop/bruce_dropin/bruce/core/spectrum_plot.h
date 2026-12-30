#pragma once
#include <Arduino.h>
// No-op stand-in for Bruce's on-screen plot. The screen-free scanChannels()
// path does not touch it; it only needs to compile and link.
struct SpectrumPlot {
    bool begin(const char *) { return true; }
    int width() { return 240; }
    void ruler(int *, String *, int) {}
    void status(const String &) {}
    void trace(uint8_t *, uint8_t *, int, int) {}
    void pushRow(uint8_t *) {}
    void end() {}
};
