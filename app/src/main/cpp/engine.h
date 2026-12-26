// Optical record playback: turns frames of a spinning record into audio.
#pragma once
#include <cstdint>
#include <functional>
#include <string>
#include <vector>

namespace vinyl {

extern void (*logSink)(const char*);      // where diagnostics go; stderr by default
void logLine(const char*);

struct Input {
    const uint8_t* px = nullptr;   // count * height * width luma bytes, grooves roughly vertical
    int width = 0, height = 0, count = 0;
    std::vector<double> time;      // seconds, one per frame
};

struct Options {
    int threads = 4;
    bool brightGrooves = false;    // grooves are lighter than the land between them
    std::function<void(float, const std::string&)> progress;
    std::function<bool()> cancelled;
};

struct Result {
    bool ok = false;
    std::string error;             // plain-language reason when !ok
    std::vector<float> audio;      // mono, [-1, 1]
    int sampleRate = 24000;
    // diagnostics
    double rpm = 0, rowsPerTurn = 0, pitchPx = 0, matchQuality = 0, closure = 0;
    int framesUsed = 0, turns = 0;
    std::vector<double> t;         // angular position per frame, rows
    std::vector<uint8_t> good;
};

struct Quality {                   // live viewfinder feedback for a single frame
    float pitchPx = 0;             // pixels between grooves, 0 if none found
    float contrast = 0;            // groove contrast relative to brightness
    float coverage = 0;            // fraction of the picture with readable grooves
    float angleDeg = 0;            // tilt of the grooves away from vertical
    float brightness = 0, clipped = 0;
};

Result reconstruct(const Input& in, const Options& opt);
Quality inspect(const uint8_t* px, int width, int height, int stride);

}  // namespace vinyl
