#include "hud/analog_rows.hpp"

#include <algorithm>
#include <cstdio>

namespace hud {

namespace {
const char* const kRx[] = {"HD", "ANALOG"};
const char* const kAnt[] = {"AUTO", "A", "B"};
const char* const kStd[] = {"AUTO", "NTSC", "PAL"};
const char* const kSharp[] = {"SOFT", "MEDIUM", "SHARP", "CRISP"};
}  // namespace

void AnalogRows::seed(const gnd::AnalogState& s) {
    rx = s.mode == gnd::ANALOG_ON ? 1 : 0;
    ant = s.ant_mode;
    standard = s.standard;
    sharp = s.sharpness;
    nr = s.noise_reduction ? 1 : 0;
    colour = s.colour ? 1 : 0;
}

bool AnalogRows::change(int id, int dir, const std::function<int(int, int, int)>& step, bool apply, gnd::Analog* a) {
    const bool tell = apply && a;
    switch (id) {
    case kReceiver: rx = step(rx, dir, 2); return true;
    case kAntenna: ant = step(ant, dir, 3); if (tell) a->set_antenna(ant); return true;
    case kStandard: standard = step(standard, dir, 3); if (tell) a->set_standard(standard); return true;
    case kSharpness: sharp = step(sharp, dir, 4); if (tell) a->set_sharpness(sharp); return true;
    case kNoiseReduction: nr = step(nr, dir, 2); if (tell) a->set_noise_reduction(nr != 0); return true;
    case kColour: colour = step(colour, dir, 2); if (tell) a->set_colour(colour != 0); return true;
    default: return false;
    }
}

bool AnalogRows::value(int id, char* buf, size_t cap) const {
    const char* v;
    switch (id) {
    case kReceiver: v = kRx[rx ? 1 : 0]; break;
    case kAntenna: v = kAnt[std::clamp(ant, 0, 2)]; break;
    case kStandard: v = kStd[std::clamp(standard, 0, 2)]; break;
    case kSharpness: v = kSharp[std::clamp(sharp, 0, 3)]; break;
    case kNoiseReduction: v = nr ? "ON" : "OFF"; break;
    case kColour: v = colour ? "ON" : "OFF"; break;
    default: return false;
    }
    snprintf(buf, cap, "< %s >", v);
    return true;
}

}  // namespace hud
