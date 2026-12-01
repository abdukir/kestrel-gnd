#pragma once
// The analog 5.8 GHz receiver: this VRX's own radio running AnalogAscention's
// analog image, its engine demodulating in-process. The box is either an HD
// receiver (the AR8030 link) or an analog one; this part says which, and
// carries the analog receiver's state and settings.
#include <cstdint>

#include "system/part.hpp"

namespace gnd {

// AnalogState::mode
enum AnalogMode { ANALOG_OFF = 0, ANALOG_ENTERING, ANALOG_ON, ANALOG_LEAVING };

inline constexpr int kAnalogSearchMax = 96;

struct AnalogState {
    bool installed = false;     // the analog radio image is on the box
    int mode = ANALOG_OFF;      // AnalogMode
    int freq_mhz = 0;           // tuned
    bool locked = false;        // a picture is locked
    bool pal = false;           // its standard
    int antenna = 0;            // the chain of the last frame: 0 A, 1 B
    bool can_hold_antenna = false;
    float cn_db = 0;            // carrier to noise
    int quality = 0;            // 0..100, from cn_db (the HUD's bar)
    uint64_t lock_losses = 0;
    uint64_t blocks_dropped = 0;  // the radio's sample stream: blocks the host did not keep up with
    // The search (the analog channel page): every channel of the table
    // measured, then the strongest checked for a picture.
    bool search_active = false;
    bool search_finished = false;
    int search_done = 0, search_total = 0;
    uint8_t level[kAnalogSearchMax] = {0};   // 0..100 per channel of the table, in its order
    uint8_t picture[kAnalogSearchMax] = {0}; // 1: a lockable picture found there
    // Its settings, as it holds them (the menu shows these).
    int ant_mode = 0;           // 0 auto, 1 A, 2 B
    int standard = 0;           // 0 auto, 1 NTSC, 2 PAL
    int sharpness = 2;          // 0 soft .. 3 crisp
    bool noise_reduction = true;
    bool colour = true;
    char error[64] = {0};       // why the last switch failed ("" = it did not)
};

class Analog : public Part<AnalogState> {
public:
    // HD or analog: the radio restarts on the other, the picture is back in a
    // few seconds. Refused (state().error) while armed or recording - the
    // caller checks those.
    virtual void set_analog(bool on) = 0;
    virtual void tune(int mhz) = 0;
    virtual void set_antenna(int mode) = 0;          // 0 auto, 1 A, 2 B
    virtual void set_standard(int mode) = 0;         // 0 auto, 1 NTSC, 2 PAL
    virtual void set_sharpness(int level) = 0;       // 0 soft .. 3 crisp
    virtual void set_noise_reduction(bool on) = 0;
    virtual void set_colour(bool on) = 0;
    // GROUND UNIT > DISPLAY > No Signal (base::NoSignal): SNOW, IDLE SCREEN
    // (nothing to the screen, the HUD's idle screen instead) or LAST PICTURE.
    // The setting is the HUD's to save; this tells the running receiver.
    virtual void set_no_signal(int mode) = 0;
    // The channel page's search over the whole table (analog/channels.hpp's
    // order); the receiver tunes back when it ends or is cancelled.
    virtual void search() = 0;
    virtual void search_cancel() = 0;
};

}  // namespace gnd
