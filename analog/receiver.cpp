#include "analog/receiver.hpp"

#include "system/gnd/analog_channels.hpp"
#include "analog/settings.hpp"
#include "base/bus.hpp"
#include "base/frame_mode.hpp"
#include "base/time_util.h"
#include "third_party/analogascention/aa_engine.h"
#include "third_party/analogascention/arlink.h"

#include <drm/drm.h>
#include <fcntl.h>
#include <drm/drm_fourcc.h>
#include <drm/drm_mode.h>
#include <pthread.h>
#include <sched.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <algorithm>
#include <functional>
#include <cstdio>
#include <cstring>

namespace analog {
namespace {

// Active picture rows: NTSC 240 from field line 20, PAL 286 from 22.
inline int first_active(int pal) { return pal ? 22 : 20; }
inline int visible(int pal) { return pal ? 286 : 240; }
// The rows the screen is given: PAL's 286 and two black rows below them. The
// display controller refuses a 720x286 NV12 plane (the commit fails with
// ENOSPC, then every flip after it); 288, a multiple of 16 like NTSC's 240, it
// takes. The two rows are never written, so they keep the buffers' black.
inline int shown(int pal) { return pal ? 288 : 240; }
// Lowest delay: a field handed over every this many rows (five times a field).
constexpr int kRowsPerPart = 48;

Receiver* g_rx = nullptr;   // the engine is a singleton, so is its sink
void field_cb(void*, const uint8_t* luma, int lines, int pal, double, int, uint64_t) {
    if (g_rx) g_rx->on_field(luma, lines, pal);
}
void line_cb(void*, int row, const uint8_t* px, int pal) {
    if (g_rx) g_rx->on_line(row, px, pal);
}

// The carrier-to-noise estimate as the HUD's 0..100 bar: a picture starts to
// lock around 6 dB and is clean from about 24.
int quality_of(double cn_db) {
    const double q = (cn_db - 6.0) / 18.0 * 100.0;
    return (int)std::clamp(q, 0.0, 100.0);
}

// The engine's own No Signal for DISPLAY > No Signal: SNOW its noise; LAST
// PICTURE its last picture held; IDLE SCREEN the HUD's - until it comes (a
// picture gone for kWithholdAfterUs, see withhold) the engine holds its last
// picture too, so a weak signal's dropouts do not blank it.
int engine_no_signal(int mode) { return mode == base::kNoSignalSnow ? 0 : 2; }
// No picture this long, with No Signal IDLE SCREEN: nothing to the screen
// (the HUD goes to its idle screen a little later, 1.5 s). Not at the first
// dropout: on a weak signal the lock flickers within a second, and the
// engine's last picture carries it over.
constexpr uint64_t kWithholdAfterUs = 1000000;

// This thread to normal scheduling on every core: the engine's threads are
// made from it and must not start real-time (the radio thread is SCHED_FIFO
// while the HD link runs), they set their own.
void ordinary_scheduling() {
    struct sched_param z = {};
    pthread_setschedparam(pthread_self(), SCHED_OTHER, &z);
    cpu_set_t all;
    CPU_ZERO(&all);
    const long n = sysconf(_SC_NPROCESSORS_CONF);
    for (long i = 0; i < n && i < CPU_SETSIZE; i++) CPU_SET((int)i, &all);
    pthread_setaffinity_np(pthread_self(), sizeof all, &all);
}

}  // namespace

Receiver::Receiver(Settings& settings, const hal::Scanout* scanout, bool lowest_delay, SystemPaths paths)
    : settings_(settings), scanout_(scanout), lowest_delay_(lowest_delay), paths_(std::move(paths)) {
    st_.installed = installed(paths_);
    st_.freq_mhz = settings_.get(setting::analog_freq_mhz);
    st_.ant_mode = settings_.get(setting::analog_antenna);
    st_.standard = settings_.get(setting::analog_standard);
    st_.sharpness = settings_.get(setting::analog_sharpness);
    st_.noise_reduction = settings_.get(setting::analog_noise_reduction) != 0;
    st_.colour = settings_.get(setting::analog_colour) != 0;
    no_signal_ = settings_.get(base::setting::no_signal);
    // The receiver the box was last set to: started in it (the radio thread
    // starts analog first when this is set). Without the analog radio image
    // the box is an HD receiver, whatever the setting says.
    want_ = st_.installed && settings_.get(setting::analog_receiver);
}

Receiver::~Receiver() { free_buffers(); }

gnd::AnalogState Receiver::state() const {
    std::lock_guard<std::mutex> l(m_);
    return st_;
}

void Receiver::publish(const std::function<void(gnd::AnalogState&)>& f) {
    {
        std::lock_guard<std::mutex> l(m_);
        f(st_);
    }
    version_++;
    if (waker_) waker_->poke();
}

void Receiver::set_analog(bool on) {
    if (on && !st_.installed) {
        publish([](gnd::AnalogState& s) { snprintf(s.error, sizeof s.error, "NOT INSTALLED"); });
        return;
    }
    if (on) publish([](gnd::AnalogState& s) { s.error[0] = 0; });
    // Kept: the next start is in this receiver too. (A switch that fails -
    // the radio or the engine - leaves the choice as it is: the next start
    // tries again.)
    settings_.set(setting::analog_receiver, on);
    want_ = on;
}

void Receiver::tune(int mhz) {
    settings_.set(setting::analog_freq_mhz, mhz);
    publish([mhz](gnd::AnalogState& s) { s.freq_mhz = mhz; });
    if (running_) aa_tune(mhz * 1000);
}
void Receiver::set_antenna(int mode) {
    publish([=](gnd::AnalogState& s) { s.ant_mode = mode; });
    settings_.set(setting::analog_antenna, mode);
    if (running_) aa_set_antenna(mode);
}
void Receiver::set_standard(int mode) {
    publish([=](gnd::AnalogState& s) { s.standard = mode; });
    settings_.set(setting::analog_standard, mode);
    if (running_) aa_set_standard(mode);
}
void Receiver::set_sharpness(int level) {
    publish([=](gnd::AnalogState& s) { s.sharpness = level; });
    settings_.set(setting::analog_sharpness, level);
    if (running_) aa_set_sharpness(level);
}
void Receiver::set_noise_reduction(bool on) {
    publish([=](gnd::AnalogState& s) { s.noise_reduction = on; });
    settings_.set(setting::analog_noise_reduction, on ? 1 : 0);
    if (running_) aa_set_noise_reduction(on);
}
void Receiver::set_colour(bool on) {
    publish([=](gnd::AnalogState& s) { s.colour = on; });
    settings_.set(setting::analog_colour, on ? 1 : 0);
    if (running_) aa_set_colour(on);
}
void Receiver::set_no_signal(int mode) {
    no_signal_ = mode;
    if (running_) aa_set_no_signal(engine_no_signal(mode));
}

void Receiver::search() {
    if (!running_) return;
    int khz[gnd::kAnalogBandCount * 8];
    for (int b = 0; b < gnd::kAnalogBandCount; b++)
        for (int c = 0; c < 8; c++) khz[b * 8 + c] = gnd::kAnalogBands[b].mhz[c] * 1000;
    aa_search_start(khz, gnd::kAnalogBandCount * 8);
    publish([](gnd::AnalogState& s) {
        s.search_active = true;
        s.search_finished = false;
        s.search_done = 0;
        s.search_total = gnd::kAnalogBandCount * 8;
        memset(s.level, 0, sizeof s.level);
        memset(s.picture, 0, sizeof s.picture);
    });
}
void Receiver::search_cancel() {
    if (running_) aa_search_cancel();
}

void Receiver::apply_settings() {
    aa_set_standard(settings_.get(setting::analog_standard));
    aa_set_sharpness(settings_.get(setting::analog_sharpness));
    aa_set_noise_reduction(settings_.get(setting::analog_noise_reduction));
    aa_set_colour(settings_.get(setting::analog_colour));
    aa_set_no_signal(engine_no_signal(no_signal_.load()));
    aa_set_antenna(settings_.get(setting::analog_antenna));
    aa_tune(settings_.get(setting::analog_freq_mhz) * 1000);
}

// ---- the pictures --------------------------------------------------------
// NV12 dumb buffers made on the display's DRM file: mapped, exported as
// dma-bufs, and their GEM handle closed at once - the renderer imports the
// dma-buf on the same file, gets the same handle back, and closes it when it
// lets the picture go (as the decoder's buffers, hal/rockchip/vdec_rk.cpp).
// The mapping and the dma-buf keep the buffer alive.
bool Receiver::make_buffers() {
    if (bufs_[0].map) return true;
    const int fd = scanout_ ? scanout_->scanout_fd() : -1;
    if (fd < 0) return false;
    for (auto& b : bufs_) {
        struct drm_mode_create_dumb c = {};
        c.width = kCols;
        c.height = kRows * 3 / 2;
        c.bpp = 8;
        if (ioctl(fd, DRM_IOCTL_MODE_CREATE_DUMB, &c) != 0) {
            fprintf(stderr, "analog: picture buffer: %s\n", strerror(errno));
            free_buffers();
            return false;
        }
        // The driver pads each line (the RK3568: to 64 bytes, 768 for 720): the
        // buffers' own pitch, the same for all of them.
        if (&b == &bufs_[0]) pitch_ = c.pitch;
        else if (c.pitch != pitch_) {
            fprintf(stderr, "analog: picture buffers of different pitches (%u, %u)\n", pitch_, c.pitch);
            free_buffers();
            return false;
        }
        struct drm_mode_map_dumb mq = {};
        mq.handle = c.handle;
        struct drm_prime_handle ph = {};
        ph.handle = c.handle;
        ph.flags = DRM_CLOEXEC | DRM_RDWR;
        const bool ok = ioctl(fd, DRM_IOCTL_MODE_MAP_DUMB, &mq) == 0 && ioctl(fd, DRM_IOCTL_PRIME_HANDLE_TO_FD, &ph) == 0;
        void* p = ok ? mmap(nullptr, c.size, PROT_READ | PROT_WRITE, MAP_SHARED, fd, mq.offset) : MAP_FAILED;
        struct drm_gem_close gc = {};
        gc.handle = c.handle;
        ioctl(fd, DRM_IOCTL_GEM_CLOSE, &gc);
        if (p == MAP_FAILED) {
            if (ok) close(ph.fd);
            fprintf(stderr, "analog: picture buffer map: %s\n", strerror(errno));
            free_buffers();
            return false;
        }
        b.map = (uint8_t*)p;
        b.size = c.size;
        b.fd = ph.fd;
        b.token = std::make_shared<int>(0);
        memset(b.map, 16, (size_t)pitch_ * kRows);                       // black
        memset(b.map + (size_t)pitch_ * kRows, 128, (size_t)pitch_ * kRows / 2);
    }
    return true;
}

void Receiver::free_buffers() {
    for (auto& b : bufs_) {
        if (b.map) munmap(b.map, b.size);
        if (b.fd >= 0) close(b.fd);
        b = Buffer();
    }
}

// A buffer no picture on its way to the screen, or on it, is made from.
int Receiver::free_buffer() const {
    for (int i = 0; i < kBuffers; i++)
        if (i != last_queued_ && bufs_[i].token.use_count() == 1) return i;
    return -1;
}

void Receiver::queue(int b, int vis, bool complete) {
    auto du = std::make_shared<DecodedUnit>();
    const uint64_t now = get_time_us();
    du->pts = ++seq_;
    du->width = kCols;
    du->height = (uint32_t)vis;
    du->recv_ts = du->dec_start_ts = du->dec_end_ts = now;
    du->tx_encode_delay_us = 0;
    du->tx_processing_delay_us = kAirUnknown;
    du->is_keyframe = true;              // every field stands alone (and the HUD's reveal waits for one)
    du->frame_ref = bufs_[b].token;
    du->drm_pixel_format = DRM_FORMAT_NV12;
    du->pitches[0] = du->pitches[1] = pitch_;
    du->offsets[1] = pitch_ * kRows;
    du->has_prime_fd = true;
    du->prime_fd = bufs_[b].fd;
    du->buf_epoch = 0xA0A0u;
    du->early = false;   // (a part is shown as it is: the renderer copies it, FrontBuffer)
    memset(du->data, 0, sizeof du->data);
    memset(du->linesize, 0, sizeof du->linesize);
    du->data[0] = bufs_[b].map;
    du->data[1] = bufs_[b].map + (size_t)pitch_ * kRows;
    du->linesize[0] = du->linesize[1] = (int)pitch_;
    if (complete) {
        // The display's lock times the screen to the fields: each one's
        // completion is its capture stamp (display/display_lock.cpp).
        auto st = std::make_shared<SliceTimes>();
        st->height = (uint32_t)vis;
        st->frame_cap_us = now;
        st->key = true;
        st->complete = true;
        du->slices = st;
    }
    last_queued_ = b;
    sink_->queue_frame(du);
}

// No picture, and nothing goes to the screen. IDLE SCREEN: from a second
// without one - the HUD shows its idle screen (OSD::analog_ready_screen), and
// the first picture after it brings the HUD's warp back into it. LAST
// PICTURE: at once, so the last picture locked stays - the engine's fields go
// on after the lock is lost (it tracks the noise a while as if it were a
// picture), and they put the snow on screen. SNOW: never.
bool Receiver::withhold() const {
    const int mode = no_signal_.load(std::memory_order_relaxed);
    if (mode == base::kNoSignalSnow) return false;
    const uint64_t since = unlocked_since_us_.load(std::memory_order_relaxed);
    return since && (mode == base::kNoSignalLast || get_time_us() >= since + kWithholdAfterUs);
}

// Called on the engine's tracking thread: copy, hand over, return.
void Receiver::on_field(const uint8_t* l, int lines, int pal) {
    const int fa = first_active(pal), vis = visible(pal);
    if (lowest_delay_ ? withheld_ : withhold()) { rows_since_ = 0; return; }
    if (lowest_delay_) {
        // The lines are in already (on_line): the rest of the field's rows.
        queue(line_buf_, shown(pal), true);
        rows_since_ = 0;
        return;
    }
    const int b = free_buffer();
    if (b < 0) return;   // every buffer still on its way: this field is dropped
    uint8_t* y = bufs_[b].map;
    uint8_t* uv = y + (size_t)pitch_ * kRows;
    const uint8_t* ch = aa_field_chroma();
    for (int r = 0; r < vis; r++) {
        const int src = fa + r;
        if (src < lines) memcpy(y + (size_t)r * pitch_, l + (size_t)src * kCols, kCols);
        else memset(y + (size_t)r * pitch_, 16, kCols);
    }
    for (int j = 0; j < vis / 2; j++) {   // chroma is made on the even rows
        const int s0 = fa + 2 * j;
        if (s0 < lines) memcpy(uv + (size_t)j * pitch_, ch + (size_t)(s0 & ~1) * kCols, kCols);
        else memset(uv + (size_t)j * pitch_, 128, kCols);
    }
    queue(b, shown(pal), true);
}

// Lowest delay: each line into the one buffer as it comes; the renderer
// copies the whole buffer into the screen's, so what is not written yet is the
// previous field's - as on any screen scanned without a sync.
void Receiver::on_line(int row, const uint8_t* px, int pal) {
    if (!lowest_delay_) return;
    const int r = row - first_active(pal), vis = visible(pal);
    if (r < 0 || r >= vis) return;
    if (r == 0) withheld_ = withhold();   // (decided at each field's top)
    if (withheld_) return;
    uint8_t* y = bufs_[line_buf_].map;
    memcpy(y + (size_t)r * pitch_, px, kCols);
    if (!(r & 1)) {   // the colour of a row pair is made on its even row
        uint8_t* uv = y + (size_t)pitch_ * kRows;
        memcpy(uv + (size_t)(r / 2) * pitch_, aa_field_chroma() + (size_t)(row & ~1) * kCols, kCols);
    }
    if (++rows_since_ >= kRowsPerPart && r + 1 < vis) {
        rows_since_ = 0;
        queue(line_buf_, shown(pal), false);
    }
}

// ---- the session ---------------------------------------------------------
void Receiver::poll_engine() {
    aa_status_t s;
    aa_get_status(&s);
    // Since when there has been no picture, for No Signal (withhold).
    if (s.locked) unlocked_since_us_.store(0, std::memory_order_relaxed);
    else if (!unlocked_since_us_.load(std::memory_order_relaxed)) unlocked_since_us_.store(get_time_us(), std::memory_order_relaxed);
    aa_search_t q;
    aa_search_get(&q);
    const bool can_hold = aa_can_force_antenna() != 0;
    // The display lock and the screen mode follow the camera's rate.
    if (s.locked) {
        g_camera_lines.store(visible(s.pal), std::memory_order_relaxed);
        g_camera_fps.store(s.pal ? 50 : 60, std::memory_order_release);
    }
    // The state as it is now; published only when something the HUD shows
    // changed - each publish wakes the HUD for a frame. The signal figures
    // (they move at every poll) at most twice a second.
    gnd::AnalogState a = state();
    const gnd::AnalogState was = a;
    a.locked = s.locked != 0;
    a.pal = s.pal != 0;
    a.antenna = s.antenna;
    a.can_hold_antenna = can_hold;
    a.freq_mhz = aa_tuned_khz() > 0 && !q.active ? (aa_tuned_khz() + 500) / 1000 : a.freq_mhz;
    a.search_active = q.active != 0;
    a.search_finished = q.finished != 0;
    a.search_done = q.done;
    a.search_total = q.total;
    memcpy(a.level, q.level, std::min(sizeof a.level, sizeof q.level));
    memset(a.picture, 0, sizeof a.picture);
    for (int i = 0; i < q.n_hits; i++)
        if (q.hit[i].index >= 0 && q.hit[i].index < gnd::kAnalogSearchMax && q.hit[i].has_picture)
            a.picture[q.hit[i].index] = 1;
    const bool changed = a.locked != was.locked || a.pal != was.pal || a.antenna != was.antenna ||
                         a.can_hold_antenna != was.can_hold_antenna || a.freq_mhz != was.freq_mhz ||
                         a.search_active != was.search_active || a.search_finished != was.search_finished ||
                         a.search_done != was.search_done || memcmp(a.level, was.level, sizeof a.level) != 0 ||
                         memcmp(a.picture, was.picture, sizeof a.picture) != 0;
    const uint64_t now = get_time_us();
    if (!changed && now - signal_published_us_ < 500000) return;
    signal_published_us_ = now;
    a.cn_db = (float)s.cn_db;
    a.quality = s.locked ? quality_of(s.cn_db) : 0;
    a.lock_losses = s.lock_losses;
    a.blocks_dropped = s.blocks_dropped;
    publish([&](gnd::AnalogState& st) {
        // (only the receiver's own figures: a setting changed meanwhile stays)
        st.locked = a.locked; st.pal = a.pal; st.antenna = a.antenna; st.can_hold_antenna = a.can_hold_antenna;
        st.freq_mhz = a.freq_mhz; st.search_active = a.search_active; st.search_finished = a.search_finished;
        st.search_done = a.search_done; st.search_total = a.search_total;
        memcpy(st.level, a.level, sizeof st.level); memcpy(st.picture, a.picture, sizeof st.picture);
        st.cn_db = a.cn_db; st.quality = a.quality; st.lock_losses = a.lock_losses; st.blocks_dropped = a.blocks_dropped;
    });
}

void Receiver::run(const std::atomic<bool>& stop) {
    ordinary_scheduling();
    auto fail = [this](const std::string& why) {
        fprintf(stderr, "analog: %s: staying in HD\n", why.c_str());
        want_ = false;
        publish([&](gnd::AnalogState& s) {
            s.mode = gnd::ANALOG_OFF;
            snprintf(s.error, sizeof s.error, "%s", why.c_str());
        });
    };
    publish([](gnd::AnalogState& s) { s.mode = gnd::ANALOG_ENTERING; s.error[0] = 0; });
    printf("analog: entering analog mode (%d MHz)\n", settings_.get(setting::analog_freq_mhz));
    if (!sink_ || !make_buffers()) { fail("no picture buffers"); return; }
    const std::string why = enter(sys_, settings_.get(setting::analog_freq_mhz) * 1000, paths_);
    if (!why.empty()) { fail(why); return; }
    aa_config_t cfg;
    aa_config_default(&cfg);
    g_rx = this;
    const aa_sink_t sink = {field_cb, lowest_delay_ ? line_cb : nullptr, nullptr};
    if (aa_start(&cfg, &sink) != 0) {
        g_rx = nullptr;
        arlink_set_heartbeat(120);
        leave(sys_, paths_);
        fail("the receiver did not start");
        return;
    }
    running_ = true;
    apply_settings();
    publish([](gnd::AnalogState& s) { s.mode = gnd::ANALOG_ON; });
    printf("analog: receiving (%s)\n", lowest_delay_ ? "lowest delay: lines as they come" : "whole fields");
    while (want_ && !stop) {
        usleep(50000);
        poll_engine();
    }
    publish([](gnd::AnalogState& s) { s.mode = gnd::ANALOG_LEAVING; s.locked = false; s.quality = 0; });
    printf("analog: leaving analog mode\n");
    running_ = false;
    aa_stop();
    g_rx = nullptr;
    // The engine turned the client's heartbeat off (its echoes cost stream
    // time); the HD link that comes next needs it.
    arlink_set_heartbeat(120);
    sink_->request_flush();   // the pictures in flight let go of our buffers
    const std::string back = leave(sys_, paths_);
    if (!back.empty()) fprintf(stderr, "analog: %s\n", back.c_str());
    want_ = false;
    publish([&](gnd::AnalogState& s) {
        s.mode = gnd::ANALOG_OFF;
        s.search_active = false;
        if (!back.empty()) snprintf(s.error, sizeof s.error, "RADIO DID NOT COME BACK");
    });
}

}  // namespace analog
