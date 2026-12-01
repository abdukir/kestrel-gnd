// Unit test of hud/analog_rows.cpp, RADIO's analog rows: the values are the
// menu's, seeded from the receiver; a press is told to the receiver once, with
// the row's new value; the menu's walk of a row (OSD::menu_options, which
// steps it from end to end to list its values) tells the receiver nothing -
// it used to, which retuned the receiver through every value, lost the
// picture and listed values the receiver had moved on from; Receiver is never
// told (Enter switches); the values read as the menu shows them.
//   cmake -DKESTREL_TESTS=ON ... && ctest
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "hud/analog_rows.hpp"

static int fails;
#define CHECK(c) do { if (!(c)) { fails++; std::printf("FAIL line %d: %s\n", __LINE__, #c); } } while (0)

// The receiver, as a list of what it was told.
struct FakeAnalog : gnd::Analog {
    std::vector<std::string> told;
    gnd::AnalogState state() const override { return {}; }
    uint32_t version() const override { return 0; }
    void watch(bus::Waker*) override {}
    void set_analog(bool on) override { told.push_back(std::string("analog ") + (on ? "1" : "0")); }
    void tune(int mhz) override { told.push_back("tune " + std::to_string(mhz)); }
    void set_antenna(int m) override { told.push_back("antenna " + std::to_string(m)); }
    void set_standard(int m) override { told.push_back("standard " + std::to_string(m)); }
    void set_sharpness(int l) override { told.push_back("sharpness " + std::to_string(l)); }
    void set_noise_reduction(bool on) override { told.push_back(std::string("nr ") + (on ? "1" : "0")); }
    void set_colour(bool on) override { told.push_back(std::string("colour ") + (on ? "1" : "0")); }
    void set_no_signal(int m) override { told.push_back("nosig " + std::to_string(m)); }
    void search() override { told.push_back("search"); }
    void search_cancel() override { told.push_back("cancel"); }
};

// OSD::menu_step: wraps, or stops at the ends while the menu walks a row.
static bool walking;
static int step(int v, int dir, int n) {
    if (n <= 1) return 0;
    if (walking) { const int r = v + dir; return r < 0 ? 0 : (r >= n ? n - 1 : r); }
    return (v + dir + n) % n;
}

// OSD::menu_options' walk of a row: to its first value, along to its last,
// back to where it was; the values met on the way.
static std::vector<std::string> walk(hud::AnalogRows& r, int id, gnd::Analog* a) {
    const hud::AnalogRows before = r;
    walking = true;
    for (int i = 0; i < 8; i++) r.change(id, -1, step, false, a);
    std::vector<std::string> seen;
    char v[32];
    for (int i = 0; i < 8; i++) {
        r.value(id, v, sizeof v);
        if (seen.empty() || seen.back() != v) seen.push_back(v);
        r.change(id, +1, step, false, a);
    }
    walking = false;
    r = before;
    return seen;
}

int main() {
    using R = hud::AnalogRows;
    const int rows[] = {R::kReceiver, R::kAntenna, R::kStandard, R::kSharpness, R::kNoiseReduction, R::kColour};
    char v[32];

    // Seeded from the receiver.
    gnd::AnalogState s;
    s.mode = gnd::ANALOG_ON;
    s.ant_mode = 2; s.standard = 1; s.sharpness = 3; s.noise_reduction = false; s.colour = false;
    hud::AnalogRows r;
    r.seed(s);
    CHECK(r.rx == 1 && r.ant == 2 && r.standard == 1 && r.sharp == 3 && r.nr == 0 && r.colour == 0);
    s.mode = gnd::ANALOG_OFF;
    r.seed(s);
    CHECK(r.rx == 0);
    s.mode = gnd::ANALOG_ENTERING;   // (switching: shown as not ANALOG yet)
    r.seed(s);
    CHECK(r.rx == 0);

    // The values as shown.
    hud::AnalogRows d;   // the defaults: HD, AUTO, AUTO, SHARP, ON, ON
    CHECK(d.value(R::kReceiver, v, sizeof v) && !strcmp(v, "< HD >"));
    CHECK(d.value(R::kAntenna, v, sizeof v) && !strcmp(v, "< AUTO >"));
    CHECK(d.value(R::kStandard, v, sizeof v) && !strcmp(v, "< AUTO >"));
    CHECK(d.value(R::kSharpness, v, sizeof v) && !strcmp(v, "< SHARP >"));
    CHECK(d.value(R::kNoiseReduction, v, sizeof v) && !strcmp(v, "< ON >"));
    CHECK(d.value(R::kColour, v, sizeof v) && !strcmp(v, "< ON >"));
    CHECK(!d.value(R::kChannel, v, sizeof v) && !d.value(9, v, sizeof v));   // not these rows'
    d.ant = 7; d.sharp = -1;   // out of range: the nearest
    CHECK(d.value(R::kAntenna, v, sizeof v) && !strcmp(v, "< B >"));
    CHECK(d.value(R::kSharpness, v, sizeof v) && !strcmp(v, "< SOFT >"));

    // The menu's walk of each row: every value listed, in order, and the
    // receiver told nothing; the row as it was afterwards.
    FakeAnalog a;
    hud::AnalogRows w;
    const std::vector<std::vector<std::string>> lists = {
        {"< HD >", "< ANALOG >"},
        {"< AUTO >", "< A >", "< B >"},
        {"< AUTO >", "< NTSC >", "< PAL >"},
        {"< SOFT >", "< MEDIUM >", "< SHARP >", "< CRISP >"},
        {"< OFF >", "< ON >"},
        {"< OFF >", "< ON >"},
    };
    for (int k = 0; k < 6; k++) {
        CHECK(walk(w, rows[k], &a) == lists[k]);
    }
    CHECK(a.told.empty());
    CHECK(w.rx == 0 && w.ant == 0 && w.standard == 0 && w.sharp == 2 && w.nr == 1 && w.colour == 1);

    // A press: told once, with the new value; the arrows wrap.
    CHECK(w.change(R::kAntenna, +1, step, true, &a));
    CHECK(a.told.size() == 1 && a.told.back() == "antenna 1");
    w.change(R::kAntenna, +1, step, true, &a);
    w.change(R::kAntenna, +1, step, true, &a);
    CHECK(w.ant == 0 && a.told.back() == "antenna 0");                // B -> AUTO
    w.change(R::kSharpness, -1, step, true, &a);
    CHECK(a.told.back() == "sharpness 1");
    w.change(R::kStandard, -1, step, true, &a);
    CHECK(a.told.back() == "standard 2");                             // AUTO <- PAL
    w.change(R::kNoiseReduction, +1, step, true, &a);
    CHECK(a.told.back() == "nr 0");
    w.change(R::kColour, -1, step, true, &a);
    CHECK(a.told.back() == "colour 0");
    CHECK(a.told.size() == 7);

    // Receiver: the menu's value only; Enter switches, not a press.
    const size_t n = a.told.size();
    CHECK(w.change(R::kReceiver, +1, step, true, &a) && w.rx == 1);
    CHECK(a.told.size() == n);
    // Not these rows: nothing changes.
    const hud::AnalogRows before = w;
    CHECK(!w.change(R::kChannel, +1, step, true, &a) && !w.change(9, +1, step, true, &a));
    CHECK(a.told.size() == n && w.ant == before.ant && w.rx == before.rx);
    // No receiver (not on this box): the menu's value still moves.
    CHECK(w.change(R::kAntenna, +1, step, true, nullptr) && w.ant == 1);

    if (fails) { std::printf("%d failure(s)\n", fails); return 1; }
    std::printf("analog_rows_test: ok\n");
    return 0;
}
