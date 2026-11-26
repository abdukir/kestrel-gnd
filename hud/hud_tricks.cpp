// The freestyle tricks over the picture (HUD > Trick Score): motion/tricks.hpp reads them from
// the air unit's camera IMU and scores them; this draws them, and makes a show of it:
//
//   the trick just landed      its name, a third of the way down, does the trick on its way in
//                              - a flip flips it over, a roll rolls it, a yaw spin spins it, a
//                              power loop swings it round a loop - and lands with a burst of
//                              rays and a shock ring (two for a trick of 300 points or more), its
//                              points popping in under it; then the points fly up into the combo
//   the combo                  under the score: its points, which bump as a trick's points land,
//                              and its multiplier, which pops; the time left to chain the next
//                              as a bar, amber then red and blinking as it runs out
//   a combo banked             its points fly into the score, which counts up, pulses and bursts,
//                              with a word for it: NICE!, SICK!, HUGE!, INSANE!
//   the flight's card          on disarming: it grows in, the score counts up from nothing, the
//                              figures come in one after the other, and NEW BEST pops with a
//                              burst and keeps pulsing - for 10 s or until the aircraft is armed
//
// It all stays in the top third and is over within a second and a half of a trick, the card
// aside (it comes once the aircraft is disarmed). In pixel space (osd_screen.cpp), inside the
// picture's rectangle, sized by its height and the UI scale. In the theme's roles: text for what
// was done, accent for points won, data for the multiplier, quiet for the labels; each group on
// a soft band of the theme's ground, so it reads over sky as well as over grass. The timings are
// the same as the browser mock-up the look was worked out on.
#include "hud/osd_detail.hpp"

namespace {

constexpr float kPi = 3.14159265358979323846f;
constexpr int64_t kFar = 1LL << 40;             // "long ago"

float clamp01(float t) { return t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t; }
float ease_out(float t) { t = 1.0f - clamp01(t); return 1.0f - t * t * t; }
float ease_in_out(float t) {
    t = clamp01(t);
    return t < 0.5f ? 4.0f * t * t * t : 1.0f - std::pow(-2.0f * t + 2.0f, 3.0f) * 0.5f;
}
// A little past 1 and back: a word landing.
float ease_back(float t) {
    t = clamp01(t);
    const float c = 1.70158f, u = t - 1.0f;
    return 1.0f + (c + 1.0f) * u * u * u + c * u * u;
}

void mix(const float* a, const float* b, float t, float out[3]) {
    t = clamp01(t);
    for (int i = 0; i < 3; i++) out[i] = a[i] + (b[i] - a[i]) * t;
}

// The trick's timeline, ms from when it was read: the word does the trick for kEnterMs, lands at
// kLandMs (the burst), holds until kHoldMs, then its points fly up to the combo in kFlyMs.
constexpr int64_t kEnterMs = 480, kLandMs = 440, kHoldMs = 1150, kFlyMs = 300;
constexpr int64_t kArriveMs = kHoldMs + kFlyMs;
constexpr int64_t kCountUpMs = 700;        // the score counting up to a banked combo
constexpr int64_t kCardInMs = 250, kCardOutMs = 600;

// The time running out: the link edge's amber and red.
const float kAmber[3] = { 1.00f, 0.72f, 0.15f };
const float kRed[3]   = { 1.00f, 0.30f, 0.25f };

// What a combo is called when it is banked, by how many tricks it had.
const char* const kCallout[6] = { "", "", "NICE!", "SICK!", "HUGE!", "INSANE!" };

// The word doing its trick, age ms after it was read: scaled (a flip shows its underside as a
// negative height, a spin its back as a negative width), turned, and moved, in 1080-line units.
struct Pose { float sx = 1, sy = 1, rot = 0, dx = 0, dy = 0; };

Pose trick_pose(const motion::Trick& t, float age) {
    const float e = ease_out(age / kEnterMs);
    const float dir = t.dir < 0 ? -1.0f : 1.0f;
    const float phi = (1.0f - e) * (float)std::max(1, t.turns) * 2.0f * kPi;   // still to turn
    Pose p;
    switch (t.kind) {
        case motion::TrickKind::kFlip:
            p.sy = std::cos(phi);
            p.dy = -14.0f * std::sin(phi) * dir;
            break;
        case motion::TrickKind::kRoll:
            p.rot = dir * phi;
            break;
        case motion::TrickKind::kYawSpin:
            p.sx = std::cos(phi);
            break;
        case motion::TrickKind::kInvertedYawSpin:
            p.sx = std::cos(phi);
            p.rot = (1.0f - e) * kPi;            // and righting itself
            break;
        case motion::TrickKind::kPowerLoop: {
            const float r = 70.0f;               // round a loop, nose first
            p.dx = r * std::sin(phi) * dir;
            p.dy = -r * (1.0f - std::cos(phi));
            p.rot = -phi * dir;
            break;
        }
        case motion::TrickKind::kBarrelRoll: {
            p.rot = dir * phi;                   // rolling round a shrinking circle
            const float r = 40.0f * (1.0f - e);
            p.dx = r * std::cos(phi);
            p.dy = r * std::sin(phi);
            break;
        }
        case motion::TrickKind::kTrippySpin:
            p.sx = std::cos(phi);
            p.rot = (1.0f - e) * 2.0f * kPi * dir;
            break;
        case motion::TrickKind::kSplitS:
            p.rot = (1.0f - e) * kPi * dir;      // half a roll, half a flip
            p.sy = std::cos((1.0f - e) * kPi);
            break;
    }
    // Growing in past its size and back, and a punch as it lands.
    const float grow = 0.55f + 0.45f * ease_back(age / 420.0f);
    const float punch = 1.0f + 0.12f * std::max(0.0f, 1.0f - std::fabs(age - kLandMs - 40.0f) / 140.0f);
    p.sx *= grow * punch;
    p.sy *= grow * punch;
    return p;
}

}  // namespace

float OSD::px_number(int v, const char* prefix, float x, float baseline, float font_px, int align,
                     const float* c, float a) {
    char raw[16], txt[24];
    snprintf(raw, sizeof(raw), "%d", v < 0 ? 0 : v);
    const int n = (int)strlen(raw);
    int k = 0;
    for (int i = 0; i < n; i++) {
        if (i > 0 && (n - i) % 3 == 0) txt[k++] = ',';
        txt[k++] = raw[i];
    }
    txt[k] = 0;
    const float dw = px_text_w("0", font_px), cw = px_text_w(",", font_px);
    const float pw = prefix ? px_text_w(prefix, font_px) : 0.0f;
    float w = pw;
    for (int i = 0; i < k; i++) w += txt[i] == ',' ? cw : dw;
    float cx = align == 1 ? x - w * 0.5f : align == 2 ? x - w : x;
    if (prefix) {
        px_text(prefix, cx, baseline, font_px, 0, c, a);
        cx += pw;
    }
    for (int i = 0; i < k; i++) {
        const char s[2] = { txt[i], 0 };
        if (txt[i] == ',') { px_text(s, cx, baseline, font_px, 0, c, a); cx += cw; }
        else               { px_text(s, cx + dw * 0.5f, baseline, font_px, 1, c, a); cx += dw; }
    }
    return w;
}

void OSD::draw_tricks(Frame& f) {
    if (trick_mode_ == motion::Tricks::kOff || f.is_menu_open || f.menu_moving || !hud_connected_) return;
    const int64_t now = (int64_t)get_time_ms();
    const motion::TrickView v = motion::Tricks::get().view(now);
    if (!v.on) return;
    const int64_t age = v.have_last ? now - v.last_ms : kFar;
    const bool popup = v.have_last && age < kArriveMs;
    const bool scoring = v.flying && (v.tricks > 0 || v.combo_n > 0);
    if (!popup && !scoring && !v.summary) return;

    // The picture's rectangle (it is centred: as far from the top as from the bottom), and the
    // unit everything is sized in: a pixel of a 1080-line picture at UI scale 1.
    int pic_x, pic_y, pic_w, pic_h;
    if (dev) dev->picture_rect(f.screen_w, f.screen_h, pic_x, pic_y, pic_w, pic_h);
    else { pic_x = 0; pic_y = 0; pic_w = f.screen_w; pic_h = f.screen_h; }
    const int W = f.screen_w, H = f.screen_h;
    const float top = (float)(H - pic_y - pic_h);
    const float cx = pic_x + pic_w * 0.5f;
    const float u = pic_h / 1080.0f * f.s;
    const HudTheme& th = hud_theme_current();
    bool animating = false;

    // Drawing scaled sx, sy and turned rot about (x, y); begin() alone: as it is.
    auto xf = [&](float x, float y, float sx, float sy, float rot) {
        px_begin_xf(W, H, px_about(x, y, sx, sy, rot), 1.0f);
    };
    auto begin = [&] { px_begin_xf(W, H, PxXf(), 1.0f); };
    // A number's width as px_number draws it.
    auto num_w = [&](int n, float px) {
        int digits = 1;
        for (int x = n; x >= 10; x /= 10) digits++;
        return digits * px_text_w("0", px) + (float)((digits - 1) / 3) * px_text_w(",", px);
    };
    // A soft plate across a group: the theme's ground, its ends fading out.
    auto band = [&](float x0, float y0, float x1, float y1, float a, float fade) {
        a *= px_a_;
        if (a <= 0.003f || x1 - x0 < 1.0f) return;
        fade = std::min(fade, (x1 - x0) * 0.49f);
        const float* c = th.ground;
        const float xa = x0 + fade, xb = x1 - fade;
        auto quad = [&](float l, float r, float al, float ar) {
            px_vertex(l, y0, c, al); px_vertex(r, y0, c, ar); px_vertex(r, y1, c, ar);
            px_vertex(l, y0, c, al); px_vertex(r, y1, c, ar); px_vertex(l, y1, c, al);
        };
        quad(x0, xa, 0.0f, a);
        quad(xa, xb, a, a);
        quad(xb, x1, a, 0.0f);
    };
    // Rays bursting out of an ellipse rx x ry about (x, y), q 0..1 through the burst: n thin
    // wedges, each its own length, flying out and shrinking as they go.
    auto rays = [&](float x, float y, float rx, float ry, float q, int n, float len, const float* c, float a) {
        if (q <= 0.0f || q >= 1.0f) return;
        const float e = ease_out(q);
        for (int i = 0; i < n; i++) {
            const float t = i * 2.0f * kPi / n + (float)((i * 37) % 11) * 0.03f;
            const float cs = std::cos(t), sn = std::sin(t);
            const float k = 1.0f + 0.9f * e * (0.75f + 0.5f * (float)((i * 53) % 7) / 7.0f);
            const float x0 = x + rx * cs * k, y0 = y + ry * sn * k;
            const float l = len * (1.0f - q) + 4.0f * u, w = (3.5f * (1.0f - q) + 1.0f) * 0.5f * u;
            const float p[8] = { x0 - sn * w, y0 + cs * w, x0 + cs * l, y0 + sn * l * 0.8f,
                                 x0 + cs * l, y0 + sn * l * 0.8f, x0 + sn * w, y0 - cs * w };
            px_quad(p, c, a * (1.0f - q));
        }
    };
    // An elliptical ring, thick pixels wide.
    auto ring = [&](float x, float y, float rx, float ry, float thick, const float* c, float a) {
        if (a <= 0.003f) return;
        const int n = 48;
        for (int i = 0; i < n; i++) {
            const float a0 = i * 2.0f * kPi / n, a1 = (i + 1) * 2.0f * kPi / n;
            const float h = thick * 0.5f;
            const float p[8] = { x + (rx - h) * std::cos(a0), y + (ry - h) * std::sin(a0),
                                 x + (rx - h) * std::cos(a1), y + (ry - h) * std::sin(a1),
                                 x + (rx + h) * std::cos(a1), y + (ry + h) * std::sin(a1),
                                 x + (rx + h) * std::cos(a0), y + (ry + h) * std::sin(a0) };
            px_quad(p, c, a);
        }
    };

    // The newest trick's points are on their way to the combo until kArriveMs: until then the
    // combo is shown without them, and when they land its points bump and its multiplier pops.
    const bool in_combo = v.have_last && v.combo_n > 0 &&
                          v.last_ms == v.combo_until_ms - motion::TrickScore::kComboMs;
    const bool on_way = in_combo && age < kArriveMs;
    const int shown_n = on_way ? v.combo_n - 1 : v.combo_n;
    const int shown_p = on_way ? v.combo_points - v.last.points : v.combo_points;
    const int64_t arrived = in_combo ? age - kArriveMs : kFar;   // since they landed

    // ---- the flight's score, the combo and its time ----
    const float score_base = top + 118.0f * u, combo_base = top + 152.0f * u;
    if (scoring) {
        const int64_t bq = v.banked_ms ? now - v.banked_ms : kFar;   // since a combo was banked
        int shown = v.score;
        float flash = 0.0f;
        if (bq < kCountUpMs) {
            const float t = ease_out((float)bq / kCountUpMs);
            shown = v.score_before + (int)lroundf((v.score - v.score_before) * t);
            flash = 1.0f - t;
            animating = true;
        }
        const float pq = 1.0f - clamp01(bq / 450.0f), pulse = 1.0f + 0.22f * pq * pq;
        const float lab = 15.0f * u, num = 30.0f * u, gap = 12.0f * u;
        const float lw = px_text_w("SCORE", lab);
        const float nw = num_w(v.score, num);   // what it counts to: the group does not move
        const float x0 = cx - (lw + gap + nw) * 0.5f;
        begin();
        band(x0 - 70.0f * u, score_base - 34.0f * u, x0 + lw + gap + nw + 70.0f * u, score_base + 12.0f * u, 0.32f,
             60.0f * u);
        if (bq < 600) {
            rays(cx, score_base - 10.0f * u, (lw + nw) * 0.5f + 20.0f * u, 22.0f * u, bq / 600.0f, 12, 26.0f * u,
                 th.accent, 0.9f);
            animating = true;
        }
        xf(cx, score_base - 10.0f * u, pulse, pulse, 0.0f);
        px_text("SCORE", x0, score_base, lab, 0, th.quiet, 0.95f);
        float col[3];
        mix(th.text, th.accent, flash, col);
        px_number(shown, nullptr, x0 + lw + gap, score_base, num, 0, col, 1.0f);

        // The combo, once two tricks are in it: its points so far and its multiplier.
        if (shown_n >= 2) {
            const float cl = 14.0f * u, cn = 22.0f * u, cg = 9.0f * u;
            char mult[8];
            snprintf(mult, sizeof(mult), "\xC3\x97%d", motion::TrickScore::mult(shown_n));
            const float w1 = px_text_w("COMBO", cl), w2 = num_w(shown_p, cn), w3 = px_text_w(mult, cn);
            float x = cx - (w1 + cg + w2 + cg + w3) * 0.5f;
            begin();
            band(x - 50.0f * u, combo_base - 26.0f * u, x + w1 + w2 + w3 + 2 * cg + 50.0f * u, combo_base + 16.0f * u,
                 0.28f, 44.0f * u);
            px_text("COMBO", x, combo_base, cl, 0, th.quiet, 0.95f);
            x += w1 + cg;
            const float q = arrived / 500.0f;
            const bool landing = arrived >= 0 && arrived < 500;
            const float pop = landing ? 1.0f + 0.8f * (1.0f - q) * (1.0f - q) * std::cos(q * 12.0f) : 1.0f;
            const float bump = arrived >= 0 && arrived < 250 ? 1.0f + 0.25f * (1.0f - arrived / 250.0f) : 1.0f;
            xf(x + w2 * 0.5f, combo_base - 8.0f * u, bump, bump, 0.0f);
            px_number(shown_p, nullptr, x, combo_base, cn, 0, th.text, 1.0f);
            x += w2 + cg;
            if (arrived >= 0 && arrived < 450) {
                begin();
                rays(x + w3 * 0.5f, combo_base - 8.0f * u, w3 * 0.5f + 6.0f * u, 14.0f * u, arrived / 450.0f, 10,
                     18.0f * u, th.data, 1.0f);
            }
            float mc[3];
            mix(th.text, th.data, landing ? q * 1.5f : 1.0f, mc);
            xf(x + w3 * 0.5f, combo_base - 8.0f * u, pop, pop, -0.12f * (pop - 1.0f));
            px_text(mult, x, combo_base, cn, 0, mc, 1.0f);
            if (landing) animating = true;
        }
        // The time to land the next: amber, then red and blinking, as it runs out.
        if (shown_n >= 1 && v.combo_until_ms > now) {
            const float left = clamp01((float)(v.combo_until_ms - now) / motion::TrickScore::kComboMs);
            float bc[3];
            if (left > 0.4f)       mix(th.accent, th.accent, 0.0f, bc);
            else if (left > 0.15f) mix(th.accent, kAmber, (0.4f - left) / 0.25f, bc);
            else                   mix(kAmber, kRed, (0.15f - left) / 0.15f, bc);
            const float blink = left < 0.25f ? 0.55f + 0.45f * std::cos(now / 1000.0f * 2.0f * kPi * 5.0f) : 1.0f;
            const float grow = arrived >= 0 && arrived < 300 ? 1.0f + 2.0f * (1.0f - arrived / 300.0f) : 1.0f;
            const float bw = 150.0f * u, bh = std::max(2.0f, 3.0f * u);
            const float by = combo_base + (shown_n >= 2 ? 10.0f : -16.0f) * u;
            begin();
            px_fill(cx - bw * 0.5f, by, bw, bh, th.quiet, 0.30f);
            px_fill(cx - bw * 0.5f * left, by - (grow - 1.0f) * bh * 0.5f, bw * left, bh * grow, bc, 0.9f * blink);
            animating = true;
        }
        // A combo banked: its points fly into the score, and a word for it.
        if (v.banked_n >= 2 && bq < 450) {
            const float q = bq / 450.0f;
            const float y = combo_base + (score_base - combo_base) * ease_in_out(q), s = 1.0f - 0.4f * q;
            xf(cx, y - 9.0f * u, s, s, 0.0f);
            px_number(v.banked_points, "+", cx, y, 24.0f * u, 1, th.accent, q < 0.6f ? 1.0f : 1.0f - (q - 0.6f) / 0.4f);
        }
        if (v.banked_n >= 2 && bq < 1300) {
            const float q = bq / 1300.0f, s = 0.6f + 0.4f * ease_back(bq / 300.0f);
            const float a = clamp01(bq / 80.0f) * (1.0f - clamp01((bq - 1000) / 300.0f));
            const float wob = -0.10f + 0.12f * std::sin(bq / 1000.0f * 2.0f * kPi * 3.0f) * (1.0f - q);
            xf(cx, combo_base + 30.0f * u, s, s, wob);
            px_text(kCallout[motion::TrickScore::mult(v.banked_n)], cx, combo_base + 42.0f * u, 32.0f * u, 1, th.accent, a);
            animating = true;
        }
        px_flush();
    }

    // ---- the trick just landed: the word does the trick, lands with a burst, its points fly ----
    if (popup) {
        const Pose p = trick_pose(v.last, (float)age);
        const float out = clamp01((float)(age - kHoldMs) / kFlyMs);
        const float a = clamp01(age / 120.0f) * (1.0f - ease_out(out));
        const float y = top + pic_h * 0.27f + p.dy * u - 10.0f * u * ease_out(out);
        const float name_px = 40.0f * u, nw = px_text_w(v.last.name, name_px);
        const bool big = v.last.points >= 300;
        const float bw = ease_out(age / 220.0f);
        begin();
        band(cx - (nw * 0.5f + 120.0f * u) * bw, y - 46.0f * u, cx + (nw * 0.5f + 120.0f * u) * bw, y + 50.0f * u,
             0.42f * a, 100.0f * u);
        rays(cx, y - 14.0f * u, nw * 0.5f + 24.0f * u, 30.0f * u, (age - kLandMs) / 560.0f, big ? 24 : 16,
             (big ? 44.0f : 32.0f) * u, th.accent, 1.0f);
        const float rq = (age - kLandMs - 20) / 420.0f;
        if (rq > 0.0f && rq < 1.0f)
            ring(cx, y - 14.0f * u, (nw * 0.5f + 40.0f * u) * (1.0f + 0.45f * ease_out(rq)),
                 46.0f * u * (1.0f + 0.9f * ease_out(rq)), (6.0f * (1.0f - rq) + 1.0f) * u, big ? th.text : th.accent,
                 0.8f * (1.0f - rq));
        const float r2 = (age - kLandMs - 140) / 420.0f;
        if (big && r2 > 0.0f && r2 < 1.0f)
            ring(cx, y - 14.0f * u, (nw * 0.5f + 40.0f * u) * (1.0f + 0.45f * ease_out(r2)),
                 46.0f * u * (1.0f + 0.9f * ease_out(r2)), (4.0f * (1.0f - r2) + 1.0f) * u, th.accent, 0.7f * (1.0f - r2));
        const float sc = 1.0f + 0.12f * ease_out(out);
        xf(cx + p.dx * u, y - 14.0f * u, p.sx * sc, p.sy * sc, p.rot);
        px_text(v.last.name, cx + p.dx * u, y, name_px, 1, th.text, a);
        // Its points: popping in as it lands, then flying up to the combo line.
        if (age >= kLandMs - 20) {
            const float pa = (float)(age - (kLandMs - 20));
            const float pop = 0.6f + 0.4f * ease_back(pa / 260.0f), fq = ease_in_out(out);
            const float py = (y + 36.0f * u) + (combo_base - (y + 36.0f * u)) * fq, ps = pop * (1.0f - 0.35f * fq);
            const float pal = clamp01(pa / 100.0f) * (out < 0.85f ? 1.0f : 1.0f - (out - 0.85f) / 0.15f);
            xf(cx, py - 9.0f * u, ps, ps, 0.0f);
            px_number(v.last.points, "+", cx, py, 26.0f * u, 1, th.accent, pal);
        }
        px_flush();
        animating = true;
    }

    // ---- the flight's card ----
    if (v.summary) {
        const int64_t ca = now - v.summary_ms;
        const float a = clamp01((float)ca / kCardInMs) * clamp01((float)(motion::Tricks::kSummaryMs - ca) / kCardOutMs);
        const float s = 0.85f + 0.15f * ease_back(ca / 350.0f);
        const float cw = 540.0f * u, ch = 250.0f * u;
        const float x0 = cx - cw * 0.5f, y0 = top + pic_h * 0.34f - ch * 0.5f;
        const PxXf card = px_about(cx, y0 + ch * 0.5f, s, s, 0.0f);
        px_begin_xf(W, H, card, 1.0f);
        px_fill(x0, y0, cw, ch, th.ground, 0.62f * a);
        px_fill(x0, y0, cw * ease_out(ca / 400.0f), std::max(2.0f, 3.0f * u), th.accent, 0.9f * a);
        px_text("FLIGHT SCORE", cx, y0 + 40.0f * u, 17.0f * u, 1, th.quiet, a);
        const int counted = (int)lroundf(v.ended.score * ease_out((ca - 200) / 1100.0f));
        px_number(counted, nullptr, cx, y0 + 104.0f * u, 60.0f * u, 1, th.text, a);
        if (v.ended.new_best && ca >= 1300) {
            const float pa = (float)(ca - 1300);
            const float ps = (0.5f + 0.5f * ease_back(pa / 300.0f)) *
                             (1.0f + 0.05f * std::sin(ca / 1000.0f * 2.0f * kPi * 1.5f));
            const float pf = 15.0f * u, pw = px_text_w("NEW BEST", pf) + pf;
            rays(cx, y0 + 128.0f * u, pw * 0.5f + 10.0f * u, 16.0f * u, pa / 700.0f, 14, 26.0f * u, th.accent, a);
            px_begin_xf(W, H, px_mul(card, px_about(cx, y0 + 128.0f * u, ps, ps, 0.0f)), 1.0f);
            px_pill("NEW BEST", cx - pw * 0.5f, y0 + 116.0f * u, pf, th.accent, th.ground, a, false);
            px_begin_xf(W, H, card, 1.0f);
        } else if (!v.ended.new_best && v.best > 0) {
            px_number(v.best, "BEST ", cx, y0 + 136.0f * u, 15.0f * u, 1, th.quiet, a * clamp01((ca - 1300) / 200.0f));
        }
        px_fill(x0 + 30.0f * u, y0 + 156.0f * u, cw - 60.0f * u, std::max(1.0f, 1.0f * u), th.quiet, 0.35f * a);
        // The figures, one after the other, each rising into place: two side by side, then the
        // best trick on its own line.
        const float f1 = clamp01((ca - 500) / 200.0f), f2 = clamp01((ca - 620) / 200.0f),
                    f3 = clamp01((ca - 740) / 200.0f);
        const float lab = 14.0f * u, val = 21.0f * u;
        const float q1 = x0 + cw * 0.25f, q3 = x0 + cw * 0.75f;
        const float row1 = y0 + (192.0f + 6.0f * (1.0f - f1)) * u, row2 = y0 + (192.0f + 6.0f * (1.0f - f2)) * u;
        px_text("TRICKS", q1 - 6.0f * u, row1, lab, 2, th.quiet, a * f1);
        px_number(v.ended.tricks, nullptr, q1 + 6.0f * u, row1, val, 0, th.text, a * f1);
        px_text("BEST COMBO", q3 - 6.0f * u, row2, lab, 2, th.quiet, a * f2);
        if (v.ended.best_combo > 0) px_number(v.ended.best_combo, nullptr, q3 + 6.0f * u, row2, val, 0, th.text, a * f2);
        else                        px_text("-", q3 + 6.0f * u, row2, val, 0, th.quiet, a * f2);
        if (v.ended.best_trick[0]) {
            const float r3 = y0 + (228.0f + 6.0f * (1.0f - f3)) * u;
            const float w1 = px_text_w("BEST TRICK", lab), w2 = px_text_w(v.ended.best_trick, val);
            char pts[16];
            snprintf(pts, sizeof(pts), "+%d", v.ended.best_trick_points);
            const float w3 = px_text_w(pts, val), g = 10.0f * u;
            float x = cx - (w1 + g + w2 + g + w3) * 0.5f;
            px_text("BEST TRICK", x, r3, lab, 0, th.quiet, a * f3);
            x += w1 + g;
            px_text(v.ended.best_trick, x, r3, val, 0, th.text, a * f3);
            x += w2 + g;
            px_text(pts, x, r3, val, 0, th.accent, a * f3);
        }
        px_flush();
        // Coming in, counting up, NEW BEST pulsing, going out: frames until it is all still.
        if (ca < 1600 || v.ended.new_best || motion::Tricks::kSummaryMs - ca < kCardOutMs) animating = true;
    }

    if (animating) signal_render(prof::kWakeAnim);
}
