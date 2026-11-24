// The freestyle tricks over the picture (HUD > Trick Score): motion/tricks.hpp reads them from
// the air unit's camera IMU and scores them; this draws
//
//   the trick just landed      its name, big, a third of the way down, and the points it won;
//                              it pops in, holds, and drifts up as it fades
//   the flight's score         small, at the top, once the first trick has landed; it counts up
//                              when a combo is banked
//   the combo                  its points so far and its multiplier under the score, with the
//                              time left to chain the next trick as a shrinking bar
//   the flight's card          on disarming: the score, how many tricks, the best combo, the
//                              best trick, and whether it beat the best flight - for 10 s or
//                              until the aircraft is armed again
//
// In pixel space (osd_screen.cpp), inside the picture's rectangle, sized by its height and the
// UI scale. In the theme's roles: text for what was done, accent for points won, data for the
// multiplier, quiet for the labels; each group on a soft band of the theme's ground, so it reads
// over sky as well as over grass.
#include "hud/osd_detail.hpp"

namespace {

float clamp01(float t) { return t < 0.0f ? 0.0f : t > 1.0f ? 1.0f : t; }
float ease_out(float t) { t = 1.0f - clamp01(t); return 1.0f - t * t * t; }
// A little past 1 and back: a word landing.
float ease_back(float t) {
    t = clamp01(t);
    const float c = 1.70158f, u = t - 1.0f;
    return 1.0f + (c + 1.0f) * u * u * u + c * u * u;
}

void mix(const float* a, const float* b, float t, float out[3]) {
    for (int i = 0; i < 3; i++) out[i] = a[i] + (b[i] - a[i]) * t;
}

// The popup's timing (ms): in, held, out.
constexpr int64_t kPopInMs = 160, kPopOutAtMs = 1350, kPopOutMs = 350;
constexpr int64_t kCountUpMs = 700;        // the score counting up to a banked combo
constexpr int64_t kBankedMs = 1000;        // the banked combo's points rising off the combo line
constexpr int64_t kCardInMs = 300, kCardOutMs = 600;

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
    if (!trick_score_ || f.is_menu_open || f.menu_moving || !hud_connected_) return;
    const int64_t now = (int64_t)get_time_ms();
    const motion::TrickView v = motion::Tricks::get().view(now);
    if (!v.on) return;
    const bool popup = v.have_last && now - v.last_ms < kPopOutAtMs + kPopOutMs;
    const bool scoring = v.flying && (v.tricks > 0 || v.combo_n > 0);
    if (!popup && !scoring && !v.summary) return;

    // The picture's rectangle (it is centred: as far from the top as from the bottom), and the
    // unit everything is sized in: a pixel of a 1080-line picture at UI scale 1.
    int pic_x, pic_y, pic_w, pic_h;
    if (dev) dev->picture_rect(f.screen_w, f.screen_h, pic_x, pic_y, pic_w, pic_h);
    else { pic_x = 0; pic_y = 0; pic_w = f.screen_w; pic_h = f.screen_h; }
    const float top = (float)(f.screen_h - pic_y - pic_h);
    const float cx = pic_x + pic_w * 0.5f;
    const float u = pic_h / 1080.0f * f.s;
    const HudTheme& th = hud_theme_current();
    bool animating = false;
    // A number's width as px_number draws it.
    auto num_w = [&](int n, float px) {
        int digits = 1;
        for (int x = n; x >= 10; x /= 10) digits++;
        return digits * px_text_w("0", px) + (float)((digits - 1) / 3) * px_text_w(",", px);
    };

    // A soft plate across a group: the theme's ground, its ends fading out.
    auto band = [&](float x0, float y0, float x1, float y1, float a, float fade) {
        a *= px_a_;
        if (a <= 0.003f) return;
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

    // ---- the flight's score, the combo and its time ----
    const float score_base = top + 118.0f * u;
    if (scoring) {
        px_begin(f.screen_w, f.screen_h, cx, score_base, 1.0f, 1.0f);
        int shown = v.score;
        float flash = 0.0f;
        if (v.banked_ms && now - v.banked_ms < kCountUpMs) {
            const float t = ease_out((float)(now - v.banked_ms) / kCountUpMs);
            shown = v.score_before + (int)lroundf((v.score - v.score_before) * t);
            flash = 1.0f - t;
            animating = true;
        }
        const float lab = 15.0f * u, num = 30.0f * u, gap = 12.0f * u;
        const float lw = px_text_w("SCORE", lab);
        // The width of the score it is counting to, so the group does not move as it counts.
        const float nw = num_w(v.score, num);
        const float x0 = cx - (lw + gap + nw) * 0.5f;
        band(x0 - 70.0f * u, score_base - 34.0f * u, x0 + lw + gap + nw + 70.0f * u, score_base + 12.0f * u, 0.32f,
             60.0f * u);
        px_text("SCORE", x0, score_base, lab, 0, th.quiet, 0.95f);
        float col[3];
        mix(th.text, th.accent, flash, col);
        px_number(shown, nullptr, x0 + lw + gap, score_base, num, 0, col, 1.0f);

        // The combo: its points so far and its multiplier, once there are two; for any, the
        // time left to land the next as a bar.
        const float combo_base = score_base + 34.0f * u;
        if (v.combo_n >= 2) {
            const float cl = 14.0f * u, cn = 22.0f * u, cg = 9.0f * u;
            char mult[8];
            snprintf(mult, sizeof(mult), "\xC3\x97%d", v.combo_mult);
            const float w1 = px_text_w("COMBO", cl), w2 = num_w(v.combo_points, cn), w3 = px_text_w(mult, cn);
            float x = cx - (w1 + cg + w2 + cg + w3) * 0.5f;
            band(x - 50.0f * u, combo_base - 26.0f * u, x + w1 + w2 + w3 + 2 * cg + 50.0f * u, combo_base + 16.0f * u,
                 0.28f, 44.0f * u);
            px_text("COMBO", x, combo_base, cl, 0, th.quiet, 0.95f);
            x += w1 + cg;
            x += px_number(v.combo_points, nullptr, x, combo_base, cn, 0, th.text, 1.0f) + cg;
            px_text(mult, x, combo_base, cn, 0, th.data, 1.0f);
        }
        if (v.combo_n >= 1 && v.combo_until_ms > now) {
            const float left = clamp01((float)(v.combo_until_ms - now) / motion::TrickScore::kComboMs);
            const float bw = 150.0f * u, bh = std::max(2.0f, 3.0f * u);
            const float by = combo_base + (v.combo_n >= 2 ? 10.0f : -16.0f) * u;
            px_fill(cx - bw * 0.5f, by, bw, bh, th.quiet, 0.30f);
            px_fill(cx - bw * 0.5f * left, by, bw * left, bh, th.accent, 0.9f);
            animating = true;
        }
        // A combo banked: its points rising off the combo line into the score.
        if (v.banked_ms && v.banked_n >= 2 && now - v.banked_ms < kBankedMs) {
            const float t = (float)(now - v.banked_ms) / kBankedMs;
            const float y = combo_base - 20.0f * u * ease_out(t);
            px_number(v.banked_points, "+", cx, y, 24.0f * u, 1, th.accent, 1.0f - t * t);
            animating = true;
        }
        px_flush();
    }

    // ---- the trick just landed ----
    if (popup) {
        const int64_t age = now - v.last_ms;
        const float in = clamp01((float)age / kPopInMs);
        const float out = clamp01((float)(age - kPopOutAtMs) / kPopOutMs);
        const float a = in * (1.0f - out);
        const float sc = 1.25f - 0.25f * ease_back(in);
        const float y = top + pic_h * 0.27f - 16.0f * u * ease_out(out);
        px_begin(f.screen_w, f.screen_h, cx, y, sc, a);
        const float name_px = 40.0f * u, pts_px = 26.0f * u;
        const float nw = px_text_w(v.last.name, name_px);
        band(cx - nw * 0.5f - 120.0f * u, y - 46.0f * u, cx + nw * 0.5f + 120.0f * u, y + 50.0f * u, 0.42f, 100.0f * u);
        px_text(v.last.name, cx, y, name_px, 1, th.text, 1.0f);
        px_number(v.last.points, "+", cx, y + 36.0f * u, pts_px, 1, th.accent, 1.0f);
        px_flush();
        animating = true;
    }

    // ---- the flight's card ----
    if (v.summary) {
        const int64_t age = now - v.summary_ms;
        const float a = clamp01((float)age / kCardInMs) *
                        clamp01((float)(motion::Tricks::kSummaryMs - age) / kCardOutMs);
        if (age < kCardInMs || motion::Tricks::kSummaryMs - age < kCardOutMs) animating = true;
        const float cw = 540.0f * u, ch = 250.0f * u;
        const float x0 = cx - cw * 0.5f, y0 = top + pic_h * 0.34f - ch * 0.5f;
        const float rise = 12.0f * u * (1.0f - ease_out((float)age / kCardInMs));
        px_begin(f.screen_w, f.screen_h, cx, y0 + ch * 0.5f, 1.0f, a);
        px_fill(x0, y0 + rise, cw, ch, th.ground, 0.62f);
        px_fill(x0, y0 + rise, cw, std::max(2.0f, 3.0f * u), th.accent, 0.9f);
        const float yy = y0 + rise;
        px_text("FLIGHT SCORE", cx, yy + 40.0f * u, 17.0f * u, 1, th.quiet, 1.0f);
        px_number(v.ended.score, nullptr, cx, yy + 104.0f * u, 60.0f * u, 1, th.text, 1.0f);
        if (v.ended.new_best) {
            const float pf = 15.0f * u;
            const float pw = px_text_w("NEW BEST", pf) + pf;
            px_pill("NEW BEST", cx - pw * 0.5f, yy + 116.0f * u, pf, th.accent, th.ground, 1.0f, false);
        } else if (v.best > 0) {
            px_number(v.best, "BEST ", cx, yy + 136.0f * u, 15.0f * u, 1, th.quiet, 1.0f);
        }
        px_fill(x0 + 30.0f * u, yy + 156.0f * u, cw - 60.0f * u, std::max(1.0f, 1.0f * u), th.quiet, 0.35f);
        // Two figures side by side, then the best trick on a line of its own.
        const float lab = 14.0f * u, val = 21.0f * u;
        const float q1 = x0 + cw * 0.25f, q3 = x0 + cw * 0.75f, row = yy + 192.0f * u;
        px_text("TRICKS", q1 - 6.0f * u, row, lab, 2, th.quiet, 1.0f);
        px_number(v.ended.tricks, nullptr, q1 + 6.0f * u, row, val, 0, th.text, 1.0f);
        px_text("BEST COMBO", q3 - 6.0f * u, row, lab, 2, th.quiet, 1.0f);
        if (v.ended.best_combo > 0) px_number(v.ended.best_combo, nullptr, q3 + 6.0f * u, row, val, 0, th.text, 1.0f);
        else                        px_text("-", q3 + 6.0f * u, row, val, 0, th.quiet, 1.0f);
        if (v.ended.best_trick[0]) {
            const float r2 = yy + 228.0f * u;
            const float w1 = px_text_w("BEST TRICK", lab), w2 = px_text_w(v.ended.best_trick, val);
            char pts[16];
            snprintf(pts, sizeof(pts), "+%d", v.ended.best_trick_points);
            const float w3 = px_text_w(pts, val), g = 10.0f * u;
            float x = cx - (w1 + g + w2 + g + w3) * 0.5f;
            px_text("BEST TRICK", x, r2, lab, 0, th.quiet, 1.0f);
            x += w1 + g;
            px_text(v.ended.best_trick, x, r2, val, 0, th.text, 1.0f);
            x += w2 + g;
            px_text(pts, x, r2, val, 0, th.accent, 1.0f);
        }
        px_flush();
    }

    if (animating) signal_render(prof::kWakeAnim);
}
