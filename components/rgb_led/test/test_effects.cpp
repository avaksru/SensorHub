#include "rgb_led_effects.h"

#include <math.h>

static bool same(RgbEffectPixel a, RgbEffectPixel b) {
    return a.r == b.r && a.g == b.g && a.b == b.b;
}

static int max_channel(RgbEffectPixel p) {
    int m = p.r > p.g ? p.r : p.g;
    return m > p.b ? m : p.b;
}

static uint8_t gamma_at_20_percent(uint8_t value) {
    int scaled = (int)(value * 0.2f + 0.5f);
    return (uint8_t)((int)(powf(scaled / 255.0f, 2.2f) * 1023.0f + 0.5f) / 4);
}

static RgbEffectPixel normalized(RgbEffectPixel color) {
    int level = max_channel(color);
    if (!level) return color;
    return {(uint8_t)((color.r * 255 + level / 2) / level),
            (uint8_t)((color.g * 255 + level / 2) / level),
            (uint8_t)((color.b * 255 + level / 2) / level)};
}

static bool near_color(RgbEffectPixel a, RgbEffectPixel b) {
    int dr = (int)a.r - b.r, dg = (int)a.g - b.g, db = (int)a.b - b.b;
    return dr >= -2 && dr <= 2 && dg >= -2 && dg <= 2 && db >= -2 && db <= 2;
}

static int color_distance(RgbEffectPixel a, RgbEffectPixel b) {
    int dr = (int)a.r - b.r, dg = (int)a.g - b.g, db = (int)a.b - b.b;
    if (dr < 0) dr = -dr;
    if (dg < 0) dg = -dg;
    if (db < 0) db = -db;
    return dr > dg ? (dr > db ? dr : db) : (dg > db ? dg : db);
}

extern "C" int test_effects() {
    RgbEffectPixel base[8], out[8], saved[8];
    for (int i = 0; i < 8; ++i) base[i] = {200, 100, 50};

    if (rgb_builtin_effect("sunrise") != RGB_BUILTIN_SUNRISE ||
        rgb_builtin_effect("fx:fire") != RGB_BUILTIN_NONE) return 1;
    if (rgb_builtin_render(RGB_BUILTIN_SUNRISE, 0, 1000, 8, 1, 0, false, base, out) ||
        !same(out[0], {0, 0, 0})) return 2;
    if (!rgb_builtin_render(RGB_BUILTIN_SUNRISE, 1000, 1000, 8, 1, 0, false, base, out) ||
        !same(out[0], {255, 235, 190})) return 3;
    if (rgb_builtin_render(RGB_BUILTIN_SUNSET, 0, 1000, 8, 1, 0, false, base, out) ||
        !same(out[0], {255, 235, 190})) return 4;
    if (!rgb_builtin_render(RGB_BUILTIN_SUNSET, 1000, 1000, 8, 1, 0, false, base, out) ||
        !same(out[0], {0, 0, 0})) return 5;

    rgb_builtin_render(RGB_BUILTIN_STAIRS_ON, 400, 800, 4, 2, 0, false, base, out);
    for (int i = 0; i < 8; ++i)
        if (!same(out[i], i < 4 ? base[i] : RgbEffectPixel{0, 0, 0})) return 6;
    rgb_builtin_render(RGB_BUILTIN_STAIRS_ON, 400, 800, 4, 2, 0, true, base, out);
    for (int i = 0; i < 8; ++i)
        if (!same(out[i], i >= 4 ? base[i] : RgbEffectPixel{0, 0, 0})) return 7;
    rgb_builtin_render(RGB_BUILTIN_STAIRS_OFF, 400, 800, 4, 2, 0, false, base, out);
    for (int i = 0; i < 8; ++i)
        if (!same(out[i], i >= 4 ? base[i] : RgbEffectPixel{0, 0, 0})) return 8;
    if (!rgb_builtin_render(RGB_BUILTIN_STAIRS_ON, 800, 800, 8, 1, 3, false, base, out))
        return 9;
    for (int i = 0; i < 8; ++i) if (!same(out[i], base[i])) return 10;
    if (!rgb_builtin_render(RGB_BUILTIN_STAIRS_OFF, 800, 800, 8, 1, 3, true, base, out))
        return 11;
    for (int i = 0; i < 8; ++i) if (!same(out[i], {0, 0, 0})) return 12;

    rgb_builtin_render(RGB_BUILTIN_AURORA, 0, 8000, 4, 2, 0, false, base, out);
    for (int i = 0; i < 8; ++i) saved[i] = out[i];
    rgb_builtin_render(RGB_BUILTIN_AURORA, 2000, 8000, 4, 2, 0, false, base, out);
    bool changed = false;
    for (int i = 0; i < 8; ++i) changed |= !same(out[i], saved[i]);
    if (!changed) return 13;
    rgb_builtin_render(RGB_BUILTIN_AURORA, 8000, 8000, 4, 2, 0, false, base, out);
    for (int i = 0; i < 8; ++i) if (!same(out[i], saved[i])) return 14;
    RgbEffectPixel aurora_base[64] = {}, aurora_frame[64];
    bool saw_emerald = false, saw_purple = false;
    for (int t = 0; t < 8000; t += 250) {
        rgb_builtin_render(RGB_BUILTIN_AURORA, t, 8000, 8, 8, 0, false,
                           aurora_base, aurora_frame);
        for (int i = 0; i < 64; ++i) {
            const RgbEffectPixel c = aurora_frame[i];
            saw_emerald |= c.g >= 120 && c.g > c.r * 2 && c.g > c.b;
            saw_purple |= c.r >= 100 && c.b >= 160 && c.g < 30;
        }
    }
    if (!saw_emerald || !saw_purple) return 57;
    if (rgb_builtin_effect("aurora_warm") != RGB_BUILTIN_AURORA_WARM ||
        rgb_builtin_default_period(RGB_BUILTIN_AURORA_WARM) != 8000) return 58;
    bool saw_cyan = false, saw_yellow = false, saw_orange = false, saw_orange_red = false;
    for (int t = 0; t < 8000; t += 250) {
        rgb_builtin_render(RGB_BUILTIN_AURORA_WARM, t, 8000, 8, 8, 0, false,
                           aurora_base, aurora_frame);
        for (int i = 0; i < 64; ++i) {
            const RgbEffectPixel c = aurora_frame[i];
            saw_cyan |= c.b >= 180 && c.g >= 100 && c.b > c.r;
            saw_yellow |= c.r >= 180 && c.g >= 140 && c.b < 80;
            saw_orange |= c.r >= 180 && c.g >= 50 && c.g < 150 && c.b < 50;
            saw_orange_red |= c.r >= 180 && c.g < 60 && c.b < 30;
        }
    }
    if (!saw_cyan || !saw_yellow || !saw_orange || !saw_orange_red) return 59;
    rgb_builtin_render(RGB_BUILTIN_FIRE, 0, 2000, 8, 1, 0, false, base, out);
    for (int i = 0; i < 8; ++i) saved[i] = out[i];
    rgb_builtin_render(RGB_BUILTIN_FIRE, 1000, 2000, 8, 1, 0, false, base, out);
    changed = false;
    for (int i = 0; i < 8; ++i) changed |= !same(out[i], saved[i]);
    if (!changed) return 15;
    RgbEffectPixel single = {255, 160, 80}, result;
    rgb_builtin_render(RGB_BUILTIN_STAIRS_ON, 500, 1000, 1, 1, 0, false, &single, &result);
    if (result.r < 126 || result.r > 128) return 16;
    if (!rgb_builtin_render(RGB_BUILTIN_STAIRS_ON, 4294967295ULL, 4294967295U,
                            1, 1, 1, false, &single, &result) ||
        !same(result, single)) return 17;

    RgbEffectPixel visible[] = {{200, 40, 100}, {0, 0, 0}, {10, 250, 30}};
    RgbEffectPixel fade_frame[3], previous_fade[3];
    rgb_fade_out_frame(visible, fade_frame, 3, 0, 1000);
    for (int i = 0; i < 3; ++i) {
        if (!same(fade_frame[i], visible[i])) return 50;
        previous_fade[i] = fade_frame[i];
    }
    for (int t = 250; t <= 1000; t += 250) {
        rgb_fade_out_frame(visible, fade_frame, 3, t, 1000);
        for (int i = 0; i < 3; ++i) {
            if (fade_frame[i].r > previous_fade[i].r ||
                fade_frame[i].g > previous_fade[i].g ||
                fade_frame[i].b > previous_fade[i].b) return 51;
            previous_fade[i] = fade_frame[i];
        }
        if (t == 500 && !same(fade_frame[0], {100, 20, 50})) return 52;
        if (t < 1000 && max_channel(fade_frame[2]) == 0) return 53;
    }
    for (int i = 0; i < 3; ++i)
        if (!same(fade_frame[i], {0, 0, 0})) return 54;
    if (!same(visible[0], {200, 40, 100}) || !same(visible[2], {10, 250, 30})) return 55;
    rgb_fade_out_frame(visible, fade_frame, 3, 2000, 1000);
    if (!same(fade_frame[0], {0, 0, 0})) return 56;

    if (rgb_builtin_effect("lava") != RGB_BUILTIN_LAVA ||
        rgb_builtin_effect("waterfall") != RGB_BUILTIN_WATERFALL ||
        rgb_builtin_effect("ripple") != RGB_BUILTIN_RIPPLE ||
        rgb_builtin_effect("wave_2d") != RGB_BUILTIN_WAVE_2D ||
        rgb_builtin_effect("rainbow_waves") != RGB_BUILTIN_RAINBOW_WAVES) return 18;

    rgb_builtin_render(RGB_BUILTIN_LAVA, 0, 4000, 1, 1, 0, false, &single, &result);
    if (max_channel(result) != 26) return 19;
    rgb_builtin_render(RGB_BUILTIN_LAVA, 1000, 4000, 1, 1, 0, false, &single, &result);
    RgbEffectPixel lava_quarter = result;
    rgb_builtin_render(RGB_BUILTIN_LAVA, 3000, 4000, 1, 1, 0, false, &single, &result);
    if (max_channel(result) != max_channel(lava_quarter) || same(result, lava_quarter)) return 20;
    rgb_builtin_render(RGB_BUILTIN_LAVA, 2000, 4000, 1, 1, 0, false, &single, &result);
    if (max_channel(result) != 255) return 21;
    for (int t = 0; t < 4000; t += 25) {
        rgb_builtin_render(RGB_BUILTIN_LAVA, t, 4000, 1, 1, 0, false, &single, &result);
        if (max_channel(result) < 26 || max_channel(result) > 255) return 22;
    }

    RgbEffectPixel matrix[25], frame[25], earlier[25];
    for (int i = 0; i < 25; ++i) matrix[i] = {0, 0, 0};
    rgb_builtin_render(RGB_BUILTIN_WATERFALL, 0, 4000, 1, 9, 0, false, matrix, earlier);
    rgb_builtin_render(RGB_BUILTIN_WATERFALL, 1000, 4000, 1, 9, 0, false, matrix, frame);
    for (int y = 0; y < 7; ++y) if (!same(earlier[y], frame[y + 2])) return 23;

    rgb_builtin_render(RGB_BUILTIN_RIPPLE, 250, 4000, 5, 5, 0, false, matrix, frame);
    for (int y = 0; y < 5; ++y)
        for (int x = 0; x < 5; ++x)
            if (!same(frame[y * 5 + x], frame[y * 5 + 4 - x]) ||
                !same(frame[y * 5 + x], frame[(4 - y) * 5 + x])) return 24;
    if (same(frame[12], frame[0])) return 25;

    rgb_builtin_render(RGB_BUILTIN_WAVE_2D, 0, 5000, 5, 5, 0, false, matrix, frame);
    if (same(frame[2 * 5 + 3], frame[3 * 5 + 2])) return 26;
    for (int i = 0; i < 25; ++i) earlier[i] = frame[i];
    rgb_builtin_render(RGB_BUILTIN_WAVE_2D, 1250, 5000, 5, 5, 0, false, matrix, frame);
    changed = false;
    for (int i = 0; i < 25; ++i) changed |= !same(frame[i], earlier[i]);
    if (!changed) return 27;

    RgbEffectPixel rainbow_base[64] = {}, rainbow_frame[64], rainbow_start[64];
    rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, 0, 2560, 8, 8, 0, false, rainbow_base, rainbow_start);
    for (int i = 1; i < 64; ++i) if (!same(rainbow_start[i], rainbow_start[0])) return 28;
    rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, 2560, 2560, 8, 8, 0, false, rainbow_base, rainbow_frame);
    RgbEffectPixel from = normalized(rainbow_start[0]), to = normalized(rainbow_frame[0]);
    if (near_color(from, to)) return 29;
    int dr = (int)to.r - from.r, dg = (int)to.g - from.g, db = (int)to.b - from.b;
    int largest_delta = dr < 0 ? -dr : dr;
    if ((dg < 0 ? -dg : dg) > largest_delta) largest_delta = dg < 0 ? -dg : dg;
    if ((db < 0 ? -db : db) > largest_delta) largest_delta = db < 0 ? -db : db;
    int lowest = 0, peak = 0;
    bool advanced = false, retreated = false;
    for (int t = 0; t <= 2048; t += 16) {
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, t, 2560, 8, 8, 0, false, rainbow_base, rainbow_frame);
        RgbEffectPixel c = normalized(rainbow_frame[7]);
        int score = ((int)c.r - from.r) * dr + ((int)c.g - from.g) * dg + ((int)c.b - from.b) * db;
        if (score < lowest) lowest = score;
        if (score > peak) peak = score;
        if (score - lowest > 3 * largest_delta) advanced = true;
        if (peak - score > 3 * largest_delta) retreated = true;
    }
    if (!advanced || !retreated) return 34;

    const RgbEffectPixel colors[12] = {
        {255, 240, 0}, {255, 175, 0}, {0, 150, 255}, {160, 0, 255},
        {255, 0, 170}, {0, 255, 220}, {160, 255, 0}, {255, 150, 0},
        {0, 205, 255}, {225, 0, 255}, {255, 205, 0}, {0, 255, 160}
    };
    RgbEffectPixel previous = {};
    unsigned successors[12] = {};
    unsigned seen_colors = 0;
    int previous_index = -1;
    for (int cycle = 0; cycle < 256; ++cycle) {
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, cycle * 2560, 2560,
                           1, 1, 0, false, &single, &result);
        RgbEffectPixel color = normalized(result);
        if (cycle && near_color(color, previous)) return 35;
        previous = color;
        if ((color.r == 0) + (color.g == 0) + (color.b == 0) != 1 ||
            max_channel(color) != 255) return 36;
        int index = 0;
        for (int i = 1; i < 12; ++i)
            if (color_distance(colors[i], color) < color_distance(colors[index], color)) index = i;
        if (color_distance(colors[index], color) > 11) return 37;
        seen_colors |= 1u << index;
        if (previous_index >= 0) successors[previous_index] |= 1u << index;
        previous_index = index;
    }
    if (seen_colors != (1u << 12) - 1) return 41;
    int varied_successors = 0;
    for (unsigned choices : successors)
        if (choices && (choices & (choices - 1))) ++varied_successors;
    if (varied_successors < 8) return 47;

    int min_duration = 2560, max_duration = 0;
    RgbEffectPixel pair_base[2] = {}, pair_frame[2];
    for (int pair = 0; pair < 32; ++pair) {
        int duration = 0;
        bool moving = false;
        for (int t = 0; t <= 2300; t += 8) {
            rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, pair * 5120 + t, 2560,
                               2, 1, 0, false, pair_base, pair_frame);
            if (!same(pair_frame[0], pair_frame[1])) moving = true;
            else if (moving) { duration = t; break; }
        }
        if (duration < 1450 || duration > 2200) return 42;
        if (duration < min_duration) min_duration = duration;
        if (duration > max_duration) max_duration = duration;
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, pair * 5120 + duration + 12, 2560,
                           2, 1, 0, false, pair_base, pair_frame);
        if (!same(pair_frame[0], pair_frame[1])) return 43;
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, (pair + 1) * 5120 - 1, 2560,
                           1, 1, 0, false, &single, &result);
        RgbEffectPixel before = result;
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, (pair + 1) * 5120, 2560,
                           1, 1, 0, false, &single, &result);
        if (!near_color(before, result)) return 39;
    }
    if (max_duration - min_duration < 175) return 44;
    bool different_seed = false;
    for (int cycle = 0; cycle < 16; ++cycle) {
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, cycle * 5120, 2560,
                           1, 1, 0, false, &single, &result, 123);
        RgbEffectPixel seeded = result;
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, cycle * 5120, 2560,
                           1, 1, 0, false, &single, &result, 456);
        if (!same(seeded, result)) different_seed = true;
    }
    if (!different_seed) return 45;
    rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, 1, 1, 1, 1, 0, false, &single, &result);
    RgbEffectPixel short_period = result;
    rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, 2, 1, 1, 1, 0, false, &single, &result);
    if (same(short_period, result)) return 48;
    rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, 8589934590ULL, 4294967295U,
                       1, 1, 0, false, &single, &result);
    if (max_channel(result) < 225) return 49;
    for (int t = 0; t < 5120; t += 127) {
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, t, 2560, 8, 8, 0, false, rainbow_base, rainbow_frame);
        for (int i = 0; i < 64; ++i) {
            int channels = (gamma_at_20_percent(rainbow_frame[i].r) > 0) +
                           (gamma_at_20_percent(rainbow_frame[i].g) > 0) +
                           (gamma_at_20_percent(rainbow_frame[i].b) > 0);
            if (channels < 2) return 46;
        }
    }
    for (uint32_t seed = 0; seed < 8; ++seed) {
        int dominant_frames = 0, nearly_full_frames = 0;
        for (int t = 0; t < 2560; t += 40) {
            rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, t, 2560, 8, 8, 0, false,
                               rainbow_base, rainbow_frame, seed);
            int first = 0, last = 0;
            for (int i = 0; i < 64; ++i) {
                first += same(rainbow_frame[i], rainbow_frame[0]);
                last += same(rainbow_frame[i], rainbow_frame[63]);
            }
            if (first >= 48 || last >= 48) ++dominant_frames;
            if (first >= 56 || last >= 56) ++nearly_full_frames;
        }
        if (dominant_frames < 39 || nearly_full_frames < 35) return 38;
    }

    int varying_hue_seeds = 0, varying_brightness_seeds = 0;
    for (uint32_t seed = 0; seed < 16; ++seed) {
        RgbEffectPixel first = {}, last = {};
        int low = 255, high = 0;
        for (int t = 0; t <= 1600; t += 20) {
            rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, t, 8000, 1, 1, 0, false,
                               &single, &result, seed);
            if (!t) first = result;
            else if (color_distance(last, result) > 2) return 57;
            last = result;
            int level = max_channel(result);
            if (level < 225 || level > 255) return 58;
            if (level < low) low = level;
            if (level > high) high = level;
            if (color_distance(normalized(first), normalized(result)) > 22) return 59;
        }
        if (color_distance(normalized(first), normalized(last)) > 2) ++varying_hue_seeds;
        if (high - low > 2) ++varying_brightness_seeds;
    }
    if (varying_hue_seeds < 6 || varying_brightness_seeds < 6) return 60;

    RgbEffectPixel smooth_previous[64];
    for (uint32_t seed = 0; seed < 8; ++seed) {
        for (int t = 0; t <= 32000; t += 20) {
            rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, t, 8000, 8, 8, 0, false,
                               rainbow_base, rainbow_frame, seed);
            if (t)
                for (int i = 0; i < 64; ++i)
                    if (color_distance(smooth_previous[i], rainbow_frame[i]) > 32) return 61;
            for (int i = 0; i < 64; ++i) smooth_previous[i] = rainbow_frame[i];
        }
    }

    /* Кастомная палитра: rainbow_waves с двумя цветами */
    const RgbEffectPixel two_color[] = {{255, 0, 0}, {0, 0, 255}};
    bool saw_red = false, saw_blue = false;
    for (int t = 0; t < 5120; t += 80) {
        rgb_builtin_render(RGB_BUILTIN_RAINBOW_WAVES, t, 2560, 1, 1, 0, false,
                           &single, &result, 0, two_color, 2);
        if (result.r > result.g && result.r > result.b) saw_red = true;
        if (result.b > result.g && result.b > result.r) saw_blue = true;
    }
    if (!saw_red || !saw_blue) return 63;

    /* Кастомная палитра fire: всё поле должно быть красно-синим, зелёный отсутствует */
    RgbEffectPixel fire_base[25] = {}, fire_out[25];
    rgb_builtin_render(RGB_BUILTIN_FIRE, 500, 2000, 5, 5, 0, false,
                       fire_base, fire_out, 0, two_color, 2);
    for (int i = 0; i < 25; ++i) {
        if (fire_out[i].g != 0) return 64;
        if (fire_out[i].r == 0 && fire_out[i].b == 0) return 65;
    }

    /* Кастомная палитра aurora: должен появиться и красный, и синий оттенки */
    bool aurora_red = false, aurora_blue = false;
    RgbEffectPixel aurora_base2[64] = {}, aurora_frame2[64];
    for (int t = 0; t < 8000; t += 250) {
        rgb_builtin_render(RGB_BUILTIN_AURORA, t, 8000, 8, 8, 0, false,
                           aurora_base2, aurora_frame2, 0, two_color, 2);
        for (int i = 0; i < 64; ++i) {
            if (aurora_frame2[i].r > aurora_frame2[i].b && aurora_frame2[i].g == 0) aurora_red = true;
            if (aurora_frame2[i].b > aurora_frame2[i].r && aurora_frame2[i].g == 0) aurora_blue = true;
        }
    }
    if (!aurora_red || !aurora_blue) return 66;

    const RgbBuiltinEffect effects[] = {RGB_BUILTIN_LAVA, RGB_BUILTIN_WATERFALL,
        RGB_BUILTIN_RIPPLE, RGB_BUILTIN_WAVE_2D, RGB_BUILTIN_RAINBOW_WAVES};
    for (RgbBuiltinEffect effect : effects) {
        if (rgb_builtin_render(effect, 0, 0, 1, 1, 0, false, &single, &result)) return 30;
        for (int i = 0; i < 25; ++i) earlier[i] = {0, 0, 0};
        rgb_builtin_render(effect, 0, 4000, 5, 5, 0, false, matrix, earlier);
        if (effect != RGB_BUILTIN_RAINBOW_WAVES) {
            rgb_builtin_render(effect, 4000, 4000, 5, 5, 0, false, matrix, frame);
            for (int i = 0; i < 25; ++i) if (!same(earlier[i], frame[i])) return 31;
        }
    }
    RgbEffectPixel large_base[514] = {}, large_frame[514] = {};
    for (RgbBuiltinEffect effect : effects) {
        large_frame[512] = {23, 45, 67};
        large_frame[513] = {89, 123, 145};
        rgb_builtin_render(effect, 750, 4000, 32, 16, 0, false, large_base, large_frame);
        if (!same(large_frame[512], {23, 45, 67}) ||
            !same(large_frame[513], {89, 123, 145})) return 32;
        rgb_builtin_render(effect, 750, 4000, 512, 1, 0, false, large_base, large_frame);
        if (!same(large_frame[512], {23, 45, 67}) ||
            !same(large_frame[513], {89, 123, 145})) return 33;
    }
    return 0;
}

#ifdef RGB_LED_TEST_MAIN
int main() { return test_effects(); }
#endif
