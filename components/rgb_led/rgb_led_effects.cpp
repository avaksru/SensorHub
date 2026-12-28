#include "rgb_led_effects.h"

#include <math.h>
#include <string.h>

RgbBuiltinEffect rgb_builtin_effect(const char *name) {
    if (!name) return RGB_BUILTIN_NONE;
    if (!strcmp(name, "sunrise")) return RGB_BUILTIN_SUNRISE;
    if (!strcmp(name, "sunset")) return RGB_BUILTIN_SUNSET;
    if (!strcmp(name, "stairs_on")) return RGB_BUILTIN_STAIRS_ON;
    if (!strcmp(name, "stairs_off")) return RGB_BUILTIN_STAIRS_OFF;
    if (!strcmp(name, "aurora")) return RGB_BUILTIN_AURORA;
    if (!strcmp(name, "aurora_warm")) return RGB_BUILTIN_AURORA_WARM;
    if (!strcmp(name, "fire")) return RGB_BUILTIN_FIRE;
    if (!strcmp(name, "lava")) return RGB_BUILTIN_LAVA;
    if (!strcmp(name, "waterfall")) return RGB_BUILTIN_WATERFALL;
    if (!strcmp(name, "ripple")) return RGB_BUILTIN_RIPPLE;
    if (!strcmp(name, "wave_2d")) return RGB_BUILTIN_WAVE_2D;
    if (!strcmp(name, "rainbow_waves")) return RGB_BUILTIN_RAINBOW_WAVES;
    return RGB_BUILTIN_NONE;
}

uint32_t rgb_builtin_default_period(RgbBuiltinEffect effect) {
    switch (effect) {
        case RGB_BUILTIN_SUNRISE:
        case RGB_BUILTIN_SUNSET: return 60000;
        case RGB_BUILTIN_STAIRS_ON:
        case RGB_BUILTIN_STAIRS_OFF: return 3000;
        case RGB_BUILTIN_AURORA: return 8000;
        case RGB_BUILTIN_AURORA_WARM: return 8000;
        case RGB_BUILTIN_FIRE: return 2000;
        case RGB_BUILTIN_LAVA: return 4000;
        case RGB_BUILTIN_WATERFALL: return 3000;
        case RGB_BUILTIN_RIPPLE: return 4000;
        case RGB_BUILTIN_WAVE_2D: return 5000;
        case RGB_BUILTIN_RAINBOW_WAVES: return 8000;
        default: return 1000;
    }
}

static uint8_t mix(uint8_t a, uint8_t b, unsigned p) {
    return (uint8_t)(((unsigned)a * (255 - p) + (unsigned)b * p + 127) / 255);
}

static RgbEffectPixel gradient(const RgbEffectPixel *palette, int count, unsigned p) {
    unsigned position = p * (unsigned)(count - 1);
    unsigned index = position / 255;
    if (index >= (unsigned)(count - 1)) return palette[count - 1];
    unsigned fraction = position % 255;
    return {mix(palette[index].r, palette[index + 1].r, fraction),
            mix(palette[index].g, palette[index + 1].g, fraction),
            mix(palette[index].b, palette[index + 1].b, fraction)};
}

static unsigned triangle(unsigned v) {
    v &= 511;
    return v < 256 ? v : 511 - v;
}

static int sine(unsigned phase) {
    static const uint8_t quarter[] = {
        0, 6, 13, 19, 25, 31, 37, 44, 50, 56, 62, 68, 74, 80, 86, 92,
        98, 103, 109, 115, 120, 126, 131, 136, 142, 147, 152, 157, 162,
        167, 171, 176, 180, 185, 189, 193, 197, 201, 205, 208, 212, 215,
        219, 222, 225, 228, 231, 233, 236, 238, 240, 242, 244, 246, 247,
        249, 250, 251, 252, 253, 254, 254, 255, 255, 255
    };
    phase &= 255;
    unsigned offset = phase & 63;
    unsigned quadrant = phase >> 6;
    int value = quarter[(quadrant & 1) ? 64 - offset : offset];
    return quadrant >= 2 ? -value : value;
}

static unsigned integer_sqrt(unsigned value) {
    unsigned root = 0;
    unsigned bit = 1u << 30;
    while (bit > value) bit >>= 2;
    while (bit) {
        if (value >= root + bit) {
            value -= root + bit;
            root = (root >> 1) + bit;
        } else {
            root >>= 1;
        }
        bit >>= 2;
    }
    return root;
}

static unsigned angle8(int x, int y) {
    unsigned ax = (unsigned)(x < 0 ? -x : x);
    unsigned ay = (unsigned)(y < 0 ? -y : y);
    unsigned a = ax + ay ? 64 * ay / (ax + ay) : 0;
    if (x < 0) return y < 0 ? 128 + a : 128 - a;
    return y < 0 ? (256 - a) & 255 : a;
}

static RgbEffectPixel rainbow(unsigned hue) {
    hue &= 255;
    unsigned scaled = hue * 6;
    unsigned segment = scaled >> 8;
    uint8_t up = (uint8_t)(scaled & 255);
    uint8_t down = 255 - up;
    switch (segment) {
        case 0: return {255, up, 0};
        case 1: return {down, 255, 0};
        case 2: return {0, 255, up};
        case 3: return {0, down, 255};
        case 4: return {up, 0, 255};
        default: return {255, 0, down};
    }
}

static RgbEffectPixel scale(RgbEffectPixel c, unsigned level) {
    return {(uint8_t)((c.r * level + 127) / 255),
            (uint8_t)((c.g * level + 127) / 255),
            (uint8_t)((c.b * level + 127) / 255)};
}

void rgb_fade_out_frame(const RgbEffectPixel *start, RgbEffectPixel *out, int count,
                        uint64_t elapsed_ms, uint32_t duration_ms) {
    float p = duration_ms && elapsed_ms < duration_ms ? (float)elapsed_ms / duration_ms : 1.0f;
    float level = 1.0f - p * p * (3.0f - 2.0f * p);
    for (int i = 0; i < count; ++i) {
        out[i] = {(uint8_t)(start[i].r * level + 0.5f),
                  (uint8_t)(start[i].g * level + 0.5f),
                  (uint8_t)(start[i].b * level + 0.5f)};
    }
}

static unsigned noise(unsigned x, unsigned y, uint32_t t) {
    uint32_t v = x * 0x9e3779b9u + y * 0x85ebca6bu + t * 0xc2b2ae35u;
    v ^= v >> 16;
    v *= 0x7feb352du;
    v ^= v >> 15;
    return v >> 24;
}

static unsigned rainbow_random(uint64_t index, uint32_t seed, uint32_t salt) {
    return noise((uint32_t)index, (uint32_t)(index >> 32) ^ seed, salt);
}

static int rainbow_variation(uint64_t elapsed_ms, uint32_t period_ms, uint32_t seed,
                             uint32_t salt, int minimum, int maximum) {
    uint32_t interval = period_ms / 4;
    if (!interval) interval = 1;
    uint64_t index = elapsed_ms / interval;
    uint32_t part = (uint32_t)((elapsed_ms % interval) * 65535 / interval);
    uint32_t ease = (uint32_t)((uint64_t)part * part * (3 * 65535 - 2 * part) /
                               (65535ULL * 65535));
    int range = maximum - minimum + 1;
    int from = minimum + (int)(rainbow_random(index, seed, salt) % range);
    int to = minimum + (int)(rainbow_random(index + 1, seed, salt) % range);
    return from + (to - from) * (int)ease / 65535;
}

static RgbEffectPixel rainbow_shift_color(RgbEffectPixel color, int shift) {
    uint8_t *middle;
    if (color.r == 255) middle = color.g ? &color.g : &color.b;
    else if (color.g == 255) middle = color.r ? &color.r : &color.b;
    else middle = color.r ? &color.r : &color.g;
    int value = (int)*middle + shift;
    if (value < 150) value = 150;
    if (value > 255) value = 255;
    *middle = (uint8_t)value;
    return color;
}

static unsigned rainbow_color_index(uint64_t cycle, uint32_t seed, int palette_count) {
    if (palette_count < 2) palette_count = 12;
    uint64_t pair = cycle / 2;
    unsigned first = rainbow_random(pair, seed, 1) % (unsigned)palette_count;
    if (!(cycle & 1)) return first;
    unsigned next = rainbow_random(pair + 1, seed, 1) % (unsigned)palette_count;
    if (palette_count <= 2) return next;
    unsigned lower = first < next ? first : next;
    unsigned upper = first > next ? first : next;
    unsigned mod = (first == next) ? (unsigned)palette_count - 1 : (unsigned)palette_count - 2;
    unsigned result = rainbow_random(pair, seed, 2) % mod;
    if (result >= lower) ++result;
    if (first != next && result >= upper) ++result;
    return result;
}

static RgbEffectPixel rainbow_mixed_color(RgbEffectPixel from, RgbEffectPixel to, unsigned blend) {
    RgbEffectPixel c = {mix(from.r, to.r, blend), mix(from.g, to.g, blend), mix(from.b, to.b, blend)};
    uint8_t *a = &c.r, *b = &c.g;
    unsigned largest = c.b;
    if (c.r >= c.g && c.r >= c.b) { largest = c.r; a = &c.g; b = &c.b; }
    else if (c.g >= c.b) { largest = c.g; a = &c.r; b = &c.b; }
    unsigned second = *a > *b ? *a : *b;
    unsigned floor = largest < 150 ? largest : 150;
    if (second > 0 && second < floor) {
        *a = (uint8_t)((unsigned)*a * floor / second);
        *b = (uint8_t)((unsigned)*b * floor / second);
    }
    return c;
}

bool rgb_builtin_render(RgbBuiltinEffect effect, uint64_t elapsed_ms, uint32_t period_ms,
                        int cols, int rows, int steps, bool reverse,
                        const RgbEffectPixel *base, RgbEffectPixel *out,
                        uint32_t random_seed,
                        const RgbEffectPixel *palette, int palette_count) {
    if (!period_ms) period_ms = rgb_builtin_default_period(effect);
    const int count = cols * rows;
    const bool oneshot = effect == RGB_BUILTIN_SUNRISE || effect == RGB_BUILTIN_SUNSET ||
                         effect == RGB_BUILTIN_STAIRS_ON || effect == RGB_BUILTIN_STAIRS_OFF;
    const bool done = oneshot && elapsed_ms >= period_ms;
    const unsigned progress = done ? 255 : (unsigned)((elapsed_ms * 255 / period_ms) % 256);
    if (steps < 1) steps = rows > 1 ? rows : count;
    if (steps > count) steps = count;
    const uint64_t span = (elapsed_ms >= period_ms ? period_ms : elapsed_ms) * (uint64_t)steps;
    const int64_t stair_progress = (int64_t)(span * 255 / period_ms);
    const unsigned phase = (unsigned)((elapsed_ms % period_ms) * 512 / period_ms);
    const uint64_t scaled = elapsed_ms * 16;
    const uint32_t tick = (uint32_t)(scaled / period_ms);
    const unsigned part = (unsigned)((scaled % period_ms) * 255 / period_ms);
    const unsigned wave_time = phase / 2;
    const int max_x = cols - 1, max_y = rows - 1;
    const unsigned max_radius = integer_sqrt((unsigned)(max_x * max_x + max_y * max_y));

    static const RgbEffectPixel default_sun[] = {
        {180, 8, 0}, {255, 35, 0}, {255, 110, 8}, {255, 190, 70}, {255, 235, 190}
    };
    static const RgbEffectPixel default_aurora[] = {
        {0, 220, 105}, {0, 145, 95}, {10, 35, 180},
        {190, 0, 255}, {220, 0, 255}, {110, 0, 185}, {55, 0, 100}
    };
    static const RgbEffectPixel default_aurora_warm[] = {
        {35, 175, 255}, {255, 220, 0}, {255, 150, 0}, {255, 55, 0}, {180, 15, 0}
    };
    static const RgbEffectPixel default_fire[] = {
        {0, 0, 0}, {100, 0, 0}, {230, 28, 0}, {255, 130, 0}, {255, 235, 130}
    };
    static const RgbEffectPixel default_lava[] = {
        {255, 5, 0}, {255, 45, 0}, {255, 170, 0}, {255, 20, 25}, {255, 5, 0}
    };
    static const RgbEffectPixel default_ocean[] = {
        {0, 2, 15}, {0, 24, 80}, {0, 95, 155}, {0, 190, 195}, {180, 255, 245}
    };
    static const RgbEffectPixel default_rainbow[12] = {
        {255, 240, 0}, {255, 175, 0}, {0, 150, 255}, {160, 0, 255},
        {255, 0, 170}, {0, 255, 220}, {160, 255, 0}, {255, 150, 0},
        {0, 205, 255}, {225, 0, 255}, {255, 205, 0}, {0, 255, 160}
    };

    /* Выбор палитры: пользовательская или дефолтная для эффекта.
       Минимум 2 стопа; меньше -- игнорируем и берём дефолт. */
    const RgbEffectPixel *sun = default_sun;
    const RgbEffectPixel *aurora = default_aurora;
    const RgbEffectPixel *aurora_warm = default_aurora_warm;
    const RgbEffectPixel *fire = default_fire;
    const RgbEffectPixel *lava = default_lava;
    const RgbEffectPixel *ocean = default_ocean;
    const RgbEffectPixel *rainbow_pal = default_rainbow;
    int sun_count = 5, aurora_count = 7, aurora_warm_count = 5, fire_count = 5;
    int lava_count = 5, ocean_count = 5, rainbow_count = 12;

    if (palette_count >= 2) {
        sun = palette; sun_count = palette_count;
        aurora = aurora_warm = fire = lava = ocean = palette;
        aurora_count = aurora_warm_count = fire_count = lava_count = ocean_count = palette_count;
        rainbow_pal = palette; rainbow_count = palette_count;
    }

    RgbEffectPixel rainbow_from = {}, rainbow_to = {};
    const int rainbow_width = 80;
    int rainbow_front = 0;
    unsigned rainbow_level = 255;
    if (effect == RGB_BUILTIN_RAINBOW_WAVES) {
        const uint64_t pair_ms = (uint64_t)period_ms * 2;
        const uint64_t pair = elapsed_ms / pair_ms;
        uint64_t position = elapsed_ms % pair_ms;
        int jitter = (int)(rainbow_random(pair, random_seed, 3) % 31) - 15;
        uint64_t duration = ((uint64_t)period_ms * (100 + jitter) + 50) / 100;
        if (duration < 1) duration = 1;
        if (duration >= pair_ms) duration = pair_ms - 1;
        uint64_t cycle = pair * 2;
        if (position >= duration) {
            position -= duration;
            duration = pair_ms - duration;
            ++cycle;
        }
        int hue_shift = rainbow_variation(elapsed_ms, period_ms, random_seed, 4, -10, 10);
        rainbow_from = rainbow_shift_color(rainbow_pal[rainbow_color_index(cycle, random_seed, rainbow_count)], hue_shift);
        rainbow_to = rainbow_shift_color(rainbow_pal[rainbow_color_index(cycle + 1, random_seed, rainbow_count)], hue_shift);
        float time = (float)position / (float)duration;
        float motion = time <= 0.25f ? 0.0f : time >= 0.75f ? 1.0f : (time - 0.25f) * 2.0f;
        float front = motion * (255 + rainbow_width) - rainbow_width / 2.0f;
        if (motion > 0.0f && motion < 1.0f)
            front += sinf(motion * 6.28318530718f) * 65.0f;
        rainbow_front = (int)(front * 256.0f);
        rainbow_level = (unsigned)rainbow_variation(elapsed_ms, period_ms, random_seed, 5, 225, 255);
    }

    for (int i = 0; i < count; ++i) {
        const int x = i % cols;
        const int y = i / cols;
        RgbEffectPixel c = base[i];
        if (effect == RGB_BUILTIN_SUNRISE || effect == RGB_BUILTIN_SUNSET) {
            unsigned p = effect == RGB_BUILTIN_SUNSET ? 255 - progress : progress;
            c = gradient(sun, sun_count, p);
            c.r = (uint8_t)((unsigned)c.r * p / 255);
            c.g = (uint8_t)((unsigned)c.g * p / 255);
            c.b = (uint8_t)((unsigned)c.b * p / 255);
        } else if (effect == RGB_BUILTIN_STAIRS_ON || effect == RGB_BUILTIN_STAIRS_OFF) {
            int step = i * steps / count;
            if (reverse) step = steps - 1 - step;
            int64_t level = stair_progress - step * 255;
            if (level < 0) level = 0;
            if (level > 255) level = 255;
            if (effect == RGB_BUILTIN_STAIRS_OFF) level = 255 - level;
            c.r = (uint8_t)((unsigned)c.r * level / 255);
            c.g = (uint8_t)((unsigned)c.g * level / 255);
            c.b = (uint8_t)((unsigned)c.b * level / 255);
        } else if (effect == RGB_BUILTIN_AURORA || effect == RGB_BUILTIN_AURORA_WARM) {
            unsigned a = triangle(phase + x * 31 + y * 11);
            unsigned b = triangle(phase * 2 + x * 13 + y * 37 + 170);
            if (effect == RGB_BUILTIN_AURORA_WARM)
                c = gradient(aurora_warm, aurora_warm_count, (a * 2 + b) / 3);
            else
                c = gradient(aurora, aurora_count, (a * 2 + b) / 3);
        } else if (effect == RGB_BUILTIN_FIRE) {
            int height = rows > 1 ? y : x;
            int extent = rows > 1 ? rows : cols;
            unsigned a = noise((unsigned)x, (unsigned)y, tick);
            unsigned b = noise((unsigned)x, (unsigned)y, tick + 1);
            unsigned flicker = mix((uint8_t)a, (uint8_t)b, part);
            unsigned heat = (150 + flicker * 105 / 255) * (unsigned)(extent - height) / (unsigned)extent;
            c = gradient(fire, fire_count, heat);
        } else if (effect == RGB_BUILTIN_LAVA) {
            unsigned level = 26 + (unsigned)(255 - sine(wave_time + 64)) * 229 / 510;
            c = scale(gradient(lava, lava_count, wave_time), level);
        } else if (effect == RGB_BUILTIN_WATERFALL) {
            int position = rows > 1 ? y : x;
            int extent = rows > 1 ? rows : cols;
            unsigned distance = extent > 1 ? (unsigned)position * 256 / (unsigned)(extent - 1) : 0;
            unsigned flow = distance - wave_time;
            unsigned value = (unsigned)(sine(flow) + sine(flow * 2 + x * 9 + 35) + 510) / 4;
            c = gradient(ocean, ocean_count, value);
        } else if (effect == RGB_BUILTIN_RIPPLE || effect == RGB_BUILTIN_WAVE_2D) {
            int dx = 2 * x - max_x, dy = 2 * y - max_y;
            unsigned radius = max_radius ? integer_sqrt((unsigned)(dx * dx + dy * dy)) * 255 / max_radius : 0;
            if (effect == RGB_BUILTIN_RIPPLE) {
                unsigned value = (unsigned)(sine(radius * 2 - wave_time) + 255) / 2;
                c = gradient(ocean, ocean_count, value);
            } else {
                unsigned angle = angle8(dx, dy);
                int waves = sine(radius * 2 - wave_time) + sine(angle * 2 + wave_time);
                unsigned level = 64 + (unsigned)(waves + 510) * 191 / 1020;
                c = scale(rainbow(radius + angle / 4 + wave_time), level);
            }
        } else if (effect == RGB_BUILTIN_RAINBOW_WAVES) {
            int diagonal = max_x + max_y ? (x + y) * 255 / (max_x + max_y) : 0;
            int blend = (rainbow_front - diagonal * 256 + rainbow_width * 128) / rainbow_width;
            if (blend < 0) blend = 0;
            if (blend > 255) blend = 255;
            c = scale(rainbow_mixed_color(rainbow_from, rainbow_to, (unsigned)blend), rainbow_level);
        }
        out[i] = c;
    }
    return done;
}
