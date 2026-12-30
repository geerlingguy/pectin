#pragma once
#include <stdbool.h>
#include <stdint.h>

// When macOS may give a film a layer of its own. The display controller cannot show every film, and macOS does not ask:
// a setting of QuartzCore lets all of them through, or none that names its colors (rv_films_on_their_own_layer).
// It stays off until the GPU has drawn a film that the display can show, and goes off again for any other.
// Before each picture macOS reads it anew.
//
// A film that starts in full screen, straight after one that could be shown, is not drawn by the GPU first. There the
// driver has to refuse a picture and says so (tint.h).

typedef struct {
    uint32_t code, width, height;   // the IOSurface's pixel format and size. No film if code is 0
    bool colors;                    // the driver's film::Colors takes its color tags
} PectinFilm;

typedef struct {
    PectinFilm refused;     // the display would not take it, for a reason that only the driver knows
    uint64_t unsuitable;    // when a film was last drawn that has to stay on the GPU, in ns
    bool on;
} PectinFilms;

// Every YCbCr format, as in the driver's film::format(): "420", "422" or "444" with a letter before or after it, and
// the packed ones "2vuy", "yuvs", "yuvf", "v210" and "v216" in either case.
static inline bool pectin_film_code(uint32_t code) {
    const uint32_t digits[] = {0x343230u, 0x343232u, 0x343434u};
    const uint32_t packed[] = {0x32767579u, 0x79757673u, 0x79757666u, 0x76323130u, 0x76323136u};
    for (unsigned i = 0; i < 3; ++i)
        if ((code & 0xffffffu) == digits[i] || code >> 8 == digits[i]) return true;
    for (unsigned i = 0; i < 5; ++i)
        if ((code | 0x20202020u) == packed[i]) return true;
    return false;
}

static inline bool pectin_same_film(PectinFilm a, PectinFilm b) {
    return a.code == b.code && a.width == b.width && a.height == b.height && a.colors == b.colors;
}

// As the driver's film::format() and film::Picture::fits(), without the size on the screen.
static inline bool pectin_film_fits(PectinFilm f) {
    return (f.code == 0x78343230u /* x420 */ || f.code == 0x34323076u /* 420v */ || f.code == 0x34323066u /* 420f */) &&
           f.colors && f.width >= 16 && f.height >= 16 && f.width <= 3840 && f.height <= 2176 && !((f.width | f.height) & 1);
}

// The GPU draws a picture of this film. `hdr`: a display shows HDR. The setting counts for all films and displays, so
// one that has to stay on the GPU keeps the others there, until it has not been drawn for a second.
static inline bool pectin_film_drawn(PectinFilms *s, PectinFilm film, bool hdr, uint64_t now) {
    if (hdr || !pectin_film_fits(film) || pectin_same_film(film, s->refused)) {
        if (hdr) s->refused.code = 0;   // that may have been the reason
        s->unsuitable = now;
        s->on = false;
    } else if (now - s->unsuitable >= 1000000000u) {
        s->refused.code = 0;
        s->on = true;
    }
    return s->on;
}

// The driver could not show a picture of this film.
static inline void pectin_film_refused(PectinFilms *s, PectinFilm film, uint64_t now) {
    s->refused = film;
    s->unsuitable = now;
    s->on = false;
}
