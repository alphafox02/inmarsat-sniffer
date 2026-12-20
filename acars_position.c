/*
 * Aircraft-reported positions and altitude in ACARS message text
 *
 * Each accepted report type is parsed at its own field position with its
 * own coordinate encoding. Route and flight plan coordinates are waypoints,
 * not the aircraft's position, so free text is never scanned for them.
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#include <ctype.h>
#include <stdlib.h>
#include <string.h>
#include "acars_position.h"

enum coord_units { DEG_MIN, MILLIDEG };

static int ndigits(const char *s)
{
    int n = 0;
    while (isdigit((unsigned char)s[n]))
        n++;
    return n;
}

/* Value of n digits; the caller has checked they are digits. */
static long num(const char *s, int n)
{
    long v = 0;
    for (int i = 0; i < n; i++)
        v = v * 10 + (s[i] - '0');
    return v;
}

static int lbl(const char *label, const char *want)
{
    return label[0] == want[0] && label[1] == want[1];
}

/* [NS]ddddd[EW]dddddd, an optional space before the longitude. DEG_MIN is
 * degrees then minutes and tenths (N43312 = 43 31.2'), MILLIDEG is
 * thousandths of a degree (N43312 = 43.312). */
static int parse_coord(const char *s, enum coord_units u,
                       double *lat, double *lon)
{
    if (*s != 'N' && *s != 'S')
        return 0;
    const char *la = s + 1;
    if (ndigits(la) != 5)
        return 0;
    const char *e = la + 5;
    if (*e == ' ')
        e++;
    if (*e != 'E' && *e != 'W')
        return 0;
    const char *lo = e + 1;
    if (ndigits(lo) != 6)
        return 0;

    long lav = num(la, 5), lov = num(lo, 6);
    double a, b;
    if (u == DEG_MIN) {
        if (lav % 1000 >= 600 || lov % 1000 >= 600)
            return 0;
        a = lav / 1000 + (lav % 1000) / 600.0;
        b = lov / 1000 + (lov % 1000) / 600.0;
    } else {
        a = lav / 1000.0;
        b = lov / 1000.0;
    }
    if (a > 90.0 || b > 180.0)
        return 0;

    *lat = (*s == 'S') ? -a : a;
    *lon = (*e == 'W') ? -b : b;
    return 1;
}

/* H1 text may start with a "- #M1" or "#M1B" header before the type. */
static const char *h1_body(const char *t)
{
    while (*t == ' ' || *t == '-')
        t++;
    if (t[0] == '#' && isalnum((unsigned char)t[1]) &&
        isalnum((unsigned char)t[2])) {
        t += 3;
        if (t[0] == 'B' && strncmp(t + 1, "POS", 3) == 0)
            t++;
    }
    return t;
}

/* 44: [00]TYPE0n,coords,... for POS, ETA, OFF, ON and IN events. */
static int label44(const char *t, double *lat, double *lon)
{
    static const char *const types[] = { "POS", "ETA", "OFF", "ON", "IN" };
    if (t[0] == '0' && t[1] == '0')
        t += 2;
    for (size_t i = 0; i < sizeof(types) / sizeof(types[0]); i++) {
        size_t n = strlen(types[i]);
        if (strncmp(t, types[i], n) == 0 && t[n] == '0' &&
            t[n + 1] >= '1' && t[n + 1] <= '3' && t[n + 2] == ',')
            return parse_coord(t + n + 3, DEG_MIN, lat, lon);
    }
    return 0;
}

/* 15: FST01 + departure + arrival ICAO, then [NS]dddddd[EW]ddddddd in
 * ten-thousandths of a degree. */
static int label15(const char *t, double *lat, double *lon)
{
    if (strncmp(t, "FST01", 5) != 0 || strlen(t) < 13)
        return 0;
    const char *s = t + 13;
    if ((*s != 'N' && *s != 'S') || ndigits(s + 1) != 6)
        return 0;
    const char *e = s + 7;
    if ((*e != 'E' && *e != 'W') || ndigits(e + 1) < 7)
        return 0;
    double a = num(s + 1, 6) / 10000.0;
    double b = num(e + 1, 7) / 10000.0;
    if (a > 90.0 || b > 180.0)
        return 0;
    *lat = (*s == 'S') ? -a : a;
    *lon = (*e == 'W') ? -b : b;
    return 1;
}

/* LAT N 33.917/LON W 77.988 */
static int tagged(const char *t, double *lat, double *lon)
{
    const char *p = strstr(t, "LAT ");
    if (!p)
        return 0;
    p += 4;
    char ns = *p++;
    if (ns != 'N' && ns != 'S')
        return 0;
    while (*p == ' ')
        p++;
    char *end;
    double a = strtod(p, &end);
    if (end == p || strncmp(end, "/LON ", 5) != 0)
        return 0;
    p = end + 5;
    char ew = *p++;
    if (ew != 'E' && ew != 'W')
        return 0;
    while (*p == ' ')
        p++;
    double b = strtod(p, &end);
    if (end == p || a < 0 || a > 90.0 || b < 0 || b > 180.0)
        return 0;
    *lat = (ns == 'S') ? -a : a;
    *lon = (ew == 'W') ? -b : b;
    return 1;
}

int acars_extract_text_position(const char *label, const char *text,
                                double *lat, double *lon)
{
    if (!label || !label[0] || !label[1] || !text || !text[0])
        return 0;

    if (lbl(label, "H1")) {
        const char *b = h1_body(text);
        if (strncmp(b, "POS", 3) == 0 && parse_coord(b + 3, DEG_MIN, lat, lon))
            return 1;
    } else if (lbl(label, "20")) {
        if (strncmp(text, "POS", 3) == 0 &&
            parse_coord(text + 3, MILLIDEG, lat, lon))
            return 1;
    } else if (lbl(label, "44")) {
        if (label44(text, lat, lon))
            return 1;
    } else if (lbl(label, "15")) {
        if (label15(text, lat, lon))
            return 1;
    }
    /* Tagged decimal degrees, only on labels that carry position reports */
    if (lbl(label, "H1") || lbl(label, "20") || lbl(label, "44") ||
        lbl(label, "4J") || lbl(label, "15") || lbl(label, "SA"))
        return tagged(text, lat, lon);
    return 0;
}

/*
 * Altitude extraction. Tried formats, in order:
 *  1. FLnnn        e.g., "FL350" -> 35000 ft
 *  2. nnnF         e.g., "TUPAC289F" at end-of-token -> FL289 -> 28900 ft
 *                  (MDPOS trailing flight level — must be followed by a
 *                   delimiter or EOL and preceded by a non-digit to avoid
 *                   matching parts of lat/lon coordinates)
 *  3. ALT nnnnn    e.g., "ALT 35000"
 *  4. nnnnnFT      e.g., "35000FT"
 * Returns 1 on match, fills *alt_ft in feet.
 */
static int is_digit(char c) { return c >= '0' && c <= '9'; }

int acars_extract_text_altitude(const char *text, int *alt_ft)
{
    if (!text || !text[0] || !alt_ft) return 0;

    /* Format 1: FLnnn */
    for (const char *p = strstr(text, "FL"); p; p = strstr(p + 2, "FL")) {
        const char *q = p + 2;
        if (is_digit(q[0]) && is_digit(q[1]) && is_digit(q[2]) && !is_digit(q[3])) {
            int fl = (q[0]-'0')*100 + (q[1]-'0')*10 + (q[2]-'0');
            if (fl > 0 && fl < 600) { *alt_ft = fl * 100; return 1; }
        }
    }

    /* Format 2: nnnF (flight level + F suffix at word boundary) */
    for (const char *s = text; s[0] && s[1] && s[2] && s[3]; s++) {
        if (is_digit(s[0]) && is_digit(s[1]) && is_digit(s[2]) && s[3] == 'F') {
            /* Require non-digit before (avoid mid-coordinate matches like
             * "000W060" where the 000 lives inside a lat/lon) */
            if (s != text && is_digit(s[-1])) continue;
            /* Require delimiter or end-of-string after the F */
            char after = s[4];
            if (after != '\0' && after != '.' && after != ',' &&
                after != ' '  && after != '\r' && after != '\n' &&
                after != '/') continue;
            int fl = (s[0]-'0')*100 + (s[1]-'0')*10 + (s[2]-'0');
            if (fl > 0 && fl < 600) { *alt_ft = fl * 100; return 1; }
        }
    }

    /* Format 3: ALT <digits> */
    const char *p = strstr(text, "ALT");
    if (p) {
        p += 3;
        while (*p == ' ' || *p == '\t') p++;
        if (is_digit(*p)) {
            char *end;
            long v = strtol(p, &end, 10);
            if (end != p && v > 0 && v < 60000) { *alt_ft = (int)v; return 1; }
        }
    }

    /* Format 4: nnnnnFT (5-digit feet with FT suffix) */
    for (const char *s = text; s[0] && s[1] && s[2] && s[3] && s[4] && s[5]; s++) {
        if (is_digit(s[0]) && is_digit(s[1]) && is_digit(s[2]) &&
            is_digit(s[3]) && is_digit(s[4]) &&
            s[5] == 'F' && s[6] == 'T') {
            if (s != text && is_digit(s[-1])) continue;
            int v = (s[0]-'0')*10000 + (s[1]-'0')*1000 + (s[2]-'0')*100 +
                    (s[3]-'0')*10   + (s[4]-'0');
            if (v > 0 && v < 60000) { *alt_ft = v; return 1; }
        }
    }

    return 0;
}
