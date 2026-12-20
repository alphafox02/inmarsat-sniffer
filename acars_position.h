/*
 * Aircraft-reported positions and altitude in ACARS message text
 *
 * Copyright (c) 2026 CEMAXECUTER LLC
 * SPDX-License-Identifier: GPL-3.0-or-later
 */
#ifndef ACARS_POSITION_H
#define ACARS_POSITION_H

/*
 * Position from an ACARS position report, by label and message type:
 *   H1  POS     degrees and minutes (N43312 = 43 31.2')
 *   20  POS     thousandths of a degree
 *   44  POS/ETA/OFF/ON/IN 01-03 event reports, degrees and minutes
 *   15  FST01   decimal degrees
 *   H1/20/44/4J/15/SA  LAT N dd.ddd/LON W ddd.ddd
 * Anything else has no position. Returns 1 and sets lat/lon
 * (south/west negative), else 0.
 */
int acars_extract_text_position(const char *label, const char *text,
                                double *lat, double *lon);

/*
 * Altitude from ACARS text: FLnnn, nnnF (MDPOS trailing flight level),
 * ALT nnnnn, nnnnnFT. Returns 1 and sets *alt_ft, else 0.
 */
int acars_extract_text_altitude(const char *text, int *alt_ft);

#endif
