/**
  ******************************************************************************
  * @file    font7x10.h
  * @brief   Bitmap font 7x10: descriptor type and the exported glyph table.
  ******************************************************************************
  */
#ifndef FONT7X10_H
#define FONT7X10_H

#include <stdint.h>

/* Glyph table: 95 printable ASCII characters (codes 32..126), each glyph
 * occupies FONT7X10_HEIGHT uint16 words, bit 15 = leftmost column. */
#define FONT7X10_WIDTH   7u
#define FONT7X10_HEIGHT  10u
#define FONT7X10_FIRST   32u   /* first character code in the table        */
#define FONT7X10_COUNT   96u   /* number of glyphs (32..127)               */

extern const uint16_t Font7x10[];

#endif /* FONT7X10_H */
