/* Bitmap font format produced by tools/gen_font.py. */
#pragma once
#include <stdint.h>

typedef struct {
    uint16_t offset;  /* into the font's data: rows of 4-bit alpha, two pixels per byte */
    uint8_t w, h;
    int8_t xoff, yoff; /* glyph position within its cell, from the cell's top left */
    uint8_t advance;   /* cell width */
} glyph_t;

typedef struct {
    uint8_t height;    /* cell height */
    uint8_t first, last;
    const glyph_t *glyphs;
    const uint8_t *data;
} font_t;
