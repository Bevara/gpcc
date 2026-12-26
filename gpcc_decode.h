/*
 *  Point clouds of MPEG G-PCC (ISO/IEC 23090-9) as PLY files. Only this file
 *  sees both the decoder and the rest: no GPAC here, no C++ outside.
 *
 *  This file is part of the Bevara filters, LGPL-2.1-or-later.
 */
#ifndef GPCC_DECODE_H
#define GPCC_DECODE_H

#include <stddef.h>

#ifdef __cplusplus
extern "C" {
#endif

typedef struct
{
	unsigned char *ply;     /* to be freed by gpcc_free() */
	size_t size;
	size_t points;
	int colours, reflectance;
	char message[160];      /* why it failed */
} GpccCloud;

#define GPCC_OK          0
#define GPCC_ERR_MEMORY -1
#define GPCC_ERR_DATA   -2
#define GPCC_ERR_EMPTY  -3

/* Is this a sequence of G-PCC units (annex B: type, length, unit)? */
int gpcc_probe(const unsigned char *data, size_t size);

/* The cloud of a file, the first one of a sequence. */
int gpcc_decode(const unsigned char *data, size_t size, GpccCloud *out);
void gpcc_free(GpccCloud *c);

#ifdef __cplusplus
}
#endif
#endif
