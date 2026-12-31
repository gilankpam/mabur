/* The first slice NAL header of an Annex-B access unit. Pure, host-tested. */
#ifndef FIRST_VCL_H
#define FIRST_VCL_H

#include <stddef.h>
#include <stdint.h>

/* Offset of the first VCL NAL's header byte (HEVC type 0..31), or -1. Stops
 * there, so only the parameter sets before it are walked, not the picture. */
static inline long first_vcl_offset(const uint8_t *au, size_t len)
{
	for (size_t i = 0; i + 4 < len; ++i) {
		if (au[i] || au[i + 1] || au[i + 2] != 1)
			continue;
		if (((au[i + 3] >> 1) & 0x3F) < 32)
			return (long)(i + 3);
		i += 3;
	}
	return -1;
}

#endif /* FIRST_VCL_H */
