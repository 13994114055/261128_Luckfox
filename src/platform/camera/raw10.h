#ifndef LUCKFOX_RAW10_H
#define LUCKFOX_RAW10_H
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif
/* CIF DDR packs consecutive little-endian 10-bit samples, not MIPI wire RAW10.
 * The SC3336 sensor pad is BGGR even though CIF negotiates the RG10 fourcc.
 * Conversion uses one colour sample per 2x2 Bayer cell and full-range NV12. */
void raw10_init(void);
void raw10_unpack4(const uint8_t p[5], uint8_t samples[4]);
int raw10_to_nv12(const uint8_t *raw, size_t bytes, unsigned stride,
                  unsigned width, unsigned height, uint8_t *nv12);

#ifdef __cplusplus
}
#endif

#endif
