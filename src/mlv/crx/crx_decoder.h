#ifndef CRX_DECODER_H
#define CRX_DECODER_H

#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* Decode one CRX sample (Canon CR3 raw codec: tile/plane/subband headers +
 * plane bitstreams) as stored in MLV frames with MLV_VIDEO_CLASS_FLAG_CRX,
 * recorded by mlv_lite on DIGIC 8, into width x height 16-bit Bayer values.
 * Tiles (side by side, equal width) are counted from the sample's headers.
 * cfa_layout: plane-to-Bayer order (0 RGGB, 1 GRBG, 2 GBRG, 3 BGGR);
 * enc_type: 0 plain planes, 3 decorrelated planes.  mlv_lite's own encodes
 * (Canon's reduced-raw setup) use 1 / 0; frames from Canon's full-raw setup
 * (MLV_VIDEO_CLASS_FLAG_CRX_FULL, RAW burst pre-shooting) 0 / 3.
 * levels: wavelet levels, 0 = lossless, 3 = C-RAW; -1 = from the sample's
 * subband headers.  Returns 0 on success. */
int crx_decode_frame(const uint8_t *data, uint32_t size,
                     int width, int height, int bits,
                     int cfa_layout, int enc_type, int levels, uint16_t *out);

/* Decode one CRXV record: a frame of an MLV with MLV_VIDEO_CLASS_FLAG_CRXV
 * (mlv_lite on the EOS R8, raw video on the EOS R).  It holds the same CRX
 * sample cut into pieces, each starting on a 64-byte boundary, and the
 * encoder's CMP1 header, from which plane order, encoding type, wavelet
 * levels and tiles are taken.  Little endian:
 *   +0 "CRXV"  +4 version (1)  +8 number of pieces  +12 CMP1 size
 *   +32 piece sizes (32 bit each)  +192 CMP1, then the pieces
 * width, height and bits must match CMP1.  Returns 0 on success. */
int crx_decode_crxv(const uint8_t *data, uint32_t size,
                    int width, int height, int bits, uint16_t *out);

/* Decode one CRX sample with the CMP1 header that belongs to it, as in a .CRM
 * file (one CMP1 for the whole clip).  bits is what crx_cmp1_bits() gives: the
 * depth of the decoded values, or -1 if CMP1 can't be used. */
int crx_cmp1_bits(const uint8_t *cmp1, uint32_t cmp1_size);
int crx_decode_cmp1(const uint8_t *cmp1, uint32_t cmp1_size,
                    const uint8_t *data, uint32_t size,
                    int width, int height, int bits, uint16_t *out);

/* Wavelet levels from the first bytes of a CRXV record (at least
 * CRXV_PROBE_SIZE): 0 = lossless, 3 = C-RAW, -1 = not a CRXV record */
#define CRXV_PROBE_SIZE 224
int crx_crxv_levels(const uint8_t *data, uint32_t size);

#ifdef __cplusplus
}
#endif

#endif
