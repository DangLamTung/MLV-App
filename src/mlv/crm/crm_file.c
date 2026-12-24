#include "crm_file.h"

#include <stdlib.h>
#include <string.h>

#if defined(_WIN32)
#define crm_seek(f, pos, whence) _fseeki64(f, pos, whence)
#define crm_tell(f) _ftelli64(f)
#else
#define crm_seek(f, pos, whence) fseeko(f, pos, whence)
#define crm_tell(f) ftello(f)
#endif

#define MOOV_MAX (256u << 20)

typedef struct
{
    const uint8_t *data;
    uint64_t size;
} box_t;

static uint32_t be32(const uint8_t *p) { return (uint32_t)p[0] << 24 | p[1] << 16 | p[2] << 8 | p[3]; }
static uint64_t be64(const uint8_t *p) { return (uint64_t)be32(p) << 32 | be32(p + 4); }
static uint32_t le16(const uint8_t *p) { return p[1] << 8 | p[0]; }
static uint32_t le32(const uint8_t *p) { return (uint32_t)p[3] << 24 | p[2] << 16 | p[1] << 8 | p[0]; }

/* The n-th box of a type inside another one; data is NULL if there is none */
static box_t find_box(box_t in, const char *type, int n)
{
    box_t none = { NULL, 0 };
    uint64_t pos = 0;

    while (in.data && in.size - pos >= 8)
    {
        const uint8_t *p = in.data + pos;
        uint64_t size = be32(p), header = 8;
        if (size == 1)
        {
            if (in.size - pos < 16) return none;
            size = be64(p + 8);
            header = 16;
        }
        else if (size == 0) size = in.size - pos;
        if (size < header || size > in.size - pos) return none;

        if (!memcmp(p + 4, type, 4) && n-- == 0)
        {
            box_t box = { p + header, size - header };
            return box;
        }
        pos += size;
    }
    return none;
}

static box_t skip(box_t box, uint64_t n)
{
    box_t none = { NULL, 0 };
    if (!box.data || box.size < n) return none;
    box.data += n;
    box.size -= n;
    return box;
}

/* Exif entry of a little endian TIFF block: type, count and where the value is */
static const uint8_t *exif_value(box_t tiff, uint32_t tag, uint32_t min_size, uint32_t *type, uint32_t *count)
{
    static const uint8_t type_size[] = { 0, 1, 1, 2, 4, 8, 1, 1, 2, 4, 8 };

    if (!tiff.data || tiff.size < 10 || memcmp(tiff.data, "II", 2)) return NULL;
    uint64_t ifd = le32(tiff.data + 4);
    if (ifd > tiff.size - 2) return NULL;
    uint32_t entries = le16(tiff.data + ifd);

    for (uint32_t i = 0; i < entries; i++)
    {
        uint64_t pos = ifd + 2 + 12 * (uint64_t)i;
        if (pos + 12 > tiff.size) return NULL;
        const uint8_t *e = tiff.data + pos;
        if (le16(e) != tag) continue;

        *type = le16(e + 2);
        *count = le32(e + 4);
        if (*type >= sizeof(type_size)) return NULL;
        uint64_t size = (uint64_t)type_size[*type] * *count;
        if (size < min_size) return NULL;
        if (size <= 4) return e + 8;
        uint64_t value = le32(e + 8);
        return value <= tiff.size && size <= tiff.size - value ? tiff.data + value : NULL;
    }
    return NULL;
}

static void exif_string(box_t tiff, uint32_t tag, char *out, uint32_t out_size)
{
    uint32_t type, count;
    const uint8_t *p = exif_value(tiff, tag, 1, &type, &count);
    if (!p || type != 2) return;
    uint32_t n = count < out_size - 1 ? count : out_size - 1;
    memcpy(out, p, n);
    out[n] = 0;
}

static double exif_number(box_t tiff, uint32_t tag)
{
    uint32_t type, count;
    const uint8_t *p = exif_value(tiff, tag, 2, &type, &count);
    if (!p) return 0;
    if (type == 3) return le16(p);
    if (type == 4) return le32(p);
    if (type == 5 && le32(p + 4)) return (double)le32(p) / le32(p + 4);
    return 0;
}

static uint32_t exif_scaled(box_t tiff, uint32_t tag, double scale)
{
    double v = exif_number(tiff, tag) * scale + 0.5;
    return v > 0 && v < 4e9 ? (uint32_t)v : 0;
}

static void read_metadata(box_t moov, crm_file_t *crm)
{
    static const uint8_t canon[16] = { 0x85, 0xc0, 0xb6, 0x87, 0x82, 0x0f, 0x11, 0xe0,
                                       0x81, 0x11, 0xf4, 0xce, 0x46, 0x2b, 0x6a, 0x48 };
    box_t uuid;
    for (int i = 0; (uuid = find_box(moov, "uuid", i)).data; i++)
    {
        if (uuid.size < 16 || memcmp(uuid.data, canon, 16)) continue;

        box_t boxes = skip(uuid, 16);
        box_t cmt1 = find_box(boxes, "CMT1", 0);
        box_t cmt2 = find_box(boxes, "CMT2", 0);
        box_t cmt3 = find_box(boxes, "CMT3", 0);

        exif_string(cmt1, 0x0110, crm->camera, sizeof(crm->camera));
        exif_string(cmt2, 0xA434, crm->lens, sizeof(crm->lens));
        exif_string(cmt2, 0x9003, crm->date, sizeof(crm->date));
        crm->iso = exif_scaled(cmt2, 0x8827, 1);
        crm->shutter_us = exif_scaled(cmt2, 0x829A, 1000000);
        crm->aperture_x100 = exif_scaled(cmt2, 0x829D, 100);
        crm->focal_length = exif_scaled(cmt2, 0x920A, 1);
        crm->model_id = exif_scaled(cmt3, 0x0010, 1);

        /* Magic Lantern's template: named after the R6, with the R5's model id */
        crm->from_ml = !strcmp(crm->camera, "Canon EOS R6") && crm->model_id == 0x80000421;
        return;
    }
}

/* Offsets and sizes of the samples, from stsz, stsc and co64 or stco */
static int read_samples(box_t stbl, uint64_t file_size, crm_file_t *crm)
{
    box_t stsz = find_box(stbl, "stsz", 0);
    box_t stsc = find_box(stbl, "stsc", 0);
    box_t chunks = find_box(stbl, "co64", 0);
    uint32_t width = 8;
    if (!chunks.data)
    {
        chunks = find_box(stbl, "stco", 0);
        width = 4;
    }
    if (!stsz.data || stsz.size < 12 || !stsc.data || stsc.size < 8 || !chunks.data || chunks.size < 8) return -1;

    uint32_t fixed = be32(stsz.data + 4), samples = be32(stsz.data + 8);
    uint32_t runs = be32(stsc.data + 4), chunk_count = be32(chunks.data + 4);
    if (!samples || !runs || samples > MOOV_MAX / 4 ||
        (!fixed && samples > (stsz.size - 12) / 4) ||
        runs > (stsc.size - 8) / 12 || chunk_count > (chunks.size - 8) / width) return -1;

    crm->offset = (uint64_t *)malloc(samples * sizeof(uint64_t));
    crm->size = (uint32_t *)malloc(samples * sizeof(uint32_t));
    if (!crm->offset || !crm->size) return -1;

    uint32_t sample = 0, run = 0;
    for (uint32_t c = 0; c < chunk_count && sample < samples; c++)
    {
        while (run + 1 < runs && be32(stsc.data + 8 + 12 * (run + 1)) <= c + 1) run++;
        uint32_t per_chunk = be32(stsc.data + 8 + 12 * run + 4);
        const uint8_t *p = chunks.data + 8 + (uint64_t)width * c;
        uint64_t pos = width == 8 ? be64(p) : be32(p);

        for (uint32_t i = 0; i < per_chunk && sample < samples; i++, sample++)
        {
            uint32_t size = fixed ? fixed : be32(stsz.data + 12 + 4 * (uint64_t)sample);
            if (pos > file_size || size > file_size - pos)
            {
                crm->frames = sample; /* the file was cut off */
                return sample ? 0 : -1;
            }
            crm->offset[sample] = pos;
            crm->size[sample] = size;
            pos += size;
        }
    }
    crm->frames = sample;
    return sample ? 0 : -1;
}

/* The CRX movie track: size, frame rate, CMP1 and samples */
static int read_track(box_t trak, uint64_t file_size, crm_file_t *crm)
{
    box_t mdia = find_box(trak, "mdia", 0);
    box_t mdhd = find_box(mdia, "mdhd", 0);
    box_t stbl = find_box(find_box(mdia, "minf", 0), "stbl", 0);
    box_t craw = find_box(skip(find_box(stbl, "stsd", 0), 8), "CRAW", 0);
    box_t stts = find_box(stbl, "stts", 0);
    if (!craw.data || craw.size < 82 || !mdhd.data || mdhd.size < 24 || !stts.data || stts.size < 16) return -1;

    /* the boxes in Canon's sample entry follow 4 bytes after the standard fields */
    box_t cmp1 = find_box(skip(craw, 82), "CMP1", 0);
    if (!cmp1.data) cmp1 = find_box(skip(craw, 78), "CMP1", 0);
    if (!cmp1.data || cmp1.size < 32) return -1;

    crm->cmp1_size = cmp1.size < CRM_CMP1_MAX ? (uint32_t)cmp1.size : CRM_CMP1_MAX;
    memcpy(crm->cmp1, cmp1.data, crm->cmp1_size);
    crm->width = be32(cmp1.data + 8);
    crm->height = be32(cmp1.data + 12);

    crm->fps_nom = be32(mdhd.data + (mdhd.data[0] == 1 ? 20 : 12));
    crm->fps_denom = be32(stts.data + 12);
    if (!crm->fps_nom || !crm->fps_denom) return -1;

    return read_samples(stbl, file_size, crm);
}

int crm_is_crm(FILE *file)
{
    uint8_t head[12] = { 0 };
    crm_seek(file, 0, SEEK_SET);
    size_t n = fread(head, sizeof(head), 1, file);
    crm_seek(file, 0, SEEK_SET);
    return n == 1 && !memcmp(head + 4, "ftypcrx ", 8);
}

int crm_read(FILE *file, crm_file_t *crm, char *error, int error_size)
{
    memset(crm, 0, sizeof(*crm));

    crm_seek(file, 0, SEEK_END);
    uint64_t file_size = crm_tell(file), pos = 0;
    box_t moov = { NULL, 0 };
    uint8_t *buffer = NULL;

    while (!buffer && pos + 16 <= file_size)
    {
        uint8_t head[16];
        crm_seek(file, pos, SEEK_SET);
        if (fread(head, sizeof(head), 1, file) != 1) break;
        uint64_t size = be32(head), header = 8;
        if (size == 1)
        {
            size = be64(head + 8);
            header = 16;
        }
        else if (size == 0) size = file_size - pos;
        if (size < header || size > file_size - pos) break;

        if (!memcmp(head + 4, "moov", 4))
        {
            moov.size = size - header;
            if (moov.size > MOOV_MAX || !(buffer = (uint8_t *)malloc(moov.size + 1))) break;
            crm_seek(file, pos + header, SEEK_SET);
            if (fread(buffer, moov.size, 1, file) != 1)
            {
                free(buffer);
                buffer = NULL;
                break;
            }
            moov.data = buffer;
        }
        pos += size;
    }

    if (!buffer)
    {
        snprintf(error, error_size, "The CRM file has no index");
        return -1;
    }

    int ret = -1;
    box_t trak;
    for (int i = 0; ret && (trak = find_box(moov, "trak", i)).data; i++)
    {
        crm_free(crm);
        ret = read_track(trak, file_size, crm);
    }
    if (ret)
    {
        crm_free(crm);
        snprintf(error, error_size, "No RAW video track found in the CRM file");
    }
    else read_metadata(moov, crm);

    free(buffer);
    return ret;
}

void crm_free(crm_file_t *crm)
{
    free(crm->offset);
    free(crm->size);
    crm->offset = NULL;
    crm->size = NULL;
    crm->frames = 0;
}
