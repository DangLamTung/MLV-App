#ifndef CRM_FILE_H
#define CRM_FILE_H

#include <stdint.h>
#include <stdio.h>

/* Canon .CRM (Cinema RAW Light) files as Magic Lantern writes them on the
 * EOS R8 and EOS R6: an MP4 style file whose first track holds one CRX sample
 * per frame, with one CMP1 header for the whole clip.  Only the parts that
 * are needed to play the picture are read, sound is not. */

#define CRM_CMP1_MAX 256

typedef struct
{
    uint32_t frames;
    uint64_t *offset;           /* position of each frame's CRX sample */
    uint32_t *size;
    uint8_t cmp1[CRM_CMP1_MAX]; /* content of the CMP1 box */
    uint32_t cmp1_size;
    uint32_t width, height;
    uint32_t fps_nom, fps_denom;

    /* from the Exif boxes, 0 or empty if missing */
    char camera[32];
    char lens[32];
    char date[20];              /* "2026:12:24 13:38:51" */
    uint32_t model_id;
    uint32_t iso;
    uint32_t shutter_us;
    uint32_t aperture_x100;
    uint32_t focal_length;
    int from_ml;                /* the header is Magic Lantern's */
} crm_file_t;

/* 1 if the file starts with Canon's CRM file type */
int crm_is_crm(FILE *file);

/* Returns 0 on success, else error says what is wrong. Free with crm_free(). */
int crm_read(FILE *file, crm_file_t *crm, char *error, int error_size);
void crm_free(crm_file_t *crm);

#endif
