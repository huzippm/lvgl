/**
 * @file lv_gstreamer_encoder.h
 *
 * GStreamer based video encoder for Rockchip MPP
 * Supports both DMA-BUF (zero-copy) and memory buffer input
 */

#ifndef LV_GSTREAMER_ENCODER_H
#define LV_GSTREAMER_ENCODER_H

#ifdef __cplusplus
extern "C" {
#endif

/*********************
 *      INCLUDES
 *********************/
#include "../../lv_conf_internal.h"
#include <stdint.h>
#include <stdbool.h>

/*********************
 *      DEFINES
 *********************/

/* Default encoding parameters */
#define LV_ENCODER_DEFAULT_WIDTH       1920
#define LV_ENCODER_DEFAULT_HEIGHT      1080
#define LV_ENCODER_DEFAULT_FPS         30
#define LV_ENCODER_DEFAULT_BITRATE     4000000    /* 4 Mbps */
#define LV_ENCODER_DEFAULT_GOP         30         /* 1 I-frame per second at 30fps */
#define LV_ENCODER_DEFAULT_JPEG_QUAL   90     /* Quality factor 1-100, lower = smaller file */

/* Input format */
#define LV_ENCODER_FORMAT_NV12         0
#define LV_ENCODER_FORMAT_BGRA         1
#define LV_ENCODER_FORMAT_ARGB         2

/**********************
 *      TYPEDEFS
 **********************/

typedef struct {
    int width;
    int height;
    int fps;
    int bitrate;            /* Target bitrate in bps */
    int gop;                /* Group of pictures: I-frame interval */
    int jpeg_quality;       /* JPEG quality 1-99 */
    char filepath[256];     /* Output file path */
} lv_encoder_config_t;

typedef struct lv_gstreamer_encoder_s lv_gstreamer_encoder_t;

/**********************
 * GLOBAL PROTOTYPES
 **********************/

/**
 * Initialize GStreamer (call once before using encoder)
 */
void lv_gstreamer_encoder_init(void);

/**
 * Create encoder with given configuration
 * @param cfg Encoder configuration
 * @return Encoder handle or NULL on failure
 */
lv_gstreamer_encoder_t * lv_gstreamer_encoder_create(lv_encoder_config_t * cfg);

/**
 * Destroy encoder and free resources
 * @param enc Encoder handle
 */
void lv_gstreamer_encoder_destroy(lv_gstreamer_encoder_t * enc);

/**
 * Start recording
 * @param enc Encoder handle
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_start(lv_gstreamer_encoder_t * enc);

/**
 * Stop recording and finalize file
 * @param enc Encoder handle
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_stop(lv_gstreamer_encoder_t * enc);

/**
 * Check if encoder is recording
 * @param enc Encoder handle
 * @return true if recording
 */
bool lv_gstreamer_encoder_is_recording(lv_gstreamer_encoder_t * enc);

/* ============================================================================
 * DMA-BUF Interface (Zero-copy, preferred for Rockchip)
 * ============================================================================ */

/**
 * Push a DMA-BUF frame for encoding (zero-copy)
 * Use this when you have V4L2 DMA-BUF from camera
 *
 * @param enc Encoder handle
 * @param dmabuf_fd DMA-BUF file descriptor from V4L2 EXPBUF
 * @param width Frame width
 * @param height Frame height
 * @param format LV_ENCODER_FORMAT_NV12 or other
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_push_dmabuf(lv_gstreamer_encoder_t * enc,
                                      int dmabuf_fd,
                                      int width, int height,
                                      int format);

/**
 * Take a photo from DMA-BUF (JPEG, single frame)
 *
 * @param dmabuf_fd DMA-BUF file descriptor
 * @param width Frame width
 * @param height Frame height
 * @param format Input format
 * @param filepath Output JPEG file path
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_photo_dmabuf(int dmabuf_fd,
                                       int width, int height,
                                       int format,
                                       const char * filepath);

/* ============================================================================
 * Memory Buffer Interface (Has copy, more portable)
 * ============================================================================ */

/**
 * Push a memory buffer for encoding
 * Data will be copied into the pipeline
 *
 * @param enc Encoder handle
 * @param data Frame data (NV12 or BGRA buffer)
 * @param width Frame width
 * @param height Frame height
 * @param format LV_ENCODER_FORMAT_NV12, BGRA, or ARGB
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_push_buffer(lv_gstreamer_encoder_t * enc,
                                      const void * data,
                                      int width, int height,
                                      int format);

/**
 * Take a photo from memory buffer (JPEG, single frame)
 *
 * @param data Frame data
 * @param width Frame width
 * @param height Frame height
 * @param format Input format
 * @param filepath Output JPEG file path
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_photo_buffer(const void * data,
                                       int width, int height,
                                       int format,
                                       const char * filepath);

/* ============================================================================
 * Utility Functions
 * ============================================================================ */

/**
 * Get default encoder configuration
 * @param cfg Configuration to fill
 */
void lv_gstreamer_encoder_get_default_config(lv_encoder_config_t * cfg);

/**
 * Set encoder bitrate (can be called during recording)
 * @param enc Encoder handle
 * @param bitrate New bitrate in bps
 */
void lv_gstreamer_encoder_set_bitrate(lv_gstreamer_encoder_t * enc, int bitrate);

/**
 * Get encoded file size
 * @param enc Encoder handle
 * @return File size in bytes
 */
uint64_t lv_gstreamer_encoder_get_file_size(lv_gstreamer_encoder_t * enc);

#ifdef __cplusplus
}
#endif

#endif /* LV_GSTREAMER_ENCODER_H */