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

/* Encoder mode flags */
#define LV_ENCODER_MODE_BUFFER         0    /* Memory buffer mode (has copy) */
#define LV_ENCODER_MODE_DMABUF         1    /* DMA-BUF mode (zero-copy) */

/* DMA-BUF transfer mode - controls how DMA-BUF is handled internally */
typedef enum {
    LV_ENCODER_TRANSFER_ZERO_COPY = 0,   /* True zero-copy: DMA-BUF fd directly to MPP */
    LV_ENCODER_TRANSFER_MMAP      = 1,   /* mmap DMA-BUF + memory copy (safer, avoids sync issues) */
} lv_encoder_transfer_mode_t;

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
 * Unified Interface (Recommended - Mode Switchable)
 * ============================================================================ */

/**
 * Unified photo capture interface
 * Supports both DMA-BUF and memory buffer input with transfer mode control
 *
 * @param input Input data - either dmabuf_fd (int*) or memory pointer (void*)
 * @param width Frame width
 * @param height Frame height
 * @param format Input format (LV_ENCODER_FORMAT_NV12, BGRA, etc.)
 * @param filepath Output JPEG file path
 * @param mode Transfer mode: ZERO_COPY for true zero-copy, MMAP for safer mmap+copy
 * @return 0 on success, negative on error
 *
 * Usage:
 *   // DMA-BUF zero-copy (may have sync issues on some platforms)
 *   lv_gstreamer_encoder_photo(&dmabuf_fd, w, h, LV_ENCODER_FORMAT_NV12, path, LV_ENCODER_TRANSFER_ZERO_COPY);
 *
 *   // DMA-BUF with mmap (safer, recommended for now)
 *   lv_gstreamer_encoder_photo(&dmabuf_fd, w, h, LV_ENCODER_FORMAT_NV12, path, LV_ENCODER_TRANSFER_MMAP);
 *
 *   // Memory buffer (direct copy)
 *   lv_gstreamer_encoder_photo(data_ptr, w, h, LV_ENCODER_FORMAT_NV12, path, LV_ENCODER_TRANSFER_MMAP);
 */
int lv_gstreamer_encoder_photo(const void * input,
                                int width, int height,
                                int format,
                                const char * filepath,
                                lv_encoder_transfer_mode_t mode);

/**
 * Extended encoder start with transfer mode control
 * Creates appropriate pipeline based on transfer mode
 *
 * @param enc Encoder handle
 * @param mode Transfer mode for DMA-BUF handling
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_start_ex(lv_gstreamer_encoder_t * enc,
                                   lv_encoder_transfer_mode_t mode);

/**
 * Extended frame push with transfer mode control and timestamp
 * Handles DMA-BUF fd according to transfer mode setting
 * Uses V4L2 timestamp for accurate PTS calculation
 *
 * @param enc Encoder handle (must be started with start_ex)
 * @param input Input data - either dmabuf_fd pointer or memory pointer
 * @param width Frame width
 * @param height Frame height
 * @param format Input format
 * @param timestamp_us Frame timestamp in microseconds (from V4L2 buf.timestamp)
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_push_frame_ex(lv_gstreamer_encoder_t * enc,
                                        const void * input,
                                        int width, int height,
                                        int format,
                                        uint64_t timestamp_us);

/* ============================================================================
 * Legacy Interface (Backward Compatibility)
 * ============================================================================ */

/**
 * Take a photo from DMA-BUF (JPEG, single frame)
 * NOTE: This uses ZERO_COPY mode internally. For safer operation,
 * use lv_gstreamer_encoder_photo() with LV_ENCODER_TRANSFER_MMAP mode.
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

/**
 * Push a DMA-BUF frame for encoding (zero-copy)
 * NOTE: Legacy interface. Use push_frame_ex() for mode control.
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
 * Push a memory buffer for encoding
 * NOTE: Legacy interface. Use push_frame_ex() for unified interface.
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
 * Start recording with DMA-BUF pipeline (zero-copy)
 * Creates NV12 direct pipeline: appsrc(NV12) -> mpph264enc -> h264parse -> mp4mux -> filesink
 *
 * @param enc Encoder handle
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_start_dmabuf(lv_gstreamer_encoder_t * enc);

/**
 * Start recording with memory buffer pipeline (has copy)
 * Creates pipeline: appsrc(BGRA) -> videoconvert -> capsfilter(NV12) -> mpph264enc
 *
 * @param enc Encoder handle
 * @return 0 on success, negative on error
 */
int lv_gstreamer_encoder_start_buffer(lv_gstreamer_encoder_t * enc);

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

/**
 * Check if encoder is using DMA-BUF mode
 * @param enc Encoder handle
 * @return true if DMA-BUF mode, false if buffer mode
 */
bool lv_gstreamer_encoder_is_dmabuf_mode(lv_gstreamer_encoder_t * enc);

#ifdef __cplusplus
}
#endif

#endif /* LV_GSTREAMER_ENCODER_H */