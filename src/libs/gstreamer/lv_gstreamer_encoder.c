/**
 * @file lv_gstreamer_encoder.c
 *
 * GStreamer based video encoder for Rockchip MPP
 */

/*********************
 *      INCLUDES
 *********************/

#include "lv_gstreamer_encoder.h"

#if LV_USE_GSTREAMER

#include <gst/gst.h>
#include <gst/app/gstappsrc.h>
#include <gst/video/video.h>
#include <gst/allocators/gstdmabuf.h>
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <pthread.h>
#include <sys/mman.h>
#include <sys/ioctl.h>
#include <errno.h>
#include <linux/dma-buf.h>  /* For DMA_BUF_IOCTL_SYNC */
#include <time.h>          /* For clock_gettime fallback */

/* Simple logging macros for debug */
#define ENC_LOG(fmt, ...) g_print("[encoder] " fmt "\n", ##__VA_ARGS__)
#define ENC_ERR(fmt, ...) g_printerr("[encoder ERROR] " fmt "\n", ##__VA_ARGS__)

/*********************
 *      DEFINES
 *********************/

#define TAG "gst_encoder"

/**********************
 *      TYPEDEFS
 **********************/

struct lv_gstreamer_encoder_s {
    /* Pipeline elements */
    GstElement * pipeline;
    GstElement * src;           /* appsrc or v4l2src for dmabuf */
    GstElement * enc;           /* mpph264enc or mppjpegenc */
    GstElement * parse;
    GstElement * mux;
    GstElement * sink;

    /* DMA-BUF allocator for zero-copy */
    GstAllocator * dmabuf_allocator;

    /* Configuration */
    lv_encoder_config_t config;

    /* State - protected by mutex */
    pthread_mutex_t mutex;
    bool is_recording;
    bool use_dmabuf;
    lv_encoder_transfer_mode_t transfer_mode;  /* DMA-BUF handling mode */
    uint64_t frame_count;

    /* PTS calculation - V4L2 timestamp with system clock fallback */
    uint64_t start_pts;          /**< First frame timestamp (V4L2) */
    uint64_t last_timestamp_us;  /**< Last frame V4L2 timestamp (for detecting stale timestamps) */
    uint64_t start_system_ns;    /**< System clock start time (CLOCK_MONOTONIC, nanoseconds) */
    uint64_t last_system_ns;     /**< Last frame system clock time (for measuring actual fps) */
    uint64_t pts_accumulator_ns; /**< Accumulated PTS for smooth monotonic increase */
    bool use_system_clock;       /**< True if using system clock instead of V4L2 timestamp */
    int timestamp_stale_count;   /**< Count of frames with identical V4L2 timestamps */

    /* For DMA-BUF mode */
    int current_dmabuf_fd;

    /* For buffer mode */
    GstSample * last_sample;
};

/**********************
 *  STATIC PROTOTYPES
 **********************/

static GstElement * create_h264_pipeline(lv_gstreamer_encoder_t * enc, bool use_dmabuf);
static GstElement * create_dmabuf_h264_pipeline(lv_gstreamer_encoder_t * enc);
static int init_dmabuf_allocator(lv_gstreamer_encoder_t * enc);

/**********************
 *  GLOBAL FUNCTIONS
 **********************/

void lv_gstreamer_encoder_init(void)
{
    static bool initialized = false;
    if(!initialized) {
        /* Enable RGA acceleration for videoconvert - MUST be set before gst_init() */
        setenv("GST_VIDEO_CONVERT_USE_RGA", "1", 1);

        /* Check if GStreamer is already initialized */
        if(!gst_is_initialized()) {
            gst_init(NULL, NULL);
        }
        initialized = true;
    }
}

void lv_gstreamer_encoder_get_default_config(lv_encoder_config_t * cfg)
{
    if(!cfg) return;

    cfg->width = LV_ENCODER_DEFAULT_WIDTH;
    cfg->height = LV_ENCODER_DEFAULT_HEIGHT;
    cfg->fps = LV_ENCODER_DEFAULT_FPS;
    cfg->bitrate = LV_ENCODER_DEFAULT_BITRATE;
    cfg->gop = LV_ENCODER_DEFAULT_GOP;
    cfg->jpeg_quality = LV_ENCODER_DEFAULT_JPEG_QUAL;
    cfg->filepath[0] = '\0';
}

lv_gstreamer_encoder_t * lv_gstreamer_encoder_create(lv_encoder_config_t * cfg)
{
    lv_gstreamer_encoder_t * enc;

    lv_gstreamer_encoder_init();

    enc = calloc(1, sizeof(lv_gstreamer_encoder_t));
    if(!enc) {
        return NULL;
    }

    /* Initialize mutex */
    pthread_mutex_init(&enc->mutex, NULL);

    if(cfg) {
        memcpy(&enc->config, cfg, sizeof(lv_encoder_config_t));
    } else {
        lv_gstreamer_encoder_get_default_config(&enc->config);
    }

    enc->is_recording = false;
    enc->use_dmabuf = false;
    enc->frame_count = 0;
    enc->dmabuf_allocator = NULL;

    return enc;
}

void lv_gstreamer_encoder_destroy(lv_gstreamer_encoder_t * enc)
{
    if(!enc) return;

    pthread_mutex_lock(&enc->mutex);
    if(enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        lv_gstreamer_encoder_stop(enc);
        pthread_mutex_lock(&enc->mutex);
    }

    if(enc->pipeline) {
        gst_element_set_state(enc->pipeline, GST_STATE_NULL);
        gst_object_unref(enc->pipeline);
    }

    if(enc->dmabuf_allocator) {
        gst_object_unref(enc->dmabuf_allocator);
        enc->dmabuf_allocator = NULL;
    }

    pthread_mutex_unlock(&enc->mutex);
    pthread_mutex_destroy(&enc->mutex);
    free(enc);
}

int lv_gstreamer_encoder_start(lv_gstreamer_encoder_t * enc)
{
    /* Default to buffer mode for backward compatibility */
    return lv_gstreamer_encoder_start_buffer(enc);
}

int lv_gstreamer_encoder_start_buffer(lv_gstreamer_encoder_t * enc)
{
    if(!enc) return -1;

    pthread_mutex_lock(&enc->mutex);

    if(enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    /* Create pipeline for H.264 recording (buffer mode with videoconvert) */
    enc->pipeline = create_h264_pipeline(enc, false);
    if(!enc->pipeline) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    GstStateChangeReturn ret = gst_element_set_state(enc->pipeline, GST_STATE_PLAYING);
    if(ret == GST_STATE_CHANGE_FAILURE) {
        gst_object_unref(enc->pipeline);
        enc->pipeline = NULL;
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    enc->is_recording = true;
    enc->use_dmabuf = false;
    enc->frame_count = 0;
    enc->start_pts = 0;  /* Will be set from first frame's V4L2 timestamp */

    pthread_mutex_unlock(&enc->mutex);
    return 0;
}

int lv_gstreamer_encoder_start_dmabuf(lv_gstreamer_encoder_t * enc)
{
    if(!enc) return -1;

    pthread_mutex_lock(&enc->mutex);

    if(enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    /* Initialize DMA-BUF allocator */
    if(init_dmabuf_allocator(enc) < 0) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    /* Create DMA-BUF pipeline (NV12 direct to mpph264enc) */
    enc->pipeline = create_dmabuf_h264_pipeline(enc);
    if(!enc->pipeline) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    GstStateChangeReturn ret = gst_element_set_state(enc->pipeline, GST_STATE_PLAYING);
    if(ret == GST_STATE_CHANGE_FAILURE) {
        gst_object_unref(enc->pipeline);
        enc->pipeline = NULL;
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    enc->is_recording = true;
    enc->use_dmabuf = true;
    enc->frame_count = 0;
    enc->start_pts = 0;  /* Will be set from first frame's V4L2 timestamp */

    pthread_mutex_unlock(&enc->mutex);
    return 0;
}

int lv_gstreamer_encoder_stop(lv_gstreamer_encoder_t * enc)
{
    if(!enc) return -1;

    pthread_mutex_lock(&enc->mutex);

    if(!enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    enc->is_recording = false;
    GstElement * src = enc->src;
    GstElement * pipeline = enc->pipeline;

    pthread_mutex_unlock(&enc->mutex);

    /* Send EOS to finalize the file */
    if(src && GST_IS_APP_SRC(src)) {
        gst_app_src_end_of_stream(GST_APP_SRC(src));
    }

    /* Wait for EOS to be processed */
    if(pipeline) {
        GstBus * bus = gst_pipeline_get_bus(GST_PIPELINE(pipeline));
        GstMessage * msg = gst_bus_timed_pop_filtered(bus,
            5 * GST_SECOND,
            GST_MESSAGE_EOS | GST_MESSAGE_ERROR);

        if(msg) {
            if(GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
                GError * err = NULL;
                gchar * debug = NULL;
                gst_message_parse_error(msg, &err, &debug);
                ENC_ERR("pipeline error: %s", err ? err->message : "unknown");
                if(err) g_error_free(err);
                if(debug) g_free(debug);
            }
            gst_message_unref(msg);
        } else {
            ENC_ERR("EOS timeout - file may be incomplete");
        }

        gst_object_unref(bus);
        gst_element_set_state(pipeline, GST_STATE_NULL);
    }

    pthread_mutex_lock(&enc->mutex);
    if(enc->pipeline) {
        gst_object_unref(enc->pipeline);
        enc->pipeline = NULL;
    }
    enc->src = NULL;
    pthread_mutex_unlock(&enc->mutex);

    return 0;
}

bool lv_gstreamer_encoder_is_recording(lv_gstreamer_encoder_t * enc)
{
    return enc ? enc->is_recording : false;
}

int lv_gstreamer_encoder_push_dmabuf(lv_gstreamer_encoder_t * enc,
                                      int dmabuf_fd,
                                      int width, int height,
                                      int format)
{
    if(!enc) {
        ENC_ERR("push_dmabuf: enc is NULL");
        return -1;
    }

    pthread_mutex_lock(&enc->mutex);

    if(!enc->is_recording || !enc->use_dmabuf) {
        pthread_mutex_unlock(&enc->mutex);
        ENC_ERR("push_dmabuf: not in DMA-BUF recording mode");
        return -1;
    }

    if(!enc->src || !enc->dmabuf_allocator) {
        pthread_mutex_unlock(&enc->mutex);
        ENC_ERR("push_dmabuf: src or allocator not initialized");
        return -1;
    }

    /* Calculate buffer size based on format */
    gsize size;
    if(format == LV_ENCODER_FORMAT_NV12) {
        size = width * height * 3 / 2;
    } else {
        /* BGRA/ARGB */
        size = width * height * 4;
    }

    /* Create GstMemory from DMA-BUF fd using allocator */
    GstMemory * mem = gst_dmabuf_allocator_alloc(enc->dmabuf_allocator,
                                                   dmabuf_fd,
                                                   size);
    if(!mem) {
        pthread_mutex_unlock(&enc->mutex);
        ENC_ERR("push_dmabuf: failed to allocate GstMemory from fd=%d", dmabuf_fd);
        return -1;
    }

    /* Set DONT_CLOSE flag - fd is owned by V4L2, not GStreamer
     * This is critical: camera will requeue the buffer via VIDIOC_QBUF
     * and we must not close the fd */
    GST_MINI_OBJECT_FLAGS(mem) |= GST_FD_MEMORY_FLAG_DONT_CLOSE;

    /* Create GstBuffer wrapping the GstMemory */
    GstBuffer * buffer = gst_buffer_new();
    gst_buffer_append_memory(buffer, mem);

    /* Set timestamp based on frame count */
    GST_BUFFER_PTS(buffer) = gst_util_uint64_scale(enc->frame_count,
                                                    GST_SECOND,
                                                    enc->config.fps);
    GST_BUFFER_DTS(buffer) = GST_BUFFER_PTS(buffer);

    /* Increment frame count */
    enc->frame_count++;
    GstElement * src = enc->src;

    pthread_mutex_unlock(&enc->mutex);

    /* Push buffer to appsrc (outside mutex to avoid blocking) */
    GstFlowReturn ret = gst_app_src_push_buffer(GST_APP_SRC(src), buffer);
    if(ret != GST_FLOW_OK) {
        ENC_ERR("push_dmabuf: push failed, ret=%d", ret);
        return -1;
    }

    return 0;
}

int lv_gstreamer_encoder_push_buffer(lv_gstreamer_encoder_t * enc,
                                      const void * data,
                                      int width, int height,
                                      int format)
{
    if(!enc || !data) {
        return -1;
    }

    pthread_mutex_lock(&enc->mutex);

    if(!enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    if(!enc->src || !GST_IS_APP_SRC(enc->src)) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    GstBuffer * buffer;
    GstMapInfo map;
    GstFlowReturn ret;
    gsize size;

    /* Calculate buffer size */
    if(format == LV_ENCODER_FORMAT_NV12) {
        size = width * height * 3 / 2;
    } else {
        /* BGRA/ARGB */
        size = width * height * 4;
    }

    /* Create a new buffer */
    buffer = gst_buffer_new_allocate(NULL, size, NULL);
    if(!buffer) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    /* Copy data */
    gst_buffer_map(buffer, &map, GST_MAP_WRITE);
    memcpy(map.data, data, size);
    gst_buffer_unmap(buffer, &map);

    /* Set timestamp */
    GST_BUFFER_PTS(buffer) = gst_util_uint64_scale(enc->frame_count,
                                                    GST_SECOND,
                                                    enc->config.fps);
    GST_BUFFER_DTS(buffer) = GST_BUFFER_PTS(buffer);

    /* Push buffer - keep mutex locked for minimal time */
    GstElement * src = enc->src;
    enc->frame_count++;

    pthread_mutex_unlock(&enc->mutex);

    ret = gst_app_src_push_buffer(GST_APP_SRC(src), buffer);
    if(ret != GST_FLOW_OK) {
        return -1;
    }

    return 0;
}

int lv_gstreamer_encoder_photo_dmabuf(int dmabuf_fd,
                                       int width, int height,
                                       int format,
                                       const char * filepath)
{
    if(dmabuf_fd < 0 || !filepath) {
        ENC_ERR("photo_dmabuf: invalid parameters");
        return -1;
    }

    lv_gstreamer_encoder_init();

    /* Calculate buffer size */
    gsize size;
    if(format == LV_ENCODER_FORMAT_NV12) {
        size = width * height * 3 / 2;
    } else {
        size = width * height * 4;
    }

    int quality = LV_ENCODER_DEFAULT_JPEG_QUAL;
    GstAllocator * allocator = NULL;
    GstElement * pipeline = NULL;
    GstElement * src = NULL;
    GstElement * enc = NULL;
    GstElement * sink = NULL;
    GstCaps * caps = NULL;
    GstMemory * mem = NULL;
    GstBuffer * buffer = NULL;
    int ret = -1;
    bool dmabuf_sync_started = false;  /* Track DMA-BUF sync state */

    /* Step 1: Begin DMA-BUF sync for read access
     * This ensures proper cache synchronization before hardware encoder reads
     * MUST call SYNC_END after this, regardless of success or failure */
    struct dma_buf_sync sync_start = {
        .flags = DMA_BUF_SYNC_START | DMA_BUF_SYNC_READ
    };
    if(ioctl(dmabuf_fd, DMA_BUF_IOCTL_SYNC, &sync_start) == 0) {
        dmabuf_sync_started = true;
        ENC_LOG("photo_dmabuf: DMA_BUF_SYNC_START successful for fd=%d", dmabuf_fd);
    } else {
        ENC_ERR("photo_dmabuf: DMA_BUF_SYNC_START failed for fd=%d, errno=%d", dmabuf_fd, errno);
        /* Continue anyway - some DMA-BUF implementations don't require explicit sync */
    }

    /* Create DMA-BUF allocator for zero-copy */
    allocator = gst_dmabuf_allocator_new();
    if(!allocator) {
        ENC_ERR("photo_dmabuf: failed to create DMA-BUF allocator");
        goto cleanup;
    }

    /* Create zero-copy pipeline: appsrc(NV12 dmabuf) -> mppjpegenc -> filesink
     * NO videoconvert - true zero-copy path for Rockchip MPP */
    pipeline = gst_pipeline_new("photo_dmabuf_pipeline");
    src = gst_element_factory_make("appsrc", "photo_src");
    enc = gst_element_factory_make("mppjpegenc", "photo_enc");
    sink = gst_element_factory_make("filesink", "photo_sink");

    if(!pipeline || !src || !enc || !sink) {
        ENC_ERR("photo_dmabuf: failed to create pipeline elements");
        goto cleanup;
    }

    /* Configure encoder */
    g_object_set(enc, "q-factor", quality, NULL);
    g_object_set(sink, "location", filepath, NULL);

    /* Configure appsrc */
    g_object_set(src,
        "stream-type", 0,  /* GST_APP_STREAM_TYPE_STREAM */
        "format", GST_FORMAT_TIME,
        "is-live", TRUE,
        "min-latency", G_GUINT64_CONSTANT(0),
        "max-latency", G_GUINT64_CONSTANT(0),
        NULL);

    /* Set caps for NV12 input - mppjpegenc accepts NV12 directly */
    caps = gst_caps_new_simple("video/x-raw",
        "format", G_TYPE_STRING, "NV12",
        "width", G_TYPE_INT, width,
        "height", G_TYPE_INT, height,
        "framerate", GST_TYPE_FRACTION, 30, 1,
        NULL);
    g_object_set(src, "caps", caps, NULL);
    gst_caps_unref(caps);
    caps = NULL;

    /* Add and link elements */
    gst_bin_add_many(GST_BIN(pipeline), src, enc, sink, NULL);
    if(!gst_element_link_many(src, enc, sink, NULL)) {
        ENC_ERR("photo_dmabuf: failed to link pipeline");
        goto cleanup;
    }

    /* Start pipeline */
    GstStateChangeReturn state_ret = gst_element_set_state(pipeline, GST_STATE_PLAYING);
    if(state_ret == GST_STATE_CHANGE_FAILURE) {
        ENC_ERR("photo_dmabuf: failed to start pipeline");
        goto cleanup;
    }

    /* Wait for preroll */
    state_ret = gst_element_get_state(pipeline, NULL, NULL, 1 * GST_SECOND);
    if(state_ret == GST_STATE_CHANGE_FAILURE) {
        ENC_ERR("photo_dmabuf: pipeline failed to preroll");
        goto cleanup;
    }

    /* Create GstMemory from DMA-BUF fd - TRUE ZERO-COPY */
    mem = gst_dmabuf_allocator_alloc(allocator, dmabuf_fd, size);
    if(!mem) {
        ENC_ERR("photo_dmabuf: failed to allocate GstMemory from fd=%d", dmabuf_fd);
        goto cleanup;
    }

    /* Set DONT_CLOSE flag - fd is owned by V4L2, camera will VIDIOC_QBUF it */
    GST_MINI_OBJECT_FLAGS(mem) |= GST_FD_MEMORY_FLAG_DONT_CLOSE;

    /* Create GstBuffer wrapping the GstMemory */
    buffer = gst_buffer_new();
    gst_buffer_append_memory(buffer, mem);
    mem = NULL;  /* Now owned by buffer */

    GST_BUFFER_PTS(buffer) = 0;
    GST_BUFFER_DTS(buffer) = 0;

    /* Push buffer directly - NO mmap, NO memcpy */
    GstFlowReturn flow_ret = gst_app_src_push_buffer(GST_APP_SRC(src), buffer);
    buffer = NULL;  /* Now owned by pipeline */
    if(flow_ret != GST_FLOW_OK) {
        ENC_ERR("photo_dmabuf: push buffer failed, ret=%d", flow_ret);
        goto cleanup;
    }

    /* Send EOS */
    gst_app_src_end_of_stream(GST_APP_SRC(src));

    /* Wait for EOS */
    GstBus * bus = gst_pipeline_get_bus(GST_PIPELINE(pipeline));
    GstMessage * msg = gst_bus_timed_pop_filtered(bus,
        5 * GST_SECOND,
        GST_MESSAGE_EOS | GST_MESSAGE_ERROR);
    gst_object_unref(bus);

    if(msg) {
        if(GST_MESSAGE_TYPE(msg) == GST_MESSAGE_EOS) {
            ret = 0;
            ENC_LOG("photo_dmabuf: Photo saved: %s (%dx%d) - TRUE ZERO-COPY", filepath, width, height);
        } else {
            GError * err = NULL;
            gchar * debug = NULL;
            gst_message_parse_error(msg, &err, &debug);
            ENC_ERR("photo_dmabuf: pipeline error: %s", err ? err->message : "unknown");
            if(err) g_error_free(err);
            if(debug) g_free(debug);
        }
        gst_message_unref(msg);
    } else {
        ENC_ERR("photo_dmabuf: timeout waiting for EOS");
    }

cleanup:
    if(caps) gst_caps_unref(caps);
    if(buffer) gst_buffer_unref(buffer);
    if(mem) gst_memory_unref(mem);
    if(pipeline) {
        gst_element_set_state(pipeline, GST_STATE_NULL);
        gst_object_unref(pipeline);
    }
    if(allocator) gst_object_unref(allocator);

    /* Step 2: End DMA-BUF sync */
    if(dmabuf_sync_started) {
        struct dma_buf_sync sync_end = {
            .flags = DMA_BUF_SYNC_END
        };
        if(ioctl(dmabuf_fd, DMA_BUF_IOCTL_SYNC, &sync_end) == 0) {
            ENC_LOG("photo_dmabuf: DMA_BUF_SYNC_END successful for fd=%d", dmabuf_fd);
        } else {
            ENC_ERR("photo_dmabuf: DMA_BUF_SYNC_END failed for fd=%d, errno=%d", dmabuf_fd, errno);
        }
    }

    return ret;
}

int lv_gstreamer_encoder_photo_buffer(const void * data,
                                       int width, int height,
                                       int format,
                                       const char * filepath)
{
    if(!data || !filepath) {
        return -1;
    }

    lv_gstreamer_encoder_init();

    GstElement * pipeline;
    GstElement * src, * conv, * filter, * enc, * sink;
    GstCaps * caps;
    GstBuffer * buffer;
    GstMapInfo map;
    GstFlowReturn ret;
    gsize size;
    int quality = LV_ENCODER_DEFAULT_JPEG_QUAL;

    /* Calculate buffer size */
    if(format == LV_ENCODER_FORMAT_NV12) {
        size = width * height * 3 / 2;
    } else {
        size = width * height * 4;
    }

    /* Create JPEG encoding pipeline - ALWAYS use videoconvert
     * Original verified implementation: appsrc -> videoconvert -> capsfilter(NV12) -> mppjpegenc -> filesink
     * mppjpegenc requires videoconvert as intermediary even for NV12 input
     */
    pipeline = gst_pipeline_new("photo_pipeline");
    src = gst_element_factory_make("appsrc", "photo_src");
    conv = gst_element_factory_make("videoconvert", "photo_conv");
    filter = gst_element_factory_make("capsfilter", "photo_filter");
    enc = gst_element_factory_make("mppjpegenc", "photo_enc");
    sink = gst_element_factory_make("filesink", "photo_sink");

    if(!pipeline || !src || !conv || !filter || !enc || !sink) {
        ENC_ERR("Failed to create pipeline elements");
        if(pipeline) gst_object_unref(pipeline);
        return -1;
    }

    /* Configure encoder */
    g_object_set(enc, "q-factor", quality, NULL);
    g_object_set(sink, "location", filepath, NULL);

    /* Configure appsrc - use original verified settings */
    g_object_set(src,
        "stream-type", 0,  /* GST_APP_STREAM_TYPE_STREAM */
        "format", GST_FORMAT_TIME,
        "is-live", TRUE,
        "min-latency", G_GUINT64_CONSTANT(0),
        "max-latency", G_GUINT64_CONSTANT(0),
        NULL);

    /* Set input caps based on format */
    if(format == LV_ENCODER_FORMAT_NV12) {
        ENC_LOG("Photo pipeline: NV12 input");
        caps = gst_caps_new_simple("video/x-raw",
            "format", G_TYPE_STRING, "NV12",
            "width", G_TYPE_INT, width,
            "height", G_TYPE_INT, height,
            "framerate", GST_TYPE_FRACTION, 30, 1,
            NULL);
    } else {
        ENC_LOG("Photo pipeline: BGRA input");
        caps = gst_caps_new_simple("video/x-raw",
            "format", G_TYPE_STRING, "BGRA",
            "width", G_TYPE_INT, width,
            "height", G_TYPE_INT, height,
            "framerate", GST_TYPE_FRACTION, 30, 1,
            NULL);
    }
    g_object_set(src, "caps", caps, NULL);
    gst_caps_unref(caps);

    /* Set output caps for videoconvert -> mppjpegenc (NV12 format for MPP) */
    caps = gst_caps_new_simple("video/x-raw",
        "format", G_TYPE_STRING, "NV12",
        "width", G_TYPE_INT, width,
        "height", G_TYPE_INT, height,
        "framerate", GST_TYPE_FRACTION, 30, 1,
        NULL);
    g_object_set(filter, "caps", caps, NULL);
    gst_caps_unref(caps);

    /* Add elements to pipeline */
    gst_bin_add_many(GST_BIN(pipeline), src, conv, filter, enc, sink, NULL);

    /* Link elements */
    if(!gst_element_link_many(src, conv, filter, enc, sink, NULL)) {
        ENC_ERR("Failed to link pipeline elements");
        gst_object_unref(pipeline);
        return -1;
    }

    /* Start pipeline - use original verified approach: direct GST_STATE_PLAYING */
    GstStateChangeReturn state_ret = gst_element_set_state(pipeline, GST_STATE_PLAYING);
    if(state_ret == GST_STATE_CHANGE_FAILURE) {
        /* Check bus for error messages */
        GstBus * bus = gst_pipeline_get_bus(GST_PIPELINE(pipeline));
        GstMessage * msg = gst_bus_pop_filtered(bus, GST_MESSAGE_ERROR);
        if(msg) {
            GError * err = NULL;
            gchar * debug = NULL;
            gst_message_parse_error(msg, &err, &debug);
            ENC_ERR("Failed to start pipeline: %s", err ? err->message : "unknown");
            if(err) g_error_free(err);
            if(debug) g_free(debug);
            gst_message_unref(msg);
        } else {
            ENC_ERR("Failed to start pipeline (no error message)");
        }
        gst_object_unref(bus);
        gst_object_unref(pipeline);
        return -1;
    }

    /* Wait for pipeline to preroll (negotiate formats) */
    state_ret = gst_element_get_state(pipeline, NULL, NULL, 1 * GST_SECOND);
    if(state_ret == GST_STATE_CHANGE_FAILURE) {
        ENC_ERR("Pipeline failed to preroll");
        gst_element_set_state(pipeline, GST_STATE_NULL);
        gst_object_unref(pipeline);
        return -1;
    }

    /* Create and push buffer */
    buffer = gst_buffer_new_allocate(NULL, size, NULL);
    gst_buffer_map(buffer, &map, GST_MAP_WRITE);
    memcpy(map.data, data, size);
    gst_buffer_unmap(buffer, &map);

    GST_BUFFER_PTS(buffer) = 0;
    GST_BUFFER_DTS(buffer) = 0;

    ret = gst_app_src_push_buffer(GST_APP_SRC(src), buffer);
    if(ret != GST_FLOW_OK) {
        ENC_ERR("Failed to push buffer: %d", ret);
        gst_element_set_state(pipeline, GST_STATE_NULL);
        gst_object_unref(pipeline);
        return -1;
    }

    /* Send EOS */
    gst_app_src_end_of_stream(GST_APP_SRC(src));

    /* Wait for EOS */
    GstBus * bus = gst_pipeline_get_bus(GST_PIPELINE(pipeline));
    GstMessage * msg = gst_bus_timed_pop_filtered(bus,
        5 * GST_SECOND,
        GST_MESSAGE_EOS | GST_MESSAGE_ERROR);
    gst_object_unref(bus);

    /* Cleanup */
    gst_element_set_state(pipeline, GST_STATE_NULL);
    gst_object_unref(pipeline);

    if(msg) {
        if(GST_MESSAGE_TYPE(msg) == GST_MESSAGE_ERROR) {
            GError * err;
            gchar * debug;
            gst_message_parse_error(msg, &err, &debug);
            ENC_ERR("Pipeline error: %s", err->message);
            g_error_free(err);
            g_free(debug);
        }
        gst_message_unref(msg);
    }

    return 0;
}

void lv_gstreamer_encoder_set_bitrate(lv_gstreamer_encoder_t * enc, int bitrate)
{
    if(!enc) return;

    enc->config.bitrate = bitrate;

    /* Update encoder if recording */
    if(enc->enc && enc->is_recording) {
        g_object_set(enc->enc, "bps", bitrate, NULL);
    }
}

uint64_t lv_gstreamer_encoder_get_file_size(lv_gstreamer_encoder_t * enc)
{
    if(!enc || !enc->config.filepath[0]) {
        return 0;
    }

    FILE * f = fopen(enc->config.filepath, "rb");
    if(!f) return 0;

    fseek(f, 0, SEEK_END);
    uint64_t size = ftell(f);
    fclose(f);

    return size;
}

bool lv_gstreamer_encoder_is_dmabuf_mode(lv_gstreamer_encoder_t * enc)
{
    if(!enc) return false;
    return enc->use_dmabuf;
}

/**********************
 *  UNIFIED INTERFACE (Mode Switchable)
 **********************/

/**
 * Unified photo capture - internal implementation
 * Handles both DMA-BUF zero-copy and mmap modes
 */
static int photo_dmabuf_internal(int dmabuf_fd, int width, int height,
                                  int format, const char * filepath,
                                  lv_encoder_transfer_mode_t mode)
{
    if(dmabuf_fd < 0 || !filepath) {
        ENC_ERR("photo: invalid parameters");
        return -1;
    }

    /* Calculate buffer size */
    gsize size = (format == LV_ENCODER_FORMAT_NV12) ?
                 width * height * 3 / 2 : width * height * 4;

    int ret = -1;

    if(mode == LV_ENCODER_TRANSFER_MMAP) {
        void * data = mmap(NULL, size, PROT_READ, MAP_SHARED, dmabuf_fd, 0);
        if(data == MAP_FAILED) {
            ENC_ERR("photo: mmap failed for fd=%d", dmabuf_fd);
            return -1;
        }

        ret = lv_gstreamer_encoder_photo_buffer(data, width, height, format, filepath);
        munmap(data, size);
    }
    else {
        ret = lv_gstreamer_encoder_photo_dmabuf(dmabuf_fd, width, height, format, filepath);
    }

    return ret;
}

/**
 * Unified photo capture interface
 * Supports DMA-BUF fd or memory pointer with mode control
 */
int lv_gstreamer_encoder_photo(const void * input,
                                int width, int height,
                                int format,
                                const char * filepath,
                                lv_encoder_transfer_mode_t mode)
{
    if(!input || !filepath) {
        ENC_ERR("photo: NULL input or filepath");
        return -1;
    }

    /* Detect input type:
     * - If input is small positive integer (< 1024), treat as dmabuf_fd
     * - Otherwise treat as memory pointer
     * This heuristic works because valid fd is typically < 100
     */
    int potential_fd = *(const int *)input;

    if(potential_fd > 0 && potential_fd < 1024) {
        return photo_dmabuf_internal(potential_fd, width, height, format, filepath, mode);
    }
    else {
        return lv_gstreamer_encoder_photo_buffer(input, width, height, format, filepath);
    }
}

/**
 * Extended encoder start with transfer mode control
 */
int lv_gstreamer_encoder_start_ex(lv_gstreamer_encoder_t * enc,
                                   lv_encoder_transfer_mode_t mode)
{
    if(!enc) return -1;

    pthread_mutex_lock(&enc->mutex);

    if(enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    enc->transfer_mode = mode;

    if(mode == LV_ENCODER_TRANSFER_MMAP) {
        enc->pipeline = create_h264_pipeline(enc, false);
        enc->use_dmabuf = false;
    }
    else {
        if(init_dmabuf_allocator(enc) < 0) {
            pthread_mutex_unlock(&enc->mutex);
            return -1;
        }
        enc->pipeline = create_dmabuf_h264_pipeline(enc);
        enc->use_dmabuf = true;
    }

    if(!enc->pipeline) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    GstStateChangeReturn ret = gst_element_set_state(enc->pipeline, GST_STATE_PLAYING);
    if(ret == GST_STATE_CHANGE_FAILURE) {
        gst_object_unref(enc->pipeline);
        enc->pipeline = NULL;
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    enc->is_recording = true;
    enc->frame_count = 0;
    enc->start_pts = 0;
    enc->last_timestamp_us = 0;
    enc->start_system_ns = 0;
    enc->last_system_ns = 0;
    enc->pts_accumulator_ns = 0;
    enc->use_system_clock = false;
    enc->timestamp_stale_count = 0;

    pthread_mutex_unlock(&enc->mutex);
    return 0;
}

/**
 * Extended frame push with transfer mode handling and timestamp
 *
 * PTS calculation strategy:
 * 1. Try V4L2 timestamp first (if timestamps are unique and increasing)
 * 2. Fallback to system clock (CLOCK_MONOTONIC) if V4L2 timestamps are stale
 *    (e.g., analog camera with broken timestamps)
 *
 * This ensures accurate video duration regardless of camera timestamp quality.
 */
int lv_gstreamer_encoder_push_frame_ex(lv_gstreamer_encoder_t * enc,
                                        const void * input,
                                        int width, int height,
                                        int format,
                                        uint64_t timestamp_us)
{
    if(!enc || !input) return -1;

    pthread_mutex_lock(&enc->mutex);

    if(!enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    if(!enc->src || !GST_IS_APP_SRC(enc->src)) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    lv_encoder_transfer_mode_t mode = enc->transfer_mode;
    int potential_fd = *(const int *)input;

    /* Calculate buffer size */
    gsize size = (format == LV_ENCODER_FORMAT_NV12) ?
                 width * height * 3 / 2 : width * height * 4;

    GstBuffer * buffer = NULL;

    /* Detect input type and handle accordingly */
    if(potential_fd > 0 && potential_fd < 1024) {
        /* Likely a DMA-BUF fd */
        if(mode == LV_ENCODER_TRANSFER_MMAP && !enc->use_dmabuf) {
            /* mmap mode: copy from DMA-BUF to memory buffer */
            void * data = mmap(NULL, size, PROT_READ, MAP_SHARED, potential_fd, 0);
            if(data == MAP_FAILED) {
                pthread_mutex_unlock(&enc->mutex);
                return -1;
            }

            /* Create buffer and copy data */
            buffer = gst_buffer_new_allocate(NULL, size, NULL);
            if(buffer) {
                GstMapInfo map;
                gst_buffer_map(buffer, &map, GST_MAP_WRITE);
                memcpy(map.data, data, size);
                gst_buffer_unmap(buffer, &map);
            }
            munmap(data, size);
        }
        else if(enc->use_dmabuf && enc->dmabuf_allocator) {
            /* Zero-copy mode: DMA-BUF directly */
            GstMemory * mem = gst_dmabuf_allocator_alloc(enc->dmabuf_allocator,
                                                          potential_fd, size);
            if(mem) {
                GST_MINI_OBJECT_FLAGS(mem) |= GST_FD_MEMORY_FLAG_DONT_CLOSE;
                buffer = gst_buffer_new();
                gst_buffer_append_memory(buffer, mem);
            }
        }
        else {
            pthread_mutex_unlock(&enc->mutex);
            return -1;
        }
    }
    else {
        /* Memory pointer input - use buffer pipeline */
        buffer = gst_buffer_new_allocate(NULL, size, NULL);
        if(buffer) {
            GstMapInfo map;
            gst_buffer_map(buffer, &map, GST_MAP_WRITE);
            memcpy(map.data, input, size);
            gst_buffer_unmap(buffer, &map);
        }
    }

    if(!buffer) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    /* === PTS Calculation with System Clock Fallback === */

    /* Get current system clock time */
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    uint64_t current_system_ns = (uint64_t)ts.tv_sec * 1000000000ULL + ts.tv_nsec;

    uint64_t pts_ns;
    uint64_t frame_interval_ns = 0;

    /* First frame initialization */
    if(enc->frame_count == 0) {
        enc->start_system_ns = current_system_ns;
        enc->last_system_ns = current_system_ns;
        enc->start_pts = timestamp_us;
        enc->last_timestamp_us = timestamp_us;
        enc->timestamp_stale_count = 0;
        enc->use_system_clock = false;
        enc->pts_accumulator_ns = 0;
        pts_ns = 0;
    }
    else {
        /* Calculate actual frame interval from system clock */
        frame_interval_ns = current_system_ns - enc->last_system_ns;
        enc->last_system_ns = current_system_ns;

        /* Detect stale V4L2 timestamps */
        if(timestamp_us == enc->last_timestamp_us) {
            enc->timestamp_stale_count++;
            if(enc->timestamp_stale_count >= 3 && !enc->use_system_clock) {
                enc->use_system_clock = true;
            }
        }
        else {
            enc->timestamp_stale_count = 0;
        }
        enc->last_timestamp_us = timestamp_us;

        /* Calculate PTS */
        if(enc->use_system_clock) {
            /* System clock mode: accumulate frame intervals for accurate duration */
            enc->pts_accumulator_ns += frame_interval_ns;
            pts_ns = enc->pts_accumulator_ns;
        }
        else {
            /* V4L2 timestamp mode */
            if(timestamp_us > enc->start_pts) {
                pts_ns = (timestamp_us - enc->start_pts) * 1000ULL;
            }
            else {
                /* Timestamp not increasing - fallback to frame interval accumulator */
                enc->pts_accumulator_ns += frame_interval_ns;
                pts_ns = enc->pts_accumulator_ns;
            }
        }
    }

    /* Set PTS, DTS, and Duration */
    GST_BUFFER_PTS(buffer) = pts_ns;
    GST_BUFFER_DTS(buffer) = pts_ns;
    GST_BUFFER_DURATION(buffer) = frame_interval_ns > 0 ?
                                    frame_interval_ns : GST_SECOND / enc->config.fps;

    enc->frame_count++;
    GstElement * src = enc->src;

    pthread_mutex_unlock(&enc->mutex);

    GstFlowReturn flow_ret = gst_app_src_push_buffer(GST_APP_SRC(src), buffer);
    return (flow_ret == GST_FLOW_OK) ? 0 : -1;
}

/**********************
 *  STATIC FUNCTIONS
 **********************/

/**
 * Initialize DMA-BUF allocator for zero-copy encoding
 */
static int init_dmabuf_allocator(lv_gstreamer_encoder_t * enc)
{
    if(enc->dmabuf_allocator) return 0;  /* Already initialized */

    enc->dmabuf_allocator = gst_dmabuf_allocator_new();
    if(!enc->dmabuf_allocator) {
        ENC_ERR("Failed to create DMA-BUF allocator");
        return -1;
    }

    ENC_LOG("DMA-BUF allocator initialized");
    return 0;
}

/**
 * Create DMA-BUF H.264 encoding pipeline
 * Direct NV12 path: appsrc(NV12 dmabuf) -> mpph264enc -> h264parse -> mp4mux -> filesink
 * NO videoconvert - zero-copy path
 */
static GstElement * create_dmabuf_h264_pipeline(lv_gstreamer_encoder_t * enc)
{
    GstElement * pipeline;
    GstElement * src, * enc_elem, * parse, * mux, * sink;
    GstCaps * caps;

    pipeline = gst_pipeline_new("h264_dmabuf_encoder");

    src = gst_element_factory_make("appsrc", "dmabuf_src");
    enc_elem = gst_element_factory_make("mpph264enc", "dmabuf_enc");
    parse = gst_element_factory_make("h264parse", "dmabuf_parse");
    mux = gst_element_factory_make("mp4mux", "dmabuf_mux");
    sink = gst_element_factory_make("filesink", "dmabuf_sink");

    if(!pipeline || !src || !enc_elem || !parse || !mux || !sink) {
        ENC_ERR("Failed to create DMA-BUF pipeline elements");
        if(pipeline) gst_object_unref(pipeline);
        return NULL;
    }

    /* Configure appsrc for DMA-BUF input */
    g_object_set(src,
        "stream-type", 0,  /* GST_APP_STREAM_TYPE_STREAM */
        "format", GST_FORMAT_TIME,
        "is-live", TRUE,
        "min-latency", G_GUINT64_CONSTANT(0),
        "max-latency", G_GUINT64_CONSTANT(0),
        "emit-signals", FALSE,  /* We push buffers manually */
        NULL);

    /* Set caps for NV12 input (mpph264enc accepts DMA-BUF memory automatically) */
    caps = gst_caps_new_simple("video/x-raw",
        "format", G_TYPE_STRING, "NV12",
        "width", G_TYPE_INT, enc->config.width,
        "height", G_TYPE_INT, enc->config.height,
        "framerate", GST_TYPE_FRACTION, enc->config.fps, 1,
        NULL);
    /* NOTE: Do NOT add "memory:DMABuf" feature - mpph264enc doesn't explicitly declare support
     * and will reject negotiation. The encoder will accept DMA-BUF memory automatically. */

    g_object_set(src, "caps", caps, NULL);
    gst_caps_unref(caps);

    /* Configure encoder */
    g_object_set(enc_elem,
        "bps", enc->config.bitrate,
        "gop", enc->config.gop,
        "rc-mode", 1,  /* CBR */
        NULL);

    /* Configure filesink */
    g_object_set(sink, "location", enc->config.filepath, NULL);

    /* Add to pipeline - direct link without videoconvert */
    gst_bin_add_many(GST_BIN(pipeline), src, enc_elem, parse, mux, sink, NULL);

    /* Link elements directly: src -> enc -> parse -> mux -> sink */
    if(!gst_element_link_many(src, enc_elem, parse, mux, sink, NULL)) {
        ENC_ERR("Failed to link DMA-BUF pipeline elements");
        /* Debug: print each element's pad caps */
        ENC_LOG("Debug: src pads");
        GstPad * src_pad = gst_element_get_static_pad(src, "src");
        if(src_pad) {
            GstCaps * pad_caps = gst_pad_get_allowed_caps(src_pad);
            if(pad_caps) {
                gchar * caps_str = gst_caps_to_string(pad_caps);
                ENC_LOG("  src pad caps: %s", caps_str);
                g_free(caps_str);
                gst_caps_unref(pad_caps);
            }
            gst_object_unref(src_pad);
        }
        gst_object_unref(pipeline);
        return NULL;
    }

    /* Store references */
    enc->src = src;
    enc->enc = enc_elem;
    enc->parse = parse;
    enc->mux = mux;
    enc->sink = sink;

    ENC_LOG("DMA-BUF pipeline created: appsrc(NV12) -> mpph264enc -> mp4");

    return pipeline;
}

static GstElement * create_h264_pipeline(lv_gstreamer_encoder_t * enc, bool use_dmabuf)
{
    GstElement * pipeline;
    GstElement * src, * conv, * filter, * enc_elem, * parse, * mux, * sink;
    GstCaps * caps;

    (void)use_dmabuf;  /* For now, always use appsrc */

    pipeline = gst_pipeline_new("h264_encoder");

    src = gst_element_factory_make("appsrc", "enc_src");
    conv = gst_element_factory_make("videoconvert", "enc_conv");
    filter = gst_element_factory_make("capsfilter", "enc_filter");
    enc_elem = gst_element_factory_make("mpph264enc", "enc_h264");
    parse = gst_element_factory_make("h264parse", "enc_parse");
    mux = gst_element_factory_make("mp4mux", "enc_mux");
    sink = gst_element_factory_make("filesink", "enc_sink");

    if(!pipeline || !src || !conv || !filter || !enc_elem || !parse || !mux || !sink) {
        if(pipeline) gst_object_unref(pipeline);
        return NULL;
    }

    /* Configure encoder */
    g_object_set(enc_elem,
        "bps", enc->config.bitrate,
        "gop", enc->config.gop,
        "rc-mode", 1,  /* CBR */
        NULL);

    /* Configure filesink */
    g_object_set(sink, "location", enc->config.filepath, NULL);

    /* Configure appsrc */
    g_object_set(src,
        "stream-type", 0,  /* GST_APP_STREAM_TYPE_STREAM */
        "format", GST_FORMAT_TIME,
        "is-live", TRUE,
        NULL);

    /* Set input caps for appsrc - Use NV12 format to match camera output
     * videoconvert will handle format conversion if needed */
    caps = gst_caps_new_simple("video/x-raw",
        "format", G_TYPE_STRING, "NV12",
        "width", G_TYPE_INT, enc->config.width,
        "height", G_TYPE_INT, enc->config.height,
        "framerate", GST_TYPE_FRACTION, enc->config.fps, 1,
        NULL);
    g_object_set(src, "caps", caps, NULL);
    gst_caps_unref(caps);

    /* Set output caps for videoconvert -> mpph264enc (NV12 format for MPP) */
    caps = gst_caps_new_simple("video/x-raw",
        "format", G_TYPE_STRING, "NV12",
        "width", G_TYPE_INT, enc->config.width,
        "height", G_TYPE_INT, enc->config.height,
        "framerate", GST_TYPE_FRACTION, enc->config.fps, 1,
        NULL);
    g_object_set(filter, "caps", caps, NULL);
    gst_caps_unref(caps);

    /* Add to pipeline */
    gst_bin_add_many(GST_BIN(pipeline), src, conv, filter, enc_elem, parse, mux, sink, NULL);

    /* Link elements */
    if(!gst_element_link_many(src, conv, filter, enc_elem, parse, mux, sink, NULL)) {
        gst_object_unref(pipeline);
        return NULL;
    }

    /* Store references */
    enc->src = src;
    enc->enc = enc_elem;
    enc->parse = parse;
    enc->mux = mux;
    enc->sink = sink;

    ENC_LOG("H264 pipeline created: appsrc(NV12) -> videoconvert -> mpph264enc -> mp4");

    return pipeline;
}

#endif /* LV_USE_GSTREAMER */