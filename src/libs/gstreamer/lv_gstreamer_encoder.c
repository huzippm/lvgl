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
#include <string.h>
#include <stdio.h>
#include <unistd.h>
#include <pthread.h>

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

    /* Configuration */
    lv_encoder_config_t config;

    /* State - protected by mutex */
    pthread_mutex_t mutex;
    bool is_recording;
    bool use_dmabuf;
    uint64_t frame_count;
    uint64_t start_time;

    /* For DMA-BUF mode */
    int current_dmabuf_fd;

    /* For buffer mode */
    GstSample * last_sample;
};

/**********************
 *  STATIC PROTOTYPES
 **********************/

static GstElement * create_h264_pipeline(lv_gstreamer_encoder_t * enc, bool use_dmabuf);
static GstElement * create_jpeg_pipeline(const char * filepath, int width, int height, int quality);
static void on_encoder_eos(GstBus * bus, GstMessage * msg, gpointer data);
static void on_encoder_error(GstBus * bus, GstMessage * msg, gpointer data);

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
    enc->frame_count = 0;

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

    pthread_mutex_unlock(&enc->mutex);
    pthread_mutex_destroy(&enc->mutex);
    free(enc);
}

int lv_gstreamer_encoder_start(lv_gstreamer_encoder_t * enc)
{
    if(!enc) return -1;

    pthread_mutex_lock(&enc->mutex);

    if(enc->is_recording) {
        pthread_mutex_unlock(&enc->mutex);
        return -1;
    }

    /* Create pipeline for H.264 recording */
    enc->pipeline = create_h264_pipeline(enc, false);  /* Use appsrc by default */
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
    enc->start_time = g_get_real_time();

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

    /* Mark as not recording first to prevent new buffer pushes */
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
        gst_object_unref(bus);

        if(msg) {
            gst_message_unref(msg);
        }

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
    /* DMA-BUF encoding requires special pipeline setup with dmabufimport */
    /* This is a more advanced feature - for now, fall back to buffer mode */

    /* TODO: Implement true DMA-BUF zero-copy using:
     * gst_pipeline: v4l2src or dmabufimport -> mpph264enc
     *
     * For now, map the dmabuf and use push_buffer
     */

    (void)dmabuf_fd;
    (void)format;

    if(!enc || !enc->is_recording) {
        return -1;
    }

    /* TODO: Implement dmabuf mapping and push */
    /* For now, return not supported */
    return -1;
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
    /* TODO: Implement DMA-BUF photo */
    (void)dmabuf_fd;
    (void)width;
    (void)height;
    (void)format;
    (void)filepath;

    return -1;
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

    /* Create JPEG encoding pipeline with format conversion:
     * appsrc(BGRA) -> videoconvert -> capsfilter(NV12) -> mppjpegenc -> filesink
     */
    pipeline = gst_pipeline_new("photo_pipeline");
    src = gst_element_factory_make("appsrc", "photo_src");

    /* Try rgaconvert first, fallback to videoconvert */
    conv = gst_element_factory_make("rgaconvert", "photo_conv");
    if(!conv) {
        conv = gst_element_factory_make("videoconvert", "photo_conv");
    }

    filter = gst_element_factory_make("capsfilter", "photo_filter");
    enc = gst_element_factory_make("mppjpegenc", "photo_enc");
    sink = gst_element_factory_make("filesink", "photo_sink");

    if(!pipeline || !src || !conv || !filter || !enc || !sink) {
        ENC_ERR("Failed to create pipeline elements");
        if(pipeline) gst_object_unref(pipeline);
        return -1;
    }

    /* Configure elements */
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

    /* Set input caps for appsrc (BGRA format from camera) - same as H.264 recording */
    if(format == LV_ENCODER_FORMAT_NV12) {
        caps = gst_caps_new_simple("video/x-raw",
            "format", G_TYPE_STRING, "NV12",
            "width", G_TYPE_INT, width,
            "height", G_TYPE_INT, height,
            "framerate", GST_TYPE_FRACTION, 30, 1,
            NULL);
    } else {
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

    /* Start pipeline and wait for it to be ready */
    GstStateChangeReturn state_ret = gst_element_set_state(pipeline, GST_STATE_PLAYING);
    if(state_ret == GST_STATE_CHANGE_FAILURE) {
        ENC_ERR("Failed to start pipeline");
        gst_object_unref(pipeline);
        return -1;
    }

    /* Wait for pipeline to preroll (negotiate formats) */
    state_ret = gst_element_get_state(pipeline, NULL, NULL, 1 * GST_SECOND);
    if(state_ret == GST_STATE_CHANGE_FAILURE) {
        ENC_ERR("Pipeline failed to negotiate");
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

/**********************
 *  STATIC FUNCTIONS
 **********************/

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

    /* Set input caps for appsrc (BGRA format from camera) */
    caps = gst_caps_new_simple("video/x-raw",
        "format", G_TYPE_STRING, "BGRA",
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

    return pipeline;
}

static void on_encoder_eos(GstBus * bus, GstMessage * msg, gpointer data)
{
    (void)bus;
    (void)msg;
    lv_gstreamer_encoder_t * enc = (lv_gstreamer_encoder_t *)data;
    if(enc) {
        enc->is_recording = false;
    }
}

static void on_encoder_error(GstBus * bus, GstMessage * msg, gpointer data)
{
    (void)bus;
    GError * err;
    gchar * debug;

    gst_message_parse_error(msg, &err, &debug);
    g_printerr("Encoder error: %s\n", err->message);
    g_error_free(err);
    g_free(debug);

    lv_gstreamer_encoder_t * enc = (lv_gstreamer_encoder_t *)data;
    if(enc) {
        enc->is_recording = false;
    }
}

#endif /* LV_USE_GSTREAMER */