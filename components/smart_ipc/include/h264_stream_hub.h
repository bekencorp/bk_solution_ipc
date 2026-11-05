#pragma once

#include <stdint.h>
#include <stdbool.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

#define H264_STREAM_HUB_DEFAULT_CAPACITY_BYTES (4U * 1024U * 1024U)
#define H264_STREAM_HUB_DEFAULT_MAX_NODES      (256U)
#define H264_STREAM_HUB_ERR_OVERRUN            ((bk_err_t)-0x7201)

typedef struct h264_stream_hub_reader *h264_stream_hub_reader_t;

typedef struct
{
    const uint8_t *data;
    uint32_t length;
    uint32_t sequence;
    uint64_t aon_timestamp_ms;
    bool is_idr;
    uint32_t generation;
    uint32_t slot;
    uint64_t serial;
} h264_stream_hub_frame_t;

typedef struct
{
    uint64_t published;
    uint64_t evicted;
    uint64_t oversized;
    uint64_t dropped_pinned;
    uint64_t reader_overruns;
    uint32_t current_bytes;
    uint32_t peak_bytes;
    uint32_t current_nodes;
} h264_stream_hub_stats_t;

bk_err_t h264_stream_hub_init(uint32_t capacity_bytes,
                              uint32_t max_nodes,
                              uint32_t max_frame_bytes);
bk_err_t h264_stream_hub_deinit(void);
bool h264_stream_hub_is_ready(void);

bk_err_t h264_stream_hub_publish(const uint8_t *data,
                                 uint32_t length,
                                 uint32_t sequence,
                                 uint64_t aon_timestamp_ms,
                                 bool is_idr);

bk_err_t h264_stream_hub_reader_open(h264_stream_hub_reader_t *reader);
void h264_stream_hub_reader_close(h264_stream_hub_reader_t reader);
bk_err_t h264_stream_hub_reader_acquire(h264_stream_hub_reader_t reader,
                                        h264_stream_hub_frame_t *frame,
                                        uint32_t timeout_ms);
void h264_stream_hub_reader_release(h264_stream_hub_reader_t reader,
                                    h264_stream_hub_frame_t *frame);
bk_err_t h264_stream_hub_reader_seek_latest_idr(h264_stream_hub_reader_t reader);
bk_err_t h264_stream_hub_reader_seek_idr_before(
    h264_stream_hub_reader_t reader, uint64_t aon_timestamp_ms);

/* Number of frames published but not yet consumed by this reader. */
bk_err_t h264_stream_hub_reader_get_lag(h264_stream_hub_reader_t reader,
                                        uint32_t *lag_frames);

bk_err_t h264_stream_hub_get_stats(h264_stream_hub_stats_t *stats);

#ifdef __cplusplus
}
#endif
