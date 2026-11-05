#pragma once

#include <stdint.h>
#include <common/bk_err.h>

#ifdef __cplusplus
extern "C" {
#endif

/* 20 ms of 16 kHz / 16-bit / mono PCM. */
#define AUDIO_STREAM_HUB_CHUNK_MAX      (640U)
/* 250 chunks cover 5 seconds of pre-roll. */
#define AUDIO_STREAM_HUB_DEFAULT_CHUNKS (250U)

typedef struct audio_stream_hub_reader *audio_stream_hub_reader_t;

/*
 * Audio ring for the always-on microphone capture.
 *
 * Semantics differ from h264_stream_hub on purpose: the producer must never
 * block, so a full hub drops the oldest chunk instead of failing, and readers
 * hold no reference (data is copied out under the lock). A reader that fell
 * behind is realigned to the oldest chunk.
 */
bk_err_t audio_stream_hub_init(uint32_t max_chunks);
bk_err_t audio_stream_hub_deinit(void);

bk_err_t audio_stream_hub_publish(const uint8_t *data,
                                  uint32_t length,
                                  uint64_t aon_timestamp_ms);

/* The reader starts at the oldest buffered chunk so recording can pre-roll. */
audio_stream_hub_reader_t audio_stream_hub_reader_open(void);
void audio_stream_hub_reader_close(audio_stream_hub_reader_t reader);

/* Position the reader at the first chunk whose start time is >= aon_timestamp_ms. */
bk_err_t audio_stream_hub_reader_seek(audio_stream_hub_reader_t reader,
                                      uint64_t aon_timestamp_ms);

/* Copy the next chunk into buf; returns BK_ERR_NOT_FOUND when drained. */
bk_err_t audio_stream_hub_reader_read(audio_stream_hub_reader_t reader,
                                      uint8_t *buf,
                                      uint32_t cap,
                                      uint32_t *out_length);

#ifdef __cplusplus
}
#endif
