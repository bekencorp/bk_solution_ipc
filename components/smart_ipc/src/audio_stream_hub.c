#include "audio_stream_hub.h"

#include <stdbool.h>

#include <components/bk_frame_buffer.h>
#include <os/mem.h>
#include <os/os.h>

typedef struct
{
    uint64_t serial;
    uint64_t aon_timestamp_ms;
    uint32_t length;
} audio_hub_node_t;

struct audio_stream_hub_reader
{
    uint32_t generation;
    uint64_t next_serial;
    bool closed;
};

typedef struct
{
    beken_mutex_t lock;
    uint8_t *bytes;
    audio_hub_node_t *nodes;
    uint32_t max_chunks;
    uint32_t head;
    uint32_t count;
    uint32_t generation;
    uint64_t next_serial;
    bool initialized;
} audio_hub_context_t;

static audio_hub_context_t s_hub;
static uint32_t s_generation;

static audio_hub_node_t *audio_hub_node_at(uint32_t logical_index)
{
    return &s_hub.nodes[(s_hub.head + logical_index) % s_hub.max_chunks];
}

bk_err_t audio_stream_hub_init(uint32_t max_chunks)
{
    if (max_chunks == 0U)
    {
        return BK_ERR_PARAM;
    }
    if (s_hub.initialized)
    {
        return BK_OK;
    }

    os_memset(&s_hub, 0, sizeof(s_hub));
    s_hub.bytes = bk_frame_buffer_malloc(
        MEM_SLAB_HEAP_UNCODED, max_chunks * AUDIO_STREAM_HUB_CHUNK_MAX);
    s_hub.nodes = psram_malloc(max_chunks * sizeof(*s_hub.nodes));
    if (s_hub.bytes == NULL || s_hub.nodes == NULL)
    {
        if (s_hub.bytes != NULL)
        {
            bk_frame_buffer_free(s_hub.bytes);
        }
        if (s_hub.nodes != NULL)
        {
            psram_free(s_hub.nodes);
        }
        os_memset(&s_hub, 0, sizeof(s_hub));
        return BK_ERR_NO_MEM;
    }
    if (rtos_init_mutex(&s_hub.lock) != BK_OK)
    {
        bk_frame_buffer_free(s_hub.bytes);
        psram_free(s_hub.nodes);
        os_memset(&s_hub, 0, sizeof(s_hub));
        return BK_FAIL;
    }

    os_memset(s_hub.nodes, 0, max_chunks * sizeof(*s_hub.nodes));
    s_hub.max_chunks = max_chunks;
    s_hub.next_serial = 1U;
    s_hub.generation = ++s_generation;
    if (s_hub.generation == 0U)
    {
        s_hub.generation = ++s_generation;
    }
    s_hub.initialized = true;
    return BK_OK;
}

bk_err_t audio_stream_hub_deinit(void)
{
    if (!s_hub.initialized)
    {
        return BK_OK;
    }

    if (rtos_lock_mutex(&s_hub.lock) == BK_OK)
    {
        s_hub.initialized = false;
        (void)rtos_unlock_mutex(&s_hub.lock);
    }
    (void)rtos_deinit_mutex(&s_hub.lock);
    bk_frame_buffer_free(s_hub.bytes);
    psram_free(s_hub.nodes);
    os_memset(&s_hub, 0, sizeof(s_hub));
    return BK_OK;
}

bk_err_t audio_stream_hub_publish(const uint8_t *data,
                                  uint32_t length,
                                  uint64_t aon_timestamp_ms)
{
    audio_hub_node_t *node;

    if (data == NULL || length == 0U || length > AUDIO_STREAM_HUB_CHUNK_MAX)
    {
        return BK_ERR_PARAM;
    }
    if (!s_hub.initialized)
    {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    if (!s_hub.initialized)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_STATE;
    }

    /* Never block the capture callback: drop the oldest chunk when full. */
    if (s_hub.count == s_hub.max_chunks)
    {
        os_memset(audio_hub_node_at(0U), 0, sizeof(audio_hub_node_t));
        s_hub.head = (s_hub.head + 1U) % s_hub.max_chunks;
        s_hub.count--;
    }

    node = audio_hub_node_at(s_hub.count);
    os_memcpy(s_hub.bytes + (uint32_t)(node - s_hub.nodes) * AUDIO_STREAM_HUB_CHUNK_MAX,
              data, length);
    node->serial = s_hub.next_serial++;
    node->aon_timestamp_ms = aon_timestamp_ms;
    node->length = length;
    s_hub.count++;

    (void)rtos_unlock_mutex(&s_hub.lock);
    return BK_OK;
}

audio_stream_hub_reader_t audio_stream_hub_reader_open(void)
{
    struct audio_stream_hub_reader *reader;

    if (!s_hub.initialized)
    {
        return NULL;
    }
    reader = (struct audio_stream_hub_reader *)psram_malloc(sizeof(*reader));
    if (reader == NULL)
    {
        return NULL;
    }
    os_memset(reader, 0, sizeof(*reader));

    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        psram_free(reader);
        return NULL;
    }
    if (!s_hub.initialized)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        psram_free(reader);
        return NULL;
    }
    reader->generation = s_hub.generation;
    reader->next_serial = (s_hub.count > 0U) ?
                              audio_hub_node_at(0U)->serial : s_hub.next_serial;
    (void)rtos_unlock_mutex(&s_hub.lock);
    return reader;
}

void audio_stream_hub_reader_close(audio_stream_hub_reader_t reader)
{
    if (reader == NULL)
    {
        return;
    }
    reader->closed = true;
    psram_free(reader);
}

bk_err_t audio_stream_hub_reader_seek(audio_stream_hub_reader_t reader,
                                      uint64_t aon_timestamp_ms)
{
    uint32_t i;
    bool found = false;

    if (reader == NULL || reader->closed || !s_hub.initialized)
    {
        return BK_ERR_PARAM;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    if (reader->generation != s_hub.generation)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_STATE;
    }

    for (i = 0U; i < s_hub.count; i++)
    {
        audio_hub_node_t *node = audio_hub_node_at(i);

        if (node->aon_timestamp_ms >= aon_timestamp_ms)
        {
            reader->next_serial = node->serial;
            found = true;
            break;
        }
    }
    if (!found)
    {
        /* Target is newer than everything buffered: wait for fresh chunks. */
        reader->next_serial = s_hub.next_serial;
    }

    (void)rtos_unlock_mutex(&s_hub.lock);
    return found ? BK_OK : BK_ERR_NOT_FOUND;
}

bk_err_t audio_stream_hub_reader_read(audio_stream_hub_reader_t reader,
                                      uint8_t *buf,
                                      uint32_t cap,
                                      uint32_t *out_length)
{
    uint64_t oldest;
    uint64_t newest;
    uint32_t index;
    uint32_t copy;
    audio_hub_node_t *node;

    if (reader == NULL || reader->closed || buf == NULL || out_length == NULL)
    {
        return BK_ERR_PARAM;
    }
    *out_length = 0U;
    if (!s_hub.initialized)
    {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    if (reader->generation != s_hub.generation)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_STATE;
    }
    if (s_hub.count == 0U)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_NOT_FOUND;
    }

    oldest = audio_hub_node_at(0U)->serial;
    newest = audio_hub_node_at(s_hub.count - 1U)->serial;
    if (reader->next_serial < oldest)
    {
        /* Lost chunks to overrun: continue from the oldest still buffered. */
        reader->next_serial = oldest;
    }
    if (reader->next_serial > newest)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_NOT_FOUND;
    }

    index = (uint32_t)(reader->next_serial - oldest);
    node = audio_hub_node_at(index);
    copy = (node->length < cap) ? node->length : cap;
    os_memcpy(buf, s_hub.bytes + ((s_hub.head + index) % s_hub.max_chunks) *
                              AUDIO_STREAM_HUB_CHUNK_MAX,
              copy);
    *out_length = copy;
    reader->next_serial++;

    (void)rtos_unlock_mutex(&s_hub.lock);
    return BK_OK;
}
