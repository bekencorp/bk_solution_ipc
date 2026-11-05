#include "h264_stream_hub.h"

#include <os/mem.h>
#include <os/os.h>
#include <os/str.h>
#include <components/bk_frame_buffer.h>

typedef struct
{
    uint64_t serial;
    uint64_t aon_timestamp_ms;
    uint32_t sequence;
    uint32_t offset;
    uint32_t length;
    uint32_t reserved;
    uint32_t refcount;
    bool is_idr;
    bool valid;
} h264_hub_node_t;

struct h264_stream_hub_reader
{
    uint32_t generation;
    uint64_t next_serial;
    uint32_t held_slot;
    uint64_t held_serial;
    uint32_t last_source_sequence;
    bool has_source_sequence;
    bool holding;
    bool closed;
};

typedef struct
{
    beken_mutex_t lock;
    uint8_t *bytes;
    h264_hub_node_t *nodes;
    uint32_t capacity_bytes;
    uint32_t max_nodes;
    uint32_t max_frame_bytes;
    uint32_t head;
    uint32_t count;
    uint32_t used_bytes;
    uint32_t write_pos;
    uint32_t reader_count;
    uint32_t generation;
    uint64_t next_serial;
    bool initialized;
    bool closing;
    h264_stream_hub_stats_t stats;
} h264_hub_context_t;

static h264_hub_context_t s_hub;
static uint32_t s_generation;

static h264_hub_node_t *h264_hub_node_at(uint32_t logical_index,
                                         uint32_t *slot)
{
    uint32_t physical = (s_hub.head + logical_index) % s_hub.max_nodes;

    if (slot != NULL)
    {
        *slot = physical;
    }
    return &s_hub.nodes[physical];
}

static void h264_hub_evict_oldest(void)
{
    h264_hub_node_t *node = h264_hub_node_at(0, NULL);

    s_hub.used_bytes -= node->reserved;
    os_memset(node, 0, sizeof(*node));
    s_hub.head = (s_hub.head + 1U) % s_hub.max_nodes;
    s_hub.count--;
    s_hub.stats.evicted++;
    if (s_hub.count == 0U)
    {
        s_hub.head = 0U;
        s_hub.used_bytes = 0U;
        s_hub.write_pos = 0U;
    }
}

bk_err_t h264_stream_hub_init(uint32_t capacity_bytes,
                              uint32_t max_nodes,
                              uint32_t max_frame_bytes)
{
    if (capacity_bytes == 0U || max_nodes == 0U ||
        max_frame_bytes == 0U || max_frame_bytes > capacity_bytes)
    {
        return BK_ERR_PARAM;
    }
    if (s_hub.initialized)
    {
        return BK_OK;
    }

    os_memset(&s_hub, 0, sizeof(s_hub));
    s_hub.bytes = bk_frame_buffer_malloc(
        MEM_SLAB_HEAP_UNCODED, capacity_bytes);
    /* Allocate the node table from the PSRAM heap instead of os_malloc:
     * the OS heap (SRAM) is nearly exhausted during camera attach because
     * the flexa ring (138KB) plus the MQTT TLS handshake both allocate
     * from it, which made this 10KB request fail with NO_MEM. The PSRAM
     * heap keeps control structures out of the video frame-buffer slabs. */
    s_hub.nodes = psram_malloc(max_nodes * sizeof(*s_hub.nodes));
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

    os_memset(s_hub.nodes, 0, max_nodes * sizeof(*s_hub.nodes));
    s_hub.capacity_bytes = capacity_bytes;
    s_hub.max_nodes = max_nodes;
    s_hub.max_frame_bytes = max_frame_bytes;
    s_hub.next_serial = 1U;
    s_hub.generation = ++s_generation;
    if (s_hub.generation == 0U)
    {
        s_hub.generation = ++s_generation;
    }
    s_hub.initialized = true;
    return BK_OK;
}

bk_err_t h264_stream_hub_deinit(void)
{
    if (!s_hub.initialized)
    {
        return BK_OK;
    }

    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    s_hub.closing = true;
    if (s_hub.reader_count != 0U)
    {
        s_hub.closing = false;
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_BUSY;
    }
    s_hub.initialized = false;
    (void)rtos_unlock_mutex(&s_hub.lock);

    (void)rtos_deinit_mutex(&s_hub.lock);
    bk_frame_buffer_free(s_hub.bytes);
    psram_free(s_hub.nodes);
    os_memset(&s_hub, 0, sizeof(s_hub));
    return BK_OK;
}

bool h264_stream_hub_is_ready(void)
{
    return s_hub.initialized && !s_hub.closing;
}

bk_err_t h264_stream_hub_publish(const uint8_t *data,
                                 uint32_t length,
                                 uint32_t sequence,
                                 uint64_t aon_timestamp_ms,
                                 bool is_idr)
{
    uint32_t padding;
    uint32_t required;
    uint32_t slot;
    h264_hub_node_t *node;

    if (data == NULL || length == 0U)
    {
        return BK_ERR_PARAM;
    }
    if (!s_hub.initialized || s_hub.closing)
    {
        return BK_ERR_STATE;
    }
    if (length > s_hub.max_frame_bytes || length > s_hub.capacity_bytes)
    {
        s_hub.stats.oversized++;
        return BK_ERR_NO_MEM;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    if (!s_hub.initialized || s_hub.closing)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_STATE;
    }

    for (;;)
    {
        h264_hub_node_t *oldest;

        padding = (s_hub.write_pos + length > s_hub.capacity_bytes) ?
                      (s_hub.capacity_bytes - s_hub.write_pos) : 0U;
        required = padding + length;
        if (s_hub.count < s_hub.max_nodes &&
            required <= (s_hub.capacity_bytes - s_hub.used_bytes))
        {
            break;
        }
        if (s_hub.count == 0U)
        {
            s_hub.write_pos = 0U;
            padding = 0U;
            required = length;
            break;
        }
        oldest = h264_hub_node_at(0, NULL);
        if (oldest->refcount != 0U)
        {
            s_hub.stats.dropped_pinned++;
            (void)rtos_unlock_mutex(&s_hub.lock);
            return BK_ERR_BUSY;
        }
        h264_hub_evict_oldest();
    }

    if (padding != 0U)
    {
        s_hub.write_pos = 0U;
    }
    node = h264_hub_node_at(s_hub.count, &slot);
    os_memset(node, 0, sizeof(*node));
    os_memcpy(s_hub.bytes + s_hub.write_pos, data, length);
    node->serial = s_hub.next_serial++;
    node->aon_timestamp_ms = aon_timestamp_ms;
    node->sequence = sequence;
    node->offset = s_hub.write_pos;
    node->length = length;
    node->reserved = required;
    node->is_idr = is_idr;
    node->valid = true;

    s_hub.write_pos = (s_hub.write_pos + length) % s_hub.capacity_bytes;
    s_hub.used_bytes += required;
    s_hub.count++;
    s_hub.stats.published++;
    s_hub.stats.current_bytes = s_hub.used_bytes;
    s_hub.stats.current_nodes = s_hub.count;
    if (s_hub.used_bytes > s_hub.stats.peak_bytes)
    {
        s_hub.stats.peak_bytes = s_hub.used_bytes;
    }

    (void)slot;
    (void)rtos_unlock_mutex(&s_hub.lock);
    return BK_OK;
}

bk_err_t h264_stream_hub_reader_open(h264_stream_hub_reader_t *reader)
{
    struct h264_stream_hub_reader *new_reader;

    if (reader == NULL || !s_hub.initialized || s_hub.closing)
    {
        return BK_ERR_PARAM;
    }
    /* Reader context also comes from the PSRAM heap: it is opened from the
     * transfer thread right after camera attach, still inside the TLS
     * handshake window where the SRAM OS heap has no headroom. */
    new_reader = psram_malloc(sizeof(*new_reader));
    if (new_reader == NULL)
    {
        return BK_ERR_NO_MEM;
    }
    os_memset(new_reader, 0, sizeof(*new_reader));

    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        psram_free(new_reader);
        return BK_FAIL;
    }
    if (!s_hub.initialized || s_hub.closing)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        psram_free(new_reader);
        return BK_ERR_STATE;
    }
    new_reader->generation = s_hub.generation;
    new_reader->next_serial = (s_hub.count > 0U) ?
                                  h264_hub_node_at(0, NULL)->serial :
                                  s_hub.next_serial;
    s_hub.reader_count++;
    (void)rtos_unlock_mutex(&s_hub.lock);
    *reader = new_reader;
    return BK_OK;
}

void h264_stream_hub_reader_release(h264_stream_hub_reader_t reader,
                                    h264_stream_hub_frame_t *frame)
{
    h264_hub_node_t *node;

    if (reader == NULL || !reader->holding)
    {
        return;
    }
    if (s_hub.initialized && rtos_lock_mutex(&s_hub.lock) == BK_OK)
    {
        if (reader->generation == s_hub.generation &&
            reader->held_slot < s_hub.max_nodes)
        {
            node = &s_hub.nodes[reader->held_slot];
            if (node->valid && node->serial == reader->held_serial &&
                node->refcount > 0U)
            {
                node->refcount--;
            }
        }
        (void)rtos_unlock_mutex(&s_hub.lock);
    }
    reader->holding = false;
    reader->held_serial = 0U;
    if (frame != NULL)
    {
        os_memset(frame, 0, sizeof(*frame));
    }
}

void h264_stream_hub_reader_close(h264_stream_hub_reader_t reader)
{
    if (reader == NULL)
    {
        return;
    }
    h264_stream_hub_reader_release(reader, NULL);
    if (s_hub.initialized && rtos_lock_mutex(&s_hub.lock) == BK_OK)
    {
        if (reader->generation == s_hub.generation &&
            s_hub.reader_count > 0U)
        {
            s_hub.reader_count--;
        }
        (void)rtos_unlock_mutex(&s_hub.lock);
    }
    reader->closed = true;
    psram_free(reader);
}

static bk_err_t h264_hub_reader_try_acquire(
    h264_stream_hub_reader_t reader, h264_stream_hub_frame_t *frame)
{
    uint64_t oldest;
    uint64_t newest;
    uint32_t i;
    uint32_t slot;
    h264_hub_node_t *node;

    if (!s_hub.initialized || s_hub.closing ||
        reader->generation != s_hub.generation)
    {
        return BK_ERR_STATE;
    }
    if (reader->holding)
    {
        return BK_ERR_BUSY;
    }
    if (s_hub.count == 0U)
    {
        return BK_ERR_NOT_FOUND;
    }

    oldest = h264_hub_node_at(0, NULL)->serial;
    newest = h264_hub_node_at(s_hub.count - 1U, NULL)->serial;
    if (reader->next_serial < oldest)
    {
        s_hub.stats.reader_overruns++;
        return H264_STREAM_HUB_ERR_OVERRUN;
    }
    if (reader->next_serial > newest)
    {
        return BK_ERR_NOT_FOUND;
    }

    for (i = 0U; i < s_hub.count; i++)
    {
        node = h264_hub_node_at(i, &slot);
        if (node->valid && node->serial >= reader->next_serial)
        {
            if (reader->has_source_sequence &&
                node->sequence != reader->last_source_sequence + 1U)
            {
                s_hub.stats.reader_overruns++;
                return H264_STREAM_HUB_ERR_OVERRUN;
            }
            node->refcount++;
            reader->holding = true;
            reader->held_slot = slot;
            reader->held_serial = node->serial;
            reader->next_serial = node->serial + 1U;
            reader->last_source_sequence = node->sequence;
            reader->has_source_sequence = true;

            frame->data = s_hub.bytes + node->offset;
            frame->length = node->length;
            frame->sequence = node->sequence;
            frame->aon_timestamp_ms = node->aon_timestamp_ms;
            frame->is_idr = node->is_idr;
            frame->generation = s_hub.generation;
            frame->slot = slot;
            frame->serial = node->serial;
            return BK_OK;
        }
    }
    return BK_ERR_NOT_FOUND;
}

bk_err_t h264_stream_hub_reader_get_lag(h264_stream_hub_reader_t reader,
                                        uint32_t *lag_frames)
{
    uint64_t newest;
    uint32_t lag = 0U;

    if (reader == NULL || lag_frames == NULL)
    {
        return BK_ERR_PARAM;
    }
    if (reader->closed || !s_hub.initialized || s_hub.closing ||
        reader->generation != s_hub.generation)
    {
        return BK_ERR_STATE;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    if (s_hub.count > 0U)
    {
        newest = h264_hub_node_at(s_hub.count - 1U, NULL)->serial;
        if (reader->next_serial <= newest)
        {
            lag = (uint32_t)(newest - reader->next_serial + 1U);
        }
    }
    (void)rtos_unlock_mutex(&s_hub.lock);

    *lag_frames = lag;
    return BK_OK;
}

bk_err_t h264_stream_hub_reader_acquire(h264_stream_hub_reader_t reader,
                                        h264_stream_hub_frame_t *frame,
                                        uint32_t timeout_ms)
{
    uint32_t elapsed = 0U;
    bk_err_t ret;

    if (reader == NULL || frame == NULL || reader->closed)
    {
        return BK_ERR_PARAM;
    }
    os_memset(frame, 0, sizeof(*frame));
    for (;;)
    {
        if (!s_hub.initialized)
        {
            return BK_ERR_STATE;
        }
        if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
        {
            return BK_FAIL;
        }
        ret = h264_hub_reader_try_acquire(reader, frame);
        (void)rtos_unlock_mutex(&s_hub.lock);
        if (ret != BK_ERR_NOT_FOUND)
        {
            return ret;
        }
        if (elapsed >= timeout_ms)
        {
            return BK_ERR_TIMEOUT;
        }
        rtos_delay_milliseconds(5U);
        elapsed += 5U;
    }
}

bk_err_t h264_stream_hub_reader_seek_latest_idr(h264_stream_hub_reader_t reader)
{
    uint32_t i;
    h264_hub_node_t *node;

    if (reader == NULL || reader->holding || !s_hub.initialized)
    {
        return BK_ERR_PARAM;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    if (reader->generation != s_hub.generation || s_hub.closing)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_STATE;
    }
    for (i = s_hub.count; i > 0U; i--)
    {
        node = h264_hub_node_at(i - 1U, NULL);
        if (node->valid && node->is_idr)
        {
            reader->next_serial = node->serial;
            reader->has_source_sequence = false;
            (void)rtos_unlock_mutex(&s_hub.lock);
            return BK_OK;
        }
    }
    reader->next_serial = s_hub.next_serial;
    reader->has_source_sequence = false;
    (void)rtos_unlock_mutex(&s_hub.lock);
    return BK_ERR_NOT_FOUND;
}

bk_err_t h264_stream_hub_reader_seek_idr_before(
    h264_stream_hub_reader_t reader, uint64_t aon_timestamp_ms)
{
    uint32_t i;
    h264_hub_node_t *candidate = NULL;

    if (reader == NULL || reader->holding || !s_hub.initialized)
    {
        return BK_ERR_PARAM;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    if (reader->generation != s_hub.generation || s_hub.closing)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_STATE;
    }
    for (i = 0U; i < s_hub.count; i++)
    {
        h264_hub_node_t *node = h264_hub_node_at(i, NULL);
        if (node->valid && node->is_idr &&
            node->aon_timestamp_ms <= aon_timestamp_ms)
        {
            candidate = node;
        }
    }
    if (candidate == NULL)
    {
        (void)rtos_unlock_mutex(&s_hub.lock);
        return BK_ERR_NOT_FOUND;
    }
    reader->next_serial = candidate->serial;
    reader->has_source_sequence = false;
    (void)rtos_unlock_mutex(&s_hub.lock);
    return BK_OK;
}

bk_err_t h264_stream_hub_get_stats(h264_stream_hub_stats_t *stats)
{
    if (stats == NULL || !s_hub.initialized)
    {
        return BK_ERR_PARAM;
    }
    if (rtos_lock_mutex(&s_hub.lock) != BK_OK)
    {
        return BK_FAIL;
    }
    *stats = s_hub.stats;
    (void)rtos_unlock_mutex(&s_hub.lock);
    return BK_OK;
}
