#include "host.h"

#include <AudioToolbox/AudioConverter.h>
#include <mach/mach_time.h>
#include <math.h>
#include <stdatomic.h>
#include <stddef.h>
#include <stdlib.h>
#include <string.h>
#if defined(__x86_64__)
#include <xmmintrin.h>
#endif

#define SLICE_FRAMES 512U
#define QUEUE_FRAMES 8192U // of the device rate, 21 ms at 384 khz
#define QUEUE_MASK (QUEUE_FRAMES - 1U)
// what both resampler filters and the block size hold back, measured by the rate tests
#define CUSHION_FRAMES 192.0 // at 48 khz

typedef struct { float lr[2]; } frame_t;

struct sp1_host {
    sp1_dsp_pipeline_t dsp;
    sp1_ahead_t ahead;
    sp1_spatial_state_t spatial;
    sp1_loudness_state_t loud;
    sp1_chain_t chain;
    sp1_panel_t panel;

    double rate;
    uint32_t tap_buffer, left, right;

    // same rate: one block collects while the one before it plays
    frame_t in[SP1_BLOCK_FRAMES], out[SP1_BLOCK_FRAMES];
    uint32_t pos;

    // any other rate
    AudioConverterRef up, down;
    frame_t queue[QUEUE_FRAMES];
    uint32_t rd, wr;
    frame_t silence[SP1_BLOCK_FRAMES], block[SP1_BLOCK_FRAMES];

    double ticks_per_second;
    _Atomic uint64_t cycles, starved, dropped, heard;
    _Atomic float load, peak;
};

static void add(_Atomic uint64_t *to, uint64_t n)
{
    if (n) atomic_fetch_add_explicit(to, n, memory_order_relaxed);
}

static void keep_max(_Atomic float *box, float x)
{
    float was = atomic_load_explicit(box, memory_order_relaxed);
    while (x > was && !atomic_compare_exchange_weak_explicit(box, &was, x, memory_order_relaxed, memory_order_relaxed)) {}
}

static float peak_of(const frame_t *x)
{
    float top = 0.0f;
    for (uint32_t i = 0; i < SP1_BLOCK_FRAMES; ++i)
        for (uint32_t c = 0; c < 2U; ++c) top = fmaxf(top, fabsf(x[i].lr[c]));
    return top;
}

static void run_block(sp1_host_t *h, frame_t *lr)
{
    int32_t pcm[2U * SP1_BLOCK_FRAMES];
    const bool live = peak_of(lr) > 0.0f;

    if (live) atomic_store_explicit(&h->heard, mach_absolute_time(), memory_order_relaxed);
    sp1_chain_block(&h->chain, lr->lr, pcm, live);
    // 24 bits fit a float exactly
    for (uint32_t i = 0; i < SP1_BLOCK_FRAMES; ++i)
        for (uint32_t c = 0; c < 2U; ++c) lr[i].lr[c] = (float)pcm[2U * i + c] * 0x1p-23f;
    keep_max(&h->peak, peak_of(lr));
}

static OSStatus feed_up(AudioConverterRef converter, UInt32 *packets, AudioBufferList *data,
                        AudioStreamPacketDescription **descriptions, void *user)
{
    (void)converter;
    (void)descriptions;
    sp1_host_t *h = user;
    const uint32_t at = h->rd & QUEUE_MASK, ready = h->wr - h->rd;
    uint32_t n = *packets;
    const frame_t *from = h->queue + at;

    if (n > ready) n = ready;
    if (n > QUEUE_FRAMES - at) n = QUEUE_FRAMES - at;
    if (n) {
        h->rd += n;
    } else {
        // the silence stays in the line as latency, so one gap is not followed by another
        n = *packets < SP1_BLOCK_FRAMES ? *packets : SP1_BLOCK_FRAMES;
        from = h->silence;
        add(&h->starved, n);
    }
    *packets = n;
    data->mBuffers[0].mData = (void *)(uintptr_t)from;
    data->mBuffers[0].mDataByteSize = n * (UInt32)sizeof(frame_t);
    return noErr;
}

static uint32_t convert(AudioConverterRef converter, AudioConverterComplexInputDataProc feed, sp1_host_t *h,
                        frame_t *out, uint32_t frames)
{
    AudioBufferList list = { 1, { { 2, frames * (UInt32)sizeof(frame_t), out } } };
    UInt32 got = frames;

    if (AudioConverterFillComplexBuffer(converter, feed, h, &got, &list, NULL) != noErr) got = 0U;
    if (got < frames) memset(out + got, 0, (frames - got) * sizeof(*out));
    return got;
}

static OSStatus feed_down(AudioConverterRef converter, UInt32 *packets, AudioBufferList *data,
                          AudioStreamPacketDescription **descriptions, void *user)
{
    (void)converter;
    (void)descriptions;
    sp1_host_t *h = user;

    (void)convert(h->up, feed_up, h, h->block, SP1_BLOCK_FRAMES);
    run_block(h, h->block);
    *packets = SP1_BLOCK_FRAMES;
    data->mBuffers[0].mData = h->block;
    data->mBuffers[0].mDataByteSize = sizeof(h->block);
    return noErr;
}

static void render_direct(sp1_host_t *h, const frame_t *in, frame_t *out, uint32_t frames)
{
    while (frames) {
        const uint32_t room = SP1_BLOCK_FRAMES - h->pos, n = frames < room ? frames : room;

        // in may be out
        memcpy(h->in + h->pos, in, n * sizeof(*in));
        memcpy(out, h->out + h->pos, n * sizeof(*out));
        in += n;
        out += n;
        frames -= n;
        h->pos += n;
        if (h->pos < SP1_BLOCK_FRAMES) continue;
        h->pos = 0U;
        run_block(h, h->in);
        memcpy(h->out, h->in, sizeof(h->out));
    }
}

static void render_converted(sp1_host_t *h, const frame_t *in, frame_t *out, uint32_t frames)
{
    while (frames) {
        const uint32_t n = frames < SLICE_FRAMES ? frames : SLICE_FRAMES;
        const uint32_t room = QUEUE_FRAMES - (h->wr - h->rd), take = n < room ? n : room;

        for (uint32_t i = 0; i < take; ++i) h->queue[(h->wr + i) & QUEUE_MASK] = in[i];
        h->wr += take;
        add(&h->dropped, n - take);
        (void)convert(h->down, feed_down, h, out, n);
        in += n;
        out += n;
        frames -= n;
    }
}

// subnormals in decaying filters cost far more than they are worth, the firmware flushes them too
static uint64_t flush_subnormals(void)
{
#if defined(__aarch64__)
    const uint64_t was = __builtin_arm_rsr64("FPCR");
    __builtin_arm_wsr64("FPCR", was | (UINT64_C(1) << 24));
    return was;
#elif defined(__x86_64__)
    const uint64_t was = _mm_getcsr();
    _mm_setcsr((unsigned)was | 0x8040U);
    return was;
#endif
}

static void restore_subnormals(uint64_t was)
{
#if defined(__aarch64__)
    __builtin_arm_wsr64("FPCR", was);
#elif defined(__x86_64__)
    _mm_setcsr((unsigned)was);
#endif
}

void sp1_host_render(sp1_host_t *h, const float *in, float *out, uint32_t frames)
{
    const uint64_t mode = flush_subnormals();

    if (h->up) render_converted(h, (const frame_t *)in, (frame_t *)out, frames);
    else render_direct(h, (const frame_t *)in, (frame_t *)out, frames);
    restore_subnormals(mode);
}

typedef struct { float *at; uint32_t stride, frames; } lane_t;

static lane_t find_lane(const AudioBufferList *list, uint32_t channel)
{
    for (uint32_t i = 0; i < list->mNumberBuffers; ++i) {
        const AudioBuffer *b = &list->mBuffers[i];

        if (channel < b->mNumberChannels) {
            if (!b->mData) break;
            return (lane_t){ (float *)b->mData + channel, b->mNumberChannels,
                             b->mDataByteSize / (b->mNumberChannels * (uint32_t)sizeof(float)) };
        }
        channel -= b->mNumberChannels;
    }
    return (lane_t){ 0 };
}

OSStatus sp1_host_io(AudioObjectID device, const AudioTimeStamp *now, const AudioBufferList *in,
                     const AudioTimeStamp *in_time, AudioBufferList *out, const AudioTimeStamp *out_time, void *host)
{
    (void)device;
    (void)now;
    (void)in_time;
    (void)out_time;
    sp1_host_t *h = host;
    const uint64_t began = mach_absolute_time();

    for (uint32_t i = 0; i < out->mNumberBuffers; ++i)
        if (out->mBuffers[i].mData) memset(out->mBuffers[i].mData, 0, out->mBuffers[i].mDataByteSize);
    const lane_t l = find_lane(out, h->left), r = find_lane(out, h->right);
    const AudioBuffer *tap = h->tap_buffer < in->mNumberBuffers ? &in->mBuffers[h->tap_buffer] : NULL;
    const uint32_t frames = l.at && r.at ? (l.frames < r.frames ? l.frames : r.frames) : 0U;
    const frame_t *from = tap && tap->mNumberChannels == 2U ? tap->mData : NULL;
    const uint32_t have = from ? tap->mDataByteSize / (uint32_t)sizeof(frame_t) : 0U;

    for (uint32_t done = 0; done < frames; ) {
        frame_t lr[SLICE_FRAMES];
        const uint32_t n = frames - done < SLICE_FRAMES ? frames - done : SLICE_FRAMES;
        const uint32_t got = done >= have ? 0U : have - done < n ? have - done : n;

        if (got) memcpy(lr, from + done, got * sizeof(*lr));
        memset(lr + got, 0, (n - got) * sizeof(*lr));
        sp1_host_render(h, lr->lr, lr->lr, n);
        for (uint32_t i = 0; i < n; ++i) {
            l.at[(done + i) * l.stride] = lr[i].lr[0];
            r.at[(done + i) * r.stride] = lr[i].lr[1];
        }
        done += n;
    }
    add(&h->cycles, 1U);
    if (frames) keep_max(&h->load, (float)((double)(mach_absolute_time() - began) / h->ticks_per_second * h->rate / frames));
    return noErr;
}

OSStatus sp1_host_mute_other_inputs(AudioObjectID device, AudioDeviceIOProcID io, uint32_t tap_buffer, uint32_t buffers)
{
    const AudioObjectPropertyAddress address = {
        kAudioDevicePropertyIOProcStreamUsage, kAudioObjectPropertyScopeInput, kAudioObjectPropertyElementMain,
    };
    const size_t size = offsetof(AudioHardwareIOProcStreamUsage, mStreamIsOn) + buffers * sizeof(UInt32);
    AudioHardwareIOProcStreamUsage *use = calloc(1, size);

    if (!use) return kAudio_MemFullError;
    memcpy(&use->mIOProc, &io, sizeof(io));
    use->mNumberStreams = buffers;
    for (uint32_t i = 0; i < buffers; ++i) use->mStreamIsOn[i] = i == tap_buffer;
    const OSStatus status = AudioObjectSetPropertyData(device, &address, 0, NULL, (UInt32)size, use);
    free(use);
    return status;
}

static AudioConverterRef make_converter(double from, double to)
{
    AudioStreamBasicDescription a = {
        .mSampleRate = from,
        .mFormatID = kAudioFormatLinearPCM,
        .mFormatFlags = kAudioFormatFlagsNativeFloatPacked,
        .mBytesPerPacket = sizeof(frame_t),
        .mFramesPerPacket = 1,
        .mBytesPerFrame = sizeof(frame_t),
        .mChannelsPerFrame = 2,
        .mBitsPerChannel = 32,
    };
    AudioStreamBasicDescription b = a;
    AudioConverterRef c = NULL;
    const UInt32 kind = kAudioConverterSampleRateConverterComplexity_Mastering;
    const UInt32 quality = kAudioConverterQuality_High, prime = kConverterPrimeMethod_None;

    b.mSampleRate = to;
    if (AudioConverterNew(&a, &b, &c) != noErr) return NULL;
    // the normal kind is 2 db down at 20 khz from a 96 khz device and 15 db from a 44.1 khz one
    (void)AudioConverterSetProperty(c, kAudioConverterSampleRateConverterComplexity, sizeof(kind), &kind);
    (void)AudioConverterSetProperty(c, kAudioConverterSampleRateConverterQuality, sizeof(quality), &quality);
    (void)AudioConverterSetProperty(c, kAudioConverterPrimeMethod, sizeof(prime), &prime);
    return c;
}

sp1_host_t *sp1_host_create(double rate)
{
    if (!(rate >= 8000.0 && rate <= 384000.0)) return NULL;
    sp1_host_t *h = calloc(1, sizeof(*h));
    if (!h) return NULL;

    mach_timebase_info_data_t base;
    mach_timebase_info(&base);
    h->ticks_per_second = 1e9 * base.denom / base.numer;
    h->rate = rate;
    h->right = 1U;
    h->chain.dsp = &h->dsp;
    h->chain.ahead = &h->ahead;
    h->chain.spatial = &h->spatial;
    h->chain.loud = &h->loud;
    h->chain.channels = 2U;
    sp1_chain_init(&h->chain);
    sp1_panel_init(&h->panel, &h->chain);
    if (rate != SP1_SAMPLE_RATE_HZ) {
        h->up = make_converter(rate, SP1_SAMPLE_RATE_HZ);
        h->down = make_converter(SP1_SAMPLE_RATE_HZ, rate);
        if (!h->up || !h->down) {
            sp1_host_destroy(h);
            return NULL;
        }
        h->wr = (uint32_t)ceil(CUSHION_FRAMES * rate / SP1_SAMPLE_RATE_HZ);
    }
    return h;
}

void sp1_host_destroy(sp1_host_t *h)
{
    if (!h) return;
    if (h->up) AudioConverterDispose(h->up);
    if (h->down) AudioConverterDispose(h->down);
    free(h);
}

sp1_panel_t *sp1_host_panel(sp1_host_t *h) { return &h->panel; }

void sp1_host_set_volume(sp1_host_t *h, float volume_db, sp1_output_mode_t route)
{
    sp1_panel_t *p = &h->panel;
    const float ceiling_db = route == SP1_OUT_BT_TX ? SP1_BT_CEILING_DB : 20.0f * log10f(SP1_AHEAD_CEILING);

    sp1_panel_set_route(p, (uint8_t)route);
    (void)sp1_panel_set_volume_db(p, volume_db, false);
    // no analog gain follows that could play the boost of the loudness curve above full scale, so the rest makes room
    const float trim_db = sp1_bt_ceiling_db(p->ctl.reserve_db, p->ctl.reserve_db, ceiling_db) - fmaxf(0.0f, p->ctl.loud.peak_boost_db);
    sp1_panel_set_ceiling(p, powf(10.0f, ceiling_db * 0.05f));
    sp1_panel_set_digital_trim(p, powf(10.0f, trim_db * 0.05f));
}

void sp1_host_set_layout(sp1_host_t *h, uint32_t tap_buffer, uint32_t left, uint32_t right)
{
    h->tap_buffer = tap_buffer;
    h->left = left;
    h->right = right;
}

sp1_host_stats_t sp1_host_take_stats(sp1_host_t *h)
{
    return (sp1_host_stats_t){
        .cycles = atomic_load_explicit(&h->cycles, memory_order_relaxed),
        .starved = atomic_load_explicit(&h->starved, memory_order_relaxed),
        .dropped = atomic_load_explicit(&h->dropped, memory_order_relaxed),
        .heard = atomic_load_explicit(&h->heard, memory_order_relaxed),
        .load = atomic_exchange_explicit(&h->load, 0.0f, memory_order_relaxed),
        .peak = atomic_exchange_explicit(&h->peak, 0.0f, memory_order_relaxed),
    };
}
