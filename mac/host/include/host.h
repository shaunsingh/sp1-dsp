#ifndef SP1_HOST_H
#define SP1_HOST_H

#include "chain.h"

#include <CoreAudio/CoreAudio.h>

// core audio in place of usb and i2s: any rate and any buffer size around the 48 khz, 64 frame chain
// the tap and the output share the clock of one aggregate device, so there is no drift for the asrc to follow
typedef struct sp1_host sp1_host_t;

typedef struct {
    uint64_t cycles;     // io cycles since start
    uint64_t starved;    // frames of silence the resampler had to make up
    uint64_t dropped;    // device frames that found the queue full
    uint64_t heard;      // host time of the last sound, zero before the first
    float load;          // worst share of a cycle since the last call
    float peak;          // of the output since the last call, linear
} sp1_host_stats_t;

// null for a rate outside 8 to 384 khz
sp1_host_t *_Nullable sp1_host_create(double rate);
void sp1_host_destroy(sp1_host_t *_Nullable h);
sp1_panel_t *_Nonnull sp1_host_panel(sp1_host_t *_Nonnull h);

// the volume control of the device comes after us and stays with the user
// it only sets the loudness curve here, the headroom the chain took is handed back up to the ceiling
void sp1_host_set_volume(sp1_host_t *_Nonnull h, float volume_db, sp1_output_mode_t route);

// which buffer of the io cycle is the tap, and the two output channels to play on, counted across all buffers
void sp1_host_set_layout(sp1_host_t *_Nonnull h, uint32_t tap_buffer, uint32_t left, uint32_t right);

// interleaved stereo at the device rate, in place is fine
void sp1_host_render(sp1_host_t *_Nonnull h, const float *_Nonnull in, float *_Nonnull out, uint32_t frames);

// client data is the host
OSStatus sp1_host_io(AudioObjectID device, const AudioTimeStamp *_Nonnull now, const AudioBufferList *_Nonnull in,
                     const AudioTimeStamp *_Nonnull in_time, AudioBufferList *_Nonnull out,
                     const AudioTimeStamp *_Nonnull out_time, void *_Nullable host);

// only the tap is read: an output with a microphone next to it must not open that one too
OSStatus sp1_host_mute_other_inputs(AudioObjectID device, AudioDeviceIOProcID _Nonnull io, uint32_t tap_buffer, uint32_t buffers);

// one reader
sp1_host_stats_t sp1_host_take_stats(sp1_host_t *_Nonnull h);

#endif
