// Sound in and out, on one full-duplex I2S port at 16 kHz.
//  - In: loudness from the ES7210 mic ADC (the two front mics). The engine
//    turns the level into "loud room" / "sudden noise" reactions (and finds
//    the beat in music). Which side a sound came from is worked out from the
//    two mics' timing. The same audio also goes to voice commands (voice.h).
//  - Out: the engine's own little sounds (ticks, the timer's chime, chirps;
//    never words) through the ES8311 codec and its amplifier to the speaker plug.
// Each direction runs in its own task on core 0, so the pet task never waits on audio.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "driver/i2c_master.h"
#include "esp_err.h"
#include "pet.h"

#define SPEAKER_VOLUME 75  // codec output level, 0..100. The pet's "sound.volume" setting scales on top; change this for a louder or quieter speaker

esp_err_t audio_init(i2c_master_bus_handle_t bus);  // OK if either the mics or the speaker work
bool audio_ok(void);                                // mics working
float audio_level_db(void);                         // RMS of the last 20 ms, dBFS
int audio_take_blocks(float* levels, float* onsets, int max);  // what it heard every 10 ms since last time
// Which side the last 20 ms came from (-1 left .. 1 right, as you face him) and how sure it is;
// seq counts readings, so a caller can tell a new one from the last
bool audio_direction(float* x, float* strength, uint32_t* seq);
void audio_play(pet_t* pet);                        // start playing the pet's sounds (if there's a speaker)
void audio_set_muted(bool muted);                   // the engine goes silent anyway; this mutes the DAC too
// For the nap: both codecs and the amplifier power down (he can't hear meanwhile), and come back after.
void audio_sleep(bool sleep);
