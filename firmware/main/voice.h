// Voice commands, recognised on the board with no internet: Espressif's speech-command model
// (ESP-SR MultiNet7, English) listens for a fixed list of phrases (voice_phrases.h: the engine's
// commands, with each timer length spelled out). It only listens while the screen is double-tapped
// and held (pet_state_t.listen_held). That's press-to-talk on purpose, so it never acts on talk it
// overhears. The phrase it heard goes to pet_heard(), which knows what the commands mean.
#pragma once

#include <stdbool.h>
#include <stdint.h>

void voice_init(void);    // loads the model in the background (ready a few seconds after start-up)
bool voice_ready(void);   // true once the model is loaded
void voice_begin(void);   // the finger went down: start listening (call from the main loop)
void voice_end(void);     // it came up: finish making out what was already said, then stop
// How the last listen went, reported once: true when it's over, with `words` set to the phrase for
// pet_heard() ("" if it didn't catch a command)
bool voice_take(const char** words);
// For the mic task: 16 kHz mono samples go in while it's listening (both are cheap to call otherwise)
bool voice_wants_audio(void);
void voice_feed(const int16_t* samples, int n);
