// Bluetooth: Hex shows itself to Macs nearby with Hex open, so the two Hexes find each other and
// play as friends without the cable (the Mac's FriendRadio.swift is the other end).
//
// It advertises the friends service with its name, "HexB-" and its Hex's id in hex digits (the
// "B" tells a Mac it's a board, which only waits to be connected to: the Mac always connects).
// A Mac that's stayed close for a few seconds connects, subscribes to the outbox, and writes
// "@id <its Hex's id>" to the inbox; from then on the engine's friend messages go back and forth,
// the same ones the cable carries (link.h), in chunks: a first byte of "+" (more to come) or "."
// (the end), then the text.
//
// One friend at a time, and the cable wins: with a Mac's Hex near over USB, Bluetooth's waits.
// Bluetooth goes off while it naps (light sleep can't keep it) and while Wi-Fi's on (they'd share
// the radio and the fast memory), and comes back after.
#pragma once

#include <stdbool.h>
#include <stdint.h>

#include "pet.h"

typedef enum { RADIO_HOLD_NAP = 1, RADIO_HOLD_WIFI = 2 } radio_hold_t;

void radio_start(uint32_t my_id);             // once, from the pet task, once the pet exists
void radio_hold(radio_hold_t why, bool on);   // off until every hold's let go (on: off at once)
bool radio_update(pet_t* pet, bool cable);    // the pet task, every frame: a friend's messages in, and near
bool radio_send(const char* msg);             // a friend message out; false: no friend over the air
