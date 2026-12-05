#!/usr/bin/env python3
"""Writes firmware/main/voice_phrases.h: what the board listens for (voice.c), each with its sounds
spelled for the speech model (ESP-SR MultiNet7's alphabet, from g2p_en, as esp-sr/tool/multinet_g2p.py
does) and what it means to the engine (pet_heard).

The model's own spelling of typed phrases gets some words wrong (it missed "five minutes" though it heard
every sound), so the sounds are worked out here and built in.

    python3 -m venv /tmp/g2p && /tmp/g2p/bin/pip install g2p_en
    /tmp/g2p/bin/python scripts/voice_phrases.py
"""
import os

from g2p_en import G2p

# esp-sr/tool/multinet_g2p.py's alphabet: ARPAbet -> the model's letters
ALPHABET = {"AE1": "a", "N": "N", " ": " ", "OW1": "b", "V": "V", "AH0": "c", "L": "L", "F": "F", "EY1": "d", "S": "S",
            "B": "B", "R": "R", "AO1": "e", "D": "D", "AH1": "c", "EH1": "f", "OW0": "b", "IH0": "g", "G": "G", "HH": "h",
            "K": "K", "IH1": "g", "W": "W", "AY1": "i", "T": "T", "M": "M", "Z": "Z", "DH": "j", "ER0": "k", "P": "P",
            "NG": "l", "IY1": "m", "AA1": "n", "Y": "Y", "UW1": "o", "IY0": "m", "EH2": "f", "CH": "p", "AE0": "a",
            "JH": "q", "ZH": "r", "AA2": "n", "SH": "s", "AW1": "t", "OY1": "u", "AW2": "t", "IH2": "g", "AE2": "a",
            "EY2": "d", "ER1": "k", "TH": "v", "UH1": "w", "UW2": "o", "OW2": "b", "AY2": "i", "UW0": "o", "AH2": "c",
            "EH0": "f", "AW0": "t", "AO2": "e", "AO0": "e", "UH0": "w", "UH2": "w", "AA0": "n", "AY0": "i", "IY2": "m",
            "EY0": "d", "ER2": "k", "OY2": "u", "OY0": "u"}

WORDS = {1: "one", 2: "two", 3: "three", 4: "four", 5: "five", 6: "six", 7: "seven", 8: "eight", 9: "nine", 10: "ten",
         12: "twelve", 15: "fifteen", 20: "twenty", 25: "twenty five", 30: "thirty", 40: "forty", 45: "forty five",
         60: "sixty", 90: "ninety"}


def phrases():
    out = [("what time is it", None), ("whats the time", "what's the time"), ("what is the time", None),
           ("tell me the time", None)]
    for m in (1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 12, 15, 20, 25, 30, 40, 45, 60, 90):
        unit = "minute" if m == 1 else "minutes"
        means = f"set a timer for {m} {unit}"
        # (two ways each: near-alike phrases compete, and the more there are the less sure it is of any)
        out += [(f"set a timer for {WORDS[m]} {unit}", means), (f"{WORDS[m]} minute timer", means)]
    for s in (10, 15, 20, 30, 45, 90):
        means = f"set a timer for {s} seconds"
        out += [(f"set a timer for {WORDS[s]} seconds", means), (f"{WORDS[s]} second timer", means)]
    out += [("set a timer for an hour", "set a timer for 1 hour"), ("set a timer for one hour", "set a timer for 1 hour"),
            ("one hour timer", "set a timer for 1 hour"), ("set a timer for two hours", "set a timer for 2 hours"),
            ("set a timer for an hour and a half", None), ("set a timer for half an hour", None)]
    out += [(p, None) for p in ("how long is left", "how much time is left", "time left", "stop", "stop the timer",
                                "cancel the timer", "cancel", "be quiet", "unmute", "good night", "good morning",
                                "good boy", "good girl", "good job", "well done", "i love you", "love you")]
    return out


def main():
    g2p = G2p()
    rows = []
    for say, means in phrases():
        sounds = "".join(ALPHABET[c] for c in g2p(say) if c in ALPHABET)
        rows.append((say, sounds, means or say))
    path = os.path.join(os.path.dirname(__file__), "..", "firmware", "main", "voice_phrases.h")
    with open(path, "w") as f:
        f.write("// What the board listens for: the phrase, its sounds for the speech model, what it means to\n")
        f.write("// the engine. Written by scripts/voice_phrases.py (edit the list there and run it again).\n")
        f.write("#pragma once\n\n")
        f.write("typedef struct {\n    const char* say;\n    const char* sounds;\n    const char* means;\n} voice_phrase_t;\n\n")
        f.write("static const voice_phrase_t kVoicePhrases[] = {\n")
        for say, sounds, means in rows:
            f.write(f'    {{"{say}", "{sounds}", "{means}"}},\n')
        f.write("};\n")
    print(f"{len(rows)} phrases -> {os.path.normpath(path)}")


if __name__ == "__main__":
    main()
