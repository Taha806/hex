#!/usr/bin/env python3
"""Writes firmware/main/voice_phrases.h: what the board listens for (voice.c), each with its sounds
spelled for the speech model (ESP-SR MultiNet7's alphabet, from g2p_en, as esp-sr/tool/multinet_g2p.py
does) and what it means to the engine (pet_heard).

The model's own spelling of typed phrases gets some words wrong (it missed "five minutes" though it heard
every sound), so the sounds are worked out here and built in.

    python3 -m venv ~/.venvs/hex-g2p && ~/.venvs/hex-g2p/bin/pip install g2p_en
    ~/.venvs/hex-g2p/bin/python scripts/voice_phrases.py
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


# Focus sessions, the alarm clock, reminders: spelled by g2p like the rest, with what they mean
SPOKEN = [
    ("my alarms", "my alarms"),
    ("show my alarms", "show my alarms"),
    ("set a timer", "set a timer"),
    ("start a timer", "start a timer"),
    ("set an alarm", "set an alarm"),
    ("wake me up", "wake me up"),
    ("remind me", "remind me"),
    ("set a reminder", "set a reminder"),
    ("focus", "focus"),
    ("lets focus", "focus"),
    ("start a focus session", "focus"),
    ("focus for fifteen minutes", "focus for 15 minutes"),
    ("focus for thirty minutes", "focus for 30 minutes"),
    ("focus for forty five minutes", "focus for 45 minutes"),
    ("focus for fifty minutes", "focus for 50 minutes"),
    ("focus for an hour", "focus for 1 hour"),
    ("stop focusing", "stop focusing"),
    ("take a break", "take a break"),
    ("wake me up at five", "wake me up at 5:00 am"),
    ("set an alarm for five", "set an alarm for 5:00"),
    ("wake me up at five thirty", "wake me up at 5:30 am"),
    ("set an alarm for five thirty", "set an alarm for 5:30"),
    ("wake me up at six", "wake me up at 6:00 am"),
    ("set an alarm for six", "set an alarm for 6:00"),
    ("wake me up at six thirty", "wake me up at 6:30 am"),
    ("set an alarm for six thirty", "set an alarm for 6:30"),
    ("wake me up at seven", "wake me up at 7:00 am"),
    ("set an alarm for seven", "set an alarm for 7:00"),
    ("wake me up at seven thirty", "wake me up at 7:30 am"),
    ("set an alarm for seven thirty", "set an alarm for 7:30"),
    ("wake me up at eight", "wake me up at 8:00 am"),
    ("set an alarm for eight", "set an alarm for 8:00"),
    ("wake me up at eight thirty", "wake me up at 8:30 am"),
    ("set an alarm for eight thirty", "set an alarm for 8:30"),
    ("wake me up at nine", "wake me up at 9:00 am"),
    ("set an alarm for nine", "set an alarm for 9:00"),
    ("wake me up at nine thirty", "wake me up at 9:30 am"),
    ("set an alarm for nine thirty", "set an alarm for 9:30"),
    ("cancel the alarm", "cancel the alarm"),
    ("turn off the alarm", "turn off the alarm"),
    ("stop the alarm", "stop the alarm"),
    ("snooze", "snooze"),
    ("when is my alarm", "when is my alarm"),
    ("remind me in five minutes", "remind me in 5 minutes"),
    ("remind me in ten minutes", "remind me in 10 minutes"),
    ("remind me in fifteen minutes", "remind me in 15 minutes"),
    ("remind me in twenty minutes", "remind me in 20 minutes"),
    ("remind me in thirty minutes", "remind me in 30 minutes"),
    ("remind me in an hour", "remind me in 1 hour"),
    ("cancel the reminder", "cancel the reminder"),
]

# How the board actually heard some of them (from its logs): taken as well, so a near miss of a common one
# still lands. (sounds, meaning)
HEARD = [
    ("focus", "FbKkZ", "focus"),
    ("my alarms", "MicnRMZ", "my alarms"),
    ("set a timer", "fT c TiMk", "set a timer"),
]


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
    for m in (1, 2, 3, 5, 10, 15, 20, 30):  # (said without the "set a")
        unit = "minute" if m == 1 else "minutes"
        out.append((f"timer for {WORDS[m]} {unit}", f"set a timer for {m} {unit}"))
    out += [("set a timer for an hour", "set a timer for 1 hour"), ("set a timer for one hour", "set a timer for 1 hour"),
            ("one hour timer", "set a timer for 1 hour"), ("set a timer for two hours", "set a timer for 2 hours"),
            ("set a timer for an hour and a half", None), ("set a timer for half an hour", None)]
    out += [(p, None) for p in ("how long is left", "how much time is left", "time left", "stop", "stop the timer",
                                "cancel the timer", "cancel", "be quiet", "unmute", "good night", "good morning",
                                "good boy", "good girl", "good job", "well done", "i love you", "love you")]
    # the little tools
    out += [(p, None) for p in ("play a game", "lets play a game", "play the maze", "maze game", "roll a dice", "roll the dice", "roll a die", "flip a coin", "heads or tails",
                                "yes or no", "should i do it", "start the stopwatch", "start a stopwatch",
                                "stop the stopwatch", "stopwatch", "open the stopwatch",
                                "how long has it been")]
    # alarms, said shorter ("alarm for seven") as well as in full (in SPOKEN)
    for h in (5, 6, 7, 8, 9):
        for half in (False, True):
            when = f"{WORDS[h]} thirty" if half else WORDS[h]
            means = f"set an alarm for {h}:{'30' if half else '00'}"
            out.append((f"alarm for {when}", means))
    out += [("new alarm", "set an alarm"), ("alarms", "my alarms")]
    return out


def main():
    g2p = G2p()
    rows = []
    for say, means in phrases():
        sounds = "".join(ALPHABET[c] for c in g2p(say) if c in ALPHABET)
        rows.append((say, sounds, means or say))
    for say, means in SPOKEN:
        sounds = "".join(ALPHABET[c] for c in g2p(say) if c in ALPHABET)
        rows.append((say, sounds, means))
    rows += HEARD
    # "alarm" said without its R (as most of the UK says it: uh-LAHM): the dictionary only has the American
    # one, and alarms were the phrases he missed most
    rows += [(say, sounds.replace("LnRM", "LnM"), means) for say, sounds, means in list(rows) if "LnRM" in sounds]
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
