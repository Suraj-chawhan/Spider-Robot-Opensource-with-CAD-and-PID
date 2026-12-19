"""Original synthesised soundtrack for the promo video (no samples, no copyright).
uv run tools/make_music.py [--seconds 75] [--drop 10]   ->  renders/video/music.wav

120 BPM electronic track in A minor (Am - F - C - G):
  0 .. drop     ambient pad + rising noise sweep (+ soft arpeggio in the last bars)
  drop          impact hit, then four-on-the-floor kick, clap, hats, pulsing bass, pad, arpeggio
  last 6 s      drums stop, pad rings out, fade
"""
import argparse, os, wave
import numpy as np

SR = 44100
BPM = 120.0
BEAT = 60.0 / BPM

def note(n):                                   # MIDI note -> Hz
    return 440.0 * 2 ** ((n - 69) / 12)

CHORDS = [(57, 60, 64), (53, 57, 60), (48, 52, 55), (55, 59, 62)]   # Am F C G
ROOTS = [45, 41, 36, 43]

def env_adsr(n, a, d, s, r, sustain_len):
    t = np.arange(n) / SR
    e = np.where(t < a, t / max(a, 1e-6), 1.0)
    e = np.where((t >= a) & (t < a + d), 1 - (1 - s) * (t - a) / max(d, 1e-6), e)
    e = np.where((t >= a + d) & (t < sustain_len), s, e)
    e = np.where(t >= sustain_len, s * np.exp(-(t - sustain_len) / max(r, 1e-6)), e)
    return e

def pad(total):
    out = np.zeros((total, 2))
    bar = 4 * BEAT
    nbars = int(np.ceil(total / SR / bar))
    for b in range(nbars):
        ch = CHORDS[b % 4]
        start = int(b * bar * SR); n = int((bar + 1.5) * SR)
        t = np.arange(n) / SR
        e = env_adsr(n, 0.6, 0.5, 0.8, 0.9, bar)
        for k, m in enumerate(ch + (ch[0] + 12,)):
            for det, pan in ((-0.12, 0.25), (0.12, 0.75)):        # two detuned voices, spread L/R
                f = note(m) * 2 ** (det / 12)
                w = (np.sin(2 * np.pi * f * t) + 0.35 * np.sin(4 * np.pi * f * t) + 0.12 * np.sin(6 * np.pi * f * t))
                w *= e * 0.045
                seg = out[start:start + n]
                L = min(len(seg), n)
                seg[:L, 0] += w[:L] * (1 - pan) * 2
                seg[:L, 1] += w[:L] * pan * 2
    return out

def kick(n=int(0.35 * SR)):
    t = np.arange(n) / SR
    f = 45 + 120 * np.exp(-t * 35)
    ph = 2 * np.pi * np.cumsum(f) / SR
    return np.sin(ph) * np.exp(-t * 9) * 0.9

def clap(n=int(0.25 * SR), rng=np.random.default_rng(3)):
    t = np.arange(n) / SR
    x = rng.standard_normal(n)
    x = x - np.concatenate([[0], x[:-1]]) * 0.6                    # brighten
    e = np.exp(-t * 22) * (1 + 0.6 * (np.sin(2 * np.pi * 90 * t) > 0))
    return x * e * 0.22

def hat(n=int(0.06 * SR), rng=np.random.default_rng(5)):
    t = np.arange(n) / SR
    x = rng.standard_normal(n); x = x - np.concatenate([[0], x[:-1]])
    return x * np.exp(-t * 70) * 0.06

def bass_note(m, n):
    t = np.arange(n) / SR
    f = note(m)
    w = np.sin(2 * np.pi * f * t) + 0.5 * np.sin(4 * np.pi * f * t) + 0.2 * np.sin(2 * np.pi * f * 0.5 * t)
    return np.tanh(1.5 * w) * np.exp(-t * 6) * 0.30

def pluck(m, n):
    t = np.arange(n) / SR
    f = note(m)
    w = np.sin(2 * np.pi * f * t) + 0.3 * np.sin(6 * np.pi * f * t)
    return w * np.exp(-t * 9) * 0.10

def add(buf, x, at, pan=0.5):
    i = int(at * SR)
    if i >= len(buf): return
    L = min(len(x), len(buf) - i)
    buf[i:i + L, 0] += x[:L] * (1 - pan) * 2
    buf[i:i + L, 1] += x[:L] * pan * 2

def make(seconds=75.0, drop=10.0):
    total = int(seconds * SR)
    mix = pad(total)
    rng = np.random.default_rng(1)
    # rising noise sweep into the drop
    rs, re = drop - 4.0, drop
    n = int((re - rs) * SR); t = np.linspace(0, 1, n)
    noise = rng.standard_normal(n); noise = noise - np.concatenate([[0], noise[:-1]]) * (1 - t)
    add(mix, noise * t ** 2.5 * 0.10, rs, 0.5)
    # impact at the drop
    n = int(2.5 * SR); t = np.arange(n) / SR
    boom = np.sin(2 * np.pi * (38 + 60 * np.exp(-t * 6)) * t) * np.exp(-t * 2.2) * 0.8
    add(mix, boom, drop, 0.5)
    end_beat = seconds - 6.0
    step = BEAT / 4                                                   # 16th notes
    i = 0
    arp_pat = [0, 1, 2, 3, 2, 1, 2, 3]
    while i * step < seconds:
        tt = i * step
        bar = int(tt // (4 * BEAT)); beat_pos = i % 16
        ch = CHORDS[bar % 4]
        # arpeggio: softly from 4 s before the drop, full after
        if tt >= drop - 4.0 and tt < end_beat + 2:
            m = (ch + (ch[0] + 12,))[arp_pat[i % 8]] + 12
            vol = 0.5 if tt < drop else 1.0
            add(mix, pluck(m, int(0.3 * SR)) * vol, tt, 0.3 if i % 2 else 0.7)
        if drop <= tt < end_beat:
            if beat_pos % 4 == 0: add(mix, kick(), tt, 0.5)
            if beat_pos in (4, 12): add(mix, clap(), tt, 0.5)
            if beat_pos % 2 == 1: add(mix, hat(), tt, 0.62)
            if beat_pos % 2 == 0:                                     # pulsing 8th-note bass
                add(mix, bass_note(ROOTS[bar % 4] + (12 if beat_pos in (6, 14) else 0), int(0.24 * SR)), tt, 0.5)
        i += 1
    # simple stereo delay on the whole mix
    d = int(0.375 * SR)
    wet = np.zeros_like(mix); wet[d:, 0] = mix[:-d, 1] * 0.25; wet[d:, 1] = mix[:-d, 0] * 0.25
    mix += wet
    # fades + soft limiter
    t = np.arange(total) / SR
    fade = np.clip(t / 1.5, 0, 1) * np.clip((seconds - t) / 4.0, 0, 1)
    mix *= fade[:, None]
    mix = np.tanh(mix * 1.3) / np.tanh(1.3)
    mix /= max(1e-9, np.max(np.abs(mix))) / 0.89
    return mix

if __name__ == "__main__":
    ap = argparse.ArgumentParser(); ap.add_argument("--seconds", type=float, default=75.0); ap.add_argument("--drop", type=float, default=10.0)
    a = ap.parse_args()
    out_dir = os.path.join(os.path.dirname(os.path.dirname(os.path.abspath(__file__))), "renders", "video")
    os.makedirs(out_dir, exist_ok=True)
    mix = make(a.seconds, a.drop)
    path = os.path.join(out_dir, "music.wav")
    with wave.open(path, "wb") as w:
        w.setnchannels(2); w.setsampwidth(2); w.setframerate(SR)
        w.writeframes((mix * 32767).astype("<i2").tobytes())
    print("wrote", path, f"{a.seconds:.1f} s")
