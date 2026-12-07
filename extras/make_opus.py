# /// script
# dependencies = ["av"]
# ///
"""Any audio file (mp3, wav, opus, m4a, flac, ...) -> DualSense speaker Opus: 48 kHz stereo,
160 kb/s CBR, 10 ms frames, so every packet is exactly the 200 bytes one speaker report carries.

    uv run extras/make_opus.py in.mp3 extras/data/sound.opus
"""
import shutil
import sys

import av


def packet_sizes(path):
    with av.open(path) as f:
        return f.streams.audio[0].codec_context.name, [p.size for p in f.demux(audio=0) if p.size]


src, dst = sys.argv[1], sys.argv[2]
codec, sizes = packet_sizes(src)
if codec == "opus" and sizes and set(sizes) == {200}:   # already converted: re-encoding would squeeze twice
    shutil.copyfile(src, dst)
    print(f"{dst}: already 200-byte Opus, copied ({len(sizes)} packets, {len(sizes) / 100:.2f} s)")
    sys.exit(0)

with av.open(src) as inp, av.open(dst, "w", format="ogg") as out:
    enc = out.add_stream("libopus", rate=48000, layout="stereo",
                         options={"vbr": "off", "frame_duration": "10", "application": "audio"})
    enc.bit_rate = 160000
    # The pad plays one 10 ms frame per 10.667 ms report: squeeze 10.667 ms of audio into each
    # frame (resample to 45 kHz, label it 48 kHz) so pitch and speed come out right.
    squeeze = av.AudioResampler(format="s16", layout="stereo", rate=45000)
    frames = (f for fr in inp.decode(audio=0) for f in squeeze.resample(fr))
    for f in [*frames, *squeeze.resample(None)]:
        f.sample_rate, f.pts = 48000, None
        out.mux(enc.encode(f))
    out.mux(enc.encode(None))

sizes = packet_sizes(dst)[1]   # the ESP32 skips anything that isn't 200 bytes
bad = [s for s in sizes if s != 200]
print(f"{dst}: {len(sizes)} packets, {len(sizes) / 100:.2f} s" + (f", {len(bad)} NOT 200 bytes" if bad else ""))
sys.exit(1 if bad else 0)
