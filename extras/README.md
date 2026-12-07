# extras: speaker sounds

Play your own sound on the DualSense speaker in 3 steps. Needs [uv](https://docs.astral.sh/uv/) once; nothing else to install (the ESP32 core already ships the flash tools).

**1. Convert** any audio file (mp3, wav, opus, m4a, flac, ...) to the pad's format:

```powershell
uv run extras/make_opus.py my_sound.mp3 extras/data/sound.opus
```

It prints `N packets, X s`. Every file in `data/` is flashed, so you can add several (`/spiffs/name.opus`). An already-converted file is just copied.

**2. Flash** `extras/data/` to the ESP32 (close the Serial Monitor first, it holds the port):

```powershell
.\extras\upload_data.ps1 COM3
```

The sketch must use *Tools → Partition Scheme → Huge APP* (about 44 s of audio fits).

**3. Play** it from your sketch:

```cpp
#include <SPIFFS.h>
SPIFFS.begin();                          // in setup()
ps5.speakerPlay("/spiffs/sound.opus");   // volume 0..100 as 2nd arg
```

In `testEverything`, **D-pad Down** plays `sound.opus` (press again to stop).

| File | What |
|---|---|
| `make_opus.py` | audio → Ogg Opus, 48 kHz stereo, 160 kb/s CBR, 10 ms frames (200-byte packets). Speeds the audio up by 48/45 because the pad plays one 10 ms frame per 10.667 ms report. |
| `upload_data.ps1` | `data/` → SPIFFS image (mkspiffs) → flash at 0x310000 (esptool). |
| `data/sound.opus` | sample chime. |
