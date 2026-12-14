# Mission sounds

Mission control plays these with `aplay` (16-bit PCM WAV). Record them in the team's voice and put
them here; a missing file is logged and skipped, so the mission also runs without them.

| File | Played | Says |
| --- | --- | --- |
| `found.wav` | ALERT | "I found it, follow me." |
| `follow.wav` | GUIDE, while waiting for the user (every 10 s) | "Please follow me." |
| `arrived.wav` | ARRIVED | "Here it is." |
| `failed.wav` | FAILED, back at the start pose | "Sorry, I could not find it." |
| `repeat.wav` | speech_command, empty transcript | "Could you say that again?" |
| `unknown.wav` | speech_command, unknown object | "I don't know that object." |

The files here are text-to-speech placeholders (Windows `System.Speech`, 16 kHz mono 16-bit), so
the robot talks from day one. To use the team's voice instead, record over them:
`arecord -f S16_LE -r 16000 -c 1 -d 3 found.wav`
