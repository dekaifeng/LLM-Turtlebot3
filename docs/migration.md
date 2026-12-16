# Legacy migration

The repository history is retained, but root-level legacy scripts are not the
recommended runtime path. They include blocking sleep-based motion and an unsafe
text-to-`exec` control interface. New work belongs in `turtlebot3_multimodal/`.

| Legacy path | Replacement |
|---|---|
| `/chatter` Python source text | `/turtlebot3/command` validated JSON |
| `exec(msg.data)` | strict parser and action whitelist |
| blocking movement loops | timer-driven `MotionExecutor` |
| hard-coded rosbridge address | ROS-native local command topic |
| model-generated Python | model-generated JSON only |
| no emergency-stop state | latched stop/reset services and watchdog |

The previous MediaPipe task file and legacy scripts remain in the repository
history but are not part of `turtlebot3_multimodal/`. Future perception adapters
should use a documented download-and-checksum step instead of committing model
binaries.
