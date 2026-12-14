# Warm-buffer attempt on limo003367

At 20:12–20:13 Asia/Shanghai on 11 December 2026, the verified Dabai and Tmini Plus ran in device-isolated processes. The GPU warmed the LeLaN model on a generated image before either sensor provided test data. The camera requested its vendor-profile 640×480 MJPEG stream at 30 Hz. In the two-second selection window it delivered only sequence 0, already 264.27 ms old at dequeue. The selector discarded this buffer and gave the model zero RGB bytes. No live prediction or paired decision exists for this attempt. All 51 scanner rows and the individual component diagnostics were kept. The final host check confirmed release of both sensors. No chassis command was sent.

[Camera buffer log](camera.stderr) · [LiDAR stream](scan.json) · [Completion](completion.json) · [Device-release evidence](postcheck.json) · [Selection procedure](../warm_procedure.md)

The scan observer received 51 messages at 10.05 Hz. The SDK log contained 1 checksum-error lines. The observer reported 0 invalid timestamps and 0 stale scan messages at their callbacks.
