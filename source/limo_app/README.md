# limo_app

The LIMO-NAV app. It shows the robot's map, lets you pick an object (or a spot) for the robot to drive to, and has a Tests page that starts every test and job the robot offers. It runs as a web page served by the robot itself, and can also be built for Android.

## Use it

- **On the robot:** open `http://<robot>:8000/app/` and enter the token. A link with `?token=<token>` logs in straight away, and `&page=tests` opens the Tests page.
- **In the sim:** start `testing/limo_navigation/scripts/run_sim.sh connect`, then open `http://localhost:8010/app/` (token `sim`). This needs a connector started with `--app` (see below).

## What is on the screen

- **Map:**
  - walls drawn as straight lines (`/map/walls`), the objects of the object map, and the robot.
  - Tap an object (or long-press a spot), then press **Go**.
- **Find:** type a class (`chair`), or a sentence (`find the bottle`), which goes through the same parser as speech.
- **STOP:** turns the e-stop on. **Release e-stop** turns it off.
- **Start:** shown when no mission runs and the robot has the `robot` job. It starts the whole stack on a saved map.
- **Tests (flask icon):**
  - every job with its parameters, its needs and its state, with Run / Halt buttons.
  - Below or to the right: the live log of the selected job, with the last `PASS` / `FAIL` line as its verdict.
  - `test_units` runs every unit suite of the project.

While the app is open it calls `monitor` every second. That is the connector's watchdog signal: if the app goes away, tasks it started are halted and the e-stop goes on after 3 s.

## Build

```bash
flutter pub get
flutter test
flutter build web --release --base-href /app/     # Git Bash on Windows: prefix MSYS_NO_PATHCONV=1
```

`source/limo_docker/sync.sh` builds the web app and puts it in the robot image, where the connector serves it (`--app DIR` / `LIMO_APP_DIR`). CanvasKit is loaded from Google's CDN. For a robot without internet, build with `--no-web-resources-cdn` and keep `build/web/canvaskit`.

## Code

- `lib/api.dart`: the connector's HTTP API (`POST /call/<name>` with the token).
- `lib/model.dart`: map grid (zlib + base64 from `map`), pose, objects, walls.
- `lib/map_view.dart`: drawing the map and handling taps.
- `lib/jobs.dart`: the jobs feed (`jobs` + `monitor`) and the Tests page.
- `lib/main.dart`: the connect screen and the home screen.
