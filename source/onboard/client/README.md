# limo_client
Talks to the [LIMO server](../server/) from a laptop or another program: lists the functions the robot offers and calls them. The functions come from the server (`GET /funcs`), so new server functions work here without changes.

```bash
pip install -e ".[test]"
pytest tests
```

Point it at the server with `--url` / `--token` or the environment variables `LIMO_URL` (default `http://127.0.0.1:8000`) and `LIMO_TOKEN`.

# Command line
```bash
limo funcs                                    # list functions with parameters and docs
limo call info
limo call drive linear=0.2 angular=0 duration=1
limo call stop
limo call scan step=10
limo call echo topic=/odom
limo stream odom --rate 5 --count 20          # readonly functions only; Ctrl+C to stop
limo snapshot -o frame.jpg
```
`KEY=VALUE` values are read as JSON when possible (`0.2`, `true`), otherwise as text.

In Git Bash, arguments starting with `/` are turned into Windows paths (`topic=/odom` → `C:/Program Files/Git/odom`). Use PowerShell, or prefix the command with `MSYS_NO_PATHCONV=1`.

# Python
```python
from limo_client import LimoClient

with LimoClient("http://<robot-ip>:8000", token="<secret>") as limo:
    print(limo.funcs().keys())              # what the robot offers
    help(limo.drive)                        # signature and doc from the server
    limo.drive(linear=0.2, duration=1.0)    # or limo.drive(0.2, 0.0, 1.0)
    pose = limo.odom()
    for msg in limo.stream("scan", rate=2, step=10):
        print(msg["result"]["ranges"][:5])
        break
```
- Every server function is a method, and `dir(limo)` / tab completion lists them.
- `limo.call("drive", linear=0.2)` does the same by name.
- Errors (unreachable server, wrong token, bad arguments, no data yet) raise `LimoError`.
- `drive` stops by itself after `duration`, so to keep moving call it again before that.
