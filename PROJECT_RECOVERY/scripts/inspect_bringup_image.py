#!/usr/bin/env python3
"""Find ROS launch definitions in an inactive local Docker image streamed as an archive."""
import argparse
import hashlib
import json
from pathlib import PurePosixPath
import re
import subprocess
import tarfile


def scan_image(image):
    layers = {}
    manifest = None
    with subprocess.Popen(["docker", "image", "save", image], stdout=subprocess.PIPE) as docker:
        try:
            with tarfile.open(fileobj=docker.stdout, mode="r|*") as archive:
                for member in archive:
                    if not member.isfile():
                        continue
                    if member.name == "manifest.json":
                        manifest = json.load(archive.extractfile(member))
                        continue
                    if not (member.name.endswith("/layer.tar") or member.name.startswith("blobs/")):
                        continue
                    changes = []
                    try:
                        layer = tarfile.open(fileobj=archive.extractfile(member), mode="r|*")
                    except tarfile.ReadError:
                        continue  # OCI JSON blobs also live next to layers
                    with layer:
                        for item in layer:
                            path = PurePosixPath(item.name)
                            if path.name.startswith(".wh."):
                                changes.append(("remove", str(path)))
                            elif (item.isfile() and item.size < 1024*1024 and
                                  (str(path).endswith("/share/limo_jazzy_bringup/launch/" + path.name)
                                   or "/share/limo_base/launch/" in str(path)
                                   or "/share/limo_lab/launch/" in str(path)
                                   or ("guard" in path.name and path.suffix in {".py", ".yaml", ".cpp"}
                                       and "limo" in str(path).lower())
                                   or str(path) == "usr/lib/os-release")):
                                raw = layer.extractfile(item).read()
                                lines = raw.decode("utf8", errors="replace").splitlines()
                                selected = ("PRETTY_NAME=" if path.name == "os-release" else
                                            r"package\s*=|executable\s*=|get_package_share_directory|"
                                            r"launch\.py|cmd_vel|watchdog|guard|timeout|stale|max_linear|max_angular|"
                                            r"create_timer|publish\(|remap|create_subscription")
                                changes.append(("put", str(path), {
                                    "sha256": hashlib.sha256(raw).hexdigest(),
                                    "relevant_lines": [{"line": n, "text": line.strip()[:260]}
                                                       for n,line in enumerate(lines, 1)
                                                       if re.search(selected, line, re.I)]}))
                    layers[member.name] = changes
        finally:
            docker.stdout.close()
        if docker.wait() != 0:
            raise RuntimeError("docker image save failed")
    if manifest is None or len(manifest) != 1:
        raise ValueError("a single-image Docker manifest is required")
    files = {}
    for layer_name in manifest[0]["Layers"]:
        changes = layers[layer_name]
        for op, key, *_ in changes:
            if op == "remove":
                path = PurePosixPath(key)
                target = path.parent if path.name == ".wh..wh..opq" else path.with_name(path.name[4:])
                files = {f:v for f,v in files.items() if f != str(target) and target not in PurePosixPath(f).parents}
        files.update({c[1]:c[2] for c in changes if c[0] == "put"})
    return {"config": manifest[0]["Config"], "tags": manifest[0]["RepoTags"], "files": files}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("image", help="locally installed image tag or ID")
    print(json.dumps(scan_image(parser.parse_args().image), indent=2))
