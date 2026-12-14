"""One frame, user-supplied object descriptions, raw proposals only. No robot interface."""
import hashlib
import json
import math
import os
from pathlib import Path
import sys
import time

ENGINES = {
    'b88716868d4f844a212f624918411236cbceb55ad6af5ff882ff468c0bce9bc6',
    'e5df2135db5ec32f8ed804d9a5f8ee9e287bc94c5bca5edfb71ed945f88b9eac',
}
REVISION = 'cbc355fb364588351c5d51c7f74465e8e7ec6f72'
THRESHOLD = .10


def prompts(values):
    queries = [' '.join(q.split()) for q in values]
    if (not 1 <= len(queries) <= 12 or any(not 1 <= len(q) <= 64 for q in queries)
            or len(set(q.casefold() for q in queries)) != len(queries)):
        raise ValueError('supply 1–12 distinct short object descriptions')
    return queries


def proposals(queries, predictions, threshold=THRESHOLD):
    rows = []
    for label, score, box in predictions:
        if not (0 <= label < len(queries) and 0 <= score <= 1 and all(map(math.isfinite, box))):
            raise ValueError('invalid prediction')
        x, y, u, v = [max(0, min(limit, n)) for n, limit in zip(box, (640, 480, 640, 480))]
        if score >= threshold and u-x >= 12 and v-y >= 12:
            rows.append(dict(query=queries[label], score=score, xyxy=[x, y, u, v]))
    return sorted(rows, key=lambda row: -row['score'])


def artifacts():
    from compute import check_isolation
    check_isolation()
    engine = hashlib.sha256(Path('/engine.plan').read_bytes()).hexdigest()
    revision = Path('/cache/models--google--owlvit-base-patch32/refs/main').read_text().strip()
    if engine not in ENGINES or revision != REVISION:
        raise ValueError('unreviewed model artifacts')
    return engine, revision


def infer(queries):
    engine, revision = artifacts()
    data = sys.stdin.buffer.read(640*480*3 + 1)
    if len(data) != 640*480*3:
        raise ValueError('expected one complete RGB8 image')
    from PIL import Image
    import torch
    from nanoowl.owl_predictor import OwlPredictor
    with torch.inference_mode():
        model = OwlPredictor('google/owlvit-base-patch32', image_encoder_engine='/engine.plan')
        image = Image.frombytes('RGB', (640, 480), data)
        torch.cuda.synchronize()
        start = time.monotonic()
        result = model.predict(image=image, text=queries, text_encodings=model.encode_text(queries),
                               threshold=THRESHOLD, pad_square=False)
        rows = proposals(queries, zip(result.labels.tolist(), result.scores.tolist(), result.boxes.tolist()))
        torch.cuda.synchronize()
        elapsed = time.monotonic() - start
    return dict(queries=queries, threshold=THRESHOLD, proposals=rows, revision=revision,
                engine=engine, rgb_sha256=hashlib.sha256(data).hexdigest(), first_query_s=elapsed)


def watch(stream):
    engine, revision = artifacts()
    from PIL import Image
    import torch
    from nanoowl.owl_predictor import OwlPredictor
    source = sys.stdin.buffer
    with torch.inference_mode():
        model = OwlPredictor('google/owlvit-base-patch32', image_encoder_engine='/engine.plan')
        print(json.dumps(dict(ready=True, engine=engine, revision=revision)), file=stream, flush=True)
        previous = None
        while True:
            header = source.readline(4096)
            if not header:
                return
            queries = prompts(json.loads(header))
            data = source.read(640*480*3)
            if len(data) != 640*480*3:
                raise ValueError('incomplete RGB packet')
            if previous != queries:
                features = model.encode_text(queries)
                previous = queries
            result = model.predict(image=Image.frombytes('RGB', (640, 480), data), text=queries,
                                   text_encodings=features, threshold=.05, pad_square=False)
            rows = proposals(queries, zip(result.labels.tolist(), result.scores.tolist(), result.boxes.tolist()), .05)
            print(json.dumps(dict(rows=rows, digest=hashlib.sha256(data).hexdigest()), allow_nan=False),
                  file=stream, flush=True)


if __name__ == '__main__':
    with os.fdopen(os.dup(1), 'w') as stream:
        os.dup2(2, 1)
        if sys.argv[1:] == ['--watch']:
            watch(stream)
        else:
            print(json.dumps(infer(prompts(sys.argv[1:])), allow_nan=False), file=stream)
