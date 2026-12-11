"""Offline LeLaN inference from a decoded RGB image and a target instruction."""
import argparse
from pathlib import Path
import time

from lelan_baseline import bearing, load_policy, process_observation, save, sha256_file
from lelan_edge import read_cases
from lelan_trt import TrtHead


class HybridPolicy:
    """Single-stream, batch-one model. Outputs a CPU horizon in m/s and rad/s."""

    def __init__(self, checkpoint, checkpoint_hash, engine, engine_hash):
        if sha256_file(checkpoint) != checkpoint_hash or sha256_file(engine) != engine_hash:
            raise ValueError("model digest differs")
        self.text = load_policy(checkpoint).text_encoder.cuda().eval()
        self.head = TrtHead(engine)
        self.prompt = None
        self.embedding = None

    def predict(self, rgb, prompt):
        import clip
        import torch

        if rgb.mode != "RGB" or not isinstance(prompt, str) or not prompt.strip():
            raise ValueError("a decoded RGB image and nonempty text instruction are required")
        with torch.inference_mode():
            if prompt != self.prompt:
                self.embedding = self.text.encode_text(clip.tokenize([prompt]).cuda()).float()
                self.prompt = prompt
            features = process_observation(rgb).cuda(), self.embedding
            horizon = self.head.predict(features).cpu()[0]
        if horizon.shape != (24, 2) or not torch.isfinite(horizon).all():
            raise ValueError("invalid action horizon")
        return horizon


def replay(args):
    import torch

    args.out.mkdir(parents=True, exist_ok=False)
    torch.set_num_threads(2)
    torch.backends.cuda.matmul.allow_tf32 = False
    torch.backends.cudnn.allow_tf32 = False
    policy = HybridPolicy(args.checkpoint, args.checkpoint_sha256, args.engine, args.engine_sha256)
    cases, samples = read_cases(args.inputs)
    rows = []
    for case, (rgb, prompt) in zip(cases, samples):
        cached = prompt == policy.prompt
        start = time.perf_counter_ns()
        horizon = policy.predict(rgb, prompt)
        elapsed_ms = (time.perf_counter_ns() - start) / 1e6
        rows.append(dict(**case, predicted=bearing(float(horizon[0, 1])), cache_hit=cached,
                         latency_ms=elapsed_ms, actions=horizon.tolist()))
    save(args.out / "predictions.json", rows)
    save(args.out / "summary.json", dict(cases=len(rows), precision="FP32 text / FP16-enabled TensorRT head",
                                         checkpoint_sha256=args.checkpoint_sha256, engine_sha256=args.engine_sha256,
                                         cases_sha256=sha256_file(args.inputs / "cases.json"),
                                         cache_hits=sum(row["cache_hit"] for row in rows),
                                         bearing_matches=sum(row["predicted"] == row["expected"] for row in rows)))


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--checkpoint", type=Path, required=True)
    parser.add_argument("--checkpoint-sha256", required=True)
    parser.add_argument("--engine", type=Path, required=True)
    parser.add_argument("--engine-sha256", required=True)
    parser.add_argument("--inputs", type=Path, required=True)
    parser.add_argument("--out", type=Path, required=True)
    replay(parser.parse_args())
