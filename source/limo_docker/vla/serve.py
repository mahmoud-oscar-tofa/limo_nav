"""LightNav-0 for the robot, on a laptop: lightnav-serve with llama.cpp in place of vLLM (which needs 10 GB).

  serve.py             download what is missing into /models, then serve ws://0.0.0.0:8051
  serve.py --download  only download (setup.sh does this, so the first start does not wait for it)

LightNav-0's own code still chooses the frames, writes the prompt, pools the picture tokens, decodes the
answer and speaks the WebSocket protocol. Only two things are replaced: the vision tower (Eyes) and the
text generation (Brain.answer), both run on the GPU by libvla.so (shim.cpp).

Quick because: 3-bit weights, a frame pair is looked at once (LightNav-0's cache), and the part of
the prompt that did not change since the last answer is not read again.

VLA_GPU_LAYERS  how many of the 36 layers run on the GPU (all)
VLA_MODEL  Q3_K_S (2.1 GB, the least memory) | Q3_K_L (2.4 GB) | Q4_K_M (2.7 GB, 4-bit, the most exact)
Another GGUF of LightNav-0 (e.g. a classmate's own quantisation on Hugging Face):
VLA_REPO      its repository (prithivMLmods/LightNav-0-GGUF)
VLA_REVISION  a commit or branch (the tested commit of the default repository; main for any other)
VLA_GGUF      the model file in it (LightNav-0.<VLA_MODEL>.gguf), or a path: /models/<file>.gguf
VLA_MMPROJ    its vision file (LightNav-0.mmproj-bf16.gguf), or a path
"""
import ctypes
import os
import sys
import time
from pathlib import Path

MODELS = Path(os.environ.get('VLA_MODELS', '/models'))
QUANT = os.environ.get('VLA_MODEL') or 'Q3_K_L'
HOME = MODELS / 'LightNav-0'
GGUF = os.environ.get('VLA_GGUF') or f'LightNav-0.{QUANT}.gguf'
MMPROJ = os.environ.get('VLA_MMPROJ') or 'LightNav-0.mmproj-bf16.gguf'
REPO = os.environ.get('VLA_REPO') or 'prithivMLmods/LightNav-0-GGUF'
REVISION = os.environ.get('VLA_REVISION') or (
    'eb888d29b2d51db66b8bf0ce419b456d2ba80019' if REPO == 'prithivMLmods/LightNav-0-GGUF' else 'main')
# another repository's files get a folder of their own: the same file name must not mix two models
WEIGHTS = HOME if REPO == 'prithivMLmods/LightNav-0-GGUF' else MODELS / 'gguf' / REPO.replace('/', '--')
TOKENIZER = ['alpha_per_source.json', 'codebook_l0.npy', 'codebook_l1.npy', 'codebook_l2.npy', 'distance_l0.npy',
             'distance_l1.npy', 'distance_l2.npy', 'jacobian_weights.npy', 'manifest.json']
FILES = [   # (repository, commit, its files, the folder they go to)
    ('LightOriginsHQ/LightNav-0', '35dc5337259e0f793c19e9c30a62ec01d35bc5d4',
     ['config.json', 'eval_config.json', 'processor_config.json', 'chat_template.jinja', 'tokenizer.json',
      'tokenizer_config.json', *(f'action_tokenizer/{f}' for f in TOKENIZER)], HOME),
    (REPO, REVISION, [f for f in (MMPROJ, GGUF) if not os.path.isabs(f)], WEIGHTS)]   # a path: there already
CONTEXT = 3072          # tokens; a prompt is about 1400
CACHED_PAIRS = 96       # frame pairs kept, 2.3 MB each (LightNav-0's own choice is 512: 1.2 GB)
THREADS = 4


def download():
    from huggingface_hub import hf_hub_download
    for repo, commit, files, folder in FILES:
        for name in files:
            if not (folder / name).exists():
                print(f'downloading {name} from {repo}', flush=True)
                hf_hub_download(repo, name, revision=commit, local_dir=folder)


class Llama:
    def __init__(self, library='/opt/vla/libvla.so'):
        c, p, i = ctypes, ctypes.c_void_p, ctypes.c_int
        self.lib = c.CDLL(library)
        for name, result, args in (('vla_load', p, [c.c_char_p, c.c_char_p, i, i]), ('vla_n_embd', i, [p]),
                                   ('vla_look', i, [p, p, p, i, i, p, i]),
                                   ('vla_answer', i, [p, i, p, p, p, p, i, p, c.POINTER(i)])):
            f = getattr(self.lib, name)
            f.restype, f.argtypes = result, args
        self.handle = self.lib.vla_load(str(WEIGHTS / GGUF).encode(), str(WEIGHTS / MMPROJ).encode(), CONTEXT, THREADS)
        if not self.handle:
            sys.exit(f'{GGUF} could not be loaded (out of memory? docker compose logs vla, README: VLA)')
        self.width = self.lib.vla_n_embd(self.handle)

    def look(self, pair):
        """pair: uint8 [2, height, width, 3] -> float32 [tokens, self.width]."""
        import numpy as np
        pair = np.ascontiguousarray(pair)
        _, h, w, _ = pair.shape
        out = np.empty((h * w // 32 ** 2, self.width), np.float32)      # a token is 32 x 32 pixels
        n = self.lib.vla_look(self.handle, pair[0].ctypes.data, pair[1].ctypes.data, w, h, out.ctypes.data, len(out))
        if n != len(out):
            raise RuntimeError(f'looking at two frames of {w} x {h} gave {n} tokens, not {len(out)}')
        return out

    def answer(self, ids, pos, is_picture, embd, most):
        """ids [n], pos [3, n] (int32), is_picture [n] (uint8), embd [pictures, width] -> (token ids, reused)."""
        import numpy as np
        out, reused = np.empty(most, np.int32), ctypes.c_int()
        n = self.lib.vla_answer(self.handle, len(ids), ids.ctypes.data, pos.ctypes.data, is_picture.ctypes.data,
                                embd.ctypes.data, most, out.ctypes.data, ctypes.byref(reused))
        if n < 0:
            raise RuntimeError(f'the prompt ({len(ids)} tokens) is too long' if n == -2 else 'llama.cpp failed')
        return out[:n].tolist(), reused.value


class Eyes:
    """In place of LightNav-0's vision tower: vit(pixels, grid_thw=...) -> the tokens of all frame pairs."""

    def __init__(self, llama):
        import torch
        self.llama, self.dtype = llama, torch.bfloat16
        self.seconds = 0.0

    def __call__(self, pixels, grid_thw):
        import numpy as np
        import torch
        start, out, at = time.monotonic(), [], 0
        for t, h, w in grid_thw.tolist():
            for _ in range(t):
                out.append(self.llama.look(frames(pixels[at:at + h * w], h, w)))
                at += h * w
        self.seconds += time.monotonic() - start
        return torch.from_numpy(np.concatenate(out)).to(self.dtype)


def frames(patches, h, w):
    """Back from the h x w patches of a frame pair, as Qwen's processor lays them out, to its two pictures."""
    x = patches.float().view(h // 2, w // 2, 2, 2, 3, 2, 16, 16)      # row, col, row, col, colour, frame, y, x
    x = x.permute(5, 0, 2, 6, 1, 3, 7, 4).reshape(2, h * 16, w * 16, 3)
    return ((x * 0.5 + 0.5) * 255).round().clamp(0, 255).byte().numpy()


class Brain:
    def __init__(self, llama, eyes):
        self.llama, self.eyes, self.answers = llama, eyes, 0

    def answer(self, bundle, item, most):
        import numpy as np
        import torch
        start = time.monotonic()
        ids = torch.tensor([item.prompt_ids], dtype=torch.long)
        pictures = ids == bundle.processor.video_token_id
        embd = np.empty((0, self.llama.width), np.float32)
        if item.video_embeds is not None:
            embd = np.ascontiguousarray(item.video_embeds.float().numpy())
        if len(embd) != int(pictures.sum()):
            raise RuntimeError(f'{len(embd)} picture tokens for {int(pictures.sum())} places in the prompt')
        pos = bundle.position_id_func(input_ids=ids, mm_token_type_ids=pictures.long() * 2,
                                      video_grid_thw=item.video_grid_thw)['position_ids'][:, 0]
        got, reused = self.llama.answer(*(np.ascontiguousarray(a.numpy()) for a in (
            ids[0].int(), pos.int(), pictures[0].byte())), embd, most)
        if self.answers % 20 == 0:
            print(f'answer {self.answers}: {ids.shape[1]} tokens ({reused} reused), looking '
                  f'{1000 * self.eyes.seconds:.0f} ms, answering {1000 * (time.monotonic() - start):.0f} ms', flush=True)
        self.answers, self.eyes.seconds = self.answers + 1, 0.0
        return bundle.tokenizer.decode(got, skip_special_tokens=False)


def load(config, task_type='vlnce'):
    """lightnav.inference.model.load_vllm_local, with llama.cpp."""
    import torch
    from lightnav.inference import model as m
    from lightnav.processing import VLNQwen3VLProcessor
    params = m._resolve_processing_params(config.model_path, task_type=task_type,
                                          caller_overrides=m._caller_overrides_from_config(config))
    llama = Llama()
    eyes = Eyes(llama)
    processor = VLNQwen3VLProcessor.from_pretrained(m.resolve_model_paths(config.model_path)[2], padding_side='left')
    positions = m._position_id_func_from_config(config.model_path)
    bundle = m._make_bundle(eyes, processor, m._build_data_processor(processor, params, positions),
                            torch.device('cpu'), positions, params)
    return bundle, Brain(llama, eyes)


def main():
    download()
    if '--download' in sys.argv:
        return
    os.environ['VLN_VIT_CACHE_CPU'] = '1'
    import torch
    from lightnav.inference import engine, model
    from lightnav.serving import ws_server
    torch.set_num_threads(THREADS)
    torch.cuda.synchronize = lambda *_: None            # PyTorch has no GPU here
    model.load_vllm_local = load
    engine.VLNInferenceEngine.llm_generate_batch = \
        lambda self, items, most: [self.vllm_engine.answer(self.bundle, item, most) for item in items]
    sys.argv = ['lightnav-serve', '--task', 'vln', '--backend', 'vllm_local', '--model_path', str(HOME),
                '--action_tokenizer_bundle', str(HOME / 'action_tokenizer'), '--host', '0.0.0.0', '--port', '8051',
                '--max_batch_size', '1', '--vit_cache_entries', str(CACHED_PAIRS)]
    ws_server.main()


if __name__ == '__main__':
    main()
