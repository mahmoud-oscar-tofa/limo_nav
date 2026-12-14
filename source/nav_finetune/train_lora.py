"""LoRA fine-tune of LightNav-0 (O9) on the dataset of nav_dataset/build_dataset.py.

  pip install -e <LightNav-0 repo> peft pyyaml
  python train_lora.py --config configs/lora.yaml

Everything model-specific comes from LightNav-0 itself, so training sees exactly what serving does:
- the checkpoint, its processor and its data processor: lightnav.inference.model.load_hf_model
  (settings from the checkpoint's eval_config.json)
- frames: lightnav's rgb_frame_to_model_tensor (the checkpoint's video_size)
- the prompt: lightnav.inference.samples.build_vln_traj_sample (SlowFast history, the RVQ output
  sentence), byte-identical to lightnav-serve's; the assistant turn is the sample's answer
  (<apos_K><opos_K><act_l0_a><act_l1_b><act_l2_c>)
- the loss: Qwen3VLDataProcessor's labels, which ignore everything but the assistant turn, so only
  the pointing and action tokens are learned

LoRA (configs/lora.yaml) on the language model's attention and MLP projections, vision tower
frozen, bf16, gradient checkpointing. The best validation loss is kept; at the end the LoRA is
merged and saved with action_tokenizer/ and eval_config.json, so lightnav-serve --model_path
<out_dir>/merged works. metrics.csv and curves.png: loss and waypoint error, before and during.
Needs a GPU with >= 24 GB.
"""
import argparse
import csv
import json
import math
import os
import random
import re
import shutil

import numpy as np
import torch
import yaml

MODEL_KEYS = ('input_ids', 'attention_mask', 'labels', 'position_ids', 'pixel_values_videos', 'video_grid_thw')


def load_jsonl(path):
    with open(path) as f:
        return [json.loads(line) for line in f if line.strip()]


class Episodes:
    """Frames of each trajectory as model tensors, loaded once per trajectory and cached."""

    def __init__(self, data_dir, video_size, keep=4):
        self.data_dir, self.video_size, self.keep = data_dir, tuple(video_size), keep
        self.cache = {}

    def frames(self, sample):
        import cv2
        from lightnav.inference.frame_preprocessing import rgb_frame_to_model_tensor

        key = sample['frames_dir']
        if key not in self.cache:
            folder = os.path.join(self.data_dir, key)
            tensors = []
            for name in sorted(os.listdir(folder)):
                bgr = cv2.imread(os.path.join(folder, name), cv2.IMREAD_COLOR)
                tensors.append(rgb_frame_to_model_tensor(cv2.cvtColor(bgr, cv2.COLOR_BGR2RGB), self.video_size))
            if len(self.cache) >= self.keep:
                self.cache.pop(next(iter(self.cache)))
            self.cache[key] = torch.stack(tensors)
        return self.cache[key][: sample['frame'] + 1]     # the episode up to this frame, as at serving


def model_inputs(bundle, episodes, sample, answer=True):
    """Model inputs of one sample, built by lightnav exactly as lightnav-serve builds a request."""
    from lightnav.inference.samples import build_vln_traj_sample

    video = episodes.frames(sample)
    s = build_vln_traj_sample(video, sample['instruction'], list(range(video.shape[0])), bundle)
    s['conversations'][1]['value'] = sample['answer'] if answer else 'placeholder'
    out = bundle.data_processor.process_sample(s)
    return out


def to_device(batch, device, model):
    """Model tensors on the device; lightnav's post-ViT pooling hint goes where its engine puts it."""
    original = batch.get('_original_video_grid_thw')
    factors = batch.get('_post_vit_pool_factors')
    target = getattr(model, '_post_vit_target', None)
    if target is not None and original is not None:
        target._post_vit_original_grid = original
        target._post_vit_pool_factors = factors
    out = {}
    for k in MODEL_KEYS:
        v = batch.get(k)
        if v is None:
            continue
        v = v.to(device)
        if k in ('input_ids', 'attention_mask', 'labels') and v.dim() == 1:
            v = v.unsqueeze(0)          # a batch of one
        out[k] = v
    if 'pixel_values_videos' in out:
        out['pixel_values_videos'] = out['pixel_values_videos'].to(torch.bfloat16)
    return out


def act_codes(text, levels):
    codes = []
    for lvl in range(levels):
        m = re.search(rf'<act_l{lvl}_(\d+)>', text)
        if not m:
            return None
        codes.append(int(m.group(1)))
    return codes


@torch.no_grad()
def waypoint_error(model, bundle, episodes, samples, rvq, device):
    """Mean waypoint error (m, mean over the 10 waypoints) of greedy decoding, and stop accuracy."""
    model.eval()
    errs, stops = [], []
    for s in samples:
        batch = model_inputs(bundle, episodes, s)
        labels = batch['labels'].reshape(-1)
        start = int((labels != -100).nonzero()[0])
        inp = to_device(batch, device, model)
        inp = {k: v for k, v in inp.items() if k not in ('labels', 'position_ids')}
        inp['input_ids'] = inp['input_ids'][:, :start]
        inp['attention_mask'] = inp['attention_mask'][:, :start]
        gen = model.generate(**inp, max_new_tokens=8, do_sample=False)
        text = bundle.tokenizer.decode(gen[0, start:], skip_special_tokens=False)
        codes = act_codes(text, len(rvq.levels))
        truth = np.asarray(s['waypoints'])
        if codes is None:
            errs.append(float(np.linalg.norm(truth[:, :2], axis=1).mean()))   # no action = standing still
            stops.append(False)                     # no action tokens: wrong whatever the label
            continue
        wps = rvq.decode_waypoints(codes)
        errs.append(float(np.linalg.norm(wps[:, :2] - truth[:, :2], axis=1).mean()))
        stops.append(rvq.is_stop(codes) == bool(s['stop']))
    model.train()
    return float(np.mean(errs)), float(np.mean(stops))


@torch.no_grad()
def val_loss(model, bundle, episodes, samples, device):
    model.eval()
    losses = [float(model(**to_device(model_inputs(bundle, episodes, s), device, model)).loss) for s in samples]
    model.train()
    return float(np.mean(losses))


def main():
    p = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    p.add_argument('--config', default='configs/lora.yaml')
    a = p.parse_args()
    with open(a.config) as f:
        cfg = yaml.safe_load(f)
    random.seed(cfg['seed'])
    torch.manual_seed(cfg['seed'])

    from peft import LoraConfig, get_peft_model
    from lightnav.inference.config import InferenceConfig
    from lightnav.inference.model import load_hf_model, resolve_model_paths
    from lightnav.traj_vocab import load_rvq_bundle

    bundle = load_hf_model(InferenceConfig(model_path=cfg['model_path'], device='cuda'), task_type='vlnce')
    device, model = bundle.device, bundle.model
    _, weights_dir, _ = resolve_model_paths(cfg['model_path'])
    rvq = load_rvq_bundle(os.path.join(weights_dir, 'action_tokenizer'), horizon=10)

    for prm in model.parameters():
        prm.requires_grad = False
    lc = cfg['lora']
    model = get_peft_model(model, LoraConfig(r=lc['r'], lora_alpha=lc['alpha'], lora_dropout=lc['dropout'],
                                             target_modules=lc['target'], bias='none'))
    model.print_trainable_parameters()
    tc = cfg['train']
    if tc['gradient_checkpointing']:
        model.gradient_checkpointing_enable(gradient_checkpointing_kwargs={'use_reentrant': False})
        model.enable_input_require_grads()
    model.train()

    data = cfg['data_dir']
    train, val = load_jsonl(os.path.join(data, 'train.jsonl')), load_jsonl(os.path.join(data, 'val.jsonl'))
    episodes = Episodes(data, bundle.video_size)
    n_wp = tc['val_waypoint_samples'] or len(val)
    val_wp = random.Random(cfg['seed']).sample(val, min(n_wp, len(val)))

    opt = torch.optim.AdamW([q for q in model.parameters() if q.requires_grad], lr=tc['lr'], weight_decay=0.0)
    steps = math.ceil(len(train) * tc['epochs'] / (tc['batch_size'] * tc['grad_accum']))
    sched = torch.optim.lr_scheduler.LambdaLR(opt, lambda s: min(1.0, (s + 1) / tc['warmup_steps']) *
                                              0.5 * (1 + math.cos(math.pi * min(s / max(steps, 1), 1.0))))
    out = cfg['out_dir']
    os.makedirs(out, exist_ok=True)
    metrics = open(os.path.join(out, 'metrics.csv'), 'w', newline='')
    log = csv.writer(metrics)
    log.writerow(['step', 'epoch', 'train_loss', 'val_loss', 'val_waypoint_error_m', 'val_stop_accuracy'])

    wp, stop = waypoint_error(model, bundle, episodes, val_wp, rvq, device)
    vl = val_loss(model, bundle, episodes, val, device)
    log.writerow([0, 0, '', vl, wp, stop])
    metrics.flush()
    print(f'pretrained: val loss {vl:.4f}, waypoint error {wp:.3f} m, stop accuracy {stop:.2f}')
    best = vl

    def validate(step, epoch, train_loss):
        nonlocal best
        vl = val_loss(model, bundle, episodes, val, device)
        wp, stop = waypoint_error(model, bundle, episodes, val_wp, rvq, device)
        log.writerow([step, epoch, train_loss, vl, wp, stop])
        metrics.flush()
        print(f'step {step}: val loss {vl:.4f}, waypoint error {wp:.3f} m, stop accuracy {stop:.2f}')
        if vl < best:
            best = vl
            model.save_pretrained(os.path.join(out, 'best_lora'))

    step, running = 0, []
    for epoch in range(1, tc['epochs'] + 1):
        order = list(range(len(train)))
        random.shuffle(order)
        for i, idx in enumerate(order):
            loss = model(**to_device(model_inputs(bundle, episodes, train[idx]), device, model)).loss / tc['grad_accum']
            loss.backward()
            running.append(float(loss) * tc['grad_accum'])
            if (i + 1) % tc['grad_accum'] == 0 or i + 1 == len(order):
                torch.nn.utils.clip_grad_norm_(model.parameters(), tc['max_grad_norm'])
                opt.step()
                sched.step()
                opt.zero_grad(set_to_none=True)
                step += 1
                if step % tc['val_every_steps'] == 0:
                    validate(step, epoch, float(np.mean(running)))
                    running = []
        validate(step, epoch, float(np.mean(running)) if running else '')
        running = []
    metrics.close()

    # merge the best LoRA into the weights: a plain checkpoint lightnav-serve loads
    from peft import PeftModel
    base = load_hf_model(InferenceConfig(model_path=cfg['model_path'], device='cpu'), task_type='vlnce')
    merged = PeftModel.from_pretrained(base.model, os.path.join(out, 'best_lora')).merge_and_unload()
    dst = os.path.join(out, 'merged')
    merged.save_pretrained(dst)
    base.processor.save_pretrained(dst)
    for name in ('action_tokenizer', 'eval_config.json'):
        src = os.path.join(weights_dir, name)
        if os.path.isdir(src):
            shutil.copytree(src, os.path.join(dst, name), dirs_exist_ok=True)
        elif os.path.isfile(src):
            shutil.copy2(src, dst)
    plot(out)
    print(f'merged checkpoint: {dst}  (lightnav-serve --task vln --model_path {dst})')


def plot(out):
    try:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
    except ImportError:
        return
    rows = list(csv.DictReader(open(os.path.join(out, 'metrics.csv'))))
    step = [int(r['step']) for r in rows]
    fig, ax = plt.subplots(1, 2, figsize=(10, 3.5))
    ax[0].plot(step, [float(r['val_loss']) for r in rows], label='validation')
    tr = [(int(r['step']), float(r['train_loss'])) for r in rows if r['train_loss']]
    if tr:
        ax[0].plot(*zip(*tr), label='training')
    ax[0].set_xlabel('optimizer step')
    ax[0].set_ylabel('loss')
    ax[0].legend()
    ax[1].plot(step, [float(r['val_waypoint_error_m']) for r in rows])
    ax[1].set_xlabel('optimizer step')
    ax[1].set_ylabel('mean waypoint error (m)')
    fig.tight_layout()
    fig.savefig(os.path.join(out, 'curves.png'), dpi=120)


if __name__ == '__main__':
    main()
