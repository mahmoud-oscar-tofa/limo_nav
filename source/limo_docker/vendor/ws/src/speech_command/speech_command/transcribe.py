"""Moonshine Streaming Tiny (transformers), no ROS: Transcriber(name)(float audio at 16 kHz) -> text."""
from speech_command.vad import RATE


class Transcriber:
    def __init__(self, model_name):
        import torch
        from transformers import AutoProcessor, MoonshineStreamingForConditionalGeneration
        self.torch = torch
        self.device = 'cuda' if torch.cuda.is_available() else 'cpu'
        dtype = torch.float16 if self.device == 'cuda' else torch.float32
        self.proc = AutoProcessor.from_pretrained(model_name)
        self.model = MoonshineStreamingForConditionalGeneration.from_pretrained(model_name, torch_dtype=dtype)
        self.model = self.model.to(self.device).eval()
        self.dtype = dtype

    def __call__(self, audio):
        inputs = self.proc(audio, sampling_rate=RATE, return_tensors='pt')
        inputs = {k: (v.to(self.device, self.dtype) if v.is_floating_point() else v.to(self.device))
                  for k, v in inputs.items()}
        with self.torch.no_grad():
            ids = self.model.generate(**inputs, max_new_tokens=int(len(audio) / RATE * 6.5) + 10)
        return self.proc.batch_decode(ids, skip_special_tokens=True)[0].strip()
