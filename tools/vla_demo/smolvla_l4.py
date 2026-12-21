"""Colab-only L4 smoke test. No ROS, hardware access or motion output."""
import os
import subprocess
import sys
import tempfile

gpu = subprocess.check_output(["nvidia-smi", "--query-gpu=name", "--format=csv,noheader"], text=True).strip()
print("Allocated:", gpu, flush=True)
if gpu != "NVIDIA L4":
    raise RuntimeError("L4 required, no fallback")
if not os.path.isdir("/content"):
    raise RuntimeError("Colab only")

test = r'''import json
import time
from importlib.metadata import version
import torch
from lerobot.policies.smolvla.modeling_smolvla import SmolVLAPolicy
from lerobot.utils.constants import OBS_LANGUAGE_ATTENTION_MASK, OBS_LANGUAGE_TOKENS, OBS_STATE

repo = "lerobot/smolvla_base"
revision = "5e8d12a6e2975b0e5e5fce7c8caf47c371d257b6"
torch.manual_seed(42)
if not torch.cuda.is_available() or torch.cuda.get_device_name(0) != "NVIDIA L4":
    raise RuntimeError("GPU runtime required")
print(version("lerobot"), torch.__version__, torch.cuda.get_device_name(0), flush=True)
policy = SmolVLAPolicy.from_pretrained(repo, revision=revision).to("cuda").eval()
tokenizer = policy.model.vlm_with_expert.processor.tokenizer
tokens = tokenizer(["Pick up the plate.\n"], padding="max_length", max_length=48,
                   truncation=True, return_tensors="pt")
features = policy.config.input_features
batch = {k: torch.zeros((1, *f.shape), device="cuda") for k, f in features.items()
         if k.startswith("observation.images.") or k == OBS_STATE}
for key in batch:
    if key.startswith("observation.images."):
        batch[key][:, 0, 96:160, 96:160] = 1
batch[OBS_LANGUAGE_TOKENS] = tokens.input_ids.to("cuda")
batch[OBS_LANGUAGE_ATTENTION_MASK] = tokens.attention_mask.bool().to("cuda")
policy.reset()
torch.cuda.synchronize()
start = time.perf_counter()
with torch.inference_mode():
    result = policy.predict_action_chunk(batch)
torch.cuda.synchronize()
elapsed = time.perf_counter() - start
if tuple(result.shape) != (1, 50, 6) or not torch.isfinite(result).all().item():
    raise RuntimeError("Unexpected policy output")
print("SMOLVLA_OK", json.dumps(dict(version=version("lerobot"), revision=revision,
      device=torch.cuda.get_device_name(0), inputs={k:list(v.shape) for k,v in batch.items()},
      output=list(result.shape), seconds=round(elapsed,3),
      peak_mib=round(torch.cuda.max_memory_allocated()/2**20), execution=False)))'''
with tempfile.TemporaryDirectory(dir="/content") as env:
    py = os.path.join(env, "bin", "python")
    commands = [
        [sys.executable, "-m", "venv", "--without-pip", "--system-site-packages", env],
        [sys.executable, "-m", "pip", "--python", py, "install", "-q",
         "--disable-pip-version-check", "lerobot[smolvla]==0.7.1"],
        [py, "-c", test],
    ]
    for step, cmd in enumerate(commands, 1):
        print("Step", step, flush=True)
        p = subprocess.run(cmd, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True,
                           env=dict(os.environ, HF_HUB_DISABLE_XET="1",
                                    HF_HUB_DISABLE_TELEMETRY="1", HF_HUB_DISABLE_PROGRESS_BARS="1"))
        print(p.stdout[-2000:], flush=True)
        if p.returncode:
            raise RuntimeError(f"Failed step {step}")
