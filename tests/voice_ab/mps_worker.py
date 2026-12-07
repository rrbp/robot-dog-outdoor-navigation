"""Read-only CUDA resource observation from the actual vLLM GPU worker."""

import json
import os

import torch
from vllm.v1.worker.gpu_worker import Worker as NativeWorker


class Worker(NativeWorker):
    def init_device(self):
        super().init_device()
        # Read the properties of the worker's initialized device, not a probe process.
        props = torch.cuda.get_device_properties(self.device)
        print(
            "VOICE_MPS_WORKER " + json.dumps({
                "pid": os.getpid(),
                "uid": os.getuid(),
                "device": str(self.device),
                "device_name": props.name,
                "multi_processor_count": props.multi_processor_count,
                "total_memory_bytes": props.total_memory,
                "active_thread_percentage_env": os.getenv("CUDA_MPS_ACTIVE_THREAD_PERCENTAGE"),
                "pipe_directory_env": os.getenv("CUDA_MPS_PIPE_DIRECTORY"),
            }),
            flush=True,
        )
