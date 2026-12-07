"""Model-local speech cache and CUDA graphs with exclusive synthesis ownership."""

def _install_bucket(model):
    import logging
    import time
    import torch
    from transformers import StaticCache
    from transformers.cache_utils import StaticLayer

    class State:

        def __init__(self, native):
            self.native = native
            self.actual_len = 0

        def __getitem__(self, index):
            layer = self.native.layers[index]
            return (layer.keys[..., :self.actual_len, :], layer.values[..., :self.actual_len, :])
    encoder = model.model.llm.llm
    backbone = encoder.model.model
    if backbone.has_sliding_layers:
        raise RuntimeError('Bucket graphs require full attention')
    capacity = int(backbone.config.max_position_embeddings)
    buckets = sorted(set([n for n in (512, 1024, 2048, 4096, 8192, 16384) if n < capacity] + [capacity]))
    original = encoder.forward_one_step
    shared = [None]
    stats = {'captures': 0, 'resets': 0, 'max_used': 0, 'capture_ms': [], 'capacity': capacity, 'buckets': buckets}
    encoder._voice_graph_stats = stats

    class BucketLayer(StaticLayer):

        def update(self, keys, values, cache_kwargs=None):
            if not self.is_initialized:
                self.lazy_initialization(keys)
                # Native AMP uses FP32 keys and FP16 values; keep both dtypes.
                self.values = self.values.to(values.dtype)
                torch._dynamo.mark_static_address(self.values)
            k, v = super().update(keys, values, cache_kwargs)
            return (k[..., :self.active_bucket, :], v[..., :self.active_bucket, :])

    def set_bucket(state, bucket):
        for layer in state.native.layers:
            layer.active_bucket = bucket

    def mask_for(xs, positions, bucket):
        allowed = torch.arange(bucket, device=xs.device)[None, :] <= positions[:, None]
        mask = torch.zeros((positions.numel(), bucket), device=xs.device, dtype=xs.dtype)
        mask.masked_fill_(~allowed, torch.finfo(xs.dtype).min)
        return mask[None, None]

    def run(xs, state, pos, mask):
        return backbone(inputs_embeds=xs, past_key_values=state.native, cache_position=pos, position_ids=pos[None], attention_mask={'full_attention': mask}, use_cache=True, output_hidden_states=False, return_dict=True).last_hidden_state

    def forward(xs, masks, cache=None):
        # Native bistream supplies an unpadded batch of one. Mask values are all
        # valid by that interface; do not read a GPU scalar on every speech token.
        if xs.ndim != 3 or xs.shape[0] != 1 or xs.shape[1] < 1:
            raise ValueError('Speech graphs require one unpadded sequence')
        if cache is None:
            if shared[0] is None:
                native = StaticCache(config=backbone.config, max_cache_len=capacity)
                native.layers = [BucketLayer(capacity) for _ in native.layers]
                shared[0] = State(native)
                shared[0].graphs = {}
            else:
                shared[0].native.reset()
                shared[0].actual_len = 0
                stats['resets'] += 1
            state = shared[0]
        else:
            state = cache
        if state is not shared[0]:
            raise RuntimeError('Cache does not belong to this bucket graph instance')
        end = state.actual_len + xs.shape[1]
        if end > capacity:
            raise RuntimeError(f'Position limit {capacity} exceeded by {end}')
        if tuple(masks.shape) != (1, 1, end):
            raise ValueError('Expected native all-valid prefix mask shape')
        bucket = next((n for n in buckets if n >= end))
        positions = torch.arange(state.actual_len, end, device=xs.device)
        if xs.shape[1] != 1:
            set_bucket(state, bucket)
            result = run(xs, state, positions, mask_for(xs, positions, bucket))
        else:
            caller = torch.cuda.current_stream(xs.device)
            amp = (torch.is_autocast_enabled('cuda'), torch.get_autocast_dtype('cuda'))
            if not state.graphs:
                state.input_dtype = xs.dtype
                state.amp = amp
                stream = torch.cuda.Stream(device=xs.device)
                stream.wait_stream(caller)
                for size in buckets:
                    started = time.monotonic()
                    set_bucket(state, size)
                    gx = xs.clone()
                    gp = positions.clone()
                    gm = mask_for(xs, positions, size)
                    stream.wait_stream(caller)
                    # Captures must own their FP16 cast buffers beyond this AMP scope.
                    with torch.cuda.stream(stream), torch.autocast('cuda', enabled=amp[0], dtype=amp[1], cache_enabled=False):
                        for _ in range(3):
                            run(gx, state, gp, gm)
                    stream.synchronize()
                    graph = torch.cuda.CUDAGraph()
                    with torch.autocast('cuda', enabled=amp[0], dtype=amp[1], cache_enabled=False), torch.cuda.graph(graph, stream=stream):
                        output = run(gx, state, gp, gm)
                    stream.synchronize()
                    state.graphs[size] = (graph, gx, gp, gm, output)
                    stats['captures'] += 1
                    stats['capture_ms'].append(1000 * (time.monotonic() - started))
                    logging.info('VOICE_BUCKET_CAPTURE bucket=%s elapsed_ms=%.1f', size, stats['capture_ms'][-1])
                caller.wait_stream(stream)
                state.capture_stream = stream
            if state.input_dtype != xs.dtype or state.amp != amp:
                raise RuntimeError('Input dtype or AMP state changed after capture')
            set_bucket(state, bucket)
            graph, gx, gp, gm, result = state.graphs[bucket]
            gx.copy_(xs)
            gp.copy_(positions)
            gm.copy_(mask_for(xs, positions, bucket))
            graph.replay()
        state.actual_len = end
        stats['max_used'] = max(stats['max_used'], end)
        return (result, state)
    encoder.forward_one_step = forward

    def clear():
        shared[0] = None
    return (original, clear)

class Handle:

    def __init__(self, physical, generation, owner):
        self.owner = owner
        self.physical = physical
        self.generation = generation

    def __getitem__(self, index):
        return self.physical[index]

class SpeechRuntime:
    """Model-local runtime. Acquire synthesis() before creating native workers.

    Release only after closing the native generator AND joining its producer.
    Call close() explicitly when the owning model session has finished.
    """

    def __init__(self, model, audio_priority=True, speech_priority=True):
        import threading
        import weakref
        import torch
        self.lock = threading.Lock()
        self.active = False
        self.closed = False
        self.generation = 0
        self.owner = object()
        self.encoder = model.model.llm.llm
        self.core = model.model
        self.original_audio = self.core.token2wav
        self.original_context = self.core.llm_context
        self.audio_stream = None
        self.speech_stream = None
        owners = {}
        backbone = self.encoder.model.model
        for _, module in backbone.named_modules():
            for _, param in module.named_parameters(recurse=False):
                owners.setdefault(id(param), []).append((module, param))
        targets = []
        for entries in owners.values():
            if any((isinstance(m, torch.nn.Linear) for m, _ in entries)):
                if any((not isinstance(m, torch.nn.Linear) for m, _ in entries)):
                    raise RuntimeError('Linear parameter aliases non-Linear module')
                targets.append(entries[0][1])
        from .flow_runtime import FlowTimeConditioning, instance_tensor_mask
        self.flow_estimator = self.core.flow.decoder.estimator
        self.original_flow = self.flow_estimator.forward
        self.original = self.encoder.forward_one_step
        self.clear = lambda: None
        self.flow_times = None
        try:
            instance_tensor_mask(self.flow_estimator)
            if self.core.fp16:
                model_ref = weakref.ref(model)
                self.flow_times = FlowTimeConditioning(
                    self.core.flow.decoder, lambda: getattr(model_ref(), 'voice_flow_steps', {}))
            for parameter in targets:
                parameter.data = parameter.data.to(torch.float16)
            self.original, self.clear = _install_bucket(model)
            self.bucket_forward = self.encoder.forward_one_step
            ref = weakref.ref(self)
    
            def forward(xs, masks, cache=None):
                runtime = ref()
                if runtime is None or runtime.closed or (not runtime.active):
                    raise RuntimeError('Speech runtime requires an active synthesis lease')
                if cache is None:
                    runtime.generation += 1
                    physical = None
                else:
                    if not isinstance(cache, Handle) or cache.owner is not runtime.owner or cache.generation != runtime.generation:
                        raise RuntimeError('Stale speech cache handle')
                    physical = cache.physical
                hidden, physical = runtime.bucket_forward(xs, masks, physical)
                return (hidden, Handle(physical, runtime.generation, runtime.owner))
            self.encoder.forward_one_step = forward
            if speech_priority:
                self.speech_stream = torch.cuda.Stream(device=self.core.device, priority=-1)
                self.core.llm_context = torch.cuda.stream(self.speech_stream)
            if audio_priority:
                self.audio_stream = torch.cuda.Stream(device=self.core.device, priority=-1)
    
                def audio(*args, **kwargs):
                    runtime = ref()
                    if runtime is None or runtime.closed or (not runtime.active):
                        raise RuntimeError('Audio call requires an active synthesis lease')
                    caller = torch.cuda.current_stream(runtime.core.device)
                    runtime.audio_stream.wait_stream(caller)
                    with torch.cuda.stream(runtime.audio_stream):
                        result = runtime.original_audio(*args, **kwargs)
                    caller.wait_stream(runtime.audio_stream)
                    return result
                self.core.token2wav = audio

        except BaseException:
            # Failed models are discarded; restore instance callables before exit.
            self.encoder.forward_one_step = self.original
            self.core.token2wav = self.original_audio
            self.core.llm_context = self.original_context
            self.flow_estimator.forward = self.original_flow
            if self.flow_times is not None:
                self.flow_times.close()
                self.flow_times = None
            self.clear()
            self.closed = True
            raise

    def synthesis(self):
        from contextlib import contextmanager

        @contextmanager
        def lease():
            if not self.lock.acquire(blocking=False):
                raise RuntimeError('Concurrent synthesis on shared speech runtime')
            try:
                if self.closed:
                    raise RuntimeError('Speech runtime closed')
                self.active = True
                yield
            finally:
                self.active = False
                self.generation += 1
                self.lock.release()
        return lease()

    def close(self):
        import torch
        if not self.lock.acquire(blocking=False):
            raise RuntimeError('Cannot close runtime during synthesis')
        try:
            if self.closed:
                return
            torch.cuda.synchronize(self.core.device)
            self.encoder.forward_one_step = self.original
            self.core.token2wav = self.original_audio
            self.core.llm_context = self.original_context
            self.flow_estimator.forward = self.original_flow
            if self.flow_times is not None:
                self.flow_times.close()
                self.flow_times = None
            self.clear()
            self.bucket_forward = None
            self.clear = None
            self.closed = True
        finally:
            self.lock.release()
