"""Instance-local deterministic Flow attention masks without CPU scalar reads."""

import torch


def tensor_chunk_mask(xs, masks, use_dynamic_chunk, use_dynamic_left_chunk,
                      decoding_chunk_size, static_chunk_size,
                      num_decoding_left_chunks, enable_full_context=True):
    """Exact deterministic DiT mask subset; no device-to-host scalar reads."""
    if (use_dynamic_chunk or use_dynamic_left_chunk or decoding_chunk_size != 0
            or static_chunk_size < 0 or num_decoding_left_chunks != -1):
        raise ValueError('Only native deterministic DiT full/infinite-left chunk masks are supported')
    if static_chunk_size:
        positions = torch.arange(xs.shape[1], device=xs.device)
        ends = (torch.div(positions, static_chunk_size, rounding_mode='trunc') + 1) * static_chunk_size
        result = masks & (positions[None, :] < ends[:, None])[None]
    else:
        result = masks
    # Native sets every all-False query row to True, including padded rows.
    return result | ~result.any(dim=-1, keepdim=True)


def instance_tensor_mask(estimator):
    from types import FunctionType, MethodType
    original_forward = estimator.forward
    original = original_forward.__func__
    namespace = original.__globals__.copy()
    namespace['add_optional_chunk_mask'] = tensor_chunk_mask
    cloned = FunctionType(original.__code__, namespace, original.__name__,
                          original.__defaults__, original.__closure__)
    cloned.__kwdefaults__ = original.__kwdefaults__
    estimator.forward = MethodType(cloned, estimator)
    # Only this estimator changes; vendor module globals remain intact.
    return original_forward


class FlowTimeConditioning:
    """Reuse the time-only DiT projections for the native cosine/linear Euler grids."""

    def __init__(self, decoder, policy):
        self.decoder = decoder
        self.policy = policy
        self.estimator = estimator = decoder.estimator
        self.norms = [b.attn_norm for b in estimator.transformer_blocks] + [estimator.norm_out]
        self.layers = [estimator.time_embed] + [norm.linear for norm in self.norms]
        self.forwards = [layer.forward for layer in self.layers]
        self.solve = decoder.solve_euler
        self.grids = {}
        self.active = self.grid = self.values = None
        self.position = 0
        # Match native autocast on each Linear once. The model owns only the
        # FP16 parameters; keeping an additional FP32 copy would defeat this.
        for module in estimator.modules():
            if isinstance(module, torch.nn.Linear):
                module.to(dtype=torch.float16)
        self.hooks = [
            decoder.register_forward_pre_hook(self._enter),
            decoder.register_forward_hook(self._exit, always_call=True),
        ]
        decoder.solve_euler = self._solve
        for i, layer in enumerate(self.layers):
            layer.forward = self._projection(i)

    def _enter(self, module, args):
        self.active = not self.estimator.training and not torch.is_grad_enabled()

    def _exit(self, module, args, result):
        self.active = self.grid = self.values = None

    def _projection(self, i):
        original = self.forwards[i]
        def project(x):
            if self.grid is None:
                return original(x)
            if i == 0:
                self.values = self.grid[self.position]
                self.position += 1
            return self.values[i]
        return project

    def _prepare(self, times, dtype):
        # Keep the same two CFG lanes and time arithmetic as solve_euler, which
        # preserves the native AMP kernel shapes even for 3- and 4-step grids.
        t = times[0].unsqueeze(0)
        dt = times[1] - times[0]
        t_in = torch.empty(2, device=times.device, dtype=dtype)
        rows = []
        for i in range(1, len(times)):
            t_in[:] = t.unsqueeze(0)
            emb = self.forwards[0](t_in)
            rows.append([emb] + [proj(norm.silu(emb)) for norm, proj in zip(self.norms, self.forwards[1:])])
            t = t + dt
            if i < len(times) - 1:
                dt = times[i+1] - t
        return rows

    def _solve(self, x, t_span, mu, mask, spks, cond, streaming=False):
        if self.active and torch.is_autocast_enabled(x.device.type):
            kind = self.decoder.t_scheduler
            profile = (x.device, t_span.dtype, spks.dtype, torch.get_autocast_dtype(x.device.type), kind)
            grids = self.grids.setdefault(profile, {})
            n = len(t_span) - 1
            # flow_steps.enable sets its policy after model construction. Read
            # the installed steps during ordinary warmup, including custom grids.
            if n not in grids:
                grids[n] = self._prepare(t_span, spks.dtype)
                plan = self.policy()
                for count in {v for k,v in plan.items() if k.endswith("_steps") and type(v) is int and v>0}:
                    if count not in grids:
                        times = torch.linspace(0, 1, count+1, device=x.device, dtype=t_span.dtype)
                        if kind == "cosine":
                            times = 1-torch.cos(times*0.5*torch.pi)
                        grids[count] = self._prepare(times, spks.dtype)
            self.grid = grids[n]
            self.position = 0
        try:
            return self.solve(x, t_span, mu, mask, spks, cond, streaming)
        finally:
            self.grid = self.values = None

    def close(self):
        for hook in self.hooks:
            hook.remove()
        for layer, original in zip(self.layers, self.forwards):
            layer.forward = original
        self.decoder.solve_euler = self.solve
        self.grids.clear()
        self.grid = self.values = None
