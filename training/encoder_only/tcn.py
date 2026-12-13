"""Generic causal blocks reused from RedRHex sensor_v2/models.py, commit 7b2761e.
No V2 observation builder or IMU channels are reused.
"""
import torch
from torch import nn
from torch.nn import functional as F
SENSOR_FRAME_DIM_V2=36
LATENT_DIM_V2=64

def _require_last_dim(tensor: torch.Tensor, expected: int, name: str) -> None:
    if tensor.ndim < 2 or tensor.shape[-1] != expected:
        raise ValueError(f"{name} must end in dimension {expected}; got {tuple(tensor.shape)}")

class FeaturewiseNormalizerV2(nn.Module):
    """Featurewise population-statistics normalizer with serializable state."""

    def __init__(self, num_features: int, epsilon: float = 1.0e-5) -> None:
        super().__init__()
        if num_features <= 0:
            raise ValueError("num_features must be positive")
        if epsilon <= 0.0:
            raise ValueError("epsilon must be positive")
        self.num_features = int(num_features)
        self.epsilon = float(epsilon)
        self.register_buffer("mean", torch.zeros(num_features))
        self.register_buffer("variance", torch.ones(num_features))
        self.register_buffer("count", torch.zeros((), dtype=torch.float64))

    @torch.no_grad()
    def update(self, values: torch.Tensor) -> None:
        """Merge a batch into running population mean and variance."""

        _require_last_dim(values, self.num_features, "values")
        flat = values.detach().reshape(-1, self.num_features).to(
            device=self.mean.device, dtype=self.mean.dtype
        )
        if flat.shape[0] == 0:
            return

        batch_count = torch.tensor(float(flat.shape[0]), device=self.count.device, dtype=self.count.dtype)
        batch_mean = flat.mean(dim=0)
        batch_variance = flat.var(dim=0, unbiased=False)
        if self.count.item() == 0.0:
            self.mean.copy_(batch_mean)
            self.variance.copy_(batch_variance)
            self.count.copy_(batch_count)
            return

        old_count = self.count.to(dtype=self.mean.dtype)
        new_count = batch_count.to(dtype=self.mean.dtype)
        total_count = old_count + new_count
        delta = batch_mean - self.mean
        merged_mean = self.mean + delta * (new_count / total_count)
        old_m2 = self.variance * old_count
        batch_m2 = batch_variance * new_count
        merged_m2 = old_m2 + batch_m2 + delta.square() * old_count * new_count / total_count
        self.mean.copy_(merged_mean)
        self.variance.copy_(merged_m2 / total_count)
        self.count.copy_(batch_count + self.count)

    @torch.no_grad()
    def set_statistics(
        self,
        mean: torch.Tensor,
        standard_deviation: torch.Tensor,
        *,
        count: int | float = 1,
    ) -> None:
        """Set validated statistics, typically from a training checkpoint."""

        mean = torch.as_tensor(mean, device=self.mean.device, dtype=self.mean.dtype)
        standard_deviation = torch.as_tensor(
            standard_deviation, device=self.mean.device, dtype=self.mean.dtype
        )
        if mean.shape != self.mean.shape or standard_deviation.shape != self.mean.shape:
            raise ValueError(
                "normalizer statistics must have shape "
                f"{tuple(self.mean.shape)}; got {tuple(mean.shape)} and {tuple(standard_deviation.shape)}"
            )
        if not torch.isfinite(mean).all() or not torch.isfinite(standard_deviation).all():
            raise ValueError("normalizer statistics must be finite")
        if torch.any(standard_deviation <= 0.0):
            raise ValueError("normalizer standard deviations must be positive")
        if count <= 0:
            raise ValueError("normalizer count must be positive")
        self.mean.copy_(mean)
        self.variance.copy_(standard_deviation.square())
        self.count.fill_(float(count))

    def forward(self, values: torch.Tensor) -> torch.Tensor:
        _require_last_dim(values, self.num_features, "values")
        standard_deviation = torch.sqrt(torch.clamp(self.variance, min=self.epsilon))
        return (values - self.mean) / standard_deviation

class CausalResidualBlockV2(nn.Module):
    """One-convolution residual block with left-only temporal padding."""

    def __init__(self, width: int, kernel_size: int, dilation: int) -> None:
        super().__init__()
        if kernel_size <= 0 or dilation <= 0:
            raise ValueError("kernel_size and dilation must be positive")
        self.left_padding = (kernel_size - 1) * dilation
        self.convolution = nn.Conv1d(
            width,
            width,
            kernel_size=kernel_size,
            dilation=dilation,
            padding=0,
        )
        self.activation = nn.ELU()
        # LayerNorm operates over channels at each time step, so it does not
        # couple past outputs to future samples.
        self.normalization = nn.LayerNorm(width)

    def forward(self, sequence: torch.Tensor) -> torch.Tensor:
        residual = sequence
        convolved = self.convolution(F.pad(sequence, (self.left_padding, 0)))
        convolved = self.activation(convolved)
        combined = (residual + convolved).transpose(1, 2)
        return self.normalization(combined).transpose(1, 2)

class CausalTCNEncoderV2(nn.Module):
    """Four-block causal TCN with an exact 61-frame receptive field."""

    kernel_size = 5
    dilations = (1, 2, 4, 8)
    receptive_field = 1 + (kernel_size - 1) * sum(dilations)

    def __init__(self, input_dim: int = SENSOR_FRAME_DIM_V2, width: int = LATENT_DIM_V2) -> None:
        super().__init__()
        if input_dim <= 0 or width <= 0:
            raise ValueError("input_dim and width must be positive")
        self.input_dim = int(input_dim)
        self.width = int(width)
        self.input_projection = nn.Linear(input_dim, width)
        self.blocks = nn.ModuleList(
            CausalResidualBlockV2(width, self.kernel_size, dilation) for dilation in self.dilations
        )

    def forward_sequence(self, sensor_history: torch.Tensor) -> torch.Tensor:
        if sensor_history.ndim != 3 or sensor_history.shape[-1] != self.input_dim:
            raise ValueError(
                f"sensor_history must have shape [batch,time,{self.input_dim}]; "
                f"got {tuple(sensor_history.shape)}"
            )
        encoded = self.input_projection(sensor_history).transpose(1, 2)
        for block in self.blocks:
            encoded = block(encoded)
        return encoded.transpose(1, 2)

    def forward(self, sensor_history: torch.Tensor) -> torch.Tensor:
        return self.forward_sequence(sensor_history)[:, -1, :]
