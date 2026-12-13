"""Encoder-only actor; privileged critic is separate and absent from export."""
import torch
from torch import nn
from .tcn import CausalTCNEncoderV2, FeaturewiseNormalizerV2


class Actor(nn.Module):
    def __init__(self):
        super().__init__()
        self.normalizer=FeaturewiseNormalizerV2(30)
        self.encoder=CausalTCNEncoderV2(input_dim=30,width=64)
        self.actor=nn.Sequential(nn.Linear(67,128),nn.ELU(),nn.Linear(128,12),nn.Tanh())

    def forward(self,encoder_history,command):
        latent=self.encoder(self.normalizer(encoder_history))
        return self.actor(torch.cat((latent,command),dim=-1))


class ActorCritic(nn.Module):
    def __init__(self,critic_dim):
        super().__init__();self.actor=Actor()
        self.critic=nn.Sequential(nn.Linear(critic_dim,128),nn.ELU(),nn.Linear(128,128),nn.ELU(),nn.Linear(128,1))
        self.log_std=nn.Parameter(torch.full((12,),-.6))

    def distribution(self,h,c):
        return torch.distributions.Normal(self.actor(h,c),self.log_std.exp().expand(h.shape[0],12))
