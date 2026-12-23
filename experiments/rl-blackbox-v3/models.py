"""Runtime actor and optimizer-independent Gaussian utilities."""
import math
import torch
from torch import nn
from torch.nn import functional as F


def mlp(dims, final_gain=1.):
    layers = []
    for i,(a,b) in enumerate(zip(dims,dims[1:])):
        linear = nn.Linear(a,b)
        final = i == len(dims)-2
        nn.init.orthogonal_(linear.weight, final_gain if final else math.sqrt(2.))
        nn.init.zeros_(linear.bias)
        layers.extend([linear] if final else [linear,nn.SiLU()])
    return nn.Sequential(*layers)


class Actor(nn.Module):
    def __init__(self, obs, width, kind="mlp", std=.17, sac=False, symmetric=False):
        super().__init__()
        self.kind = kind
        self.width = width
        self.sac = sac
        self.symmetric = symmetric
        if symmetric:
            if kind!="mlp":
                raise ValueError("Fore-aft reflection is implemented for the feed-forward actor")
            reflection=torch.ones(19)
            reflection[[0,3,5,6,7,8,9,11,12,13,14,15,16,18]]=-1
            self.register_buffer("reflection",reflection.repeat(obs//19),persistent=False)
        if kind=="gru":
            self.encoder = nn.Sequential(nn.Linear(obs,width),nn.SiLU())
            self.memory = nn.GRUCell(width,width)
        self.net = mlp([obs if kind=="mlp" else obs+width,width,width,4 if sac else 2],.048)
        if sac:
            self.net[-1].bias.data[2:] = math.log(std)
        else:
            self.logstd = nn.Parameter(torch.full((2,),math.log(std)))

    def state(self,n,device):
        return torch.zeros((n,self.width if self.kind=="gru" else 0),device=device)

    def forward(self,obs,hidden=None):
        if self.kind=="gru":
            hidden=self.memory(self.encoder(obs),hidden)
            obs=torch.cat((obs,hidden),dim=-1)
        if self.symmetric:
            direct,mirrored=self.net(torch.cat((obs,obs*self.reflection),dim=0)).chunk(2,dim=0)
            if self.sac:
                out=torch.cat((.5*(direct[:,:2]-mirrored[:,:2]),.5*(direct[:,2:]+mirrored[:,2:])),dim=-1)
            else:
                out=.5*(direct-mirrored)
        else:
            out=self.net(obs)
        if self.sac:
            mu,logs=out.chunk(2,dim=-1)
        else:
            mu=out
            logs=self.logstd.expand_as(mu)
        return mu,logs.clamp(-4.5,.05),hidden

    def sequence(self,obs,hidden,resets):
        means,logs=[],[]
        for x,done in zip(obs,resets):
            m,s,hidden=self(x,hidden)
            means.append(m); logs.append(s)
            hidden=hidden*(~done)[:,None]
        return torch.stack(means),torch.stack(logs)


def normal_logp(z,m,s):
    return (-.5*((z-m)*(-s).exp()).square()-s-.5*math.log(2*math.pi)).sum(-1)


def squashed_logp(z,m,s):
    jac = 2*(math.log(2.)-z-F.softplus(-2*z))
    return normal_logp(z,m,s)-jac.sum(-1)


def gaussian_kl(old_mu,old_s,mu,s):
    return (s-old_s+.5*(((2*old_s).exp()+(old_mu-mu).square())*(-2*s).exp()-1.)).sum(-1)
