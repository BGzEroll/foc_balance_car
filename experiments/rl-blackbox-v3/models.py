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
    def __init__(self, obs, width, kind="mlp", std=.17, sac=False, symmetric=False, logstd_max=.05, identify=False):
        super().__init__()
        self.kind = kind
        self.width = width
        self.sac = sac
        self.symmetric = symmetric
        self.logstd_max=logstd_max
        self.identify=identify
        self.disable_ident=False
        if symmetric:
            reflection=torch.ones(19)
            reflection[[0,3,5,6,7,8,9,11,12,13,14,15,16,18]]=-1
            self.register_buffer("reflection",reflection.repeat(obs//19),persistent=False)
        if kind!="mlp":
            self.encoder = nn.Sequential(nn.Linear(obs,width),nn.SiLU())
            self.memory = nn.GRUCell(width,width)
            if identify:
                self.system_id=nn.Linear(width,4)
        self.memory_features=(width if kind=="gru" else 0)+4*identify
        self.net = mlp([obs+self.memory_features,width,width,4 if sac else 2],.048)
        if sac:
            self.net[-1].bias.data[2:] = math.log(std)
        else:
            self.logstd = nn.Parameter(torch.full((2,),math.log(std)))

    def state(self,n,device):
        return torch.zeros((n,self.width*(1+self.symmetric) if self.kind!="mlp" else 0),device=device)

    def identify_state(self,hidden):
        if self.symmetric:
            direct,mirror=hidden.chunk(2,dim=-1)
            return .5*(self.system_id(direct)+self.system_id(mirror))
        return self.system_id(hidden)

    @torch.no_grad()
    def neutralize_command_columns(self):
        # Features 11 and 18 contain opposite contributions from the raw velocity command.
        # Keep the zero-command function and remove untrained command dependence at initialization.
        projection=self.net[0].weight
        for base in range(0,projection.shape[1]-self.memory_features,19):
            projection[:,base+11].copy_(projection[:,base+18])
            projection[:,base+12].zero_()

    def forward(self,obs,hidden=None):
        if self.symmetric:
            obs=torch.cat((obs,obs*self.reflection),dim=0)
        if self.kind!="mlp":
            sequence=torch.cat(hidden.chunk(2,dim=-1),dim=0) if self.symmetric else hidden
            sequence=self.memory(self.encoder(obs),sequence)
            hidden=torch.cat(sequence.chunk(2,dim=0),dim=-1) if self.symmetric else sequence
            if self.kind=="gru":
                obs=torch.cat((obs,sequence),dim=-1)
            if self.identify:
                prediction=self.system_id(sequence)
                obs=torch.cat((obs, torch.zeros_like(prediction) if self.disable_ident else prediction),dim=-1)
        if self.symmetric:
            direct,mirrored=self.net(obs).chunk(2,dim=0)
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
        return mu,logs.clamp(-4.5,self.logstd_max),hidden

    def sequence(self,obs,hidden,resets):
        means,logs,predictions=[],[],[]
        for x,done in zip(obs,resets):
            m,s,hidden=self(x,hidden)
            means.append(m); logs.append(s)
            if self.identify:
                predictions.append(self.identify_state(hidden))
            hidden=hidden*(~done)[:,None]
        return torch.stack(means),torch.stack(logs),torch.stack(predictions) if predictions else None


@torch.no_grad()
def inherit_actor(actor, original):
    """Add inactive network capacity without changing the parent policy output."""
    if actor.symmetric != original["config"].get("symmetric",False):
        raise ValueError("This transfer preserves the parent's reflection architecture")
    old=original["actor"]
    for i,layer in zip((0,2,4),actor.net[::2]):
        weights=old[f"net.{i}.weight"]
        bias=old[f"net.{i}.bias"]
        rows=min(2,layer.weight.shape[0]) if i==4 else weights.shape[0]
        cols=weights.shape[1]
        layer.weight[:rows].zero_()
        layer.weight[:rows,:cols].copy_(weights[:rows])
        layer.bias[:rows].copy_(bias[:rows])


def normal_logp(z,m,s):
    return (-.5*((z-m)*(-s).exp()).square()-s-.5*math.log(2*math.pi)).sum(-1)


def squashed_logp(z,m,s):
    jac = 2*(math.log(2.)-z-F.softplus(-2*z))
    return normal_logp(z,m,s)-jac.sum(-1)


def gaussian_kl(old_mu,old_s,mu,s):
    return (s-old_s+.5*(((2*old_s).exp()+(old_mu-mu).square())*(-2*s).exp()-1.)).sum(-1)
