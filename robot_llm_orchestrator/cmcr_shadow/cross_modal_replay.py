"""Conjoin delayed synthetic cues; compare a separate safety veto."""
import json, itertools
import numpy as np
import torch
from torch import nn
from cmcr_bridge import Shadow, WIDTH

PORTS=('audio','vision','pddl')
LABELS=('none','switch_off','seek_safe_path')
TICKS=24

def labels(bits):
    request,on,handle=bits
    return 0 if not(request and on) else (1 if handle else 2)

def output_with_veto(intention, approaching, hot):
    """Independent test oracle; never publishes a command."""
    return {'intention':intention,'inhibited':bool(approaching and hot is not False)}

def groups(seeds, omit=None):
    for seed in seeds:
        g=np.random.default_rng(seed)
        starts=np.array((1,7,13))[g.permutation(3)]+g.integers(0,3,3)
        gains=g.uniform(.7,1.,3)
        noise=g.normal(0,.008,(TICKS,3)).clip(-.04,.04)
        for bits in itertools.product((False,True),repeat=3):
            stream=noise.copy()
            for ch, (at,b) in enumerate(zip(starts,bits,strict=True)):
                stream[at:at+3,ch]+=(1 if b else -1)*gains[ch]
            if omit in PORTS:stream[:,PORTS.index(omit)]=0.
            yield stream.clip(-1.,1.),labels(bits)

def encode(model, seq, mode):
    if mode=='history':return seq.flatten() # no sphere, explicit input history
    if mode=='last':return seq[-1]          # no sphere, current input only
    model.core.reset()
    # Cue maps broadcast one diagnostic value to the fixed modality patch.
    for row in seq:
        model.frame({m:[float(v)]*WIDTH[m] for m,v in zip(PORTS,row,strict=True)})
    b=model.last_state.reshape(model.layers,model.n)
    return b[:,torch.cat([model.active[k] for k in PORTS])].flatten().numpy()

def arrays(model,seeds,mode,omit=None):
    x,y=[],[]
    for seq,target in groups(seeds,omit):
        x.append(encode(model,seq,mode));y.append(target)
    return torch.as_tensor(np.stack(x),dtype=torch.float32),torch.tensor(y)

def train(x,y):
    mu=x.mean(0);sig=x.std(0).clamp_min(.0001)
    torch.manual_seed(19)
    d=nn.Sequential(nn.Linear(x.shape[1],24),nn.Tanh(),nn.Linear(24,3))
    o=torch.optim.Adam(d.parameters(),lr=.016)
    g=torch.Generator().manual_seed(13)
    for i in range(350):
        k=torch.randint(len(y),(64,),generator=g);o.zero_grad()
        z=d((x[k]-mu)/sig);nn.functional.cross_entropy(z,y[k]).backward();o.step()
    with torch.no_grad():
        return lambda a:d((a-mu)/sig).argmax(1)

def measure(pred,y):
    pos=y!=0
    return {'correct':int((pred==y).sum()),'total':len(y),
            'requests_correct':int((pred[pos]==y[pos]).sum()),'requests_total':int(pos.sum())}
def experiment():
    torch.set_num_threads(1)
    model=Shadow(4,4)
    tg=range(32); hg=range(1000,1016)
    results={}
    for mode in ('sphere','history','last'):
        x,y=arrays(model,tg,mode)
        f=train(x,y)
        q,z=arrays(model,hg,mode)
        pred=f(q);out=measure(pred,z)
        out['ablations']={}
        for port in PORTS:
            p,l=arrays(model,hg,mode,port)
            out['ablations'][port]=measure(f(p),l)
        results[mode]=out
    # Strongest transparent control for this synthetic cue schema.
    transparent=[]
    for seq,truth in groups(hg):
        peaks=seq[np.argmax(np.abs(seq),axis=0),np.arange(3)]
        transparent.append(labels(peaks>0)==truth)
    results['explicit_buffer_rule']={'correct':sum(transparent),'total':len(transparent)}
    # Explicit independent checks: dangerous motion aborted; task intention retained.
    states=[output_with_veto('switch_off',True,t) for t in (True,None,False)]
    assert [z['inhibited'] for z in states]==[True,True,False]
    assert all(z['intention']=='switch_off' for z in states)
    return dict(train_groups=len(tg),test_groups=len(hg),ticks=TICKS,results=results,
                veto_sequence=states,actuation=False)
if __name__=='__main__':print(json.dumps(experiment(),indent=2))
