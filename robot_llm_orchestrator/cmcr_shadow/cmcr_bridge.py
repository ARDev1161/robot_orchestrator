"""CMCR replay/observer. Never publishes goals or robot commands."""
import argparse
import json
import math
from pathlib import Path
import re

WIDTH = {'pddl': 64, 'audio': 64, 'vision': 128}
MAX_PDDL = 256_000
MAX_FRAME = 32_768


def validate(frame):
    if not isinstance(frame, dict) or frame.keys() - WIDTH.keys():
        raise ValueError('expected fields pddl, audio or vision')
    data = {}
    for name, values in frame.items():
        if type(values) is not list or len(values) != WIDTH[name]:
            raise ValueError(f'{name}: expected {WIDTH[name]} values')
        if any(type(v) not in (int, float) or not -1 <= v <= 1 for v in values):
            raise ValueError(f'{name}: expected finite numeric values in [-1, 1]')
        data[name] = values
    return data


def pddl_summary(source):
    """Read-only shape/count features for the smoke; not a semantic PDDL parser."""
    if not isinstance(source, str) or not 0 < len(source) <= MAX_PDDL:
        raise ValueError('invalid PDDL input size')
    text = re.sub(r';[^\n]*', '', source).lower()
    if not re.match(r'\s*\(\s*define\b', text):
        raise ValueError('not a PDDL problem')
    depth = 0
    for v in text:
        if v == '(':
            depth += 1
        elif v == ')':
            depth -= 1
        if not 0 <= depth <= 64:
            raise ValueError('unbalanced or too deep PDDL input')
    if depth or not re.search(r'\(\s*problem\s+[^()\s]+\s*\)', text):
        raise ValueError('unbalanced PDDL or missing problem name')
    result = [0.] * WIDTH['pddl']
    vocabulary = ('objects', 'init', 'goal', 'connected', 'adjacent', 'at', 'robot-at',
                  'room', 'zone', 'door', 'object', 'visited', 'blocked')
    tokens = re.findall(r'[a-z][a-z0-9_-]*', text)
    for i, term in enumerate(vocabulary):
        result[i] = min(1., tokens.count(term) / 16)
    result[16] = min(1., len(tokens) / 1024)
    return result


class Shadow:
    def __init__(self, freq=8, layers=4):
        import torch
        from cmcr.core import Reservoir, sphere
        if type(freq) is not int or freq not in (4, 8, 16) or type(layers) is not int or not 2 <= layers <= 24:
            raise ValueError('freq in {4,8,16}, layers in [2,24]')
        self.torch = torch
        points, adj, _ = sphere(10*freq*freq+2,6,seed=0)
        n = len(points)
        self.n, self.layers = n, layers
        # Surface rings share the angular index; only identical angular
        # indices connect across adjacent layers. Layer 0 is outermost.
        radial = torch.arange(n)
        idx, weight = [], []
        for i in range(layers):
            off = i*n
            lo, hi = max(0,i-1)*n, min(layers-1,i+1)*n
            idx.append(torch.cat((adj+off, (radial+lo)[:,None], (radial+hi)[:,None]),1))
            w = torch.zeros(n, 8)
            w[:,:6] = .07
            w[:,6] = .18 if i else 0
            w[:,7] = .18 if i+1<layers else 0
            weight.append(w)
        self.core = Reservoir(torch.cat(idx), torch.cat(weight),
                              torch.full((n*layers,),.05),dt=.01,gain=.85)
        tetra = torch.tensor(((1,1,1),(-1,-1,1),(1,-1,-1),(-1,1,-1)),dtype=points.dtype)
        scores = tetra@points.T/math.sqrt(3)
        # Scaling smoke: nearest-node disjoint patches, not calibrated physical radii.
        candidates = scores.argsort(dim=1,descending=True,stable=True)
        size = 8 if freq==4 else 32
        ports = candidates[:,:size]
        if ports.unique().numel() != 4*size:
            raise ValueError('overlapping port patches')
        self.active = dict(zip(WIDTH,ports[:3],strict=True))
        self.reserved = ports[3]
        # Fixed folding only validates transport. Production feature codecs,
        # learned tensors, spatial memory and motor output are intentionally absent.
        self.gather = {name:(torch.arange(count)%size, 1.0/(count//size))
                       for name,count in WIDTH.items()}

    def frame(self, values):
        torch = self.torch
        values = validate(values)
        drive = torch.zeros(self.n*self.layers)
        for name,data in values.items():
            index,scale = self.gather[name]
            packed = torch.zeros(len(self.active[name]))
            packed.index_add_(0,index,torch.tensor(data,dtype=drive.dtype)*scale)
            drive[self.active[name]] = packed
        state = self.core.step(drive)
        self.last_state = state
        rms = lambda p: float(p.square().mean().sqrt())
        return {'tick':self.core.tick,'nodes':state.numel(),'state_max':float(state.abs().max()),
                'port_rms':{name:rms(state[idx]) for name,idx in self.active.items()},
                'layer_rms':[rms(row) for row in state.reshape(self.layers,self.n)]}


def replay(path, core):
    with Path(path).open(encoding='utf-8') as stream:
        for line in stream:
            if len(line)>MAX_FRAME:
                raise ValueError('frame too large')
            if line.strip():
                yield core.frame(json.loads(line))


def main():
    cli=argparse.ArgumentParser(description=__doc__)
    cli.add_argument('--replay',type=Path,required=True)
    cli.add_argument('--freq',type=int,default=8)
    cli.add_argument('--layers',type=int,default=4)
    args=cli.parse_args()
    for row in replay(args.replay,Shadow(args.freq,args.layers)):
        print(json.dumps(row,allow_nan=False))

if __name__ == '__main__':
    main()
