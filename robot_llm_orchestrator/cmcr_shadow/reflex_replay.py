"""Synthetic one-dimensional approach; fit a diagnostic CMCR readout."""
import argparse
import json
import math
import numpy as np
from cmcr_bridge import Shadow

NAMES = ('clear', 'slow', 'stop')


def scene(seed, ticks=120):
    """Ground truth distance evolves independently of the shadow estimate."""
    g=np.random.default_rng(seed)
    speed=float(g.uniform(.22,.85))
    gap=float(g.uniform(.5,1.7))
    close=float(g.uniform(-.08,.32))
    if seed%4==0:
        close=-speed  # stationary gap
    missing_start=int(g.integers(25,75))
    missing_for=int(g.integers(10,25))
    for t in range(ticks):
        distance=max(.035,gap-(speed+close)*t*.01)
        if seed%6==0 and t>75:
            distance+=min(.8,(t-75)*.020)
        stopping=.10+speed*.25+speed**2/(2*.80)
        label=2 if distance<stopping else 1 if distance<stopping+.28 else 0
        missing=missing_start<=t<missing_start+missing_for
        observed=None if missing else float(np.clip(distance+g.normal(0,.028),0,2))
        yield speed,observed,label,stopping


def extract(model, seeds):
    features=[];y=[];hold=[];instant=[];missing=[]
    ids=model.active['vision']
    nparts=model.layers
    for seed in seeds:
        model.core.reset()
        past=None; age=0
        for speed,obs,label,cut in scene(seed):
            feat=[0.]*128
            feat[0]=-1 if obs is None else 1.
            feat[1]=0. if obs is None else obs/2
            feat[2]=speed
            model.frame({'vision':feat})
            # Read from the same 8 angular neighbors in every radial layer.
            state=model.last_state.reshape(nparts,model.n)
            features.append(state[:,ids[:8]].flatten().numpy().copy())
            y.append(label); missing.append(obs is None)
            classify=lambda d: 2 if d<cut else 1 if d<cut+.28 else 0
            if obs is not None:past=obs;age=0
            else:age+=1
            hold.append(classify(past) if past is not None and age<=15 else 2)
            instant.append(classify(obs) if obs is not None else 2)
    return tuple(np.asarray(z) for z in (features,y,instant,hold,missing))


def stats(a,b,missing):
    stop=b==2;clear=b==0
    mat=np.zeros((3,3),dtype=int)
    np.add.at(mat,(b,a),1)
    return dict(accuracy=float((a==b).mean()),dropout_accuracy=float((a[missing]==b[missing]).mean()),
                missed_stop=int((stop&(a!=2)).sum()),false_stop_when_clear=int((clear&(a==2)).sum()),
                stop_frames=int(stop.sum()),confusion=mat.tolist())


def experiment(train=24,test=12):
    # Disjoint scene seeds. Do not retune the readout on holdout.
    s=Shadow(4,4)
    x,y,*_=extract(s,range(train))
    q,z,instant,hold,missing=extract(s,range(1000,1000+test))
    mu=x.mean(axis=0);sigma=np.maximum(x.std(axis=0),1e-5)
    def standard(a):
        return np.column_stack((np.ones(len(a)),(a-mu)/sigma))
    a,b=standard(x),standard(q)
    w=np.linalg.solve(a.T@a+.1*np.eye(a.shape[1]),a.T@np.eye(3)[y])
    pred=np.argmax(b@w,axis=1)
    return dict(train_scenes=train,test_scenes=test,steps_per_scene=120,neurons=s.n*s.layers,
                classes=NAMES,readout=stats(pred,z,missing),depth_immediate=stats(instant,z,missing),
                depth_hold=stats(hold,z,missing),dropped_frames=int(missing.sum()),
                execution='shadow: no commands published or used to move state')


def main():
    p=argparse.ArgumentParser(description=__doc__);p.add_argument('--train',type=int,default=24);p.add_argument('--test',type=int,default=12);a=p.parse_args()
    if not 1<=a.train<=100 or not 1<=a.test<=100:p.error('train/test scene count must be 1–100')
    print(json.dumps(experiment(a.train,a.test),indent=2))
if __name__=='__main__':
    main()
