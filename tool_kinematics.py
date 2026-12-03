"""Body-local FK fitted from measured poses; polynomial valid only locally."""
import itertools
import numpy as np
POWERS=[p for degree in range(4) for p in itertools.combinations_with_replacement(range(5),degree)]
def features(q):
    q=np.atleast_2d(q)
    return np.stack([np.prod(q[:,p],axis=1) if p else np.ones(len(q)) for p in POWERS],axis=1)
def evaluate(q,center,weights):return features(np.asarray(q)-center)@weights
def jacobian(q,center,weights):
    z=np.asarray(q)-center;J=np.zeros((3,5))
    for k,p in enumerate(POWERS):
        for j in range(5):
            if j in p:
                rest=list(p);rest.remove(j)
                J[:,j]+=p.count(j)*np.prod(z[rest])*weights[k]
    return J
