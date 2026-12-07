"""Fixed NumPy class-balanced linear ridge; raw scores are not probabilities."""
import math
import numpy as np

CLASSES=('can','pet','pack','other')


def checked(x,y=None):
    x=np.asarray(x,dtype=np.float64)
    if x.ndim!=2 or not len(x) or not x.shape[1] or not np.isfinite(x).all():raise ValueError('invalid/nonfinite feature matrix')
    if y is not None:
        a=np.asarray(y)
        if a.shape!=(len(x),) or a.dtype.kind not in 'iu' or not np.isin(a,np.arange(4)).all():raise ValueError('invalid labels')
        return x,a.astype(int)
    return x


def fit(x,y):
    x,y=checked(x,y);counts=np.bincount(y,minlength=4)
    if np.any(counts==0):raise ValueError('all four training classes are required')
    mean=x.mean(0);std=x.std(0);std=np.where(std==0,1.,std)
    z=(x-mean)/std;target=2*np.eye(4)[y]-1
    w=len(y)/(4*counts[y]);xm=np.average(z,axis=0,weights=w);ym=np.average(target,axis=0,weights=w)
    a=(z-xm)*np.sqrt(w[:,None]);b=(target-ym)*np.sqrt(w[:,None])
    coef=a.T@np.linalg.solve(a@a.T+np.eye(len(y)),b)
    intercept=ym-xm@coef
    residual=z@coef+intercept-target
    gradient=z.T@(w[:,None]*residual)+coef
    objective=float(np.sum(w[:,None]*residual**2)+np.sum(coef**2))
    return dict(mean=mean,std=std,coef=coef,intercept=intercept,class_counts=counts,alpha=np.array(1.),
                objective=np.array(objective),gradient_max=np.array(np.abs(gradient).max()))


def scores(model,x):
    x=checked(x)
    if x.shape[1]!=len(model['mean']):raise ValueError('feature width mismatch')
    values=((x-model['mean'])/model['std'])@model['coef']+model['intercept']
    if not np.isfinite(values).all():raise ValueError('nonfinite scores')
    return values


def predictions(model,x):
    # np.argmax deterministically chooses the first class in CLASSES on an exact tie.
    return scores(model,x).argmax(1)


def report(y,pred):
    y=np.asarray(y);pred=np.asarray(pred)
    if not len(y) or y.shape!=pred.shape or not np.isin(y,range(4)).all() or not np.isin(pred,range(4)).all():raise ValueError('invalid evaluation labels')
    cm=np.zeros((4,4),dtype=int)
    for a,b in zip(y,pred):cm[int(a),int(b)]+=1
    per={}
    for i,label in enumerate(CLASSES):
        tp=int(cm[i,i]);n=int(cm[i].sum());p=int(cm[:,i].sum())
        per[label]={'n':n,'precision':tp/p if p else None,'recall':tp/n if n else None,
                    'f1':2*tp/(n+p) if n+p else None}
    correct=int(np.trace(cm));n=len(y);rate=correct/n;z=1.959963984540054
    center=(rate+z*z/(2*n))/(1+z*z/n);half=z*math.sqrt(rate*(1-rate)/n+z*z/(4*n*n))/(1+z*z/n)
    return dict(n=n,correct=correct,accuracy=rate,accuracy_wilson95=[center-half,center+half],
        class_order=CLASSES,confusion_true_rows_pred_cols=cm.tolist(),per_class=per,
        macro_f1=float(np.mean([v['f1'] if v['f1'] is not None else 0. for v in per.values()])),
        other_false_accept={'count':int(cm[3,:3].sum()),'n':int(cm[3].sum()),
                            'rate':float(cm[3,:3].sum()/cm[3].sum()) if cm[3].sum() else None},
        target_false_reject={'count':int(cm[:3,3].sum()),'n':int(cm[:3,:].sum()),
                             'rate':float(cm[:3,3].sum()/cm[:3,:].sum()) if cm[:3,:].sum() else None})
