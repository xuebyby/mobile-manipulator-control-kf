import math

def summary(values):
    return dict(rmse=math.sqrt(sum(v*v for v in values)/len(values)),
                mae=sum(abs(v) for v in values)/len(values), maximum=max(map(abs,values)), final=abs(values[-1]))
