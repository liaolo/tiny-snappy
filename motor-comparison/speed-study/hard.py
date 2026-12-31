import json, os
os.environ["GENTLE"]="1"
import numpy as np, flow
from concurrent.futures import ProcessPoolExecutor
def job(a):
    n,k=a; f=json.load(open(flow.fast.HERE/f"peak-{n}.json"))["gait"] if n!="usual" else None
    return max(flow.steady(s,k,"forward",2 if f else 0,f,secs=10)["peak"] for s in ("project","own"))
if __name__=="__main__":
    K=range(100,200)
    with ProcessPoolExecutor(5) as p: R=np.array(list(p.map(job,[(n,k) for n in ("f30a","f30b","usual") for k in K]))).reshape(3,100)
    s=R.mean(0); o=np.argsort(-s); print([(100+int(i),R[:,i].round(2).tolist(),round(flow.bot.varied(100+int(i))[1],2),round(flow.bot.varied(100+int(i))[2],2)) for i in o[:16]]); print("over 3 A of 100:",(R>3).sum(1)); json.dump([100+int(i) for i in o[:14]]+[100+int(i) for i in o[45:55:3]],open("hard.json","w"))
