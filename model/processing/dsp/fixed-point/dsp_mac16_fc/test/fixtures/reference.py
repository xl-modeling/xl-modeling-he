"""Original independent reference functions from the frozen processing delivery."""

import random


def vectors(dsp):
    """用独立 Python 状态机产生复位、阻塞、边界、随机和溢出向量。"""
    rng=random.Random(20261015+(4 if dsp else 5));state={'busy':0,'cnt':0,'valid':0,'value':0,'acc':0,'op':0,'a':0,'b':0}
    rows=[];accepts=completes=0;mask=(1<<40)-1
    n=18000 if dsp else 2200
    for cycle in range(n):
        rn=int(cycle not in [0,1,127,128,129,311,312]);v=int(cycle%11!=0);r=int(cycle%37<25)
        op=rng.randrange(4);a=rng.randrange(65536);b=rng.randrange(65536);pixels=[rng.randrange(256) for _ in range(9)]
        if dsp and 600<cycle<14500:op=2;a=b=32768;v=r=1
        if not dsp and cycle<100:
            pixels=([0]*9 if cycle<20 else [255]*9 if cycle<40 else [255,0,0,255,0,0,255,0,0] if cycle<60 else [i*8 for i in range(9)] if cycle<80 else [0,0,0,0,255,0,0,0,0])
        ready=int(not state['busy'] and not state['valid']) if dsp else int(not state['valid'] or r)
        rows.append([rn,v,r,op,a,b]+pixels+[ready,state['valid'],state['value']])
        if not rn:state={'busy':0,'cnt':0,'valid':0,'value':0,'acc':0,'op':0,'a':0,'b':0};continue
        take=v and ready;oldbusy=state['busy'];accepts+=int(bool(take));completes+=int(bool(state['valid'] and r))
        if dsp:
            if state['valid'] and r:state['valid']=0
            if take:state.update(busy=1,cnt=5,op=op,a=a,b=b)
            if oldbusy:
                state['cnt']-=1
                if not state['cnt']:
                    aa=state['a'] if state['a']<32768 else state['a']-65536
                    bb=state['b'] if state['b']<32768 else state['b']-65536
                    prod=aa*bb;cmd=state['op']
                    state['acc']=([0,prod,state['acc']+prod,state['acc']-prod][cmd])&mask
                    state.update(value=state['acc'],valid=1,busy=0)
        elif ready:
            state['valid']=v
            if v:
                # 卷积核参考，与 C++ 差分表达式采用不同的计算形式。
                gx=sum(x*c for x,c in zip(pixels,[-1,0,1,-2,0,2,-1,0,1]))
                gy=sum(x*c for x,c in zip(pixels,[1,2,1,0,0,0,-1,-2,-1]))
                state['value']=min(abs(gx)+abs(gy),255)
    return rows,{'seed':20261015+(4 if dsp else 5),'cycles':n,'accepted':accepts,'completed':completes,'reset_edges':7,'scope':'逐周期ready/valid及所有有效输出数据；复位中止的在途事务不计作完成'}
