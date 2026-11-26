from pathlib import Path
import json

OUT=Path(__file__).resolve().parent
rng=0xc0ffee
def random_value():
    global rng
    rng=(rng^(rng<<13))&0xffffffff
    rng=(rng^(rng>>17))&0xffffffff
    rng=(rng^(rng<<5))&0xffffffff
    return rng%17-8

cases=[]
for index,rows,cols,stride,state in [(0,16,16,19,0),(1,13,10,19,1),(2,1,1,17,2),(3,16,16,16,0)]:
    a=[(i*71+j*33+index*9)&255 for i in range(rows) for j in range(cols)]
    expected=[a[i*cols+j] if j<cols else 0xa5 for i in range(rows) for j in range(stride)]
    cases.append(dict(id='roundtrip_'+str(index),kind=0,rows=rows,cols=cols,stride=stride,state=state,bias=0,ta=0,tb=0,small=0,relu=0,a=a,b=[],d=[],expected=expected,rtl_common=True))
for index in range(16):
    a=[];b=[];d=[]
    for i in range(16):
        for j in range(16):
            av=random_value();bv=random_value();dv=random_value()*97 if index>=5 else 0
            if index==0:av=0;bv=random_value()
            elif index==1:av=(i*16+j)%256-128;bv=int(i==j)
            elif index==2:av=127;bv=127
            elif index==3:av=-128;bv=-128
            elif index==4:av=-128;bv=127
            a.append(av);b.append(bv);d.append(dv)
    ta=index in (7,10);tb=index in (8,11);small=index>=12;relu=index>=14
    expected=[]
    for i in range(16):
        for j in range(16):
            value=d[i*16+j]
            for k in range(16):value+=(a[k*16+i] if ta else a[i*16+k])*(b[j*16+k] if tb else b[k*16+j])
            if small:
                if relu:value=max(0,value)
                value=max(-128,min(127,value))
            expected.append(value)
    cases.append(dict(id='matmul_'+str(index),kind=1,rows=16,cols=16,stride=19 if small else 68,state=0,bias=int(index>=5),ta=int(ta),tb=int(tb),small=int(small),relu=int(relu),a=a,b=b,d=d,expected=expected,rtl_common=True))
# 额外定向/随机测试与20项RTL共用基准分开登记。
for index in range(24):
    n=[1,4,8,16][index%4];bias=index>=4;ta=index%6==1;tb=index%6==2;small=index%3==0;relu=small and index%2==0
    a=[random_value() for _ in range(n*n)];b=[random_value() for _ in range(n*n)];d=[random_value()*97 if bias else 0 for _ in range(n*n)]
    if index==0:a=[-128];b=[127];small=False;relu=False
    expected=[]
    for i in range(n):
        for j in range(n):
            value=d[i*n+j]
            for k in range(n):value+=(a[k*n+i] if ta else a[i*n+k])*(b[j*n+k] if tb else b[k*n+j])
            if small:value=max(-128,min(127,max(0,value) if relu else value))
            expected.append(value)
    cases.append(dict(id='extended_'+str(index),kind=1,rows=n,cols=n,stride=n+3 if small else n*4+4,state=0,bias=int(bias),ta=int(ta),tb=int(tb),small=int(small),relu=int(relu),a=a,b=b,d=d,expected=expected,rtl_common=False))
(OUT/'cases.json').write_text(json.dumps({'seed':'0x00C0FFEE','reference':'independent Python signed-integer calculation','cases':cases},ensure_ascii=False,indent=2)+'\n')
lines=[]
for c in cases:
    attrs=[c[k] for k in ['id','kind','rows','cols','stride','state','bias','ta','tb','small','relu']]
    lines.append('CASE '+' '.join(map(str,attrs)))
    for tag,key in [('A','a'),('B','b'),('D','d'),('Y','expected')]:lines.append(tag+' '+str(len(c[key]))+' '+' '.join(map(str,c[key])))
(OUT/'cases.txt').write_text('\n'.join(lines)+'\n')
print('44项功能数据：20项RTL共用基准，24项扩展测试。')
