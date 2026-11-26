"""Original independent reference functions from the frozen processing delivery."""

import random


def reference(program,memory,threads):
    """独立Python参考；各线程输出地址互不重叠。"""
    mem=memory[:];writes=[]
    for tid in range(threads):
        regs=[0]*13+[tid//4,4,tid%4];pc=0;nzp=0
        for _ in range(2048):
            word=program[pc];op=word>>12;rd=(word>>8)&15;rs=(word>>4)&15;rt=word&15;imm=word&255;nextpc=(pc+1)&255
            if op==15:break
            value=None
            if op==1:
                if nzp&((word>>9)&7):nextpc=imm
            elif op==2:
                diff=(regs[rs]-regs[rt])&0xffffffff;nzp=(4 if diff>0 else 2)
            elif op in [3,4,5,6]:
                a,b=regs[rs],regs[rt]
                if op==3:value=a+b
                elif op==4:value=a-b
                elif op==5:value=a*b
                else:
                    if b==0:raise ValueError('division by zero outside model contract')
                    value=a//b
            elif op==7:value=mem[regs[rs]]
            elif op==8:mem[regs[rs]]=regs[rt];writes.append([regs[rs],regs[rt]])
            elif op==9:value=imm
            elif op!=0:raise ValueError('unknown instruction')
            if value is not None and rd<13:regs[rd]=value&255
            pc=nextpc
        else:raise ValueError('reference timeout')
    return mem,writes


def kernels():
    """不同线程数和存储等待条件使用相同可复现工作负载。"""
    rng=random.Random(20261017);cases=[]
    for op in [3,4,5,6,9,10,11]:
        for threads in [4,8,12,16]:
            for profile in [0,1]:
                program=[0x50de,0x300f,0x9100,0x9220,0x9380,0x3410,0x7440,0x3520,0x7550]
                if op<7:program+=[(op<<12)|0x645]
                elif op==9:program+=[0x9600,0x2644,0x140e,0x96ab,0x963c] # CMP equal, branch to index14
                elif op==10:program+=[0x9600,0x9801,0x2988,0x1410,0x96ab,0x963c,0x96e1] # equal branch
                else:program+=[0x9d99,0x9e99,0x9f99,0x36de] # read-only special registers
                program+=[0x3730,0x8076,0xf000]
                memory=[0]*256
                for i in range(32):memory[i]=rng.randrange(256);memory[32+i]=rng.randrange(1,256)
                for i in range(128,256):memory[i]=0xa5
                program+= [0]*(256-len(program));expected,writes=reference(program,memory,threads)
                cases.append({'id':len(cases),'name':f'op{op}_threads{threads}_wait{profile}','threads':threads,'profile':profile,'program':program,'memory':memory,'expected':expected,'writes':writes})
    return cases
