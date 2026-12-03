import json,collections,sys
P='/home/bogdan/work/coralmicro/examples/sentai_runtime/experiments/s274_tpu_instruction_loop/power/power_b1782.jsonl'
t=None
for l in open(P):
    if '"mark": "top"' in l: t=json.loads(l)['t']
b=collections.defaultdict(list)
for l in open(P):
    if '"p"' in l:
        d=json.loads(l)
        if t-2<=d['t']<=t+int(sys.argv[1]) : b[int((d['t']-t)//1)].append(d['p'])
print(' '.join('%d:%.3f'%(k,min(v)) for k,v in sorted(b.items())), '(min per 1 s)')
