# Best result for each tread depth, with the spare joint travel a real robot would have, ready for `npm run strides`.
import json,re,glob,os,sys,math
W=sys.argv[1]; best={}
for t in glob.glob(W+'/steps/r*.txt'):
    s=open(t,encoding='utf8').read(); m=re.search(r'cost ([\d.]+)',s); j=t[:-4]+'.json'
    if not m or not os.path.exists(j): print('no result:',os.path.basename(t)); continue
    run=os.path.basename(t)[1:].split('_')[0]; v='VALID' if 'NOT VALID' not in s and 'VALID' in s else 'NOT VALID '+s.split('NOT VALID')[-1].strip()
    print(os.path.basename(t)[:-4],m[1],v[:120]); best.setdefault(run,[]).append((v!='VALID',float(m[1]),j))
os.makedirs(W+'/collect',exist_ok=True)
for run,x in sorted(best.items()):
    q=json.load(open(min(x)[2])); l=q['design']['limits']
    l['yaw']=[-math.pi/2,math.pi/2]; l['slide']=[round(l['slide'][0]-0.03,4),round(l['slide'][1]+0.03,4)]
    json.dump(q,open(f'{W}/collect/step{run}.json','w')); print('step',run,'from',os.path.basename(min(x)[2]),l['slide'])
