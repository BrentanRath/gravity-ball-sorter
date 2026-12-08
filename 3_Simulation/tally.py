import json, collections, sys
TARGET={'Tennis':'Bin_Tennis','Golf':'Bin_Golf','Marble':'Bin_Marble'}
N={'Tennis':3,'Golf':5,'Marble':7}
for label, d in [('BASELINE (as modelled: Tilt 5°)','out_base'),('Tilt 8° only','out_t8'),('Lip +40 only','out_t5_lift40'),('Tilt 8° + lip +40','out_t8_lift40'),('Tilt 8° + lip +40 + felt bin floor','out_fixed')]:
    R=json.load(open(d+'/results.json'))
    tab=collections.defaultdict(collections.Counter); stuck=collections.Counter(); acc=[]; ovf=collections.Counter()
    for r in R:
        assert len(r['balls'])==15, (d, r['seed'], len(r['balls']))
        kinds=collections.Counter(b['kind'] for b in r['balls']); assert kinds==collections.Counter(N), kinds
        for b in r['balls']:
            cat=b['bin'] if b['bin'].startswith('Bin_') else ('Not released' if b['bin'].startswith('NOT') else ('Fell out' if b['bin']=='FELL_OUT' else 'Stuck'))
            tab[b['kind']][cat]+=1
            if cat=='Stuck':
                loc=b['bin'].replace('STUCK on/at ','').replace(', ball','').replace('ball','pile')
                z=b['pos_mm'][2]; where='funnel exit / Stage 1 start' if z>590 or (b['pos_mm'][0]<120 and z>570) else loc
                stuck[(b['kind'], where if 'Funnel' in loc else loc)]+=1
        for k in r.get('overflow',[]): ovf[k]+=1
        acc.append(sum(b['bin']==TARGET[b['kind']] for b in r['balls'])/15)
    cats=['Bin_Tennis','Bin_Golf','Bin_Marble','Stuck','Not released','Fell out']
    print('\n==',label,'== (10 seeds, 150 balls)')
    print('%-8s'%'type'+''.join('%14s'%c for c in cats)+'%8s'%'total')
    tot=0
    for k in N:
        row=[tab[k][c] for c in cats]; tot+=sum(row)
        print('%-8s'%k+''.join('%14d'%v for v in row)+'%8d'%sum(row))
    print('total balls accounted for:', tot, '(expected 150)')
    print('accuracy mean %.1f%%  per-run %s'%(100*sum(acc)/len(acc), [round(100*a) for a in acc]))
    print('runs with funnel/stage-1 jam:', sum(1 for r in R if any('Funnel' in b['bin'] or 'NOT' in b['bin'] for b in r['balls'])))
    print('stuck:', dict(stuck)); print('tennis stacked above bin top (still in chute):', dict(ovf))
