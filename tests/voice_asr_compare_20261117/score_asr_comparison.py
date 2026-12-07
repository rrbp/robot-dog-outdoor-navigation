"""Offline CER comparison; never reads/transmits audio or invents references.

Benchmark: {"results":[{"model":"...","channel":"left","audio":"id","text":"..."}]}
References: {"references":[{"audio":"id","text":"human transcript"}]}
Additional benchmark fields are retained as metadata. Missing references stay unscored.
"""
import argparse
import json
from pathlib import Path
import unicodedata


def normalize(text):
    # Do not normalize Chinese/Arabic numbers, units, symbols or homophones.
    return ''.join(c for c in text.lower() if not c.isspace() and not unicodedata.category(c).startswith('P'))


def edits(reference,hypothesis):
    """Unit-cost Levenshtein; deterministic ties: match/substitution, deletion, insertion."""
    n,m=len(reference),len(hypothesis)
    dp=[[0]*(m+1) for _ in range(n+1)]
    for i in range(n+1): dp[i][0]=i
    for j in range(m+1): dp[0][j]=j
    for i in range(1,n+1):
        for j in range(1,m+1):
            dp[i][j]=min(dp[i-1][j-1]+(reference[i-1]!=hypothesis[j-1]),dp[i-1][j]+1,dp[i][j-1]+1)
    operations=[];i,j=n,m
    while i or j:
        if i and j and reference[i-1]==hypothesis[j-1] and dp[i][j]==dp[i-1][j-1]:
            i-=1;j-=1
        elif i and j and dp[i][j]==dp[i-1][j-1]+1:
            operations.append(dict(op='substitute',reference_index=i-1,hypothesis_index=j-1,reference=reference[i-1],hypothesis=hypothesis[j-1]));i-=1;j-=1
        elif i and dp[i][j]==dp[i-1][j]+1:
            operations.append(dict(op='delete',reference_index=i-1,hypothesis_index=j,reference=reference[i-1],hypothesis=''));i-=1
        else:
            operations.append(dict(op='insert',reference_index=i,hypothesis_index=j-1,reference='',hypothesis=hypothesis[j-1]));j-=1
    return list(reversed(operations))


def score(benchmark,references):
    refs={}
    for row in references['references']:
        if row['audio'] in refs: raise ValueError('Duplicate reference audio: '+row['audio'])
        if not isinstance(row['text'],str): raise TypeError('Reference text must be a human transcript string')
        refs[row['audio']]=row['text']
    rows=[];seen=set();totals={}
    for row in benchmark['results']:
        key=(row['model'],str(row['channel']),row['audio'],row.get('repetition',0))
        if key in seen: raise ValueError('Duplicate model/channel/audio result: '+str(key))
        seen.add(key)
        result=dict(row)
        if row['audio'] not in refs:
            result.update(scored=False,reason='missing explicit human reference');rows.append(result);continue
        original=refs[row['audio']];ref=normalize(original);hyp=normalize(row['text'])
        ops=edits(ref,hyp)
        counts={name:sum(op['op']==name for op in ops) for name in ('substitute','delete','insert')}
        result.update(scored=True,reference=original,normalized_reference=ref,normalized_hypothesis=hyp,
                      reference_characters=len(ref),edit_distance=len(ops),cer=len(ops)/len(ref) if ref else None,
                      counts=counts,edit_operations=ops)
        rows.append(result)
        aggregate=totals.setdefault((key[0],key[1],key[3]),dict(model=row['model'],channel=row['channel'],repetition=key[3],recordings=0,reference_characters=0,edit_distance=0))
        aggregate['recordings']+=1;aggregate['reference_characters']+=len(ref);aggregate['edit_distance']+=len(ops)
    for aggregate in totals.values():
        n=aggregate['reference_characters'];aggregate['micro_cer']=aggregate['edit_distance']/n if n else None
    return dict(normalization='lowercase; remove Unicode punctuation and whitespace; numbers/symbols unchanged',
                index_units='zero-based normalized Unicode characters',results=rows,aggregates=list(totals.values()))


def main():
    p=argparse.ArgumentParser(description=__doc__)
    p.add_argument('--benchmark',type=Path,required=True)
    p.add_argument('--references',type=Path,required=True)
    p.add_argument('--out',type=Path,required=True)
    args=p.parse_args()
    result=score(json.loads(args.benchmark.read_text(encoding='utf-8-sig')),json.loads(args.references.read_text(encoding='utf-8-sig')))
    args.out.parent.mkdir(parents=True,exist_ok=True)
    args.out.write_text(json.dumps(result,ensure_ascii=False,indent=2),encoding='utf-8')
    print(str(args.out))


if __name__=='__main__': main()
