"""Compare local Sphinx source listings and the provided SDK checklist, without importing vendor code."""
from pathlib import Path
from collections import Counter
import ast, html, re, sys

ROOT=Path(__file__).resolve().parents[1]
CHECK=ROOT/'local/sdk-checklist.md'
HTML=ROOT/'local/hrcsi/html'


def inventory(check,docs):
    methods={}
    api=(docs/'api/hrcsi.html').read_text(encoding='utf8')
    for p in (docs/'_modules/hrcsi').glob('*.html'):
        listing=p.read_text(encoding='utf8').split('<pre>')[-1].split('</pre>')[0]
        tree=ast.parse(html.unescape(re.sub('<[^>]+>','',listing)).replace('[文档]','').replace('[docs]',''))
        for c in tree.body:
            if not isinstance(c,ast.ClassDef):
                continue
            for f in c.body:
                if isinstance(f,ast.FunctionDef) and not f.name.startswith('_'):
                    key=f'{p.stem}.{c.name}.{f.name}'
                    if f'id="hrcsi.{key}"' in api:
                        methods[key]=(','.join(a.arg for a in f.args.args[1:]),ast.unparse(f.returns) if f.returns else '未标注')
    records=[]
    for line in check.read_text(encoding='utf8').splitlines():
        if line.startswith('## ') and re.match('## [1-5]',line):
            status=['可用','调用失败','返回不符','部分验证','未实测'][int(line[3])-1]
        if not line.startswith('|[A'):
            continue
        _,no,method,description,returns,note,_=line.split('|')
        name,args,module=re.search(r'\x60([\w.]+)\((.*?)\)\x60\]\(check_sdk/(\w+)\.',method).groups()
        key=module+'.'+name
        match=methods.get(key)
        state='未列出' if not match else ('共同' if match[0]==args.replace(' ','') else '参数不同')
        if match and match[1].lower()!=returns.strip('`').lower():
            state+='，返回声明不同'
        records.append((no[1:5],module,name+'('+args+')',description,returns,match[1] if match else '—',state,status,note))
    assert len(records)==len(set(r[0] for r in records))==144
    return sorted(records)


if __name__=='__main__':
    rows=inventory(*(map(Path,sys.argv[1:]) if sys.argv[1:] else [CHECK,HTML]))
    print(Counter(r[6] for r in rows),Counter(r[7] for r in rows if r[6].startswith('共同')))
    text=['# EPC V3.0 接口交叉核对','',
          '依据《华数Python二次开发接口可用性清单.md》和 hrcsi 0.0.8 的 html/api/hrcsi.html、html/_modules/hrcsi/ 逐项比对。共同表示模块、类、方法名、参数名与顺序相同。单独比较返回声明，忽略 List 与 list 的大小写。未核对参数类型、报文兼容或固件实现。接口清单不能直接判定实机兼容性。','',
          '|编号|模块|方法与参数|用途|清单返回|hrcsi 返回|交集|清单状态|原测试说明|','|---|---|---|---|---|---|---|---|---|']
    for r in rows:
        text.append('|'+'|'.join(r)+'|')
    (ROOT/'docs/EPC接口交集.md').write_text('\n'.join(text)+'\n',encoding='utf8')
