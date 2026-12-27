import re,sys
s=open(sys.argv[1]).read()
pr=[]
for m in re.finditer(r'^((?:static )?(?:inline )?[A-Za-z_][\w:]*(?:\s*[*&]|\s)+)([a-zA-Z_]\w*)\(([^;{}]*)\)\s*\{',s,re.M):
    t,n,a=m.groups()
    if t.split()[0] in('else','return','struct') : continue
    if n in('setup','loop') or 'inline' in t or 'static' in t: continue
    a=re.sub(r'\s*=\s*[^,]+','',a)
    pr.append(f'{t}{n}({a});')
k=re.search(r'^(static )?(inline )?(const )?\w+[\s*&]+\w+\([^;{}]*\)\s*\{',s,re.M).start()   # like the Arduino IDE: before the first function
# default arguments stay with the definition
open('sketch.cpp','w').write('#include "Arduino.h"\n'+s[:k]+'\n'.join(pr)+'\n'+s[k:])
