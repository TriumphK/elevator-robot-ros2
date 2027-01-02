#!/usr/bin/env python3
# 临时：改导航参数再跑。nav_set.py <elevator_nav.yaml> "GoalCritic.threshold_to_consider=0.5;wz_std=0.8"
import sys, yaml
p, text = sys.argv[1], sys.argv[2]
d = yaml.safe_load(open(p, encoding='utf-8'))
c = d['controller_server']['ros__parameters']
for item in filter(None, text.split(';')):
    key, value = item.split('=')
    for name in ('FollowPath', 'CabinPath'):
        t = c.setdefault(name, {})
        *path, last = key.split('.')
        for k in path: t = t.setdefault(k, {})
        t[last] = yaml.safe_load(value)
yaml.safe_dump(d, open(p, 'w', encoding='utf-8'), allow_unicode=True, sort_keys=False)
print('NAV', text)
for name in ('FollowPath', 'CabinPath'): print(name, {k: v for k, v in c[name].items() if k in text})
