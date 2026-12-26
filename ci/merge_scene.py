# merge_scene.py 文件 场面 另一个场面：把另一个场面里的人也加进来，截图用
import sys, yaml
p, a, b = sys.argv[1:4]
d = yaml.safe_load(open(p))
d["scenes"][a] = d["scenes"][b] + d["scenes"][a]
yaml.safe_dump(d, open(p, "w"), allow_unicode=True)
print(a, len(d["scenes"][a]), "个人")
