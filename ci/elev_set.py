import re, sys
p, text = sys.argv[1], sys.argv[2]; s = open(p, encoding="utf-8").read()
for item in filter(None, text.split(";")):
    key, value = item.split("=", 1); s, n = re.subn(r"(?m)^    " + key + r":.*$", "    " + key + ": " + value, s); print("SET", key, value, n, "处")
open(p, "w", encoding="utf-8").write(s)
