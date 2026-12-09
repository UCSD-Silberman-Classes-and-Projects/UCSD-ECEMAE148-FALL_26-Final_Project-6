import sys, re
src, dst = sys.argv[1], sys.argv[2]; s = open(src).read()
for kv in sys.argv[3:]:
    k, v = kv.split("=", 1)
    s, n = re.subn(rf"^{k} = [^#\n]*", f"{k} = {v}  ", s, count=1, flags=re.M)
    assert n == 1, k
open(dst, "w").write(s)
