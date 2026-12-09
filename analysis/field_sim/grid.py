import subprocess, sys, os, re, itertools
brain = sys.argv[1]; SQ = 0.508
G = 7 * SQ
ballx = [2.5*SQ, 3.0*SQ, 3.5*SQ]   # red zone rows 2-3 from the car
bally = [-1.0*SQ, 0.0, 1.0*SQ]
conex = [4.5*SQ, 5.0*SQ, 5.5*SQ]   # blue zone rows 4-5
coney = [-1.0*SQ, 0.0, 1.0*SQ]
res = []
for bx, by, cx, cy in itertools.product(ballx, bally, conex, coney):
    env = dict(os.environ, BX=str(bx), BY=str(by), CX=str(cx), CY=str(cy), GX=str(G))
    out = subprocess.run([sys.executable, "-I", os.path.join(os.path.dirname(os.path.abspath(__file__)), "field_sim.py"), brain], env=env, capture_output=True, text=True).stdout
    end = re.search(r"END state=(\S+) .*cone_clearance=(\S+) hit_cone=(\S+) captured=(\S+)", out)
    fld = re.search(r"max_abs_y=(\S+) max_x=(\S+)", out)
    bg = re.search(r"ball-goal dist (\S+)", out)
    st, clr, hit, cap = end.groups(); my, mx = map(float, fld.groups())
    bgd = float(bg.group(1))
    bp = re.search(r"BALLPOS (\S+) (\S+)", out); bxe, bye = float(bp.group(1)), float(bp.group(2))
    scored = st == "DONE" and bxe > G - 0.25 and abs(bye) < 0.703 - 0.05
    res.append((bx, by, cx, cy, st, float(clr), hit == "True", my, mx, bgd, scored))
ok = sum(r[-1] and not r[6] for r in res)
hits = sum(r[6] for r in res); oob = sum(r[7] > 1.27 for r in res)
print(f"clean scores {ok}/{len(res)}  cone hits {hits}  footprint past |y|1.27 m {oob}  worst |y| {max(r[7] for r in res):.2f}")
if "-v" in sys.argv:
    for r in res:
        if not r[-1] or r[6] or r[7] > 1.27:
            print("ball(%.2f,%.2f) cone(%.2f,%.2f) end=%s clr=%.2f hit=%s |y|=%.2f ball-goal=%.2f" % (r[0], r[1], r[2], r[3], r[4], r[5], r[6], r[7], r[9]))
