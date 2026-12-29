"""Compare the study harness's 3.14 open-loop plan replay with the plan's own dense rows."""
import sys, numpy as np
plan, harness = np.load(sys.argv[1]), np.load(sys.argv[2])
dim = len(plan["start"]); rows = plan["path"][::-1, :dim].astype(float)
tees = 3; A = int(plan["action_ticks"])
goal = plan["goal"].astype(float); eps = plan["task_pose_epsilon"] * float(plan["plan_goal_scale"]); rest = plan["rest_epsilon"]
H = harness["state"]  # tick 0 = boundary 0 (before the first tick)
print("rows", rows.shape, "harness", H.shape, "stopped", int(harness["stopped_tick"]))
wrap = lambda a: (a + np.pi) % (2 * np.pi) - np.pi
# Alignment: plan row k is the state after tick k; harness H[k+1] is after tick k.
print("plan row 0 vs harness H[0], H[1]:", np.abs(rows[0, :11] - H[0]).max(), np.abs(rows[0, :11] - H[1]).max())
n = min(len(rows), len(H) - 1)
d = np.abs(rows[:n, :11] - H[1:n + 1])
for t in range(tees): d[:, 4 + 3 * t] = np.abs(wrap(rows[:n, 4 + 3 * t] - H[1:n + 1, 4 + 3 * t]))
print("max |harness - plan| over ticks:", d.max(), "at tick", int(d.max(axis=1).argmax()), "first > 1e-3 at", int(np.argmax(d.max(axis=1) > 1e-3)) if (d.max(axis=1) > 1e-3).any() else None)
def pose_ok(s, t, euclid):
    k = 2 + 3 * t; dd = s[k:k + 3] - goal[k:k + 3]; dd[2] = wrap(dd[2])
    return bool((np.linalg.norm(dd[:2]) <= eps[t][0] if euclid else (np.abs(dd[:2]) < eps[t][:2]).all()) and abs(dd[2]) < eps[t][2]), dd.round(3).tolist()
for name, s in (("plan last row", rows[-1]), ("harness end", H[-1])):
    print(name, [pose_ok(s, t, False) for t in range(tees)], "euclid", [pose_ok(s, t, True)[0] for t in range(tees)])
ends = np.arange(A - 1, len(rows), A)
v = rows[ends][:, 4 + 3 * tees:]
print("plan T speeds at last end", v[-1, :9].round(3).tolist(), "rest eps", rest[0].tolist())
