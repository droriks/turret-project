"""Forward-only regression fixtures for the team's floor-frame DH model.
Run in Thonny with import model_check441; model_check441.run().
All coordinates are synthetic and in cm. This module has no hardware imports.
"""
import math

PI = math.pi
DH = ((0.0, 2.45, -3.3, PI/2, 0), (PI/2, .441, 0.0, -PI/2, None),
      (0.0, 1.45, 1.245, -PI/2, 1), (PI/2, .111, 0.0, PI/2, None))
T_BASE = ((1, 0, 0, 0), (0, 0, -1, 0), (0, 1, 0, .809), (0, 0, 0, 1))

def dh(theta, d, a, alpha):
    c, s = math.cos(theta), math.sin(theta)
    ca, sa = math.cos(alpha), math.sin(alpha)
    return ((c, -s*ca, s*sa, a*c), (s, c*ca, -c*sa, a*s),
            (0, sa, ca, d), (0, 0, 0, 1))

def pose(q):
    t = T_BASE
    joint = (-q[0], q[1])
    for offset, d, a, alpha, index in DH:
        theta = offset if index is None else offset + joint[index]
        row = dh(theta, d, a, alpha)
        t = [[sum(t[i][k]*row[k][j] for k in range(4))
              for j in range(4)] for i in range(4)]
    return t

def run():
    neutral = pose((0.0, 0.0))
    origin = [neutral[i][3] for i in range(3)]
    direction = [neutral[i][2] for i in range(3)]
    print("Neutral origin in floor frame (cm):", [round(x, 3) for x in origin])
    print("Neutral terminal +Z:", [round(x, 3) for x in direction])
    # Golden coordinates computed independently of the implementation above.
    fixture = (-47.31975741, -266.87057509, -136.08956057)
    t = pose((0.3, -0.5))
    tip = [t[i][3] + 300*t[i][2] for i in range(3)]
    deviation = math.sqrt(sum((tip[i] - fixture[i])**2 for i in range(3)))
    neutral_ok = all(abs(a-b) < .001 for a, b in
                     zip(origin + direction, [-4.75, -3.695, .479, 0, -1, 0]))
    ok = neutral_ok and deviation < .01
    print("Synthetic 300 cm fixture deviation (cm):", deviation)
    print("Forward model:", "PASS" if ok else "FAIL")
    return ok

def check_team_examples():
    """Score the three fixed examples in the team's own final team_math.py."""
    import team_math as team
    q_ref = (0.3, -0.5)
    t = team.fk(q_ref)
    p1 = [t[i][3] + 300*t[i][2] for i in range(3)]
    p2 = [300.0, 0.0, team.fk((0, 0))[2][3]]
    p3 = team.field_to_local(300.0, 1.015, 20.4, 300.0, 2.580, 2.580+PI, 0.0)
    passed = True
    for n, point in enumerate((p1, p2, p3)):
        try:
            if n == 0:
                q, _ = team.solve(point, (0.0, 0.0))
            else:
                q, _ = team.solve_any(point)
            miss, along = team.aim_error(q, point)
            norm = math.sqrt(miss[0]**2 + miss[1]**2)
            ok = along > 0 and max(abs(miss[0]), abs(miss[1])) < .05
            if n == 0:
                ok = ok and max(abs(q[i]-q_ref[i]) for i in range(2)) < .001
            print("Example", n+1, "PASS" if ok else "FAIL",
                  "| transverse cm", norm, "| forward cm", along)
            passed = passed and ok
        except ValueError as exc:
            print("Example", n+1, "FAIL", exc)
            passed = False
    return passed

if __name__ == "__main__":
    run()
