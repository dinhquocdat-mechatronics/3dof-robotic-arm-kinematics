"""Computed-torque control (CTC) of the 3-DOF arm on a figure-8 path.

Python twin of matlab/demo_ctc_figure8.m (this script produced the README
figure). Steps:
  1. Figure-8 (Lissajous) path for the tool point, period 8 s.
  2. Joint reference from closed-loop inverse kinematics (DLS iterations),
     velocities/accelerations by finite differences.
  3. CTC:  tau = M(q)(qdd_r + Kd*de + Kp*e) + C(q,dq)dq + G(q)
  4. Plant integrated with RK4, once with the nominal model and once with a
     20 % heavier camera (mismatch unknown to the controller).

Run:  python demo_ctc_figure8.py   (needs numpy and matplotlib)
"""
import numpy as np
import matplotlib.pyplot as plt
from arm_model import fk3, jac3, M_func, C_func, G_func, PAR

DT, T_END = 1e-3, 8.0
KP, KD = 100.0, 20.0                       # critically damped error dynamics
CENTER = np.array([0.24, 0.0, 0.20])       # m, centre of the figure-8
AY, AZ = 0.06, 0.04                        # m, half-widths
W = 2*np.pi/T_END


def path(t):
    return CENTER + np.array([0.0, AY*np.sin(W*t), AZ*np.sin(2*W*t)])


def ik(p, q):
    for _ in range(50):                    # DLS Newton iterations
        e = p - fk3(q)
        if np.linalg.norm(e) < 1e-10:
            break
        J = jac3(q)
        q = q + J.T @ np.linalg.solve(J @ J.T + 1e-6*np.eye(3), e)
    return q


t = np.arange(0.0, T_END + DT/2, DT)
qr = np.zeros((len(t), 3))
q = np.array([0.0, 0.9, -1.6])
for k, tk in enumerate(t):
    q = ik(path(tk), q)
    qr[k] = q
dqr = np.gradient(qr, DT, axis=0)
ddqr = np.gradient(dqr, DT, axis=0)


def simulate(plant_par):
    def f(x, k):
        q, dq = x[:3], x[3:]
        e, de = qr[k] - q, dqr[k] - dq
        tau = M_func(q) @ (ddqr[k] + KD*de + KP*e) + C_func(q, dq) @ dq + G_func(q)
        ddq = np.linalg.solve(M_func(q, plant_par),
                              tau - C_func(q, dq, plant_par) @ dq - G_func(q, plant_par))
        return np.concatenate([dq, ddq])

    x = np.concatenate([qr[0] + np.array([0.02, -0.02, 0.02]), np.zeros(3)])
    X = np.zeros((len(t), 6)); X[0] = x
    for k in range(len(t) - 1):            # RK4, reference held over a step
        k1 = f(x, k); k2 = f(x + DT/2*k1, k); k3 = f(x + DT/2*k2, k); k4 = f(x + DT*k3, k)
        x = x + DT/6*(k1 + 2*k2 + 2*k3 + k4)
        X[k + 1] = x
    return X


cases = {"nominal model": PAR.copy()}
heavy = PAR.copy(); heavy[2] *= 1.2
cases["camera +20 %"] = heavy
results = {name: simulate(p) for name, p in cases.items()}

if __name__ == "__main__":
    steady = t >= 1.0
    for name, X in results.items():
        e = qr - X[:, :3]
        rmse = np.sqrt(np.mean(e[steady]**2, axis=0))
        pe = np.array([np.linalg.norm(path(tk) - fk3(x[:3])) for tk, x in zip(t, X)])
        print(f"{name:32s} joint RMSE (t>=1 s) = {np.array2string(rmse, precision=5)} rad"
              f"   max tool error (t>=1 s) = {1e3*pe[steady].max():.3f} mm")

    plt.rcParams.update({"font.family": "serif", "font.size": 10,
                         "axes.grid": True, "grid.alpha": 0.3})
    fig = plt.figure(figsize=(11, 3.6), constrained_layout=True)
    ax0 = fig.add_subplot(1, 3, 1)
    P = np.array([path(tk) for tk in t])
    Xn = results["nominal model"]
    A = np.array([fk3(x[:3]) for x in Xn])
    ax0.plot(P[:, 1]*1e3, P[:, 2]*1e3, "k--", lw=1.2, label="desired")
    ax0.plot(A[:, 1]*1e3, A[:, 2]*1e3, color="#2c7fb8", lw=1.4, label="CTC, nominal")
    ax0.set(title="(a) tool path, y-z plane", xlabel="y [mm]", ylabel="z [mm]", aspect="equal")
    ax0.legend(fontsize=8, loc="upper right")
    for i, (name, X) in enumerate(results.items()):
        ax = fig.add_subplot(1, 3, 2 + i)
        e = (qr - X[:, :3])*1e3
        for j, c in enumerate(["#c0392b", "#2c7fb8", "#1a9850"]):
            ax.plot(t, e[:, j], color=c, lw=1.2, label=rf"$e_{j+1}$")
        ax.set(title=f"({'bc'[i]}) joint error, {name}", xlabel="time [s]", ylabel="mrad")
        ax.legend(fontsize=8, ncol=3, loc="lower right")
    fig.savefig("../figures/demo_ctc_figure8.png", dpi=200)
