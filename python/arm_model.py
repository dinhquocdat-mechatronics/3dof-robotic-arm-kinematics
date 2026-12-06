"""Kinematics and Euler-Lagrange dynamics of the 3-DOF R-R-R arm.

Python twin of matlab/lib/*.m. M, C, G were derived symbolically in MATLAB
(Symbolic Math Toolbox) and transcribed here term by term.
Parameter vector order: [m1, m2, m_cam, Izz0, lc1, lc2, L1, L2, d1, g].
"""
import numpy as np

L1, L2, D1 = 0.200, 0.180, 0.100
PAR = np.array([1.0, 1.0, 0.2, 0.1, 0.10, 0.09, L1, L2, D1, 9.81])


def fk3(q):
    r = L1*np.cos(q[1]) + L2*np.cos(q[1]+q[2])
    return np.array([r*np.cos(q[0]), r*np.sin(q[0]),
                     D1 + L1*np.sin(q[1]) + L2*np.sin(q[1]+q[2])])


def jac3(q):
    q1, q2, q3 = q
    r = L1*np.cos(q2) + L2*np.cos(q2+q3)
    a = -L1*np.sin(q2) - L2*np.sin(q2+q3)
    b = -L2*np.sin(q2+q3)
    return np.array([[-r*np.sin(q1), a*np.cos(q1), b*np.cos(q1)],
                     [ r*np.cos(q1), a*np.sin(q1), b*np.sin(q1)],
                     [ 0.0,          r,            L2*np.cos(q2+q3)]])


def M_func(q, p=PAR):
    m1, m2, mc, Izz0, lc1, lc2, l1, l2 = p[:8]
    th2, th3 = q[1], q[2]
    t2 = np.cos(th3); t3 = l1**2; t4 = l2**2; t5 = lc1**2; t6 = lc2**2
    t7 = 2*th2; t8 = 2*th3; t9 = np.cos(t7); t10 = mc*t4; t11 = m2*t6
    t12 = t7 + th3; t14 = l1*l2*mc*t2; t15 = l1*lc2*m2*t2; t16 = t7 + t8
    t13 = np.cos(t12); t17 = np.cos(t16); t18 = t10 + t11 + t14 + t15
    M11 = (Izz0 + t10/2 + t11/2 + t14 + t15 + m2*t3/2 + m1*t5/2 + mc*t3/2
           + t10*t17/2 + t11*t17/2 + m2*t3*t9/2 + m1*t5*t9/2 + mc*t3*t9/2
           + l1*l2*mc*t13 + l1*lc2*m2*t13)
    M22 = t14 + t15 + t18 + m2*t3 + m1*t5 + mc*t3
    return np.array([[M11, 0, 0], [0, M22, t18], [0, t18, t10 + t11]])


def C_func(q, dq, p=PAR):
    m1, m2, mc, Izz0, lc1, lc2, l1, l2 = p[:8]
    th2, th3 = q[1], q[2]
    d1, d2, d3 = dq
    t2 = np.sin(th3); t3 = l2*mc; t4 = lc2*m2; t5 = l1**2; t7 = lc1**2
    t9 = 2*th2; t10 = 2*th3; t11 = np.sin(t9); t12 = t9 + th3; t14 = t9 + t10
    t15 = t3 + t4; t17 = l1*t2*t3/2; t18 = l1*t2*t4/2
    t13 = np.sin(t12); t16 = np.sin(t14)
    t21 = m2*t5*t11/2; t22 = mc*t5*t11/2; t23 = m1*t7*t11/2
    t19 = l1*t3*t13; t20 = l1*t4*t13
    t26 = lc2*t4*t16/2; t27 = l2*t3*t16/2
    t24 = t19/2; t25 = t20/2
    t30 = t19 + t20 + t21 + t22 + t23 + t26 + t27
    t28 = t17 + t18 + t24 + t25 + t26 + t27
    t31 = d1*t30; t29 = d1*t28
    # MATLAB reshape(...,[3,3]) is column-major
    v = [-d3*t28 - d2*t30, t31, t29,
         -t31, -l1*d3*t2*t15, l1*d2*t2*t15,
         -t29, -l1*t2*t15*(d2 + d3), 0.0]
    return np.array(v).reshape(3, 3, order="F")


def G_func(q, p=PAR):
    m1, m2, mc, Izz0, lc1, lc2, l1, l2, d1, g = p
    th2, th3 = q[1], q[2]
    t2 = np.cos(th2); t4 = l1*t2; t5 = np.cos(th2 + th3)
    return np.array([0.0,
                     g*mc*(t4 + l2*t5) + g*m2*(t4 + lc2*t5) + g*lc1*m1*t2,
                     g*t5*(l2*mc + lc2*m2)])
