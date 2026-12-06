function J = jac3(q, L1, L2)
%JAC3  3x3 position Jacobian of the R-R-R arm, d(fk3)/dq.

q1 = q(1); q2 = q(2); q3 = q(3);
r = L1*cos(q2) + L2*cos(q2+q3);
a = -L1*sin(q2) - L2*sin(q2+q3);
b = -L2*sin(q2+q3);
J = [-r*sin(q1), a*cos(q1), b*cos(q1);
      r*cos(q1), a*sin(q1), b*sin(q1);
      0,         r,         L2*cos(q2+q3)];
end
