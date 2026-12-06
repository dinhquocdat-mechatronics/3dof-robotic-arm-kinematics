function p = fk3(q, P)
%FK3  Forward kinematics: tool-point position [x; y; z] of the R-R-R arm.
%   q = [theta1; theta2; theta3] (rad): base yaw, shoulder pitch, elbow pitch.
r = P.L1*cos(q(2)) + P.L2*cos(q(2)+q(3));          % horizontal reach
p = [r*cos(q(1));
     r*sin(q(1));
     P.d1 + P.L1*sin(q(2)) + P.L2*sin(q(2)+q(3))];
end
