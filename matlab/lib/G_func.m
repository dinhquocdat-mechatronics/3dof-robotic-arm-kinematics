function G = G_func(in1,in2)
%G_FUNC  Gravity vector G(theta) of the 3-DOF arm.
%   G = G_func(theta, par),  par = arm_params().vec
%   Generated with the MATLAB Symbolic Math Toolbox.
L1 = in2(:,7);
L2 = in2(:,8);
g = in2(:,10);
lc1 = in2(:,5);
lc2 = in2(:,6);
m1 = in2(:,1);
m2 = in2(:,2);
m_cam = in2(:,3);
theta2 = in1(2,:);
theta3 = in1(3,:);
t2 = cos(theta2);
t3 = theta2+theta3;
t4 = L1.*t2;
t5 = cos(t3);
G = [0.0;g.*m_cam.*(t4+L2.*t5)+g.*m2.*(t4+lc2.*t5)+g.*lc1.*m1.*t2;g.*t5.*(L2.*m_cam+lc2.*m2)];
end
