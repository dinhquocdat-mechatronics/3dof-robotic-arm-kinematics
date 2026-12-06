function M = M_func(in1,in2)
%M_FUNC  Inertia matrix M(theta) of the 3-DOF arm (Euler-Lagrange).
%   M = M_func(theta, par),  par = arm_params().vec
%   Generated with the MATLAB Symbolic Math Toolbox.
Izz0 = in2(:,4);
L1 = in2(:,7);
L2 = in2(:,8);
lc1 = in2(:,5);
lc2 = in2(:,6);
m1 = in2(:,1);
m2 = in2(:,2);
m_cam = in2(:,3);
theta2 = in1(2,:);
theta3 = in1(3,:);
t2 = cos(theta3);
t3 = L1.^2;
t4 = L2.^2;
t5 = lc1.^2;
t6 = lc2.^2;
t7 = theta2.*2.0;
t8 = theta3.*2.0;
t9 = cos(t7);
t10 = m_cam.*t4;
t11 = m2.*t6;
t12 = t7+theta3;
t14 = L1.*L2.*m_cam.*t2;
t15 = L1.*lc2.*m2.*t2;
t16 = t7+t8;
t13 = cos(t12);
t17 = cos(t16);
t18 = t10+t11+t14+t15;
M = reshape([Izz0+t10./2.0+t11./2.0+t14+t15+(m2.*t3)./2.0+(m1.*t5)./2.0+(m_cam.*t3)./2.0+(t10.*t17)./2.0+(t11.*t17)./2.0+(m2.*t3.*t9)./2.0+(m1.*t5.*t9)./2.0+(m_cam.*t3.*t9)./2.0+L1.*L2.*m_cam.*t13+L1.*lc2.*m2.*t13,0.0,0.0,0.0,t14+t15+t18+m2.*t3+m1.*t5+m_cam.*t3,t18,0.0,t18,t10+t11],[3,3]);
end
