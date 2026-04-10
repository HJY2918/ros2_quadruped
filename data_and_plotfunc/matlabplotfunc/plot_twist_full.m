function plot_twist_full(t, A)
figure;
subplot(2,1,1)
plot(t,A.vx,'r','DisplayName','$v_x$'); hold on;
plot(t,A.vy,'g','DisplayName','$v_y$');
plot(t,A.vx_d,'r--','DisplayName','$v_x^d$');
plot(t,A.vy_d,'g--','DisplayName','$v_y^d$'); hold off;
xlabel('Time [s]'); ylabel('Velocity [m/s]');
legend('Interpreter','latex','Location','eastoutside'); grid on;

subplot(2,1,2)
plot(t,A.wx,'r','DisplayName','$\omega_x$'); hold on;
plot(t,A.wy,'g','DisplayName','$\omega_y$');
plot(t,A.wz,'b','DisplayName','$\omega_z$');
plot(t,A.wx_d,'r--','DisplayName','$\omega_x^d$');
plot(t,A.wy_d,'g--','DisplayName','$\omega_y^d$');
plot(t,A.wz_d,'b--','DisplayName','$\omega_z^d$'); hold off;
xlabel('Time [s]'); ylabel('Angular Velocity [rad/s]');
legend('Interpreter','latex','Location','eastoutside'); grid on;

fmtfig(20,1,'Times');
end