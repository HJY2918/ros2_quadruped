function plot_window_vel_omega(t, A)
figure;
subplot(3,1,1)
plot(t,A.vx,'b-','DisplayName','$\dot{p}_x$'); hold on;
plot(t,A.vx_d,'r--','DisplayName','$\dot{p}_x^d$'); hold off;
ylabel('$\dot{x}$ [m/s]','Interpreter','latex');
legend('Interpreter','latex'); grid on;

subplot(3,1,2)
plot(t,A.vy,'b-','DisplayName','$\dot{p}_y$'); hold on;
plot(t,A.vy_d,'r--','DisplayName','$\dot{p}_y^d$'); hold off;
ylabel('$\dot{y}$ [m/s]','Interpreter','latex');
legend('Interpreter','latex'); grid on;

subplot(3,1,3)
plot(t,A.wx,'b-','DisplayName','$\omega_x$'); hold on;
plot(t,A.wy,'r-','DisplayName','$\omega_y$');
plot(t,A.wz,'m-','DisplayName','$\omega_z$');
plot(t,A.wz_d,'k--','DisplayName','Ref'); hold off;
xlabel('Time [s]'); ylabel('$\omega$ [rad/s]','Interpreter','latex');
legend('Interpreter','latex'); grid on;

fmtfig(27,3,'Times');
end