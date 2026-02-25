% ------------------- Plotting -------------------

function plot_pose_full(t, A)
figure;
subplot(2,1,1)
plot(t,A.px,'r','DisplayName','$p_x$'); hold on;
plot(t,A.py,'g','DisplayName','$p_y$');
plot(t,A.pz,'b','DisplayName','$p_z$');
plot(t,A.pz_d,'b--','DisplayName','$p_{z}^{d}$'); hold off;
xlabel('Time [s]'); ylabel('Position [m]');
legend('Interpreter','latex','Location','eastoutside'); grid on;

subplot(2,1,2)
plot(t,A.roll,'r','DisplayName','$\phi$'); hold on;
plot(t,A.pitch,'g','DisplayName','$\theta$');
plot(t,A.yaw,'b','DisplayName','$\psi$');
plot(t,A.roll_d,'r--','DisplayName','$\phi^{d}$');
plot(t,A.pitch_d,'g--','DisplayName','$\theta^{d}$'); hold off;
xlabel('Time [s]'); ylabel('Orientation [rad]');
legend('Interpreter','latex','Location','eastoutside'); grid on;

fmtfig(20,1,'Times');
end