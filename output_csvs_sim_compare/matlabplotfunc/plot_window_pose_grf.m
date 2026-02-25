function plot_window_pose_grf(t, A)
figure;
subplot(4,1,1)
plot(t,A.pz,'b-','DisplayName','$p_z$'); hold on;
plot(t,A.pz_d-0.01,'r--','DisplayName','$p_{z}^{d}$'); hold off;
ylabel('Height [m]'); legend('Interpreter','latex'); grid on;

subplot(4,1,2)
plot(t,A.roll,'b-','DisplayName','$\phi$'); hold on;
plot(t,A.pitch,'r-','DisplayName','$\theta$');
plot(t,A.pitch_d,'k--','DisplayName','Ref'); hold off;
ylabel('Orientation [rad]'); legend('Interpreter','latex'); grid on;

subplot(4,1,3)
plot(t,A.grf0z,'b','DisplayName','FL'); hold on;
plot(t,A.grf1z,'r','DisplayName','FR'); hold off;
ylabel('Front [N]'); legend('Interpreter','latex'); grid on;

subplot(4,1,4)
plot(t,A.grf2z,'m-','DisplayName','RL'); hold on;
plot(t,A.grf3z,'k-','DisplayName','RR'); hold off;
xlabel('Time [s]'); ylabel('Rear [N]');
legend('Interpreter','latex'); grid on;

fmtfig(36,4,'Times');
end
