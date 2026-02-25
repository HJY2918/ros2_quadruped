function plot_grf_full(t, A)
figure;
plot(t,A.grf0z,'r','DisplayName','$F_{0z}$'); hold on;
plot(t,A.grf1z,'g','DisplayName','$F_{1z}$');
plot(t,A.grf2z,'b','DisplayName','$F_{2z}$');
plot(t,A.grf3z,'k','DisplayName','$F_{3z}$'); hold off;
xlabel('Time [s]'); ylabel('Ground Reaction Force [N]');
legend('Interpreter','latex','Location','eastoutside'); grid on;
fmtfig(20,1,'Times');
end