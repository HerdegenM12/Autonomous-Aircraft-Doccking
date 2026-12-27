function fig=plot_tracking26(s)
% Plot errors in the tanker's horizontal frame, using actual positions.
B=s.receiver; A=s.tanker.broadcast;
forward=A(:,4:5)./vecnorm(A(:,4:5),2,2);
right=[-forward(:,2),forward(:,1)];
delta=B.slot-B.truth(:,1:3);
minutes=B.t/60;
fig=figure('Name','Phase 26 | Tracking performance','NumberTitle','off');
tiledlayout(2,2,'TileSpacing','compact','Padding','compact');
nexttile
plot(minutes,[sum(delta(:,1:2).*forward,2),sum(delta(:,1:2).*right,2)]/1000,'LineWidth',1.3);
ylabel('Correction (km)'); legend({'Along track','Right'},'Location','best'); grid on
nexttile
plot(minutes,[-A(:,3),-B.slot(:,3),-B.X(:,3)],'LineWidth',1.3);
ylabel('Altitude (m)'); legend({'Tanker','Station','Receiver'},'Location','best'); grid on
nexttile
plot(minutes,[B.history.TAS_ms,B.history.SpeedRef_ms],'LineWidth',1.2);
xlabel('Time (min)'); ylabel('Airspeed (m/s)'); legend({'Actual','Command'},'Location','best'); grid on
nexttile
curves=semilogy(minutes,max(1e-4,[s.history.StationError_m/15,s.history.RelativeSpeed_ms/0.2, ...
    abs(delta(:,3))/2,s.history.RangeError_m/5]),'LineWidth',1);
yline(1,'--','Color',[0.5 0.5 0.5],'LineWidth',1.2,'HandleVisibility','off');
 xlabel('Time (min)'); ylabel('Error / allowed error');
legend(curves,{'Position','Relative speed','Vertical','Range'},'Location','best'); grid on
sgtitle(sprintf('Start %.0f m, %.1f deg   |   %s   |   Longest hold %.1f s', ...
    B.cfg.start_m,B.cfg.heading_deg,char(s.summary.Result),s.summary.LongestHold_s));
end
