function plot_dual_flight_results(t,XA,XB)
% Visualizes independent aircraft flight.

%% Extract positions
PA = XA(:,1:3);
PB = XB(:,1:3);

%% Calculate flight data
altitudeA = -XA(:,3);
altitudeB = -XB(:,3);
airspeedA = sqrt(sum(XA(:,4:6).^2,2));
airspeedB = sqrt(sum(XB(:,4:6).^2,2));
separation = sqrt(sum((PA-PB).^2,2));

%% Figure 1: Combined trajectories
figure('Name','Dual Aircraft Trajectories');
plot3(PA(:,2),PA(:,1),-PA(:,3),'b','LineWidth',2);
hold on;
plot3(PB(:,2),PB(:,1),-PB(:,3),'r','LineWidth',2);
plot3(PA(1,2),PA(1,1),-PA(1,3),'bo','MarkerSize',8);
plot3(PB(1,2),PB(1,1),-PB(1,3),'ro','MarkerSize',8);
grid on;
axis equal;
xlabel('East [m]');
ylabel('North [m]');
zlabel('Altitude [m]');
title('Dual Aircraft 3D Trajectories');
legend('Aircraft A','Aircraft B','Start A','Start B');
view(45,25);

%% Figure 2: Flight performance
figure('Name','Dual Aircraft Flight Performance');

subplot(2,2,1);
plot(t,altitudeA,'b','LineWidth',2);
hold on;
plot(t,altitudeB,'r','LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Altitude [m]');
title('Aircraft Altitudes');
legend('Aircraft A','Aircraft B');

subplot(2,2,2);
plot(t,airspeedA,'b','LineWidth',2);
hold on;
plot(t,airspeedB,'--r','LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Airspeed [m/s]');
title('Aircraft Airspeeds');
legend('Aircraft A','Aircraft B');
ylim([49,51]);

subplot(2,2,3);
plot(t,separation,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Separation [m]');
title('Aircraft Separation');
ylim([0,1.1*max(separation)]);

subplot(2,2,4);
plot(t,PA(:,1),'b','LineWidth',2);
hold on;
plot(t,PB(:,1),'--r','LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('North position [m]');
title('North Position');
legend('Aircraft A','Aircraft B');

%% Figure 3: Aircraft attitudes
figure('Name','Dual Aircraft Attitudes');
angles = {'Roll','Pitch','Yaw'};

for i = 1:3
    subplot(3,1,i);
    plot(t,rad2deg(XA(:,6+i)),'b','LineWidth',2);
    hold on;
    plot(t,rad2deg(XB(:,6+i)),'--r','LineWidth',2);
    grid on;
    xlabel('Time [s]');
    ylabel('Angle [deg]');
    title(angles{i});
    legend('Aircraft A','Aircraft B');
end
end
