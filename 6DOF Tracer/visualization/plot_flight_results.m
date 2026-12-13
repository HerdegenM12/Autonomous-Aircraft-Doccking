function plot_flight_results(t,X,params,throttle)

%% Visualizes aircraft flight data
% Extract aircraft states
north = X(:,1);
east = X(:,2);
altitude = -X(:,3);

u = X(:,4);
v = X(:,5);
w = X(:,6);

phi = rad2deg(X(:,7));
theta = rad2deg(X(:,8));
psi = rad2deg(X(:,9));

p = rad2deg(X(:,10));
q = rad2deg(X(:,11));
r = rad2deg(X(:,12));

%% Initialize flight data
n = length(t);
airspeed = zeros(n,1);
alpha = zeros(n,1);
beta = zeros(n,1);
lift = zeros(n,1);
drag = zeros(n,1);
thrust = zeros(n,1);
density = zeros(n,1);

%% Calculate flight data
for i = 1:n
    [~,data] = aircraft_model(t(i),X(i,:).',throttle,params);

    airspeed(i) = data.aero.V;
    alpha(i) = rad2deg(data.aero.alpha);
    beta(i) = rad2deg(data.aero.beta);
    lift(i) = data.aero.L;
    drag(i) = data.aero.D;
    thrust(i) = data.thrust;
    density(i) = data.atmosphere.rho;
end

%% Figure 1: Aircraft trajectory
figure('Name','Aircraft Trajectory');
plot3(east,north,altitude,'b','LineWidth',2);
hold on;
plot3(east(1),north(1),altitude(1),'go','MarkerSize',8);
plot3(east(end),north(end),altitude(end),'ro','MarkerSize',8);
grid on;
xlabel('East [m]');
ylabel('North [m]');
zlabel('Altitude [m]');
title('3D Aircraft Trajectory');
legend('Trajectory','Start','End','Location','best');
view(45,25);

%% Figure 2: Flight states
figure('Name','Aircraft Flight States');

subplot(2,2,1);
plot(t,altitude,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Altitude [m]');
title('Altitude');

subplot(2,2,2);
plot(t,airspeed,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Airspeed [m/s]');
title('Airspeed');

subplot(2,2,3);
plot(t,[u,v,w],'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Velocity [m/s]');
title('Body Velocities');
legend('u','v','w','Location','best');

subplot(2,2,4);
plot(t,[north,east],'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Position [m]');
title('Horizontal Position');
legend('North','East','Location','best');

%% Figure 3: Attitude and aerodynamic angles
figure('Name','Aircraft Attitude');

subplot(2,2,1);
plot(t,[phi,theta,psi],'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Angle [deg]');
title('Euler Angles');
legend('Roll','Pitch','Yaw','Location','best');

subplot(2,2,2);
plot(t,[p,q,r],'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Angular Rate [deg/s]');
title('Body Angular Rates');
legend('p','q','r','Location','best');

subplot(2,2,3);
plot(t,alpha,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Angle of Attack [deg]');
title('Angle of Attack');

subplot(2,2,4);
plot(t,beta,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Sideslip [deg]');
title('Sideslip Angle');

%% Figure 4: Forces and atmosphere
figure('Name','Aircraft Forces');

subplot(2,2,1);
plot(t,lift,'LineWidth',2);
hold on;
yline(params.weight,'--r','Weight');
grid on;
xlabel('Time [s]');
ylabel('Force [N]');
title('Lift and Weight');

subplot(2,2,2);
plot(t,[thrust,drag],'LineWidth',1.5);
grid on;
xlabel('Time [s]');
ylabel('Force [N]');
title('Thrust and Drag');
legend('Thrust','Drag','Location','best');

subplot(2,2,3);
plot(t,lift./drag,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('L/D');
title('Aerodynamic Efficiency');

subplot(2,2,4);
plot(t,density,'LineWidth',2);
grid on;
xlabel('Time [s]');
ylabel('Density [kg/m^3]');
title('Atmospheric Density');
end
