
%% Aircraft Flight Envelope Verification
clear;
clc;
close all;
project_root = fileparts(fileparts(mfilename('fullpath')));
addpath(fullfile(project_root,'vehicles'));
addpath(fullfile(project_root,'dynamics'));
addpath(fullfile(project_root,'environment'));
addpath(fullfile(project_root,'utilities'));
params = aircraft_parameters();
[A,B] = aircraft_flight_requirements();
tol = 1e-7;

%% Define independent flight conditions
names = {
    'Baseline Aircraft';
    'Aircraft A - Initial';
    'Aircraft B - Initial';
    'Aircraft A - Maximum';
    'Aircraft B - Maximum'};
altitude = [1000;
    A.initial_altitude;
    B.initial_altitude;
    A.max_altitude;
    B.max_altitude];
airspeed = [50;
    A.initial_airspeed;
    B.initial_airspeed;
    A.max_airspeed;
    B.max_airspeed];
n = length(names);
feasible = false(n,1);
throttle = NaN(n,1);
alpha = NaN(n,1);
residual = NaN(n,1);
status = strings(n,1);

%% Evaluate trim conditions
for i = 1:n
    fprintf('\n%s\n',names{i});
    fprintf('Altitude: %.2f m\n',altitude(i));
    fprintf('Airspeed: %.2f m/s\n',airspeed(i));
    try
        [x,u,trim] = aircraft_trim(airspeed(i),altitude(i),params);
        dx = aircraft_model(0,x,u,params);
        throttle(i) = u;
        alpha(i) = rad2deg(trim.alpha);
        residual(i) = norm(dx(4:12));
        feasible(i) = residual(i) < tol && abs(dx(3)) < tol;
        if feasible(i)
            status(i) = "Feasible";
        else
            status(i) = "Equilibrium not satisfied";
        end
        fprintf('Throttle: %.2f%%\n',100*u);
        fprintf('Angle of attack: %.4f deg\n',alpha(i));
        fprintf('Residual norm: %.4e\n',residual(i));
    catch ME
        if contains(ME.message,'propulsion limits')
            status(i) = "Insufficient thrust";
        elseif contains(ME.message,'No trim solution')
            status(i) = "No trim solution";
        else
            rethrow(ME);
        end
    end
    fprintf('Status: %s\n',char(status(i)));
end

%% Verify baseline condition
assert(feasible(1),'Original baseline trim failed.');
fprintf('\nBaseline verification PASSED.\n');

%% Generate results table
results = table(string(names),altitude,airspeed,...
    throttle*100,alpha,residual,feasible,status,...
    'VariableNames',{'Aircraft','Altitude_m',...
    'Airspeed_ms','Throttle_pct','Alpha_deg',...
    'Residual','Feasible','Status'});
disp(results);

%% Plot flight condition feasibility
figure('Name','Aircraft Flight Envelope Verification');
subplot(2,1,1);
hold on;
for i = 1:n
    if feasible(i)
        scatter(airspeed(i),altitude(i),100,'g','filled');
    else
        scatter(airspeed(i),altitude(i),100,'r','filled');
    end
    text(airspeed(i)+2,altitude(i),names{i},'FontSize',9);
end
grid on;
xlabel('True Airspeed [m/s]');
ylabel('Altitude [m]');
title('Flight Condition Feasibility');
xlim([0,220]);
ylim([0,10000]);
subplot(2,1,2);
bar(categorical(names,names),100*throttle);
hold on;
yline(100,'r--','Maximum Throttle');
grid on;
ylabel('Throttle [%]');
title('Throttle at Feasible Trim Conditions');
ylim([0,110]);
xtickangle(20);

%% Save verification results
results_folder = fullfile(project_root,'results');
if ~isfolder(results_folder)
    mkdir(results_folder);
end
save(fullfile(results_folder,'flight_envelope.mat'),'results');
writetable(results,fullfile(results_folder,'flight_envelope.csv'));
fprintf('\nFlight conditions evaluated: %d\n',n);
fprintf('Feasible conditions: %d\n',sum(feasible));
fprintf('Infeasible conditions: %d\n',sum(~feasible));
fprintf('Flight envelope assessment completed.\n');
