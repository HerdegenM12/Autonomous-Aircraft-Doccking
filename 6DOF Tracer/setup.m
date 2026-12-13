%% Autonomous Aerial Refueling (AAR)
% Modular 6DOF GNC Simulation

clear;
clc;
close all;

%% Identify project root directory
project_root = fileparts(mfilename('fullpath'));

%% Define project directories
folders = {
    'dynamics'
    'vehicles'
    'guidance'
    'control'
    'navigation'
    'environment'
    'simulation'
    'visualization'
    'utilities'
    'refueling'
    'tests'
    'results'
    };

%% Create missing project directories
for i = 1:length(folders)
    folder_path = fullfile(project_root, folders{i});
    if ~isfolder(folder_path)
        mkdir(folder_path);
        fprintf('Created directory: %s\n', folders{i});
    end

end

%% Add project directories to MATLAB path
addpath(project_root);
for i = 1:length(folders)

    if ~strcmp(folders{i}, 'results')
        addpath(genpath(fullfile(project_root, folders{i})));
    end

end

%% Validate project directories
for i = 1:length(folders)
    folder_path = fullfile(project_root, folders{i});
    assert(isfolder(folder_path), ...
        'Missing project directory: %s', folders{i});

end

%% Display initialization results
fprintf('\n');
fprintf('   AUTONOMOUS AERIAL REFUELING SIMULATION\n');
fprintf('            Modular 6DOF GNC\n');
fprintf('\nProject root:\n%s\n', project_root);
fprintf('\nDirectory validation:\n');
for i = 1:length(folders)
    fprintf('  [PASS] %s\n', folders{i});
end
fprintf('\nProject directories: %d\n', length(folders));
fprintf('Project initialized successfully.\n');

