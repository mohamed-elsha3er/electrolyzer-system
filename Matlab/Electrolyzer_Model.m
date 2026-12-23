%% Coaxial Alkaline Electrolyzer
% Mathematical Model - Hydrogen Production

clc;
clear;
close all;

%% Load Project Parameters

run('Electrolyzer_parameters.m');

%% Current Range

Current = 0:0.5:12;  % Current range for simulation (A)

%% Faraday's Law

% Hydrogen production in mol/s
H2_mol_s_model = (Current .* eta_F) ./ (2 * F);

% Convert mol/s to L/hour
H2_L_h_model = H2_mol_s_model .* 3600 .* Vm;

%% Calculate Target Point

Target_Current = I_total;

Target_H2 = (Target_Current * eta_F / (2 * F)) ...
            * 3600 * Vm;

%% Display Results

fprintf('\n===== Mathematical Model Results =====\n');

fprintf('Target current = %.3f A\n', Target_Current);

fprintf('Hydrogen production = %.3f L/h\n', Target_H2);

%% Plot Hydrogen Production

figure;

plot(Current, H2_L_h_model, 'b', 'LineWidth', 2);

hold on;

plot(Target_Current, Target_H2, 'ro', ...
    'MarkerSize', 8, 'MarkerFaceColor', 'r');

grid on;

xlabel('Total Current (A)');
ylabel('Hydrogen Production (L/h)');

title('Hydrogen Production vs Total Current');

legend('Model Output', 'Design Target', ...
       'Location', 'northwest');

hold off;