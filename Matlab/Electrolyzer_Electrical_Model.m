%% Coaxial Alkaline Electrolyzer
% Electrical Equivalent Model

clc;
clear;
close all;

%% Load Project Parameters

run('Electrolyzer_parameters.m');

%% 1. Branch Resistances

% Values taken from report (Ohm)

R_outer = 3.380517e-3;
R_inner = 4.511083e-3;

%% 2. Equivalent Resistance

R_eq = 1 / ((1/R_outer) + (1/R_inner));

%% 3. Current Distribution

V_ohmic = I_total * R_eq;

I_outer = V_ohmic / R_outer;
I_inner = V_ohmic / R_inner;

%% 4. Cell Voltage

V_cell = E_rev + voltage_losses + V_ohmic;

%% 5. Electrical Power

P_cell = V_cell * I_total;

%% 6. Specific Energy

Specific_Energy = P_cell / H2_target_L_h;

%% 7. Display Results

fprintf('\n===== Electrical Model Results =====\n');

fprintf('Outer branch resistance = %.6f Ohm\n', R_outer);

fprintf('Inner branch resistance = %.6f Ohm\n', R_inner);

fprintf('Equivalent resistance = %.8f Ohm\n', R_eq);

fprintf('Ohmic voltage drop = %.6f V\n', V_ohmic);

fprintf('Outer branch current = %.4f A\n', I_outer);

fprintf('Inner branch current = %.4f A\n', I_inner);

fprintf('Total current = %.4f A\n', I_outer + I_inner);

fprintf('Estimated cell voltage = %.4f V\n', V_cell);

fprintf('Estimated cell power = %.4f W\n', P_cell);

fprintf('Specific energy = %.4f Wh/L\n', Specific_Energy);

%% 8. Current Distribution Graph

figure;

bar([I_outer I_inner]);

set(gca,'XTickLabel',{'Outer Branch','Inner Branch'});

ylabel('Current (A)');

title('Current Distribution Between Parallel Branches');

grid on;