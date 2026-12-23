%% Coaxial Alkaline Electrolyzer
% Project Parameters - Based on Report  (REVIEWED VERSION)
%
% Review notes (values kept as in the report so results stay unchanged;
% items marked [CHECK] should be justified in the report):
%  - Faraday's law  n_H2 = eta_F * I / (2F)  ........ standard (e.g. US patent 12344951, arXiv 2501.14576)
%  - Vm = 22.414 L/mol  ................................ ideal gas at 0 C, 1 atm (normal litres, NL)
%  - E_rev = 1.23 V  ................................... 1.229 V at 25 C, 1 atm (arXiv 2212.08842)
%  - sigma_eff = sigma * eps^1.5  ...................... Bruggeman correlation (arXiv 2111.12059)
%  - [CHECK] eta_F = 0.55 : typical alkaline cells are 0.85 - 0.95 (arXiv 2407.21698)
%  - [CHECK] sigma = 62.5 S/m : 30 wt% KOH is ~69 S/m at 30 C and ~95 S/m at 50 C
%            (J. Electrochem. Soc. 10.1149/1945-7111/ac34cc ; Processes 8(2) 248),
%            so at 60 C it should be higher. (Not used by the Simulink model.)

clc;
clear;
close all;

%% 1. Design Parameters

H2_target_L_h = 2.0;       % Combined hydrogen target (NL/hour, at 0 C & 1 atm)

L = 0.250;                 % Active electrode length (m)

KOH_concentration = 0.30;  % 30 wt%  (conductivity optimum for 50-80 C)

T_operating = 60;          % Operating temperature (C)

sigma_solution = 62.5;     % Solution conductivity (S/m)   [CHECK - see notes]

separator_thickness = 0.005; % Separator thickness (m)

separator_porosity = 0.45;

eta_F = 0.55;              % Faradaic efficiency            [CHECK - see notes]

F = 96485;                 % Faraday constant (C/mol)

Vm = 22.414;               % Molar gas volume (L/mol) at 0 C, 1 atm

E_rev = 1.23;              % Reversible voltage (V) at 25 C (~1.20 V at 60 C)

voltage_losses = 0.45;     % Combined losses per branch (V)

%% 2. Electrochemical Calculations

% Hydrogen production in mol/hour
H2_mol_h = H2_target_L_h / Vm;

% Hydrogen production in mol/second
H2_mol_s = H2_mol_h / 3600;

% Required total current (Faraday's law)
I_total = (2 * F * H2_mol_s) / eta_F;

%% 3. Separator Conductivity (Bruggeman)

sigma_effective = sigma_solution * separator_porosity^1.5;

%% 4. Display Results

fprintf('===== Electrolyzer Parameters =====\n');

fprintf('Hydrogen target = %.3f L/h\n', H2_target_L_h);

fprintf('Hydrogen production = %.8f mol/s\n', H2_mol_s);

fprintf('Required total current = %.3f A\n', I_total);

fprintf('Effective separator conductivity = %.4f S/m\n', ...
    sigma_effective);

fprintf('Operating temperature = %.1f C\n', T_operating);

fprintf('KOH concentration = %.1f %%\n', ...
    KOH_concentration * 100);

%% Simulink Parameters

R_outer = 3.380517e-3;     % Outer branch resistance (Ohm) - from report
R_inner = 4.511083e-3;     % Inner branch resistance (Ohm) - from report

R_eq = 1 / ((1/R_outer) + (1/R_inner));

V_ohmic = I_total * R_eq;

V_cell = E_rev + voltage_losses + V_ohmic;

P_cell = V_cell * I_total;

H2_gain = eta_F * 3600 * Vm / (2 * F);   % (L/h) per A

%% Current Distribution

K_outer = R_eq / R_outer;
K_inner = R_eq / R_inner;

I_outer = I_total * K_outer;
I_inner = I_total * K_inner;

Specific_Energy = P_cell / H2_target_L_h;   % Wh/L  (= kWh/Nm3)

%% Temperature Protection Parameters

T_sim      = 60;    % Nominal temperature (C)
T_shutdown = 80;    % Trip temperature (C)
T_restart  = 70;    % Restart temperature (C) - relay hysteresis
I_max      = 12;    % Max current for the sweep test (A)

%% 5. Review Checks (literature ranges)

fprintf('\n===== Review Checks =====\n');

if eta_F < 0.85
    I_typ = (2 * F * H2_mol_s) / 0.95;
    fprintf(['[CHECK] eta_F = %.2f is below the typical 0.85-0.95 range.\n' ...
             '        With eta_F = 0.95 the required current would be %.3f A (instead of %.3f A).\n'], ...
             eta_F, I_typ, I_total);
end

if sigma_solution < 95 && T_operating >= 50
    fprintf(['[CHECK] sigma = %.1f S/m is low for 30 wt%% KOH at %g C\n' ...
             '        (literature: ~69 S/m at 30 C, ~95 S/m at 50 C).\n'], ...
             sigma_solution, T_operating);
end

if Specific_Energy > 7.0
    fprintf(['[CHECK] Specific energy = %.2f Wh/L is above the typical alkaline\n' ...
             '        system range 4.5-7.0 kWh/Nm3 (mainly due to the low eta_F).\n'], ...
             Specific_Energy);
end
