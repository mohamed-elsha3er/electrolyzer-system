function build_Electrolyzer_Simulink_Model()
%% Coaxial Alkaline Electrolyzer - Full Simulink System Builder
% Builds "Electrolyzer_System_Model.slx" programmatically.
%
% Model structure:
%   1) Current source  : design current (I_total) OR a 0 -> I_max ramp sweep
%   2) Temperature Protection : test temperature profile + hysteresis relay
%                               (trip at T_shutdown, restart below T_restart)
%   3) Shutdown Switch : cuts the cell current to 0 when tripped
%   4) Electrical Model: parallel branches (outer/inner), V_ohmic, V_cell, P_cell
%   5) H2 Production   : Faraday's law (L/h) + accumulated H2 volume (L)
%   6) Performance     : specific energy (Wh/L) + consumed energy (Wh)
%   7) Displays, Scopes and To Workspace logging for every signal
%
% Usage:  put this file in the same folder as Electrolyzer_parameters.m
%         then run:  build_Electrolyzer_Simulink_Model

mdl = 'Electrolyzer_System_Model';

%% Workspace variables needed by the model
initStr = sprintf([ ...
    'if ~exist(''I_total'',''var''), run(''Electrolyzer_parameters.m''); end\n', ...
    'if ~exist(''I_max'',''var''), I_max = 12; end\n', ...
    'if ~exist(''T_restart'',''var''), T_restart = 70; end\n', ...
    'if ~exist(''sweep_mode'',''var''), sweep_mode = 0; end\n', ...
    'if ~exist(''temp_test'',''var''), temp_test = 1; end\n']);
evalin('base', initStr);

%% Create a fresh model
if bdIsLoaded(mdl), close_system(mdl, 0); end
if exist([mdl '.slx'], 'file'), delete([mdl '.slx']); end
new_system(mdl);
open_system(mdl);

set_param(mdl, ...
    'StopTime', '15', ...
    'Solver', 'ode45', ...
    'MaxStep', '0.01', ...
    'ReturnWorkspaceOutputs', 'on', ...
    'PreLoadFcn', initStr, ...
    'InitFcn', initStr);

%% ===================== ROOT LEVEL =====================
s = mdl;

% ---- Current command ----
blk('simulink/Sources/Constant', [s '/I Design'], [40 60 110 90], 'Value', 'I_total');
blk('simulink/Sources/Constant', [s '/Sweep Mode'], [40 120 110 150], 'Value', 'sweep_mode');
blk('simulink/Sources/Ramp', [s '/Current Ramp'], [40 180 70 210], ...
    'Slope', 'I_max/15', 'start', '0', 'InitialOutput', '0');
blk('simulink/Discontinuities/Saturation', [s '/Ramp Limit'], [110 180 140 210], ...
    'UpperLimit', 'I_max', 'LowerLimit', '0');
blk('simulink/Signal Routing/Switch', [s '/Mode Select'], [200 85 240 155], ...
    'Criteria', 'u2 > Threshold', 'Threshold', '0.5');

% ---- Temperature protection ----
buildTempProtection([s '/Temperature Protection'], [170 260 300 340]);

% ---- Shutdown switch ----
blk('simulink/Sources/Constant', [s '/Zero Current'], [300 40 330 70], 'Value', '0');
blk('simulink/Signal Routing/Switch', [s '/Shutdown Switch'], [380 85 420 155], ...
    'Criteria', 'u2 > Threshold', 'Threshold', '0.5');

% ---- Physical subsystems ----
buildElectrical([s '/Electrical Model'], [520 60 660 220]);
buildH2([s '/H2 Production'], [520 280 660 360]);
buildPerformance([s '/Performance'], [760 200 900 290]);
blk('simulink/Math Operations/Sum', [s '/Branch Current Check'], [770 360 800 390], ...
    'Inputs', '++');

% ---- Wiring ----
ln(s, 'Ramp Limit/1',  'Mode Select/1');
ln(s, 'Current Ramp/1','Ramp Limit/1');
ln(s, 'Sweep Mode/1',  'Mode Select/2');
ln(s, 'I Design/1',    'Mode Select/3');

ln(s, 'Zero Current/1',             'Shutdown Switch/1');
ln(s, 'Temperature Protection/1',   'Shutdown Switch/2', 'Trip');
ln(s, 'Mode Select/1',              'Shutdown Switch/3', 'I_cmd');

ln(s, 'Shutdown Switch/1', 'Electrical Model/1', 'I_cell');
ln(s, 'Shutdown Switch/1', 'H2 Production/1');

ln(s, 'Electrical Model/2', 'Performance/1', 'P_cell');
ln(s, 'H2 Production/1',    'Performance/2', 'H2_rate');

ln(s, 'Electrical Model/3', 'Branch Current Check/1', 'I_outer');
ln(s, 'Electrical Model/4', 'Branch Current Check/2', 'I_inner');

% ---- Displays + logging (To Workspace, Timeseries) ----
sig = { ...
    'Shutdown Switch/1',          'I_cell',      'Cell current (A)'
    'Temperature Protection/2',   'Temperature', 'Temperature (C)'
    'Temperature Protection/1',   'Trip',        'Trip (1=OFF)'
    'Electrical Model/1',         'V_cell',      'Cell voltage (V)'
    'Electrical Model/5',         'V_ohmic',     'Ohmic drop (V)'
    'Electrical Model/2',         'P_cell',      'Power (W)'
    'Electrical Model/3',         'I_outer',     'Outer branch (A)'
    'Electrical Model/4',         'I_inner',     'Inner branch (A)'
    'Branch Current Check/1',     'I_sum',       'Total check (A)'
    'H2 Production/1',            'H2_rate',     'H2 rate (L per h)'
    'H2 Production/2',            'H2_volume',   'H2 volume (L)'
    'Performance/1',              'Spec_Energy', 'Specific energy (Wh per L)'
    'Performance/2',              'Energy_Wh',   'Energy used (Wh)'};

y0 = 20; dy = 55;
for k = 1:size(sig,1)
    y = y0 + (k-1)*dy;
    dName = sig{k,3};
    wName = ['log_' sig{k,2}];
    blk('simulink/Sinks/Display', [s '/' dName], [1050 y 1160 y+30]);
    blk('simulink/Sinks/To Workspace', [s '/' wName], [1200 y 1280 y+30], ...
        'VariableName', sig{k,2}, 'SaveFormat', 'Timeseries');
    ln(s, sig{k,1}, [dName '/1']);
    ln(s, sig{k,1}, [wName '/1']);
end

% ---- Scopes ----
blk('simulink/Sinks/Scope', [s '/Scope Currents'], [1350 40 1390 110], 'NumInputPorts', '3');
ln(s, 'Shutdown Switch/1',  'Scope Currents/1');
ln(s, 'Electrical Model/3', 'Scope Currents/2');
ln(s, 'Electrical Model/4', 'Scope Currents/3');

blk('simulink/Sinks/Scope', [s '/Scope Cell Voltage'], [1350 160 1390 200]);
ln(s, 'Electrical Model/1', 'Scope Cell Voltage/1');

blk('simulink/Sinks/Scope', [s '/Scope Power'], [1350 250 1390 290]);
ln(s, 'Electrical Model/2', 'Scope Power/1');

blk('simulink/Sinks/Scope', [s '/Scope H2 Rate'], [1350 340 1390 380]);
ln(s, 'H2 Production/1', 'Scope H2 Rate/1');

blk('simulink/Sinks/Scope', [s '/Scope Specific Energy'], [1350 430 1390 470]);
ln(s, 'Performance/1', 'Scope Specific Energy/1');

%% Save
save_system(mdl);
fprintf('\nModel "%s.slx" built and saved in:\n  %s\n', mdl, pwd);
end

%% ===================== SUBSYSTEMS =====================

function buildTempProtection(p, pos)
newSub(p, pos);
blk('simulink/Sources/Constant', [p '/Test Mode'], [30 120 90 150], 'Value', 'temp_test');
blk('simulink/Sources/Repeating Sequence Stair', [p '/Temperature Test Profile'], ...
    [30 40 90 80], 'OutValues', '[T_sim; T_shutdown+1; T_sim]', 'tsamp', '5');
blk('simulink/Sources/Constant', [p '/Nominal Temperature'], [30 190 90 220], 'Value', 'T_sim');
blk('simulink/Signal Routing/Switch', [p '/Temp Source'], [160 80 200 180], ...
    'Criteria', 'u2 > Threshold', 'Threshold', '0.5');
blk('simulink/Discontinuities/Relay', [p '/Overtemp Relay'], [270 115 310 145], ...
    'OnSwitchValue', 'T_shutdown', 'OffSwitchValue', 'T_restart', ...
    'OnOutputValue', '1', 'OffOutputValue', '0');
blk('simulink/Sinks/Out1', [p '/Trip'], [400 115 430 135]);
blk('simulink/Sinks/Out1', [p '/Temperature'], [400 200 430 220]);
blk('simulink/Sinks/Scope', [p '/Scope Temp and Trip'], [400 30 440 80], 'NumInputPorts', '2');

ln(p, 'Temperature Test Profile/1', 'Temp Source/1');
ln(p, 'Test Mode/1',                'Temp Source/2');
ln(p, 'Nominal Temperature/1',      'Temp Source/3');
ln(p, 'Temp Source/1',  'Overtemp Relay/1', 'T');
ln(p, 'Temp Source/1',  'Temperature/1');
ln(p, 'Temp Source/1',  'Scope Temp and Trip/1');
ln(p, 'Overtemp Relay/1', 'Trip/1', 'Trip');
ln(p, 'Overtemp Relay/1', 'Scope Temp and Trip/2');
tidy(p);
end

function buildElectrical(p, pos)
newSub(p, pos);
blk('simulink/Sources/In1', [p '/I_cell'], [30 150 60 170]);
blk('simulink/Math Operations/Gain', [p '/R_eq'], [130 40 190 80], 'Gain', 'R_eq');
blk('simulink/Sources/Constant', [p '/E_rev plus Losses'], [100 100 200 130], ...
    'Value', 'E_rev + voltage_losses');
blk('simulink/Math Operations/Sum', [p '/V_cell Sum'], [250 60 280 110], 'Inputs', '++');
blk('simulink/Math Operations/Product', [p '/Power'], [350 120 390 170], 'Inputs', '2');
blk('simulink/Math Operations/Gain', [p '/K_outer'], [130 200 190 240], 'Gain', 'K_outer');
blk('simulink/Math Operations/Gain', [p '/K_inner'], [130 270 190 310], 'Gain', 'K_inner');

% Outport order defines subsystem port numbers
blk('simulink/Sinks/Out1', [p '/V_cell'],  [460 75 490 95]);   % 1
blk('simulink/Sinks/Out1', [p '/P_cell'],  [460 135 490 155]); % 2
blk('simulink/Sinks/Out1', [p '/I_outer'], [460 210 490 230]); % 3
blk('simulink/Sinks/Out1', [p '/I_inner'], [460 280 490 300]); % 4
blk('simulink/Sinks/Out1', [p '/V_ohmic'], [460 20 490 40]);   % 5

ln(p, 'I_cell/1', 'R_eq/1');
ln(p, 'I_cell/1', 'K_outer/1');
ln(p, 'I_cell/1', 'K_inner/1');
ln(p, 'I_cell/1', 'Power/2');
ln(p, 'R_eq/1', 'V_cell Sum/1', 'V_ohmic');
ln(p, 'R_eq/1', 'V_ohmic/1');
ln(p, 'E_rev plus Losses/1', 'V_cell Sum/2');
ln(p, 'V_cell Sum/1', 'Power/1', 'V_cell');
ln(p, 'V_cell Sum/1', 'V_cell/1');
ln(p, 'Power/1', 'P_cell/1', 'P_cell');
ln(p, 'K_outer/1', 'I_outer/1', 'I_outer');
ln(p, 'K_inner/1', 'I_inner/1', 'I_inner');
tidy(p);
end

function buildH2(p, pos)
newSub(p, pos);
blk('simulink/Sources/In1', [p '/I_cell'], [30 80 60 100]);
blk('simulink/Math Operations/Gain', [p '/Faraday Gain'], [120 70 200 110], 'Gain', 'H2_gain');
blk('simulink/Math Operations/Gain', [p '/Per Hour to Per Second'], [260 150 320 190], 'Gain', '1/3600');
blk('simulink/Continuous/Integrator', [p '/H2 Volume Integrator'], [370 150 400 190], ...
    'InitialCondition', '0');
blk('simulink/Sinks/Out1', [p '/H2_rate_Lph'], [460 80 490 100]); % 1
blk('simulink/Sinks/Out1', [p '/H2_volume_L'], [460 160 490 180]); % 2

ln(p, 'I_cell/1', 'Faraday Gain/1');
ln(p, 'Faraday Gain/1', 'H2_rate_Lph/1', 'H2_rate');
ln(p, 'Faraday Gain/1', 'Per Hour to Per Second/1');
ln(p, 'Per Hour to Per Second/1', 'H2 Volume Integrator/1');
ln(p, 'H2 Volume Integrator/1', 'H2_volume_L/1');
tidy(p);
end

function buildPerformance(p, pos)
newSub(p, pos);
blk('simulink/Sources/In1', [p '/P_cell'], [30 40 60 60]);
blk('simulink/Sources/In1', [p '/H2_rate'], [30 110 60 130]);
blk('simulink/Sources/Constant', [p '/Min Flow'], [30 160 80 190], 'Value', '1e-9');
blk('simulink/Math Operations/MinMax', [p '/Avoid Div0'], [130 110 170 160], ...
    'Function', 'max', 'Inputs', '2');
blk('simulink/Math Operations/Divide', [p '/Specific Energy Calc'], [240 40 280 130]);
blk('simulink/Math Operations/Gain', [p '/W to Wh per s'], [130 210 190 250], 'Gain', '1/3600');
blk('simulink/Continuous/Integrator', [p '/Energy Integrator'], [240 210 270 250], ...
    'InitialCondition', '0');
blk('simulink/Sinks/Out1', [p '/Spec_Energy_WhPerL'], [350 75 380 95]); % 1
blk('simulink/Sinks/Out1', [p '/Energy_Wh'], [350 220 380 240]);        % 2

ln(p, 'P_cell/1', 'Specific Energy Calc/1');
ln(p, 'H2_rate/1', 'Avoid Div0/1');
ln(p, 'Min Flow/1', 'Avoid Div0/2');
ln(p, 'Avoid Div0/1', 'Specific Energy Calc/2');
ln(p, 'Specific Energy Calc/1', 'Spec_Energy_WhPerL/1');
ln(p, 'P_cell/1', 'W to Wh per s/1');
ln(p, 'W to Wh per s/1', 'Energy Integrator/1');
ln(p, 'Energy Integrator/1', 'Energy_Wh/1');
tidy(p);
end

%% ===================== HELPERS =====================

function h = blk(lib, path, pos, varargin)
h = add_block(lib, path, 'Position', pos);
if ~isempty(varargin)
    set_param(h, varargin{:});
end
end

function newSub(path, pos)
add_block('simulink/Ports & Subsystems/Subsystem', path, 'Position', pos);
Simulink.SubSystem.deleteContents(path);
end

function ln(sys, src, dst, name)
h = add_line(sys, src, dst, 'autorouting', 'on');
if nargin > 3 && ~isempty(name)
    try, set_param(h, 'Name', name); catch, end
end
end

function tidy(sys)
try
    Simulink.BlockDiagram.arrangeSystem(sys);
catch
end
end
