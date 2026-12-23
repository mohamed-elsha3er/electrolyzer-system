%% Coaxial Alkaline Electrolyzer - Run Simulink System Model
% Case 1 : design current (I_total) + over-temperature test (trip 5-10 s)
% Case 2 : current sweep 0 -> I_max at nominal temperature (polarization)

clc; clear; close all;

run('Electrolyzer_parameters.m');   % project parameters (from the report)
I_max     = 12;    % max current for the sweep (A)
T_restart = 70;    % restart temperature after trip (C)  -> hysteresis

mdl = 'Electrolyzer_System_Model';
if ~exist([mdl '.slx'], 'file')
    build_Electrolyzer_Simulink_Model;
end
load_system(mdl);

%% ================= CASE 1: Design point + protection test =================
sweep_mode = 0;  temp_test = 1;
out1 = sim(mdl);

t   = out1.I_cell.Time;
idx = find(t <= 4.9, 1, 'last');     % normal operation (before trip)

fprintf('\n===== Simulink Results @ Design Point (t = %.1f s) =====\n', t(idx));
fprintf('Cell current           = %.4f A   (script: %.4f A)\n', out1.I_cell.Data(idx), I_total);
fprintf('Outer branch current   = %.4f A   (script: %.4f A)\n', out1.I_outer.Data(idx), I_outer);
fprintf('Inner branch current   = %.4f A   (script: %.4f A)\n', out1.I_inner.Data(idx), I_inner);
fprintf('Ohmic voltage drop     = %.6f V\n', out1.V_ohmic.Data(idx));
fprintf('Cell voltage           = %.4f V   (script: %.4f V)\n', out1.V_cell.Data(idx), V_cell);
fprintf('Cell power             = %.4f W   (script: %.4f W)\n', out1.P_cell.Data(idx), P_cell);
fprintf('H2 production          = %.4f L/h (target: %.2f L/h)\n', out1.H2_rate.Data(idx), H2_target_L_h);
fprintf('Specific energy        = %.4f Wh/L (script: %.4f Wh/L)\n', out1.Spec_Energy.Data(idx), Specific_Energy);
fprintf('Total H2 in %g s       = %.5f L\n', t(end), out1.H2_volume.Data(end));
fprintf('Total energy in %g s   = %.5f Wh\n', t(end), out1.Energy_Wh.Data(end));

figure('Name','Case 1 - Design point & temperature protection','Color','w');
subplot(4,1,1);
plot(out1.Temperature.Time, out1.Temperature.Data,'r','LineWidth',1.8); hold on;
yline(T_shutdown,'k--','T_{shutdown}'); yline(T_restart,'b:','T_{restart}');
ylabel('T (°C)'); title('Temperature & protection'); grid on;
subplot(4,1,2);
plot(t, out1.I_cell.Data,'k','LineWidth',1.8); hold on;
plot(out1.I_outer.Time, out1.I_outer.Data,'b','LineWidth',1.5);
plot(out1.I_inner.Time, out1.I_inner.Data,'m','LineWidth',1.5);
legend('I_{cell}','I_{outer}','I_{inner}','Location','east'); ylabel('Current (A)'); grid on;
subplot(4,1,3);
plot(out1.H2_rate.Time, out1.H2_rate.Data,'g','LineWidth',1.8);
ylabel('H_2 (L/h)'); grid on;
subplot(4,1,4);
plot(out1.P_cell.Time, out1.P_cell.Data,'Color',[0.85 0.33 0.1],'LineWidth',1.8);
ylabel('Power (W)'); xlabel('Time (s)'); grid on;

%% ================= CASE 2: Current sweep (no over-temperature) =================
sweep_mode = 1;  temp_test = 0;
out2 = sim(mdl);

I  = out2.I_cell.Data;
H2 = out2.H2_rate.Data;
H2_faraday = I .* eta_F ./ (2*F) .* 3600 .* Vm;    % same as Electrolyzer_Model.m

figure('Name','Case 2 - Current sweep','Color','w');
subplot(2,2,1);
plot(I, H2,'b','LineWidth',2); hold on;
plot(I, H2_faraday,'r--','LineWidth',1.2);
plot(I_total, H2_target_L_h,'ro','MarkerFaceColor','r');
xlabel('Current (A)'); ylabel('H_2 (L/h)'); title('H_2 production vs current');
legend('Simulink','Faraday (script)','Design target','Location','northwest'); grid on;
subplot(2,2,2);
plot(I, out2.V_cell.Data,'k','LineWidth',2);
xlabel('Current (A)'); ylabel('V_{cell} (V)'); title('Polarization curve'); grid on;
subplot(2,2,3);
plot(I, out2.P_cell.Data,'Color',[0.85 0.33 0.1],'LineWidth',2);
xlabel('Current (A)'); ylabel('Power (W)'); title('Power vs current'); grid on;
subplot(2,2,4);
bar([I_outer I_inner]); set(gca,'XTickLabel',{'Outer Branch','Inner Branch'});
ylabel('Current (A)'); title('Current distribution @ I_{total}'); grid on;

fprintf('\nMax deviation Simulink vs Faraday script = %.2e L/h\n', max(abs(H2 - H2_faraday)));
