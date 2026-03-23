% Plot Voltage PI Response
% Determine project paths relative to this script
script_path = mfilename('fullpath');
[matlab_dir, ~, ~] = fileparts(script_path);
[scripts_dir, ~, ~] = fileparts(matlab_dir);
project_root = fileparts(scripts_dir);

data_dir = fullfile(matlab_dir, 'data');

% Find the most recent data file or look for specific ones
files = dir(fullfile(data_dir, '*_data.txt'));
if isempty(files)
    error('No simulation data found in %s. Please run a testbench first.', data_dir);
end

% Sort by date to get the newest file
[~, idx] = sort([files.datenum], 'descend');
data_file = fullfile(data_dir, files(idx(1)).name);
fprintf('Plotting results from: %s\n', data_file);

data = readtable(data_file);
time = data.time / 1e6; % ns to ms

% Check if this is a full Control Subsystem log or a single PI log
if ismember('v_bus_ref', data.Properties.VariableNames)
    % --- Full Control Subsystem Plot (HESS Mode) ---
    fig = figure('Color', 'w', 'Name', 'Active HESS Dynamic Test', 'Position', [100 100 1000 800]);
    
    % Converter 1: SC -> BUS (Bidirectional)
    subplot(3, 2, 1);
    plot(time, data.v_bus_ref/2^20, 'r--', 'LineWidth', 1.5); hold on;
    plot(time, data.v_bus/2^20, 'b', 'LineWidth', 1.5);
    title('DC Bus Voltage (V)', 'FontSize', 12);
    ylabel('V_{bus}'); ylim([0 30]); grid on;
    
    subplot(3, 2, 3);
    plot(time, data.i_sc_ref/2^20, 'r--', 'LineWidth', 1.0); hold on;
    plot(time, data.i_sc/2^20, 'g', 'LineWidth', 1.5);
    title('Supercapacitor Current (A)', 'FontSize', 12);
    ylabel('I_{sc}'); grid on;
    
    subplot(3, 2, 5);
    plot(time, data.d1, 'k', 'LineWidth', 1.2);
    title('Conv1 Duty Cycle (SC)', 'FontSize', 12);
    ylabel('d_1'); ylim([0 4096]); xlabel('Time (ms)'); grid on;

    % Converter 2: BAT -> Bus (Unidirectional)
    subplot(3, 2, 2);
    plot(time, data.v_sc_ref/2^20, 'r--', 'LineWidth', 1.5); hold on;
    plot(time, data.v_sc/2^20, 'b', 'LineWidth', 1.5);
    title('Supercapacitor Voltage (V)', 'FontSize', 12);
    ylabel('V_{sc}'); ylim([10 15]); grid on;
    
    subplot(3, 2, 4);
    plot(time, data.i_bat_ref/2^20, 'r--', 'LineWidth', 1.0); hold on;
    plot(time, data.i_bat/2^20, 'g', 'LineWidth', 1.5);
    title('Battery Current (A)', 'FontSize', 12);
    ylabel('I_{bat}'); grid on;
    
    subplot(3, 2, 6);
    plot(time, data.d2, 'k', 'LineWidth', 1.2);
    title('Conv2 Duty Cycle (Bat)', 'FontSize', 12);
    ylabel('d_2'); ylim([0 4096]); xlabel('Time (ms)'); grid on;
    
    sgtitle(['HESS Workstation: ' files(idx(1)).name], 'Interpreter', 'none');
else
    % --- Standard Single PI Loop Plot ---
    v_ref = data.v_ref / 2^20;
    v_meas = data.v_meas / 2^20;
    i_ref = data.i_ref / 1048576; 
    
    fig = figure('Color', 'w', 'Name', 'PI Controller Verification');
    subplot(2,1,1);
    plot(time, v_ref, 'r--', 'LineWidth', 2); hold on;
    plot(time, v_meas, 'b', 'LineWidth', 2);
    title('Voltage Loop Step Response', 'FontSize', 14);
    xlabel('Time (ms)'); ylabel('Voltage (V)');
    legend('V_{ref}', 'V_{meas}', 'Location', 'best'); grid on;
    
    subplot(2,1,2);
    plot(time, i_ref, 'Color', [0 0.5 0], 'LineWidth', 1.5);
    title('Control Action', 'FontSize', 14);
    xlabel('Time (ms)'); ylabel('Value'); grid on;
end

% Save result to plots subdirectory using the tb name
[~, name, ~] = fileparts(data_file);
plot_dir = fullfile(matlab_dir, 'plots');
if ~exist(plot_dir, 'dir'), mkdir(plot_dir); end
save_path = fullfile(plot_dir, [name '.png']);
saveas(gcf, save_path);
fprintf('Plot saved as: %s\n', save_path);

