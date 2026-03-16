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
v_ref = data.v_ref / 2^20;
v_meas = data.v_meas / 2^20;
i_ref = data.i_ref / 1048576; 

fig = figure('Color', 'w', 'Name', 'PI Controller Verification');
subplot(2,1,1);
plot(time, v_ref, 'r--', 'LineWidth', 2); hold on;
plot(time, v_meas, 'b', 'LineWidth', 2);
title('Voltage Loop Step Response', 'FontSize', 14);
xlabel('Time (ms)', 'FontSize', 12);
ylabel('Voltage (V)', 'FontSize', 12);
legend('V_{ref}', 'V_{sc}', 'Location', 'best');
grid on;

subplot(2,1,2);
plot(time, i_ref, 'Color', [0 0.5 0], 'LineWidth', 1.5);
title('Control Action (Inner Current Reference)', 'FontSize', 14);
xlabel('Time (ms)', 'FontSize', 12);
ylabel('Current (A)', 'FontSize', 12);
grid on;

% Save result to plots subdirectory using the tb name
[~, name, ~] = fileparts(data_file);
plot_dir = fullfile(matlab_dir, 'plots');
save_path = fullfile(plot_dir, [name '.png']);
saveas(gcf, save_path);
fprintf('Plot saved as: %s\n', save_path);

