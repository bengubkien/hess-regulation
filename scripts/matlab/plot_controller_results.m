%==========================================================================
%
% @file       plot_controller_results.m
% @brief      Visualización y comparación de resultados de simulación del HESS.
%
% @author     bengubkien
% @date       2026-03-30
%
% @details
% Este script procesa los archivos de datos generados por los testbenches de
% Verilog. Detecta automáticamente el modo de simulación (PI vs STC, HESS
% dinámico o lazos individuales) y genera gráficos comparativos.
%
% El escalado de las señales se realiza considerando el formato de punto
% fijo Q20 (1 << 20) utilizado en la implementación FPGA.
%
%==========================================================================

%% Configuración de rutas y entorno
% Determina las rutas del proyecto de forma dinámica para portabilidad
script_path = mfilename('fullpath');
[matlab_dir, ~, ~] = fileparts(script_path);
[scripts_dir, ~, ~] = fileparts(matlab_dir);
project_root = fileparts(scripts_dir);

% Directorio donde se almacenan los logs de simulación (.txt)
data_dir = fullfile(matlab_dir, 'data');

%% Carga de datos y detección de modo
% Factor de escala Q20 (2^20 = 1048576) para convertir de entero a valor real
Q20 = 2^20;

% Verifica si existen archivos para una comparación directa entre PI y STC
pi_file = fullfile(data_dir, 'tb_control_subsystem_data_pi.txt');
stc_file = fullfile(data_dir, 'tb_control_subsystem_data_stc.txt');

% Con la rama super-twisting fuera del diseño (control_subsystem.USE_STC = 0)
% el testbench ya no regenera el archivo STC. Si quedó uno de una corrida
% anterior, compararlo contra datos de PI recién generados produce una figura
% que parece válida y no lo es, así que se lo descarta por antigüedad.
stc_is_current = false;
if exist(pi_file, 'file') && exist(stc_file, 'file')
    pi_info  = dir(pi_file);
    stc_info = dir(stc_file);
    stc_is_current = stc_info.datenum >= pi_info.datenum;
    if ~stc_is_current
        warning(['El archivo de datos STC es anterior al de PI: se lo ignora. ' ...
                 'Para comparar, reactive USE_STC y RUN_STC_SIM y vuelva a simular.']);
    end
end

if stc_is_current
    %% Modo: Comparación de controladores
    fprintf('Comparando resultados de controladores...\n');
    data_pi = readtable(pi_file);
    data_stc = readtable(stc_file);

    % Conversión de tiempo de nanosegundos (simulación) a milisegundos (gráfico)
    time = data_pi.time / 1e6;

    fig = figure('Color', 'w', 'Name', 'Comparativa de controladores', 'Position', [100 100 1200 800]);

    % 1. Comparación de tensión del bus de DC
    subplot(2, 2, 1);
    plot(time, data_pi.v_bus_ref/Q20, 'k--', 'LineWidth', 1.0);
    hold on;
    plot(time, data_pi.v_bus/Q20, 'b', 'LineWidth', 1.2);
    plot(time, data_stc.v_bus/Q20, 'r', 'LineWidth', 1.2);
    title('Tensión de bus [V]', 'FontSize', 12);
    ylabel('v_{bus} (V)');
    ylim([40 56]);
    grid on;
    legend('Referencia', 'PI', 'STC', 'Location', 'best');

    % 2. Comparación de tensión del supercapacitor
    subplot(2, 2, 2);
    plot(time, data_pi.v_sc_ref/Q20, 'k--', 'LineWidth', 1.0);
    hold on;
    plot(time, data_pi.v_sc/Q20, 'b', 'LineWidth', 1.2);
    plot(time, data_stc.v_sc/Q20, 'r', 'LineWidth', 1.2);
    title('Tensión de supercapacitores [V]', 'FontSize', 12);
    ylabel('v_{sc} [V]');
    ylim([20 28]);
    grid on;

    % 3. Comparación de corriente de supercapacitores
    subplot(2, 2, 3);
    plot(time, data_pi.i_sc_ref/Q20, 'k--', 'LineWidth', 1.0);
    hold on;
    plot(time, data_pi.i_sc/Q20, 'b', 'LineWidth', 1.2);
    plot(time, data_stc.i_sc/Q20, 'r', 'LineWidth', 1.2);
    title('Corriente de supercapacitores [A]', 'FontSize', 12);
    ylabel('i_{sc} [A]');
    grid on;

    % 4. Comparación de corriente de batería
    subplot(2, 2, 4);
    plot(time, data_pi.i_bat_ref/Q20, 'k--', 'LineWidth', 1.0);
    hold on;
    plot(time, data_pi.i_bat/Q20, 'b', 'LineWidth', 1.2);
    plot(time, data_stc.i_bat/Q20, 'r', 'LineWidth', 1.2);
    title('Corriente de batería [A]', 'FontSize', 12);
    ylabel('i_{bat} [A]');
    grid on;

    sgtitle('Comparativa de controladores', 'FontSize', 16);

    data_file = pi_file; % Referencia para el nombre del archivo de salida
else
    %% Lógica de archivo único original
    if exist(pi_file, 'file')
        % Corrida de control_subsystem sin par de comparación. Hay que nombrar
        % el archivo explícitamente: el glob de abajo busca '*_data.txt' y este
        % termina en '_data_pi.txt', así que nunca lo alcanzaría.
        data_file = pi_file;
    else
        % Busca el archivo de datos más reciente si no hay par de comparación
        files = dir(fullfile(data_dir, '*_data.txt'));
        if isempty(files)
            error('No se encontraron datos de simulación en %s. Por favor, ejecute un testbench primero.', data_dir);
        end

        % Ordena por fecha para obtener el archivo más reciente
        [~, idx] = sort([files.datenum], 'descend');
        data_file = fullfile(data_dir, files(idx(1)).name);
    end
    fprintf('Graficando resultados de: %s\n', data_file);

    data = readtable(data_file);
    time = data.time / 1e6; % ns to ms

    % Determina qué tipo de gráfico generar basándose en el contenido de las columnas
    if ismember('v_bus_ref', data.Properties.VariableNames)
        %% Modo: Subsistema de control (HESS dinámico)
        % Muestra el comportamiento coordinado de ambos convertidores
        fig = figure('Color', 'w', 'Name', 'Subsistema de control', 'Position', [100 100 1000 800]);

        % Convertidor 1: SC <-> BUS (bidireccional)
        subplot(3, 2, 1);
        plot(time, data.v_bus_ref/Q20, 'r--', 'LineWidth', 1.5);
        hold on;
        plot(time, data.v_bus/Q20, 'b', 'LineWidth', 1.5);
        title('Tensión de bus [V]', 'FontSize', 12);
        ylabel('v_{bus} [V]');
        ylim([0 30]);
        grid on;

        subplot(3, 2, 3);
        plot(time, data.i_sc_ref/Q20, 'r--', 'LineWidth', 1.0);
        hold on;
        plot(time, data.i_sc/Q20, 'g', 'LineWidth', 1.5);
        title('Corriente de supercapacitores [A]', 'FontSize', 12);
        ylabel('i_{sc} [A]');
        grid on;

        subplot(3, 2, 5);
        plot(time, data.d1, 'k', 'LineWidth', 1.2);
        title('Ciclo de trabajo del primer convertidor (SC)', 'FontSize', 12);
        ylabel('d_1');
        ylim([0 4096]);
        xlabel('Tiempo [ms]');
        grid on;

        % Convertidor 2: BAT <-> Bus (bidireccional)
        subplot(3, 2, 2);
        plot(time, data.v_sc_ref/Q20, 'r--', 'LineWidth', 1.5);
        hold on;
        plot(time, data.v_sc/Q20, 'b', 'LineWidth', 1.5);
        title('Tensión de supercapacitores [V]', 'FontSize', 12);
        ylabel('v_{sc} [V]');
        ylim([10 15]);
        grid on;

        subplot(3, 2, 4);
        plot(time, data.i_bat_ref/Q20, 'r--', 'LineWidth', 1.0);
        hold on;
        plot(time, data.i_bat/Q20, 'g', 'LineWidth', 1.5);
        title('Corriente de batería [A]', 'FontSize', 12);
        ylabel('i_{bat} [A]');
        grid on;

        subplot(3, 2, 6);
        plot(time, data.d2, 'k', 'LineWidth', 1.2);
        title('Ciclo de trabajo del segundo convertidor (BAT)', 'FontSize', 12);
        ylabel('d_2');
        ylim([0 4096]);
        xlabel('Tiempo [ms]');
        grid on;

        sgtitle(['Subsistema de control: ' files(idx(1)).name], 'Interpreter', 'none');

    elseif ismember('s_surface', data.Properties.VariableNames)
        %% Modo: Rendimiento de los STC
        % Análisis de convergencia de la superficie de deslizamiento
        fig = figure('Color', 'w', 'Name', 'Performance de controladores STC', 'Position', [100 100 800 900]);

        subplot(3, 1, 1);
        plot(time, data.v_ref/Q20, 'r--', 'LineWidth', 1.5);
        hold on;
        plot(time, data.v_meas/Q20, 'b', 'LineWidth', 1.5);
        title('Respuesta a escalón de tensión [V]', 'FontSize', 12);
        ylabel('v_{sc} [V]');
        grid on;
        legend('Ref', 'Meas', 'Location', 'best');

        subplot(3, 1, 2);
        plot(time, data.s_surface/Q20, 'k', 'LineWidth', 1.5);
        hold on;
        plot(time, zeros(size(time)), 'r:', 'LineWidth', 1.0);
        title('Convergencia de la superficie de deslizamiento [s]', 'FontSize', 12);
        ylabel('s');
        grid on;

        subplot(3, 1, 3);
        plot(time, data.u_stc/Q20, 'g', 'LineWidth', 1.5);
        title('Acción de control', 'FontSize', 12);
        ylabel('u_{stc}');
        xlabel('Tiempo [ms]');
        grid on;

        sgtitle(['Rendimiento de los STC: ' files(idx(1)).name], 'Interpreter', 'none');

    else
        %% Modo: Lazo PI estándar
        % Grafica un lazo de control de tensión simple
        v_ref = data.v_ref / Q20;
        v_meas = data.v_meas / Q20;
        i_ref = data.i_ref / Q20;

        fig = figure('Color', 'w', 'Name', 'Performance de controladores PI');
        subplot(2, 1, 1);
        plot(time, v_ref, 'r--', 'LineWidth', 2);
        hold on;
        plot(time, v_meas, 'b', 'LineWidth', 2);
        title('Respuesta a escalón de tensión [V]', 'FontSize', 14);
        xlabel('Tiempo [ms]');
        ylabel('v_{sc} [V]');
        legend('v_{ref}', 'v_{meas}', 'Location', 'best');
        grid on;

        subplot(2, 1, 2);
        plot(time, i_ref, 'Color', [0 0.5 0], 'LineWidth', 1.5);
        title('Acción de control', 'FontSize', 14);
        xlabel('Tiempo [ms]');
        ylabel('i_{sc} [A]');
        grid on;
    end
end

%% Guardado de resultados
% Genera un nombre de archivo descriptivo para el gráfico y lo guarda en /plots
[~, name, ~] = fileparts(data_file);
plot_dir = fullfile(matlab_dir, 'plots');

% Crea el directorio de gráficos si no existe
if ~exist(plot_dir, 'dir'), mkdir(plot_dir); end

save_path = fullfile(plot_dir, [name '_comparison.png']);
saveas(gcf, save_path);
fprintf('Gráfico guardado como: %s\n', save_path);

