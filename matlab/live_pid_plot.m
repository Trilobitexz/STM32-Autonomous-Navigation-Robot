function live_pid_plot()
% Download the completed 10-second STM32 Flash log over the Nucleo USB VCP,
% save it as CSV, and plot the line-following and four wheel-speed loops.

portName = "COM3";
baudRate = 115200;
logFolder = "C:\stm32\STM32-Autonomous-Navigation-Robot";
columnNames = ["t_ms", "dist_cm", "track_bits", "line_error", "turn_rpm", ...
    "fl_target_rpm", "fl_rpm", "rl_target_rpm", "rl_rpm", ...
    "fr_target_rpm", "fr_rpm", "rr_target_rpm", "rr_rpm"];

device = serialport(portName, baudRate, "Timeout", 10);
configureTerminator(device, "CR/LF");
flush(device);
writeline(device, "DUMP");
disp("Requesting the saved run from STM32...");

response = strip(readline(device));
while ~startsWith(response, "#DUMP_BEGIN,")
    if startsWith(response, "#DUMP_ERROR,")
        error("STM32 could not provide the log: %s", response);
    end
    response = strip(readline(device));
end

expectedRows = str2double(extractAfter(response, ","));
if ~isfinite(expectedRows) || expectedRows < 1 || expectedRows ~= floor(expectedRows)
    error("STM32 returned an invalid sample count: %s", response);
end

header = strip(readline(device));
if header ~= strjoin(columnNames, ",")
    error("Unexpected telemetry header from STM32: %s", header);
end

data = nan(expectedRows, numel(columnNames));
for row = 1:expectedRows
    raw = strip(readline(device));
    values = str2double(split(raw, ",")).';
    if numel(values) ~= numel(columnNames) || any(~isfinite(values))
        error("Invalid telemetry row %d: %s", row, raw);
    end
    data(row, :) = values;
end

endMarker = strip(readline(device));
if endMarker ~= "#DUMP_END"
    error("STM32 log transfer did not finish cleanly: %s", endMarker);
end

logName = "pid_log_" + string(datetime("now", "Format", "yyyyMMdd_HHmmss")) + ".csv";
logPath = fullfile(logFolder, logName);
telemetry = array2table(data, "VariableNames", cellstr(columnNames));
writetable(telemetry, logPath);
writeline(device, "ACK");
ack = strip(readline(device));
if ack ~= "#ACK_OK"
    error("STM32 did not confirm log release: %s", ack);
end
clear device;
disp("Telemetry saved to " + logPath);

timeSeconds = data(:, 1) / 1000;
figureLine = figure("Name", "Line Following", "Color", "w");
layoutLine = tiledlayout(figureLine, 2, 1, "TileSpacing", "compact");
axError = nexttile(layoutLine);
plot(axError, timeSeconds, data(:, 4), "LineWidth", 1.4);
yline(axError, 0, "k--");
grid(axError, "on");
xlim(axError, [0 max(timeSeconds)]);
ylabel(axError, "Line error");
title(axError, "Line tracking error");

axTurn = nexttile(layoutLine);
plot(axTurn, timeSeconds, data(:, 5), "Color", [0.85 0.33 0.10], "LineWidth", 1.4);
yline(axTurn, 0, "k--");
grid(axTurn, "on");
xlim(axTurn, [0 max(timeSeconds)]);
xlabel(axTurn, "Time (s)");
ylabel(axTurn, "Turn command (RPM)");
title(axTurn, "Outer-loop PID output");

figureWheels = figure("Name", "Four Wheel Speed PID", "Color", "w");
layoutWheels = tiledlayout(figureWheels, 2, 2, "TileSpacing", "compact");
wheelNames = ["FL", "RL", "FR", "RR"];
targetColumns = [6, 8, 10, 12];
actualColumns = [7, 9, 11, 13];
wheelColors = [0.00 0.45 0.74; 0.47 0.67 0.19; 0.85 0.33 0.10; 0.49 0.18 0.56];

fprintf("\nWheel speed summary (RPM):\n");
fprintf("Wheel   mean target   mean measured   MAE      RMSE\n");
for k = 1:4
    ax = nexttile(layoutWheels);
    target = data(:, targetColumns(k));
    measured = data(:, actualColumns(k));
    errorRpm = target - measured;
    mae = mean(abs(errorRpm));
    rmse = sqrt(mean(errorRpm .^ 2));

    plot(ax, timeSeconds, target, "--", "Color", wheelColors(k, :), "LineWidth", 1.1);
    hold(ax, "on");
    plot(ax, timeSeconds, measured, "-", "Color", wheelColors(k, :), "LineWidth", 1.5);
    hold(ax, "off");
    grid(ax, "on");
    xlim(ax, [0 max(timeSeconds)]);
    ylabel(ax, "Speed (RPM)");
    title(ax, sprintf("%s | MAE %.1f, RMSE %.1f RPM", char(wheelNames(k)), mae, rmse));
    legend(ax, {"Target", "Measured"}, "Location", "best");
    if k > 2
        xlabel(ax, "Time (s)");
    end
    fprintf("%-5s %11.1f %14.1f %8.1f %8.1f\n", ...
        char(wheelNames(k)), mean(target), mean(measured), mae, rmse);
end
end
