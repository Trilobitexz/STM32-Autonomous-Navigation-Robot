function live_pid_plot()
% Export and ACK a saved run when present, then configure the next run over UART.

closePidPlotFigures();

portName = "COM3";
baudRate = 115200;
enableInteractivePidConfig = false; % 設為 true 才會在匯出後跳出互動式 PID 快速修改提示
outputDir = 'C:\我的\大學\大三上\自主專題\PID測試資料';
if ~isfolder(outputDir)
    [created, message] = mkdir(outputDir);
    if ~created
        error("Could not create output folder: %s", message);
    end
end
checkFolderWritable(outputDir);

% Use character-vector paths for compatibility with MATLAB releases whose
% copyfile/movefile implementations do not accept string scalars.
csvPath = char(fullfile(outputDir, "pid_history.csv"));
checkHistoryCsvWritable(csvPath);
columnNames = ["t_ms", "dist_cm", "track_bits", "control_mode", ...
    "line_error", "line_pid_output", "turn_command_rpm", ...
    "fl_target_rpm", "fl_rpm", "rl_target_rpm", "rl_rpm", ...
    "fr_target_rpm", "fr_rpm", "rr_target_rpm", "rr_rpm"];
odomGeometry = struct("wheelDiameterMm", 60, "wheelbaseMm", 120, ...
    "frontTrackMm", 145, "rearTrackMm", 130);

availablePorts = string(serialportlist("available"));
if ~any(strcmpi(availablePorts, portName))
    error("Configured port %s is not listed as available. MATLAB sees: %s. " + ...
        "Update portName near the top of live_pid_plot.m.", ...
        portName, formatPortList(availablePorts));
end
availablePortsText = formatPortList(availablePorts);

device = serialport(portName, baudRate, "Timeout", 10);
configureTerminator(device, "CR/LF");
flush(device);
writeline(device, "DUMP");
disp("Requesting the saved run from STM32 on " + portName + "...");

configLine = "";
response = readSerialLine(device, portName, "waiting for the DUMP response", availablePortsText);
while ~startsWith(response, "#DUMP_BEGIN,")
    if startsWith(response, "#CONFIG,")
        configLine = response;
    elseif response == "#DUMP_ERROR,NO_DATA"
        if enableInteractivePidConfig
            disp("No saved STM32 run is pending; configure settings for the next run.");
            configureNextRunPid(device, portName, availablePortsText);
        else
            disp("No saved STM32 run is pending.");
        end
        clear device;
        return;
    elseif startsWith(response, "#DUMP_ERROR,")
        error("STM32 could not provide the log: %s", response);
    end
    response = readSerialLine(device, portName, "waiting for DUMP_BEGIN", availablePortsText);
end
config = parseFlashConfig(configLine);

expectedRows = str2double(extractAfter(response, ","));
if ~isfinite(expectedRows) || expectedRows < 1 || expectedRows ~= floor(expectedRows)
    error("STM32 returned an invalid sample count: %s", response);
end

header = readSerialLine(device, portName, "waiting for the telemetry header", availablePortsText);
if header ~= strjoin(columnNames, ",")
    error("Unexpected telemetry header from STM32: %s", header);
end

data = nan(expectedRows, numel(columnNames));
for row = 1:expectedRows
    raw = readSerialLine(device, portName, sprintf("reading telemetry row %d of %d", ...
        row, expectedRows), availablePortsText);
    values = str2double(split(raw, ",")).';
    if numel(values) ~= numel(columnNames) || any(~isfinite(values)) || ...
            values(4) ~= floor(values(4)) || values(4) < 0 || values(4) > 8
        error("Invalid telemetry row %d: %s", row, raw);
    end
    data(row, :) = values;
end

endMarker = readSerialLine(device, portName, "waiting for DUMP_END", availablePortsText);
if endMarker ~= "#DUMP_END"
    error("STM32 log transfer did not finish cleanly: %s", endMarker);
end

telemetry = array2table(data, "VariableNames", cellstr(columnNames));
telemetry.time_s = telemetry.t_ms / 1000;
telemetry.line_abs_error = abs(telemetry.line_error);
telemetry.control_mode_name = controlModeNames(telemetry.control_mode);
telemetry.line_pid_output_valid = telemetry.control_mode == 1;
telemetry.line_pid_output(~telemetry.line_pid_output_valid) = NaN;
legacyMode = telemetry.control_mode == 0;
telemetry.legacy_turn_rpm = nan(height(telemetry), 1);
telemetry.legacy_turn_rpm(legacyMode) = telemetry.turn_command_rpm(legacyMode);
telemetry.turn_command_rpm(legacyMode) = NaN;
wheelNames = ["fl", "rl", "fr", "rr"];
targetColumns = [8, 10, 12, 14];
actualColumns = [9, 11, 13, 15];
for k = 1:4
    telemetry.(wheelNames(k) + "_error_rpm") = ...
        data(:, targetColumns(k)) - data(:, actualColumns(k));
end
wheelSummary = summarizeRun(data, expectedRows, config);
odometry = estimateMecanumOdometry(data(:, 1), data(:, actualColumns), ...
    wheelSummary.intervalValid, odomGeometry);
telemetry.odom_x_cm = odometry.xMm / 10;
telemetry.odom_y_cm = odometry.yMm / 10;
telemetry.odom_heading_deg = rad2deg(odometry.headingRad);
telemetry.odom_interval_valid = odometry.intervalValid;
telemetry.odom_wheel_diameter_mm = repmat(odomGeometry.wheelDiameterMm, expectedRows, 1);
telemetry.odom_wheelbase_mm = repmat(odomGeometry.wheelbaseMm, expectedRows, 1);
telemetry.odom_front_track_mm = repmat(odomGeometry.frontTrackMm, expectedRows, 1);
telemetry.odom_rear_track_mm = repmat(odomGeometry.rearTrackMm, expectedRows, 1);
telemetry.base_pwm = repmat(config.values(28), expectedRows, 1);
telemetry.motor_kp = repmat(config.values(29), expectedRows, 1);
assignin('base', 'pidRunSummary', wheelSummary.table);
printRunSummary(wheelSummary, config);

timestamp = char(datetime("now", "Format", "yyyyMMdd_HHmmss_SSS"));
exportedAt = char(datetime("now", "Format", "yyyy-MM-dd HH:mm:ss.SSS"));
runId = makeRunId(data, config.values);
experimentId = "";
routeId = "";
batteryVoltageV = "";
payloadMassG = "";
runTable = makeHistoryTable(data, columnNames, config, runId, experimentId, ...
    routeId, batteryVoltageV, payloadMassG, exportedAt, wheelSummary, ...
    odomGeometry, odometry);
assignin('base', 'pidTelemetry', telemetry);
disp("Telemetry is available in the MATLAB workspace as pidTelemetry.");

timeSeconds = data(:, 1) / 1000;
timeMax = max(timeSeconds);
if timeMax <= 0
    timeMax = 1;
end
textColor = [0.16 0.20 0.27];
gridColor = [0.82 0.86 0.90];
zeroColor = [0.48 0.53 0.59];
if config.known
    if isfinite(config.values(29))
        if isfinite(config.values(30))
            configTitle = sprintf("Line PID %.3g / %.3g / %.3g | D tau %.3g s | Motor Kp %.3g | Base PWM %.0f", ...
                config.values(4), config.values(5), config.values(6), ...
                config.values(30), config.values(29), config.values(28));
        else
            configTitle = sprintf("Line PID %.3g / %.3g / %.3g | Motor Kp %.3g | Base PWM %.0f", ...
                config.values(4), config.values(5), config.values(6), ...
                config.values(29), config.values(28));
        end
    else
        configTitle = sprintf("Legacy config | Line PID %.3g / %.3g / %.3g | Motor Kp/PWM unknown", ...
            config.values(4), config.values(5), config.values(6));
    end
else
    configTitle = "Legacy Flash log: PID settings unknown";
end

figureLine = figure("Name", "Line Following", "Color", "w", ...
    "Position", [100 100 1000 820], "Visible", "off");
layoutLine = tiledlayout(figureLine, 2, 1, "TileSpacing", "compact");
sgtitle(layoutLine, configTitle, "Color", textColor, "FontWeight", "bold");
axError = nexttile(layoutLine);
plot(axError, timeSeconds, data(:, 5), "Color", [0.00 0.45 0.70], "LineWidth", 1.7);
yline(axError, 0, "--", "Color", zeroColor, "LineWidth", 1.0);
grid(axError, "on");
set(axError, "Color", "w", "XColor", textColor, "YColor", textColor, ...
    "GridColor", gridColor, "GridAlpha", 0.75, "FontSize", 10, ...
    "LineWidth", 0.8, "TickDir", "out");
xlim(axError, [0 timeMax]);
ylabel(axError, "Line error (sensor units)");
title(axError, "Line Tracking Error", "Color", textColor);

axTurn = nexttile(layoutLine);
pidOutput = data(:, 6);
pidOutput(data(:, 4) ~= 1) = NaN;
plot(axTurn, timeSeconds, pidOutput, "Color", [0.00 0.45 0.70], "LineWidth", 1.5);
hold(axTurn, "on");
turnCommand = data(:, 7);
turnCommand(data(:, 4) == 0) = NaN;
plot(axTurn, timeSeconds, turnCommand, "Color", [0.85 0.33 0.10], "LineWidth", 1.2);
hold(axTurn, "off");
yline(axTurn, 0, "--", "Color", zeroColor, "LineWidth", 1.0);
grid(axTurn, "on");
set(axTurn, "Color", "w", "XColor", textColor, "YColor", textColor, ...
    "GridColor", gridColor, "GridAlpha", 0.75, "FontSize", 10, ...
    "LineWidth", 0.8, "TickDir", "out");
xlim(axTurn, [0 timeMax]);
xlabel(axTurn, "Time (s)");
ylabel(axTurn, "Command (RPM)");
title(axTurn, "Line PID Output and Turn Command", "Color", textColor);
legend(axTurn, {"Line PID output (line-follow mode)", "Turn command"}, ...
    "Location", "best", "Box", "off");

figureWheels = figure("Name", "Four Wheel Speed PID", "Color", "w", ...
    "Position", [100 100 1100 850], "Visible", "off");
layoutWheels = tiledlayout(figureWheels, 2, 2, "TileSpacing", "compact");
if config.known && isfinite(config.values(29))
    wheelTitle = sprintf("Wheel RPM tracking | Base %.1f RPM | Motor PID Kp/Ki/Kd %.3g / %.3g / %.3g | PWM %.0f", ...
        config.values(3), config.values(29), config.values(10), ...
        config.values(11), config.values(28));
else
    wheelTitle = "Wheel Speed Tracking | Legacy motor Kp/PWM unknown";
end
sgtitle(layoutWheels, wheelTitle, "Color", textColor, "FontWeight", "bold");
wheelColors = [0.00 0.45 0.70; 0.00 0.62 0.45; ...
    0.85 0.33 0.10; 0.49 0.18 0.56];
for k = 1:4
    ax = nexttile(layoutWheels);
    target = data(:, targetColumns(k));
    measured = data(:, actualColumns(k));
    plot(ax, timeSeconds, target, "--", "Color", wheelColors(k, :), "LineWidth", 1.1);
    hold(ax, "on");
    plot(ax, timeSeconds, measured, "-", "Color", wheelColors(k, :), "LineWidth", 1.5);
    hold(ax, "off");
    grid(ax, "on");
    set(ax, "Color", "w", "XColor", textColor, "YColor", textColor, ...
        "GridColor", gridColor, "GridAlpha", 0.75, "FontSize", 9, ...
        "LineWidth", 0.8, "TickDir", "out");
    xlim(ax, [0 timeMax]);
    ylabel(ax, "Speed (RPM)");
    item = wheelSummary.wheels.(char(wheelNames(k)));
    title(ax, sprintf("%s | time-weighted MAE %.2f, RMSE %.2f RPM", ...
        upper(wheelNames(k)), item.timeWeightedMae, item.timeWeightedRmse), ...
        "Color", textColor);
    legend(ax, {"Target", "Measured"}, "Location", "best", "Box", "off");
    if k > 2
        xlabel(ax, "Time (s)");
    end
end

% Keep this figure hidden until it is printed so GUI interaction cannot close
% its handle during the export sequence.
figureTrajectory = figure("Name", "Encoder Odometry Trajectory", "Color", "w", ...
    "Position", [100 100 950 820], "Visible", "off");
axTrajectory = axes(figureTrajectory);
hold(axTrajectory, "on");
[trajectoryX, trajectoryY] = breakTrajectoryAtGaps(odometry.xMm / 10, ...
    odometry.yMm / 10, odometry.intervalValid);
plot(axTrajectory, trajectoryX, trajectoryY, "Color", [0.00 0.45 0.70], ...
    "LineWidth", 1.8);
plot(axTrajectory, odometry.xMm(1) / 10, odometry.yMm(1) / 10, "o", ...
    "MarkerFaceColor", [0.20 0.65 0.35], "MarkerEdgeColor", "none", ...
    "MarkerSize", 8);
plot(axTrajectory, odometry.xMm(end) / 10, odometry.yMm(end) / 10, "s", ...
    "MarkerFaceColor", [0.85 0.33 0.10], "MarkerEdgeColor", "none", ...
    "MarkerSize", 8);
arrowStep = max(1, floor(expectedRows / 20));
arrowIndices = 1:arrowStep:expectedRows;
quiver(axTrajectory, odometry.xMm(arrowIndices) / 10, ...
    odometry.yMm(arrowIndices) / 10, cos(odometry.headingRad(arrowIndices)), ...
    sin(odometry.headingRad(arrowIndices)), 1.5, "Color", [0.85 0.33 0.10], ...
    "LineWidth", 1.0, "MaxHeadSize", 1.5);
grid(axTrajectory, "on");
axis(axTrajectory, "equal");
set(axTrajectory, "Color", "w", "XColor", textColor, "YColor", textColor, ...
    "GridColor", gridColor, "GridAlpha", 0.75, "FontSize", 10, ...
    "LineWidth", 0.8, "TickDir", "out");
xlabel(axTrajectory, "Forward X (cm)");
ylabel(axTrajectory, "Left Y (cm)");
if isfinite(config.values(29))
    trajectoryConfig = sprintf("Motor Kp %.3g | fixed PWM base %.0f/1000 | start (0,0, 0 deg)", ...
        config.values(29), config.values(28));
else
    trajectoryConfig = "Motor Kp and PWM base unavailable in this legacy log";
end
title(axTrajectory, {sprintf("Encoder Odometry Estimate | %d timing gaps skipped", ...
    sum(~odometry.intervalValid(1:end-1))), ...
    sprintf("Wheel 60 mm | wheelbase 120 mm | front/rear track 145/130 mm | %s", ...
    trajectoryConfig)}, ...
    "Color", textColor);
legend(axTrajectory, {"Estimated path", "Start", "End", "Heading"}, ...
    "Location", "best", "Box", "off");
hold(axTrajectory, "off");

linePng = fullfile(outputDir, ['pid_line_' timestamp '.png']);
wheelPng = fullfile(outputDir, ['pid_wheel_speed_' timestamp '.png']);
trajectoryPng = fullfile(outputDir, ['pid_trajectory_' timestamp '.png']);
printPng(figureLine, linePng);
printPng(figureWheels, wheelPng);
printPng(figureTrajectory, trajectoryPng);
verifyPng(linePng);
verifyPng(wheelPng);
verifyPng(trajectoryPng);
setVisibleIfValid([figureLine, figureWheels, figureTrajectory], "on");

% Archive the run before ACK so a failed CSV write leaves Flash data available.
appendHistoryCsv(csvPath, runTable, runId);
writeline(device, "ACK");
ack = readSerialLine(device, portName, "waiting for ACK_OK", availablePortsText);
if ack ~= "#ACK_OK"
    error("STM32 did not confirm log release: %s", ack);
end

fprintf("Saved 300 DPI PNGs:\n%s\n%s\n%s\n", linePng, wheelPng, trajectoryPng);
fprintf("Appended run %s to:\n%s\n", runId, csvPath);
disp("STM32 log acknowledged after PNG and CSV export.");

if enableInteractivePidConfig
    configureNextRunPid(device, portName, availablePortsText);
end
clear device;
end

function configureNextRunPid(device, portName, availablePortsText)
currentPid = readLivePidSettings(device, portName, availablePortsText);
nextPid = promptNextPidSettings(currentPid);
if nextPid.motorPidChanged
    command = sprintf("SET_WHEEL_PID,%.6g,%.6g,%.6g", ...
        nextPid.motorKp, nextPid.motorKi, nextPid.motorKd);
    writeline(device, command);
    response = readSerialLine(device, portName, ...
        "waiting for the next wheel PID confirmation", availablePortsText);
    responseParts = split(response, ",");
    if numel(responseParts) ~= 5 || responseParts(1) ~= "#PID_SET_OK" || ...
            responseParts(2) ~= "WHEEL_BASE" || ...
            any(~isfinite(str2double(responseParts(3:5))))
        error("Wheel PID update was not applied: %s", response);
    end
    % split may return a column; align it with requestedGains before comparing.
    appliedGains = reshape(str2double(responseParts(3:5)), 1, 3);
    requestedGains = [nextPid.motorKp, nextPid.motorKi, nextPid.motorKd];
    if any(abs(appliedGains - requestedGains) > max(1e-5, abs(requestedGains) * 1e-5))
        error("STM32 acknowledged different wheel PID gains: %s", response);
    end
end
if nextPid.baseRpmChanged
    command = sprintf("SET_BASE_RPM,%.6g", nextPid.baseRpm);
    writeline(device, command);
    response = readSerialLine(device, portName, ...
        "waiting for the next base RPM confirmation", availablePortsText);
    responseParts = split(response, ",");
    appliedBaseRpm = NaN;
    if numel(responseParts) == 3
        appliedBaseRpm = str2double(responseParts(3));
    end
    if numel(responseParts) ~= 3 || responseParts(1) ~= "#PID_SET_OK" || ...
            responseParts(2) ~= "BASE_RPM" || ~isfinite(appliedBaseRpm) || ...
            abs(appliedBaseRpm - nextPid.baseRpm) > max(1e-5, abs(nextPid.baseRpm) * 1e-5)
        error("Base RPM update was not applied: %s", response);
    end
end

appliedPid = readLivePidSettings(device, portName, availablePortsText);
verifyLivePidSettings(appliedPid, nextPid);
fprintf("Next run settings: wheel PID Kp/Ki/Kd = %.6g / %.6g / %.6g, " + ...
    "base RPM = %.6g; fixed PWM remains 200. Press B1 when ready.\n", ...
    appliedPid.motorKp, appliedPid.motorKi, appliedPid.motorKd, appliedPid.baseRpm);
end

function closePidPlotFigures()
% Prevent repeated exports from leaving old PID figures consuming resources.
names = {"Line Following", "Four Wheel Speed PID", "Encoder Odometry Trajectory"};
for k = 1:numel(names)
    oldFigures = findall(groot, "Type", "figure", "Name", names{k});
    if ~isempty(oldFigures)
        close(oldFigures);
    end
end
end

function printPng(figureHandle, path)
if ~isgraphics(figureHandle, "figure")
    error("Cannot export PNG because its figure handle is no longer valid: %s", path);
end
if exist("exportgraphics", "file") == 2 || exist("exportgraphics", "builtin") == 5
    exportgraphics(figureHandle, path, "Resolution", 300);
else
    print(figureHandle, path, "-dpng", "-r300");
end
end

function setVisibleIfValid(figureHandles, visibility)
for k = 1:numel(figureHandles)
    if isgraphics(figureHandles(k), "figure")
        set(figureHandles(k), "Visible", visibility);
    end
end
end

function checkFolderWritable(folder)
probePath = [tempname(folder) '.tmp'];
fileId = fopen(probePath, 'w');
if fileId < 0
    error("Output folder exists but is not writable: %s", folder);
end
bytesWritten = fwrite(fileId, uint8('ok'), 'uint8');
closeStatus = fclose(fileId);
if bytesWritten ~= 2 || closeStatus ~= 0
    if isfile(probePath), delete(probePath); end
    error("Could not write to output folder: %s", folder);
end
delete(probePath);
end

function checkHistoryCsvWritable(csvPath)
if ~isfile(csvPath)
    return;
end

[fileId, message] = fopen(csvPath, "a");
if fileId < 0
    error("History CSV is open elsewhere or cannot be written: %s. " + ...
        "Close it in any spreadsheet or text editor, then rerun live_pid_plot. MATLAB reported: %s", ...
        csvPath, message);
end
fclose(fileId);
end

function line = readSerialLine(device, portName, stage, availablePortsText)
buffer = '';
timer = tic;
while toc(timer) < device.Timeout
    while device.NumBytesAvailable > 0
        nextByte = read(device, 1, "uint8");
        if isempty(nextByte)
            continue;
        end
        nextChar = char(nextByte(1));
        if nextChar == newline
            line = strip(string(buffer));
            if strlength(line) > 0
                return;
            end
            buffer = '';
        elseif nextChar ~= char(13)
            buffer(end + 1) = nextChar; %#ok<AGROW>
        end
    end
    pause(0.005);
end
error("No serial response on %s while %s. MATLAB currently lists: %s. " + ...
    "That list was captured before MATLAB opened the port. Confirm portName is the " + ...
    "ST-Link Virtual COM Port, baud is 115200, STM32 firmware is running, and no other " + ...
    "app took over the port.", portName, stage, availablePortsText);
end

function formatted = formatPortList(ports)
if isempty(ports)
    formatted = "(none)";
else
    formatted = strjoin(ports, ", ");
end
end

function settings = readLivePidSettings(device, portName, availablePortsText)
writeline(device, "GET_PID");
response = readSerialLine(device, portName, "waiting for live PID settings", availablePortsText);
while ~startsWith(response, "#LIVE_CONFIG,")
    response = readSerialLine(device, portName, "waiting for #LIVE_CONFIG", availablePortsText);
end

configParts = split(response, ",");
if numel(configParts) ~= 13 || configParts(2) ~= "BASE_RPM" || ...
        configParts(4) ~= "BASE_PWM" || configParts(6) ~= "MOTOR_KP" || ...
        configParts(8) ~= "LINE_PID" || configParts(12) ~= "LINE_D_FILTER_TAU"
    error("Malformed live PID configuration from STM32: %s", response);
end
settings.baseRpm = str2double(configParts(3));
settings.motorKp = str2double(configParts(7));
settings.lineDerivativeFilterTau = str2double(configParts(13));
settings.wheelKp = nan(1, 4);
settings.wheelKi = nan(1, 4);
settings.wheelKd = nan(1, 4);
wheelNames = ["FL", "RL", "FR", "RR"];
for k = 1:4
    response = readSerialLine(device, portName, ...
        sprintf("waiting for live wheel PID settings %d of 4", k), availablePortsText);
    parts = split(response, ",");
    if numel(parts) ~= 5 || parts(1) ~= "#LIVE_WHEEL" || parts(2) ~= wheelNames(k)
        error("Malformed live wheel PID settings from STM32: %s", response);
    end
    settings.wheelKp(k) = str2double(parts(3));
    settings.wheelKi(k) = str2double(parts(4));
    settings.wheelKd(k) = str2double(parts(5));
end

% FL uses unity Ki/Kd scale, so it exposes the common wheel PID base values.
settings.motorKi = settings.wheelKi(1);
settings.motorKd = settings.wheelKd(1);
allValues = [settings.baseRpm, settings.motorKp, settings.lineDerivativeFilterTau, settings.wheelKp, ...
    settings.wheelKi, settings.wheelKd];
if any(~isfinite(allValues))
    error("STM32 returned a nonnumeric PID setting.");
end
end

function settings = promptNextPidSettings(current)
fprintf("Current wheel PID base gains: Kp %.6g, Ki %.6g, Kd %.6g; base RPM %.6g; line D tau %.6g s.\n", ...
    current.motorKp, current.motorKi, current.motorKd, current.baseRpm, ...
    current.lineDerivativeFilterTau);
settings = current;
settings.motorKp = promptBoundedSetting("Motor Kp", current.motorKp, 0, 40);
settings.motorKi = promptBoundedSetting("Motor Ki", current.motorKi, 0, 65);
settings.motorKd = promptBoundedSetting("Motor Kd", current.motorKd, 0, 2);
settings.baseRpm = promptBoundedSetting("Base RPM", current.baseRpm, 10, 250);
settings.motorPidChanged = any(abs([settings.motorKp - current.motorKp, ...
    settings.motorKi - current.motorKi, settings.motorKd - current.motorKd]) > ...
    max(1e-5, abs([current.motorKp, current.motorKi, current.motorKd]) * 1e-5));
settings.baseRpmChanged = abs(settings.baseRpm - current.baseRpm) > ...
    max(1e-5, abs(current.baseRpm) * 1e-5);
end

function value = promptBoundedSetting(name, current, minimum, maximum)
promptText = sprintf("Next %s (%.6g-%.6g; Enter keeps %.6g): ", ...
    name, minimum, maximum, current);
while true
    raw = strtrim(input(promptText, "s"));
    if strlength(string(raw)) == 0
        value = current;
        return;
    end
    value = str2double(raw);
    if isfinite(value) && value >= minimum && value <= maximum
        return;
    end
    fprintf("Enter %s from %.6g to %.6g, or press Enter to keep the current value.\n", ...
        name, minimum, maximum);
end
end

function verifyLivePidSettings(applied, requested)
tolerance = max(1e-5, abs([requested.motorKp, requested.motorKi, ...
    requested.motorKd, requested.baseRpm, requested.lineDerivativeFilterTau]) * 1e-5);
actual = [applied.motorKp, applied.motorKi, applied.motorKd, applied.baseRpm, ...
    applied.lineDerivativeFilterTau];
expected = [requested.motorKp, requested.motorKi, requested.motorKd, ...
    requested.baseRpm, requested.lineDerivativeFilterTau];
if any(abs(actual - expected) > tolerance)
    error("STM32 live settings do not match requested values. Requested Kp/Ki/Kd/RPM/D-tau %.6g/%.6g/%.6g/%.6g/%.6g; applied %.6g/%.6g/%.6g/%.6g/%.6g.", ...
        expected(1), expected(2), expected(3), expected(4), expected(5), ...
        actual(1), actual(2), actual(3), actual(4), actual(5));
end
end

function config = parseFlashConfig(configLine)
config.known = false;
config.source = "legacy_unknown";
config.version = 0;
config.values = nan(30, 1);
config.values(1) = 0;
if strlength(configLine) == 0
    return;
end

tokens = split(configLine, ",");
if numel(tokens) == 3 && tokens(2) == "UNKNOWN"
    config.values(1) = str2double(tokens(3));
    return;
end
if ~ismember(numel(tokens), [28 30 31]) || tokens(1) ~= "#CONFIG"
    error("Malformed STM32 PID configuration line: %s", configLine);
end
values = str2double(tokens(2:end));
if any(~isfinite(values)) || ~ismember(values(1), [2 3 4 5]) || ...
        (values(1) == 5 && numel(values) ~= 30) || ...
        (values(1) == 4 && numel(values) ~= 29) || ...
        (values(1) < 4 && numel(values) ~= 27)
    error("Unsupported or invalid STM32 PID configuration line: %s", configLine);
end
config.known = true;
config.version = values(1);
config.source = "flash_v" + string(values(1));
config.values(1:numel(values)) = values(:);
end

function summary = summarizeRun(data, sampleCount, config)
wheelNames = ["fl", "rl", "fr", "rr"];
targetColumns = [8, 10, 12, 14];
actualColumns = [9, 11, 13, 15];
[weights, validIntervals, intervalMs] = makeTimeWeights(data(:, 1), config);
lineError = data(:, 5);
summary.lineMean = mean(lineError);
summary.lineMae = mean(abs(lineError));
summary.lineRmse = sqrt(mean(lineError .^ 2));
[summary.lineTimeWeightedMae, summary.lineTimeWeightedRmse, ...
    summary.coverageS] = weightedErrorStats(lineError, weights);

linePidWeights = weights;
if sampleCount > 1
    sameLineMode = data(1:end-1, 4) == 1 & data(2:end, 4) == 1;
    linePidWeights(1:end-1) = linePidWeights(1:end-1) .* sameLineMode;
end
[summary.linePidTimeWeightedMae, summary.linePidTimeWeightedRmse, ...
    summary.linePidCoverageS] = weightedErrorStats(lineError, linePidWeights);
summary.sampleCount = sampleCount;
summary.durationS = (max(data(:, 1)) - min(data(:, 1))) / 1000;
summary.validIntervalCount = sum(validIntervals);
summary.gapCount = sum(~validIntervals);
summary.intervalMs = intervalMs;
summary.intervalValid = [validIntervals; false];
summary.wheels = struct();
summaryValues = {summary.lineMean, summary.lineMae, summary.lineRmse, ...
    summary.lineTimeWeightedMae, summary.lineTimeWeightedRmse, ...
    summary.linePidTimeWeightedMae, summary.linePidTimeWeightedRmse, ...
    summary.linePidCoverageS, summary.sampleCount, summary.durationS, ...
    summary.coverageS, summary.validIntervalCount, summary.gapCount};
summaryNames = ["line_error_sample_mean", "line_error_sample_mae", ...
    "line_error_sample_rmse", "line_error_time_weighted_mae", ...
    "line_error_time_weighted_rmse", "line_pid_time_weighted_mae", ...
    "line_pid_time_weighted_rmse", "line_pid_coverage_s", "sample_count", ...
    "duration_s", "time_weighted_coverage_s", "valid_interval_count", "gap_count"];

for k = 1:4
    target = data(:, targetColumns(k));
    actual = data(:, actualColumns(k));
    err = target - actual;
    name = char(wheelNames(k));
    item.meanTarget = mean(target);
    item.meanActual = mean(actual);
    item.meanError = mean(err);
    item.sampleMae = mean(abs(err));
    item.sampleRmse = sqrt(mean(err .^ 2));
    [item.timeWeightedMae, item.timeWeightedRmse] = weightedErrorStats(err, weights);
    item.maxAbsError = max(abs(err));
    summary.wheels.(name) = item;
    values = [item.meanTarget, item.meanActual, item.meanError, ...
        item.sampleMae, item.sampleRmse, item.timeWeightedMae, ...
        item.timeWeightedRmse, item.maxAbsError];
    labels = [wheelNames(k) + "_mean_target_rpm", wheelNames(k) + "_mean_actual_rpm", ...
        wheelNames(k) + "_mean_error_rpm", wheelNames(k) + "_sample_mae_rpm", ...
        wheelNames(k) + "_sample_rmse_rpm", wheelNames(k) + "_time_weighted_mae_rpm", ...
        wheelNames(k) + "_time_weighted_rmse_rpm", ...
        wheelNames(k) + "_max_abs_error_rpm"];
    summaryValues = [summaryValues, num2cell(values)]; %#ok<AGROW>
    summaryNames = [summaryNames, labels]; %#ok<AGROW>
end
summary.table = cell2table(summaryValues, "VariableNames", cellstr(summaryNames));
end

function [weights, validIntervals, intervalMs] = makeTimeWeights(timeMs, config)
sampleCount = numel(timeMs);
weights = zeros(sampleCount, 1);
validIntervals = false(max(sampleCount - 1, 0), 1);
intervalMs = nan(sampleCount, 1);
if sampleCount < 2
    return;
end
if config.known && isfinite(config.values(26)) && config.values(26) > 0
    nominalMs = config.values(26);
else
    nominalMs = 100;
end
delta = diff(timeMs);
validIntervals = delta > 0 & delta <= max(2.5 * nominalMs, nominalMs + 1);
weights(1:end-1) = delta .* validIntervals;
intervalMs(1:end-1) = delta;
end

function [mae, rmse, coverageS] = weightedErrorStats(errorValues, weightsMs)
valid = weightsMs > 0 & isfinite(errorValues);
coverageS = sum(weightsMs(valid)) / 1000;
if ~any(valid) || coverageS <= 0
    mae = NaN;
    rmse = NaN;
    return;
end
validWeights = weightsMs(valid);
validErrors = errorValues(valid);
mae = sum(abs(validErrors) .* validWeights) / sum(validWeights);
rmse = sqrt(sum((validErrors .^ 2) .* validWeights) / sum(validWeights));
end

function names = controlModeNames(modeCode)
labels = ["unknown_legacy", "line_pid", "line_recovery", "turn_nudge", ...
    "turn_90", "avoid_brake", "avoid_strafe", "avoid_pass", "avoid_return"];
indices = modeCode + 1;
indices(indices < 1 | indices > numel(labels)) = 1;
names = labels(indices);
names = reshape(names, [], 1);
end

function printRunSummary(summary, config)
fprintf("\nRun summary (%s; %d samples; %.2f s):\n", ...
    config.source, summary.sampleCount, summary.durationS);
fprintf("Line error (sample-weighted): mean %.3f, MAE %.3f, RMSE %.3f sensor units\n", ...
    summary.lineMean, summary.lineMae, summary.lineRmse);
fprintf("Line error (time-weighted): MAE %.3f, RMSE %.3f; line-PID-only coverage %.2f s\n", ...
    summary.lineTimeWeightedMae, summary.lineTimeWeightedRmse, summary.linePidCoverageS);
fprintf("Valid intervals: %d; gaps/excluded intervals: %d\n", ...
    summary.validIntervalCount, summary.gapCount);
fprintf("Wheel   mean target   mean actual   mean error   TW-MAE  TW-RMSE   max |error|\n");
names = ["fl", "rl", "fr", "rr"];
for k = 1:4
    item = summary.wheels.(char(names(k)));
    fprintf("%-5s %11.2f %13.2f %12.2f %8.2f %7.2f %12.2f\n", ...
        upper(names(k)), item.meanTarget, item.meanActual, item.meanError, ...
        item.timeWeightedMae, item.timeWeightedRmse, item.maxAbsError);
end
if config.known
    fprintf("Line PID Kp/Ki/Kd: %.6g / %.6g / %.6g\n", ...
        config.values(4), config.values(5), config.values(6));
    if isfinite(config.values(30))
        fprintf("Line PID derivative filter tau: %.6g s\n", config.values(30));
    end
    if isfinite(config.values(29))
        fprintf("Motor Kp %.6g; fixed PWM feedforward %.0f/1000 (%.1f%% duty)\n", ...
            config.values(29), config.values(28), config.values(28) / 10);
    end
end
end

function runTable = makeHistoryTable(data, columnNames, config, runId, experimentId, ...
    routeId, batteryVoltageV, payloadMassG, exportedAt, summary, odomGeometry, odometry)
rowCount = size(data, 1);
runTable = table(repmat(string(runId), rowCount, 1), ...
    repmat(string(experimentId), rowCount, 1), ...
    repmat(string(routeId), rowCount, 1), ...
    repmat(string(batteryVoltageV), rowCount, 1), ...
    repmat(string(payloadMassG), rowCount, 1), ...
    repmat(string(exportedAt), rowCount, 1), ...
    repmat(config.source, rowCount, 1), ...
    (1:rowCount).', ...
    'VariableNames', cellstr(["run_id", "experiment_id", "route_id", ...
    "battery_voltage_v", "payload_mass_g", "exported_at", ...
    "config_source", "sample_index"]));

configNames = ["flash_version", "run_started_tick", "base_rpm", ...
    "line_kp", "line_ki", "line_kd", "line_integral_limit", "line_output_limit", ...
    "fl_kp", "fl_ki", "fl_kd", "rl_kp", "rl_ki", "rl_kd", ...
    "fr_kp", "fr_ki", "fr_kd", "rr_kp", "rr_ki", "rr_kd", ...
    "wheel_integral_limit", "wheel_output_limit", "wheel_rpm_filter_tau_s", ...
    "encoder_ppr", "test_duration_ms", "telemetry_interval_ms", "pid_update_interval_ms", ...
    "base_pwm", "motor_kp", "line_d_filter_tau_s"];
configTable = array2table(repmat(config.values(:).', rowCount, 1), ...
    "VariableNames", cellstr(configNames));
odometryTable = table( ...
    repmat(odomGeometry.wheelDiameterMm, rowCount, 1), ...
    repmat(odomGeometry.wheelbaseMm, rowCount, 1), ...
    repmat(odomGeometry.frontTrackMm, rowCount, 1), ...
    repmat(odomGeometry.rearTrackMm, rowCount, 1), ...
    odometry.xMm / 10, odometry.yMm / 10, rad2deg(odometry.headingRad), ...
    double(odometry.intervalValid), ...
    'VariableNames', cellstr(["odom_wheel_diameter_mm", "odom_wheelbase_mm", ...
    "odom_front_track_mm", "odom_rear_track_mm", "odom_x_cm", "odom_y_cm", ...
    "odom_heading_deg", "odom_interval_valid"]));
telemetry = array2table(data, "VariableNames", cellstr(columnNames));
telemetry.time_s = telemetry.t_ms / 1000;
telemetry.line_abs_error = abs(telemetry.line_error);
telemetry.control_mode_name = controlModeNames(telemetry.control_mode);
telemetry.line_pid_output_valid = telemetry.control_mode == 1;
telemetry.line_pid_output(~telemetry.line_pid_output_valid) = NaN;
telemetry.sample_interval_ms = summary.intervalMs;
telemetry.interval_valid = summary.intervalValid;
legacyMode = telemetry.control_mode == 0;
telemetry.legacy_turn_rpm = nan(rowCount, 1);
telemetry.legacy_turn_rpm(legacyMode) = telemetry.turn_command_rpm(legacyMode);
telemetry.turn_command_rpm(legacyMode) = NaN;
wheelNames = ["fl", "rl", "fr", "rr"];
targetColumns = [8, 10, 12, 14];
actualColumns = [9, 11, 13, 15];
for k = 1:4
    telemetry.(wheelNames(k) + "_error_rpm") = ...
        data(:, targetColumns(k)) - data(:, actualColumns(k));
end

summaryTable = repmat(summary.table, rowCount, 1);
runTable = [runTable, configTable, telemetry, odometryTable, summaryTable];
end

function odometry = estimateMecanumOdometry(timeMs, wheelRpm, intervalValid, geometry)
% Wheel order is FL, RL, FR, RR. X is forward, Y is left, heading is CCW.
frontLever = (geometry.wheelbaseMm + geometry.frontTrackMm) / 2;
rearLever = (geometry.wheelbaseMm + geometry.rearTrackMm) / 2;
kinematics = [1, -1, -frontLever; ...
              1,  1, -rearLever; ...
              1,  1,  frontLever; ...
              1, -1,  rearLever];
inverseKinematics = pinv(kinematics);
sampleCount = numel(timeMs);
odometry.xMm = zeros(sampleCount, 1);
odometry.yMm = zeros(sampleCount, 1);
odometry.headingRad = zeros(sampleCount, 1);
odometry.intervalValid = logical(intervalValid(:));
wheelLinearMmPerS = wheelRpm .* (pi * geometry.wheelDiameterMm / 60);

for sample = 1:sampleCount-1
    dt = (timeMs(sample+1) - timeMs(sample)) / 1000;
    valid = odometry.intervalValid(sample) && isfinite(dt) && dt > 0 && ...
        all(all(isfinite(wheelLinearMmPerS(sample:sample+1, :))));
    odometry.intervalValid(sample) = valid;
    odometry.xMm(sample+1) = odometry.xMm(sample);
    odometry.yMm(sample+1) = odometry.yMm(sample);
    odometry.headingRad(sample+1) = odometry.headingRad(sample);
    if ~valid
        continue;
    end

    meanWheelSpeed = mean(wheelLinearMmPerS(sample:sample+1, :), 1).';
    bodyVelocity = inverseKinematics * meanWheelSpeed;
    deltaHeading = bodyVelocity(3) * dt;
    midpointHeading = odometry.headingRad(sample) + deltaHeading / 2;
    worldVx = bodyVelocity(1) * cos(midpointHeading) - ...
        bodyVelocity(2) * sin(midpointHeading);
    worldVy = bodyVelocity(1) * sin(midpointHeading) + ...
        bodyVelocity(2) * cos(midpointHeading);
    odometry.xMm(sample+1) = odometry.xMm(sample) + worldVx * dt;
    odometry.yMm(sample+1) = odometry.yMm(sample) + worldVy * dt;
    odometry.headingRad(sample+1) = odometry.headingRad(sample) + deltaHeading;
end
if sampleCount > 0
    odometry.intervalValid(end) = false;
end
end

function [plotX, plotY] = breakTrajectoryAtGaps(x, y, intervalValid)
plotX = x(1);
plotY = y(1);
for sample = 1:numel(x)-1
    if ~intervalValid(sample)
        plotX(end+1, 1) = NaN; %#ok<AGROW>
        plotY(end+1, 1) = NaN; %#ok<AGROW>
    end
    plotX(end+1, 1) = x(sample+1); %#ok<AGROW>
    plotY(end+1, 1) = y(sample+1); %#ok<AGROW>
end
end

function runId = makeRunId(data, configValues)
payload = sprintf('%.9g,', [data(:); configValues(:)]);
digestEngine = javaMethod('getInstance', 'java.security.MessageDigest', 'SHA-256');
payloadBytes = unicode2native(payload, 'UTF-8');
digestEngine.update(typecast(uint8(payloadBytes(:)), 'int8'));
digestBytes = typecast(digestEngine.digest(), 'uint8');
runId = lower(reshape(dec2hex(digestBytes, 2).', 1, []));
end

function appendHistoryCsv(csvPath, runTable, runId)
expectedHeader = strjoin(string(runTable.Properties.VariableNames), ",");
if isfile(csvPath)
    existingText = string(fileread(csvPath));
    existingLines = splitlines(existingText);
    if isempty(existingLines) || existingLines(1) ~= expectedHeader
        migrateHistoryCsv(csvPath, runTable);
        existingText = string(fileread(csvPath));
        existingLines = splitlines(existingText);
        if isempty(existingLines) || existingLines(1) ~= expectedHeader
            error("History CSV schema upgrade did not produce the expected header: %s", csvPath);
        end
    end
    runRows = startsWith(existingLines(2:end), string(runId) + ",");
    existingRunRows = sum(runRows);
    if existingRunRows == height(runTable)
        disp("This run is already present in pid_history.csv; skipping duplicate rows.");
        return;
    elseif existingRunRows > 0
        error("A partial copy of this run already exists in pid_history.csv. Flash data was retained; repair the partial run before retrying.");
    end

    try
        writetable(runTable, csvPath, "WriteMode", "append", "WriteVariableNames", false);
    catch exception
        error("Could not append to history CSV; STM32 Flash data was retained. " + ...
            "Close the CSV if it is open elsewhere and check folder permissions. MATLAB reported: %s", ...
            exception.message);
    end
else
    try
        writetable(runTable, csvPath);
    catch exception
        error("Could not create history CSV; STM32 Flash data was retained. " + ...
            "Check folder permissions. MATLAB reported: %s", exception.message);
    end
end

savedText = string(fileread(csvPath));
savedLines = splitlines(savedText);
savedRunRows = sum(startsWith(savedLines(2:end), string(runId) + ","));
if savedRunRows ~= height(runTable)
    error("History CSV verification failed; STM32 Flash data was retained: %s", csvPath);
end
end

function migrateHistoryCsv(csvPath, templateTable)
% Preserve earlier exports while adding the current telemetry and metric columns.
oldTable = readtable(csvPath, "TextType", "string");
oldNames = string(oldTable.Properties.VariableNames);
requiredNames = ["run_id", "t_ms", "line_error", "fl_target_rpm", "fl_rpm"];
if ~all(ismember(requiredNames, oldNames))
    error("Existing history CSV has an unsupported schema; it was left unchanged: %s", csvPath);
end

if any(oldNames == "turn_rpm") && ~any(oldNames == "legacy_turn_rpm")
    oldTable.legacy_turn_rpm = oldTable.turn_rpm;
    oldTable.turn_rpm = [];
end
legacyMetricNames = ["line_error_mean", "line_error_sample_mean"; ...
    "line_error_mae", "line_error_sample_mae"; ...
    "line_error_rmse", "line_error_sample_rmse"; ...
    "fl_mae_rpm", "fl_sample_mae_rpm"; "fl_rmse_rpm", "fl_sample_rmse_rpm"; ...
    "rl_mae_rpm", "rl_sample_mae_rpm"; "rl_rmse_rpm", "rl_sample_rmse_rpm"; ...
    "fr_mae_rpm", "fr_sample_mae_rpm"; "fr_rmse_rpm", "fr_sample_rmse_rpm"; ...
    "rr_mae_rpm", "rr_sample_mae_rpm"; "rr_rmse_rpm", "rr_sample_rmse_rpm"];
for k = 1:size(legacyMetricNames, 1)
    oldName = legacyMetricNames(k, 1);
    newName = legacyMetricNames(k, 2);
    oldNames = string(oldTable.Properties.VariableNames);
    if any(oldNames == oldName) && ~any(oldNames == newName)
        oldTable.(char(newName)) = oldTable.(char(oldName));
        oldTable.(char(oldName)) = [];
    end
end
oldNames = string(oldTable.Properties.VariableNames);

rowCount = height(oldTable);
expectedNames = string(templateTable.Properties.VariableNames);
unexpectedNames = oldNames(~ismember(oldNames, expectedNames));
if ~isempty(unexpectedNames)
    error("Existing history CSV has unsupported columns (%s); it was left unchanged: %s", ...
        strjoin(unexpectedNames, ", "), csvPath);
end
for k = 1:numel(expectedNames)
    name = expectedNames(k);
    if any(oldNames == name)
        continue;
    end
    prototype = templateTable.(char(name));
    if isstring(prototype)
        added = repmat("", rowCount, 1);
    elseif islogical(prototype)
        added = false(rowCount, 1);
    elseif iscell(prototype)
        added = repmat({''}, rowCount, 1);
    else
        added = nan(rowCount, 1);
    end

    switch name
        case "experiment_id"
            added = "legacy_" + string(oldTable.run_id);
        case "route_id"
            added = repmat("unspecified_legacy", rowCount, 1);
        case "control_mode"
            added = zeros(rowCount, 1);
        case "control_mode_name"
            added = repmat("unknown_legacy", rowCount, 1);
        case "line_pid_output_valid"
        case "interval_valid"
            added = false(rowCount, 1);
    end
    oldTable.(char(name)) = added;
    oldNames(end + 1) = name; %#ok<AGROW>
end

oldTable = populateLegacyTimeMetrics(oldTable);

oldTable = oldTable(:, cellstr(expectedNames));
backupPath = sprintf('%s.pre_schema_upgrade_%s.csv', csvPath, ...
    char(datetime("now", "Format", "yyyyMMdd_HHmmss_SSS")));
[copied, copyMessage] = copyfile(csvPath, backupPath);
if ~copied
    error("Could not back up the old history CSV; it was left unchanged: %s", copyMessage);
end

tempPath = [tempname(fileparts(csvPath)) '.csv'];
cleanup = onCleanup(@() deleteIfPresent(tempPath));
writetable(oldTable, tempPath);
upgraded = readtable(tempPath, "TextType", "string");
if height(upgraded) ~= rowCount || ...
        string(strjoin(string(upgraded.Properties.VariableNames), ",")) ~= ...
        string(strjoin(expectedNames, ","))
    error("History CSV schema verification failed; original and backup were preserved.");
end
[moved, moveMessage] = movefile(tempPath, csvPath, 'f');
if ~moved
    error("Could not install upgraded CSV; original and backup were preserved: %s", moveMessage);
end
fprintf("Upgraded history CSV schema. Previous version backed up to:\n%s\n", backupPath);
end

function oldTable = populateLegacyTimeMetrics(oldTable)
runIds = unique(string(oldTable.run_id));
for r = 1:numel(runIds)
    rows = find(string(oldTable.run_id) == runIds(r));
    if ismember("sample_index", string(oldTable.Properties.VariableNames))
        [~, order] = sort(oldTable.sample_index(rows));
        rows = rows(order);
    end
    timeMs = oldTable.t_ms(rows);
    if ismember("telemetry_interval_ms", string(oldTable.Properties.VariableNames))
        nominalMs = oldTable.telemetry_interval_ms(rows(1));
        if ~isfinite(nominalMs) || nominalMs <= 0, nominalMs = 100; end
    else
        nominalMs = 100;
    end
    intervals = diff(timeMs);
    valid = intervals > 0 & intervals <= max(2.5 * nominalMs, nominalMs + 1);
    weights = [intervals .* valid; 0];
    oldTable.sample_interval_ms(rows) = [intervals; NaN];
    oldTable.interval_valid(rows) = [valid; false];
    coverageS = sum(weights) / 1000;
    oldTable.time_weighted_coverage_s(rows) = coverageS;
    oldTable.valid_interval_count(rows) = sum(valid);
    oldTable.gap_count(rows) = sum(~valid);

    [lineMae, lineRmse] = weightedErrorStats(oldTable.line_error(rows), weights);
    oldTable.line_error_time_weighted_mae(rows) = lineMae;
    oldTable.line_error_time_weighted_rmse(rows) = lineRmse;
    % Old Flash logs have no mode tags, so a line-PID-only metric cannot be reconstructed.
    wheelNames = ["fl", "rl", "fr", "rr"];
    for k = 1:4
        errorColumn = oldTable.(char(wheelNames(k) + "_error_rpm"));
        err = errorColumn(rows);
        [mae, rmse] = weightedErrorStats(err, weights);
        maeColumnName = char(wheelNames(k) + "_time_weighted_mae_rpm");
        rmseColumnName = char(wheelNames(k) + "_time_weighted_rmse_rpm");
        maeColumn = oldTable.(maeColumnName);
        rmseColumn = oldTable.(rmseColumnName);
        maeColumn(rows) = mae;
        rmseColumn(rows) = rmse;
        oldTable.(maeColumnName) = maeColumn;
        oldTable.(rmseColumnName) = rmseColumn;
    end
end
end

function verifyPng(path)
if ~isfile(path)
    error("PNG export did not create the expected file: %s", path);
end
fileInfo = dir(path);
if isempty(fileInfo) || fileInfo.bytes == 0
    error("PNG export produced an empty file: %s", path);
end
try
    imfinfo(path);
catch exception
    error("PNG validation failed for %s: %s", path, exception.message);
end
end

function deleteIfPresent(path)
if isfile(path)
    delete(path);
end
end
