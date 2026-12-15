function live_pid_plot()
% Download one STM32 Flash run, plot it, append it to pid_history.csv, then ACK.

portName = "COM3";
baudRate = 115200;
outputDir = 'C:\我的\大學\大三上\自主專題\PID測試資料';
if ~isfolder(outputDir)
    [created, message] = mkdir(outputDir);
    if ~created
        error("Could not create output folder: %s", message);
    end
end
checkFolderWritable(outputDir);

csvPath = fullfile(outputDir, "pid_history.csv");
columnNames = ["t_ms", "dist_cm", "track_bits", "control_mode", ...
    "line_error", "line_pid_output", "turn_command_rpm", ...
    "fl_target_rpm", "fl_rpm", "rl_target_rpm", "rl_rpm", ...
    "fr_target_rpm", "fr_rpm", "rr_target_rpm", "rr_rpm"];

device = serialport(portName, baudRate, "Timeout", 10);
configureTerminator(device, "CR/LF");
flush(device);
writeline(device, "DUMP");
disp("Requesting the saved run from STM32...");

configLine = "";
response = strip(readline(device));
while ~startsWith(response, "#DUMP_BEGIN,")
    if startsWith(response, "#CONFIG,")
        configLine = response;
    elseif startsWith(response, "#DUMP_ERROR,")
        error("STM32 could not provide the log: %s", response);
    end
    response = strip(readline(device));
end
config = parseFlashConfig(configLine);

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
    if numel(values) ~= numel(columnNames) || any(~isfinite(values)) || ...
            values(4) ~= floor(values(4)) || values(4) < 0 || values(4) > 8
        error("Invalid telemetry row %d: %s", row, raw);
    end
    data(row, :) = values;
end

endMarker = strip(readline(device));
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
assignin('base', 'pidTelemetry', telemetry);
disp("Telemetry is available in the MATLAB workspace as pidTelemetry.");

wheelSummary = summarizeRun(data, expectedRows, config);
assignin('base', 'pidRunSummary', wheelSummary.table);
printRunSummary(wheelSummary, config);

timestamp = char(datetime("now", "Format", "yyyyMMdd_HHmmss_SSS"));
exportedAt = char(datetime("now", "Format", "yyyy-MM-dd HH:mm:ss.SSS"));
runId = makeRunId(data, config.values);
experimentId = string(input("Experiment ID (e.g. SPD150_LINE_A_R1; Enter for automatic): ", "s"));
experimentId = strtrim(experimentId);
if strlength(experimentId) == 0
    experimentId = "EXP_" + string(timestamp);
else
    experimentId = regexprep(experimentId, "[^A-Za-z0-9_-]", "_");
end
routeId = strtrim(string(input("Route ID/name (Enter if unknown): ", "s")));
if strlength(routeId) == 0, routeId = "unspecified"; end
batteryVoltageV = promptOptionalNumber("Battery voltage before this run (V; blank if not measured): ");
payloadMassG = promptOptionalNumber("Robot payload mass (g; blank if unknown): ");
runTable = makeHistoryTable(data, columnNames, config, runId, experimentId, ...
    routeId, batteryVoltageV, payloadMassG, exportedAt, wheelSummary);

timeSeconds = data(:, 1) / 1000;
timeMax = max(timeSeconds);
if timeMax <= 0
    timeMax = 1;
end
textColor = [0.16 0.20 0.27];
gridColor = [0.82 0.86 0.90];
zeroColor = [0.48 0.53 0.59];
if config.known
    configTitle = sprintf("Line PID: Kp %.3g, Ki %.3g, Kd %.3g", ...
        config.values(4), config.values(5), config.values(6));
else
    configTitle = "Legacy Flash log: PID settings unknown";
end

figureLine = figure("Name", "Line Following", "Color", "w", ...
    "Position", [100 100 1000 820]);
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
    "Position", [100 100 1100 850]);
layoutWheels = tiledlayout(figureWheels, 2, 2, "TileSpacing", "compact");
if config.known
    wheelTitle = sprintf("Four-wheel Speed Tracking | Base %.1f RPM", config.values(3));
else
    wheelTitle = "Four-wheel Speed Tracking | Base RPM unknown";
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

linePng = fullfile(outputDir, ['pid_line_' timestamp '.png']);
wheelPng = fullfile(outputDir, ['pid_wheel_speed_' timestamp '.png']);
drawnow;
print(figureLine, linePng, '-dpng', '-r300');
print(figureWheels, wheelPng, '-dpng', '-r300');
verifyPng(linePng);
verifyPng(wheelPng);

% Archive the run before ACK so a failed CSV write leaves Flash data available.
appendHistoryCsv(csvPath, runTable, runId);
writeline(device, "ACK");
ack = strip(readline(device));
if ack ~= "#ACK_OK"
    error("STM32 did not confirm log release: %s", ack);
end
clear device;

fprintf("Saved 300 DPI PNGs:\n%s\n%s\n", linePng, wheelPng);
fprintf("Appended run %s to:\n%s\n", runId, csvPath);
disp("STM32 log acknowledged after PNG and CSV export.");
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

function value = promptOptionalNumber(promptText)
raw = strtrim(input(promptText, "s"));
if strlength(string(raw)) == 0
    value = NaN;
    return;
end
value = str2double(raw);
if ~isfinite(value) || value < 0
    error("Expected a nonnegative numeric value or a blank response.");
end
end

function config = parseFlashConfig(configLine)
config.known = false;
config.source = "legacy_unknown";
config.version = 0;
config.values = nan(27, 1);
config.values(1) = 0;
if strlength(configLine) == 0
    return;
end

tokens = split(configLine, ",");
if numel(tokens) == 3 && tokens(2) == "UNKNOWN"
    config.values(1) = str2double(tokens(3));
    return;
end
if numel(tokens) ~= 28 || tokens(1) ~= "#CONFIG"
    error("Malformed STM32 PID configuration line: %s", configLine);
end
values = str2double(tokens(2:end));
if any(~isfinite(values)) || ~ismember(values(1), [2 3])
    error("Unsupported or invalid STM32 PID configuration line: %s", configLine);
end
config.known = true;
config.version = values(1);
config.source = "flash_v" + string(values(1));
config.values = values(:);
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
summaryNames = {"line_error_sample_mean", "line_error_sample_mae", ...
    "line_error_sample_rmse", "line_error_time_weighted_mae", ...
    "line_error_time_weighted_rmse", "line_pid_time_weighted_mae", ...
    "line_pid_time_weighted_rmse", "line_pid_coverage_s", "sample_count", ...
    "duration_s", "time_weighted_coverage_s", "valid_interval_count", "gap_count"};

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
    summaryNames = [summaryNames, cellstr(labels)]; %#ok<AGROW>
end
summary.table = cell2table(summaryValues, "VariableNames", summaryNames);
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
end
end

function runTable = makeHistoryTable(data, columnNames, config, runId, experimentId, ...
    routeId, batteryVoltageV, payloadMassG, exportedAt, summary)
rowCount = size(data, 1);
runTable = table(repmat(string(runId), rowCount, 1), ...
    repmat(string(experimentId), rowCount, 1), ...
    repmat(string(routeId), rowCount, 1), ...
    repmat(batteryVoltageV, rowCount, 1), ...
    repmat(payloadMassG, rowCount, 1), ...
    repmat(string(exportedAt), rowCount, 1), ...
    repmat(config.source, rowCount, 1), ...
    (1:rowCount).', ...
    'VariableNames', {"run_id", "experiment_id", "route_id", "battery_voltage_v", ...
    "payload_mass_g", "exported_at", "config_source", "sample_index"});

configNames = {"flash_version", "run_started_tick", "base_rpm", ...
    "line_kp", "line_ki", "line_kd", "line_integral_limit", "line_output_limit", ...
    "fl_kp", "fl_ki", "fl_kd", "rl_kp", "rl_ki", "rl_kd", ...
    "fr_kp", "fr_ki", "fr_kd", "rr_kp", "rr_ki", "rr_kd", ...
    "wheel_integral_limit", "wheel_output_limit", "wheel_rpm_filter_tau_s", ...
    "encoder_ppr", "test_duration_ms", "telemetry_interval_ms", "pid_update_interval_ms"};
configTable = array2table(repmat(config.values(:).', rowCount, 1), ...
    "VariableNames", configNames);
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
runTable = [runTable, configTable, telemetry, summaryTable];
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
blockPath = [tempname(fileparts(csvPath)) '.csv'];
blockCleanup = onCleanup(@() deleteIfPresent(blockPath)); %#ok<NASGU>
writetable(runTable, blockPath);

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

    blockId = fopen(blockPath, 'r');
    if blockId < 0
        error("Could not reopen temporary CSV block: %s", blockPath);
    end
    blockHeader = string(fgetl(blockId));
    blockRows = fread(blockId, Inf, '*char').';
    fclose(blockId);
    if blockHeader ~= expectedHeader
        error("Temporary CSV header validation failed.");
    end

    fileId = fopen(csvPath, 'a');
    if fileId < 0
        error("Could not append to history CSV: %s", csvPath);
    end
    fprintf(fileId, '%s', blockRows);
    [writeError, writeErrorNumber] = ferror(fileId);
    closeStatus = fclose(fileId);
    if ~isempty(writeError) || writeErrorNumber ~= 0 || closeStatus ~= 0
        error("History CSV append failed; STM32 Flash data was retained: %s", csvPath);
    end
else
    [moved, message] = movefile(blockPath, csvPath);
    if ~moved
        error("Could not create history CSV: %s", message);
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
    oldNames = string(oldTable.Properties.VariableNames);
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
backupPath = [csvPath '.pre_schema_upgrade_' char(datetime("now", ...
    "Format", "yyyyMMdd_HHmmss_SSS")) '.csv'];
[copied, copyMessage] = copyfile(csvPath, backupPath);
if ~copied
    error("Could not back up the old history CSV; it was left unchanged: %s", copyMessage);
end

tempPath = [tempname(fileparts(csvPath)) '.csv'];
cleanup = onCleanup(@() deleteIfPresent(tempPath)); %#ok<NASGU>
writetable(oldTable, tempPath);
upgraded = readtable(tempPath, "TextType", "string");
if height(upgraded) ~= rowCount || ...
        string(strjoin(string(upgraded.Properties.VariableNames), ",")) ~= ...
        string(strjoin(expectedNames, ","))
    error("History CSV schema verification failed; original and backup were preserved.");
end
[moved, moveMessage] = movefile(tempPath, csvPath, "f");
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
