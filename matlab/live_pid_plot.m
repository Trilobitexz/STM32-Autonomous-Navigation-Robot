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
columnNames = ["t_ms", "dist_cm", "track_bits", "line_error", "turn_rpm", ...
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
    if numel(values) ~= numel(columnNames) || any(~isfinite(values))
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
wheelNames = ["fl", "rl", "fr", "rr"];
targetColumns = [6, 8, 10, 12];
actualColumns = [7, 9, 11, 13];
for k = 1:4
    telemetry.(wheelNames(k) + "_error_rpm") = ...
        data(:, targetColumns(k)) - data(:, actualColumns(k));
end
assignin('base', 'pidTelemetry', telemetry);
disp("Telemetry is available in the MATLAB workspace as pidTelemetry.");

wheelSummary = summarizeRun(data, expectedRows);
assignin('base', 'pidRunSummary', wheelSummary.table);
printRunSummary(wheelSummary, config);

timestamp = char(datetime("now", "Format", "yyyyMMdd_HHmmss_SSS"));
exportedAt = char(datetime("now", "Format", "yyyy-MM-dd HH:mm:ss.SSS"));
runId = makeRunId(data, config.values);
runTable = makeHistoryTable(data, columnNames, config, runId, exportedAt, wheelSummary);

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
plot(axError, timeSeconds, data(:, 4), "Color", [0.00 0.45 0.70], "LineWidth", 1.7);
yline(axError, 0, "--", "Color", zeroColor, "LineWidth", 1.0);
grid(axError, "on");
set(axError, "Color", "w", "XColor", textColor, "YColor", textColor, ...
    "GridColor", gridColor, "GridAlpha", 0.75, "FontSize", 10, ...
    "LineWidth", 0.8, "TickDir", "out");
xlim(axError, [0 timeMax]);
ylabel(axError, "Line error (sensor units)");
title(axError, "Line Tracking Error", "Color", textColor);

axTurn = nexttile(layoutLine);
plot(axTurn, timeSeconds, data(:, 5), "Color", [0.85 0.33 0.10], "LineWidth", 1.7);
yline(axTurn, 0, "--", "Color", zeroColor, "LineWidth", 1.0);
grid(axTurn, "on");
set(axTurn, "Color", "w", "XColor", textColor, "YColor", textColor, ...
    "GridColor", gridColor, "GridAlpha", 0.75, "FontSize", 10, ...
    "LineWidth", 0.8, "TickDir", "out");
xlim(axTurn, [0 timeMax]);
xlabel(axTurn, "Time (s)");
ylabel(axTurn, "Turn command (RPM)");
title(axTurn, "Outer-loop PID Output", "Color", textColor);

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
    errorRpm = target - measured;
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
    title(ax, sprintf("%s | MAE %.2f, RMSE %.2f RPM", ...
        upper(wheelNames(k)), mean(abs(errorRpm)), sqrt(mean(errorRpm .^ 2))), ...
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

function config = parseFlashConfig(configLine)
config.known = false;
config.source = "legacy_unknown";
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
if any(~isfinite(values)) || values(1) ~= 2
    error("Unsupported or invalid STM32 PID configuration line: %s", configLine);
end
config.known = true;
config.source = "flash_v2";
config.values = values(:);
end

function summary = summarizeRun(data, sampleCount)
wheelNames = ["fl", "rl", "fr", "rr"];
targetColumns = [6, 8, 10, 12];
actualColumns = [7, 9, 11, 13];
summary.lineMean = mean(data(:, 4));
summary.lineMae = mean(abs(data(:, 4)));
summary.lineRmse = sqrt(mean(data(:, 4) .^ 2));
summary.sampleCount = sampleCount;
summary.durationS = (max(data(:, 1)) - min(data(:, 1))) / 1000;
summary.wheels = struct();
summaryValues = {summary.lineMean, summary.lineMae, summary.lineRmse, ...
    summary.sampleCount, summary.durationS};
summaryNames = {"line_error_mean", "line_error_mae", "line_error_rmse", ...
    "sample_count", "duration_s"};

for k = 1:4
    target = data(:, targetColumns(k));
    actual = data(:, actualColumns(k));
    err = target - actual;
    name = char(wheelNames(k));
    item.meanTarget = mean(target);
    item.meanActual = mean(actual);
    item.meanError = mean(err);
    item.mae = mean(abs(err));
    item.rmse = sqrt(mean(err .^ 2));
    item.maxAbsError = max(abs(err));
    summary.wheels.(name) = item;
    values = [item.meanTarget, item.meanActual, item.meanError, ...
        item.mae, item.rmse, item.maxAbsError];
    labels = [wheelNames(k) + "_mean_target_rpm", wheelNames(k) + "_mean_actual_rpm", ...
        wheelNames(k) + "_mean_error_rpm", wheelNames(k) + "_mae_rpm", ...
        wheelNames(k) + "_rmse_rpm", wheelNames(k) + "_max_abs_error_rpm"];
    summaryValues = [summaryValues, num2cell(values)]; %#ok<AGROW>
    summaryNames = [summaryNames, cellstr(labels)]; %#ok<AGROW>
end
summary.table = cell2table(summaryValues, "VariableNames", summaryNames);
end

function printRunSummary(summary, config)
fprintf("\nRun summary (%s; %d samples; %.2f s):\n", ...
    config.source, summary.sampleCount, summary.durationS);
fprintf("Line error: mean %.3f, MAE %.3f, RMSE %.3f sensor units\n", ...
    summary.lineMean, summary.lineMae, summary.lineRmse);
fprintf("Wheel   mean target   mean actual   mean error     MAE    RMSE   max |error|\n");
names = ["fl", "rl", "fr", "rr"];
for k = 1:4
    item = summary.wheels.(char(names(k)));
    fprintf("%-5s %11.2f %13.2f %12.2f %8.2f %7.2f %12.2f\n", ...
        upper(names(k)), item.meanTarget, item.meanActual, item.meanError, ...
        item.mae, item.rmse, item.maxAbsError);
end
if config.known
    fprintf("Line PID Kp/Ki/Kd: %.6g / %.6g / %.6g\n", ...
        config.values(4), config.values(5), config.values(6));
end
end

function runTable = makeHistoryTable(data, columnNames, config, runId, exportedAt, summary)
rowCount = size(data, 1);
runTable = table(repmat(string(runId), rowCount, 1), ...
    repmat(string(exportedAt), rowCount, 1), ...
    repmat(config.source, rowCount, 1), ...
    (1:rowCount).', ...
    'VariableNames', {"run_id", "exported_at", "config_source", "sample_index"});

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
wheelNames = ["fl", "rl", "fr", "rr"];
targetColumns = [6, 8, 10, 12];
actualColumns = [7, 9, 11, 13];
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
        error("Existing history CSV has a different header; it was left unchanged: %s", csvPath);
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
