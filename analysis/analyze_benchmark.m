%% analyze_benchmark.m - error metrics and three-panel figure from a bench log (bench.txt)
clear; clc; close all;

filename = fullfile(fileparts(mfilename('fullpath')), '..', 'data', 'bench_run1.csv');

if ~isfile(filename)
    error('File "%s" not found in current folder: %s', filename, pwd);
end

% 1. Read file and strip '#' comment lines and blank lines
rawLines = readlines(filename);
cleanLines = strings(0, 1);
for i = 1:numel(rawLines)
    line = strtrim(rawLines(i));
    if line == "" || startsWith(line, "#")
        continue;
    end
    cleanLines(end+1, 1) = line; %#ok<AGROW>
end

if isempty(cleanLines)
    error('No numeric data rows found in "%s".', filename);
end

% Prepend header only if the first non-comment row starts with a number
expectedCols = ["t_ms","ctrl","sp_cm","raw_cm","pos_cm","vel_cms", ...
                "ff_deg","p_deg","i_deg","d_deg","out_deg","pitch_deg","mode"];
firstParts = split(cleanLines(1), ",");
if ~isnan(str2double(firstParts(1)))
    nCols = numel(firstParts);
    headerLine = strjoin(expectedCols(1:min(nCols, numel(expectedCols))), ",");
    cleanLines = [headerLine; cleanLines];
end

tmpCsv = tempname + ".csv";
writelines(cleanLines, tmpCsv);
opts = detectImportOptions(tmpCsv, 'TextType', 'string');
if ismember('ctrl', opts.VariableNames)
    opts = setvartype(opts, 'ctrl', 'string');
end
T = readtable(tmpCsv, opts);
delete(tmpCsv);

% Ensure all data columns except 'ctrl' are numeric
for k = 1:numel(T.Properties.VariableNames)
    colName = T.Properties.VariableNames{k};
    if strcmp(colName, "ctrl"), continue; end
    if ~isnumeric(T.(colName))
        T.(colName) = str2double(T.(colName));
    end
end

% 2. Compute time vector & performance metrics
t     = (T.t_ms - T.t_ms(1)) / 1000.0;
err   = T.sp_cm - T.pos_cm;
valid = ~isnan(T.pos_cm) & ~isnan(T.sp_cm) & (T.pos_cm > 0);

maeCm  = mean(abs(err(valid)), 'omitnan');
rmseCm = sqrt(mean(err(valid).^2, 'omitnan'));
maxErr = max(abs(err(valid)), [], 'omitnan');
chat   = mean(abs(diff(T.out_deg)), 'omitnan');

ctrlLabel = "UNKNOWN";
if ismember('ctrl', T.Properties.VariableNames) && ~isempty(T.ctrl)
    uCtrl = unique(strtrim(T.ctrl));
    uCtrl = uCtrl(uCtrl ~= "" & ~ismissing(uCtrl));
    if ~isempty(uCtrl)
        ctrlLabel = strjoin(uCtrl, "+");
    end
end

fprintf('Controller : %s\n', ctrlLabel);
fprintf('Duration   : %.2f s (%d samples)\n', t(end), height(T));
fprintf('MAE        : %.2f cm\n', maeCm);
fprintf('RMSE       : %.2f cm\n', rmseCm);
fprintf('Max |Err|  : %.2f cm\n', maxErr);
fprintf('Chatter    : %.3f deg/sample\n', chat);

% Auto-detect the largest setpoint step
dsp = diff(T.sp_cm);
[maxJump, jumpIdx] = max(abs(dsp));
if ~isempty(jumpIdx) && maxJump > 3.0
    tStep0   = t(jumpIdx + 1);
    stepMask = (t >= tStep0) & (t <= tStep0 + 6.0) & valid;
    if nnz(stepMask) >= 5
        ts     = t(stepMask) - tStep0;
        ys     = T.pos_cm(stepMask);
        y0     = T.pos_cm(jumpIdx);
        yFinal = T.sp_cm(jumpIdx + 1);
        span   = yFinal - y0;
        if abs(span) > 1.0
            yNorm = (ys - y0) / span;
            i10   = find(yNorm >= 0.10, 1, 'first');
            i90   = find(yNorm >= 0.90, 1, 'first');
            t10   = NaN; if ~isempty(i10), t10 = ts(i10); end
            t90   = NaN; if ~isempty(i90), t90 = ts(i90); end
            riseS = t90 - t10;
            peakV = max(sign(span) * (ys - yFinal));
            overP = max(0.0, peakV / abs(span) * 100.0);
            ssMsk = ts >= max(0, ts(end) - 1.5);
            ssErr = mean(abs(ys(ssMsk) - yFinal), 'omitnan');
            fprintf('Step (@%.1fs): Rise=%.2fs | Overshoot=%.1f%% | SS Err=%.2f cm\n', ...
                tStep0, riseS, overP, ssErr);
        end
    end
end

% 3. Okabe-Ito colorblind-safe palette
cBlue   = [  0, 114, 178] / 255; % #0072B2 — Filtered Pos / FF term
cVerm   = [213,  94,   0] / 255; % #D55E00 — Setpoint / P term
cGreen  = [  0, 158, 115] / 255; % #009E73 — Measured IMU Pitch / I term
cPurple = [204, 121, 167] / 255; % #CC79A7 — D term
cDark   = [ 30,  41,  59] / 255; % #1E293B — Commanded angle
cGrey   = [160, 168, 178] / 255; % #A0A8B2 — Raw ToF dots

% 4. Create figure
figW = 16.0;
figH = 15.5;
fig = figure('Units', 'centimeters', 'Position', [2, 2, figW, figH], ...
             'Color', 'w', 'PaperUnits', 'centimeters', ...
             'PaperSize', [figW, figH], 'PaperPosition', [0, 0, figW, figH]);

if isprop(fig, 'Theme')
    fig.Theme = 'light';
end

tl = tiledlayout(fig, 3, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

% --- Panel (a): Ball Position Tracking ---
ax1 = nexttile(tl);
hold(ax1, 'on');
if ismember('raw_cm', T.Properties.VariableNames)
    rawPlot = T.raw_cm;
    rawPlot(rawPlot <= 0) = NaN;
    plot(ax1, t, rawPlot, '.', 'Color', cGrey, 'MarkerSize', 4.0, 'DisplayName', 'Raw ToF');
end
plot(ax1, t, T.pos_cm, '-',  'Color', cBlue, 'LineWidth', 1.5, 'DisplayName', 'Filtered $\hat{x}$');
plot(ax1, t, T.sp_cm,  '--', 'Color', cVerm, 'LineWidth', 1.3, 'DisplayName', 'Setpoint $x_{\mathrm{sp}}$');
ylim(ax1, [10, 44]);
ylabel(ax1, 'Position $x$ (cm)', 'Interpreter', 'latex');
text(ax1, 0.012, 0.88, '\textbf{(a)}', 'Units', 'normalized', ...
     'Interpreter', 'latex', 'FontSize', 9.5, 'Color', 'k');

% --- Panel (b): Commanded vs. Measured Beam Tilt ---
ax2 = nexttile(tl);
hold(ax2, 'on');
yline(ax2, 0, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.7, 'HandleVisibility', 'off');
plot(ax2, t, T.out_deg, '--', 'Color', cDark, 'LineWidth', 1.2, 'DisplayName', 'Command $\theta_{\mathrm{cmd}}$');
if ismember('pitch_deg', T.Properties.VariableNames)
    plot(ax2, t, T.pitch_deg, '-', 'Color', cGreen, 'LineWidth', 1.4, 'DisplayName', 'IMU Pitch $\theta_{\mathrm{IMU}}$');
end
ylabel(ax2, 'Angle $\theta$ ($^\circ$)', 'Interpreter', 'latex');
text(ax2, 0.012, 0.88, '\textbf{(b)}', 'Units', 'normalized', ...
     'Interpreter', 'latex', 'FontSize', 9.5, 'Color', 'k');

% --- Panel (c): Active Controller Terms ---
ax3 = nexttile(tl);
hold(ax3, 'on');
yline(ax3, 0, ':', 'Color', [0.45 0.45 0.45], 'LineWidth', 0.7, 'HandleVisibility', 'off');
if ismember('ff_deg', T.Properties.VariableNames) && max(abs(T.ff_deg), [], 'omitnan') > 1e-4
    plot(ax3, t, T.ff_deg, '-', 'Color', cBlue, 'LineWidth', 1.5, 'DisplayName', 'FF');
end
if ismember('p_deg', T.Properties.VariableNames)
    plot(ax3, t, T.p_deg, '-', 'Color', cVerm, 'LineWidth', 1.2, 'DisplayName', 'P');
end
if ismember('i_deg', T.Properties.VariableNames) && max(abs(T.i_deg), [], 'omitnan') > 1e-4
    plot(ax3, t, T.i_deg, '--', 'Color', cGreen, 'LineWidth', 1.3, 'DisplayName', 'I');
end
if ismember('d_deg', T.Properties.VariableNames)
    plot(ax3, t, T.d_deg, '-', 'Color', cPurple, 'LineWidth', 1.1, 'DisplayName', 'D');
end
xlabel(ax3, 'Time $t$ (s)', 'Interpreter', 'latex');
ylabel(ax3, 'Control Term ($^\circ$)', 'Interpreter', 'latex');
text(ax3, 0.012, 0.88, '\textbf{(c)}', 'Units', 'normalized', ...
     'Interpreter', 'latex', 'FontSize', 9.5, 'Color', 'k');

% 5. Apply uniform styling across all panels
axesList = [ax1, ax2, ax3];
linkaxes(axesList, 'x');
xlim(ax1, [0, t(end)]);

for ax = axesList
    set(ax, ...
        'Color', 'w', ...
        'XColor', 'k', 'YColor', 'k', ...
        'FontSize', 9.5, ...
        'LineWidth', 0.75, ...
        'Box', 'on', ...
        'TickDir', 'out', ...
        'TickLabelInterpreter', 'latex', ...
        'XGrid', 'on', 'YGrid', 'on', ...
        'GridColor', [0.15 0.15 0.15], ...
        'GridAlpha', 0.16, ...
        'Layer', 'top');
    lgd = legend(ax, 'Orientation', 'horizontal', 'Location', 'northeast', ...
                 'Interpreter', 'latex', 'FontSize', 8.0, 'Box', 'on', ...
                 'Color', 'w', 'EdgeColor', [0.8 0.8 0.8], 'TextColor', 'k');
    lgd.ItemTokenSize = [16, 10];
end

xticklabels(ax1, {});
xticklabels(ax2, {});

% 6. Export vector PDF + 600 DPI PNG
exportgraphics(fig, 'bench_matlab.pdf', 'ContentType', 'vector', 'BackgroundColor', 'white');
exportgraphics(fig, 'bench_matlab.png', 'Resolution', 600, 'BackgroundColor', 'white');
fprintf('Exported: bench_matlab.pdf (vector) and bench_matlab.png (600 DPI)\n');

%[appendix]{"version":"1.0"}
%---
%[metadata:view]
%   data: {"layout":"onright"}
%---
