# ThingSpeak chart (MATLAB)

Plots temperature/humidity/relay state (fields 1-5) and absolute humidity (fields 6-8) from the ThingSpeak channel. Run as a ThingSpeak MATLAB Analysis or locally in MATLAB.

- field1/2 = outside temp/RH, field3/4 = inside temp/RH, field5 = relay state
- field6 = inside AH (g/m³), field7 = outside AH (g/m³), field8 = AH diff (inside − outside), the value driving the relay ON/OFF thresholds

```matlab
channelID = 3418182;
readKey   = 'VYBUS4IIDBI8MIBI';

[data, time] = thingSpeakRead(channelID, 'Fields', [1,2,3,4,5,6,7,8], ...
    'NumMinutes', 1440, 'ReadKey', readKey);

% Convert UTC to local time with automatic DST
time = datetime(time, 'TimeZone', 'UTC');
time.TimeZone = 'Europe/Vilnius';

tOut = data(:,3);  hOut = data(:,4);
tIn  = data(:,1);  hIn  = data(:,2);
relay = data(:,5);

ahIn   = data(:,6);   % inside absolute humidity (g/m^3)
ahOut  = data(:,7);   % outside absolute humidity (g/m^3)
ahDiff = data(:,8);   % inside - outside — the value the relay logic acts on

fig = figure('WindowStyle', 'normal');
set(fig, 'units', 'normalized', 'outerposition', [0 0 1 1]);
tl = tiledlayout(fig, 2, 1, 'TileSpacing', 'compact', 'Padding', 'compact');

ax1 = nexttile(tl);
yyaxis(ax1, 'left')
plot(ax1, time, tOut, 'b-o', time, tIn, 'r-o', 'LineWidth', 1.5)
ylabel(ax1, 'Temperature (°C)')

yyaxis(ax1, 'right')
plot(ax1, time, hOut, 'b--', time, hIn, 'r--', 'LineWidth', 1.5)
hold(ax1, 'on')
area(ax1, time, relay * 100, 'FaceAlpha', 0.1, 'FaceColor', 'green', 'EdgeColor', 'none')
hold(ax1, 'off')
ylabel(ax1, 'Humidity (%) / Relay')

legend(ax1, 'Temp Outside','Temp Inside','Hum Outside','Hum Inside','Ventilation ON')
title(ax1, 'Inside vs Outside — Temperature & Humidity')
grid(ax1, 'on')

ax2 = nexttile(tl);
plot(ax2, time, ahOut, 'b-', time, ahIn, 'r-', time, ahDiff, 'k-', 'LineWidth', 1.5)
hold(ax2, 'on')
yline(ax2, 1.5, 'g--', 'ON threshold')
yline(ax2, 0.5, 'm--', 'OFF threshold')
yl = ylim(ax2);
area(ax2, time, relay * yl(2), 'FaceAlpha', 0.1, 'FaceColor', 'green', 'EdgeColor', 'none')
ylim(ax2, yl)
hold(ax2, 'off')
ylabel(ax2, 'Absolute Humidity (g/m^3)')
legend(ax2, 'AH Outside','AH Inside','AH Diff (In-Out)','Ventilation ON','Location','best')
title(ax2, 'Absolute Humidity — drives ventilation relay')
grid(ax2, 'on')

linkaxes([ax1 ax2], 'x')
```

**Note:** `tOut`/`hOut` read from fields 3/4 and `tIn`/`hIn` from fields 1/2 — this is the reverse of the firmware's actual field mapping (field1/2 = outside, field3/4 = inside per `postToThingSpeak()` in `src/main.cpp`). Kept as-is to match the existing script; swap if this was unintentional.
