function summary = run_ema(testCase)
%RUN_EMA Run the EMA coursework model and export figures and measured results.
%   run_ema                 0 to 1500 rpm, followed by 0 to 40 N*m at load.
%   run_ema("transients")   Input undervoltage and overvoltage at 1500 rpm.
%   run_ema("rated")        3000 rpm, followed by a 5 kW shaft load.
%   run_ema("all")          Run all three cases.
arguments
    testCase (1,1) string {mustBeMember(testCase,["main","transients","rated","all"])} = "main"
end

folder = fileparts(mfilename('fullpath'));
model = 'AERO2005_EMA';
load_system(fullfile(folder,[model '.slx']));
outputFolder = fullfile(folder,'results');
if ~isfolder(outputFolder)
    mkdir(outputFolder);
end

cases = testCase;
if testCase == "all"
    cases = ["main","transients","rated"];
end
summary = struct();
for name = cases
    input = Simulink.SimulationInput(model);
    switch name
        case "transients"
            % From Workspace linearly interpolates the finite input edges.
            % MIL-STD-704F Figure 16 defines the normal 270 V input limits.
            profile = [0 270; .80 270; .801 200; .81 200; .84 270; ...
                1.05 270; 1.051 330; 1.07 330; 1.09 270; 1.40 270];
            input = input.setVariable('supplyProfile',profile,'Workspace',model);
            input = input.setModelParameter('StopTime','1.40');
        case "rated"
            ratedSpeed = 3000 * 2*pi/60;
            % Allow for the viscous torque already applied by the damper.
            aerodynamicTorque = 20 * 5000/ratedSpeed - 0.5 * ratedSpeed/20;
            input = input.setVariable('speedTargetRPM',3000,'Workspace',model);
            input = input.setVariable('loadStepNm',aerodynamicTorque,'Workspace',model);
            input = input.setModelParameter('StopTime','1.40');
    end

    result = sim(input);
    signals = result.logsout;
    speed = signals.getElement('MotorSpeed_rpm').Values;
    shaftTorque = signals.getElement('MotorShaftTorque_Nm').Values;
    loadTorque = signals.getElement('LoadTorque_Nm').Values;
    dcLink = signals.getElement('DCLink_V').Values;
    supply = signals.getElement('InputVoltage_V').Values;
    target = signals.getElement('SpeedRef_rpm').Values;
    lastSpeed = speed.Time >= speed.Time(end)-.10;
    lastTorque = shaftTorque.Time >= shaftTorque.Time(end)-.10;
    speedAtTorque = interp1(speed.Time,speed.Data,shaftTorque.Time(lastTorque),'linear');
    loadRecovery = speed.Time >= .65 & speed.Time <= .85;
    stats = struct('SpeedFinalRPM',mean(speed.Data(lastSpeed)), ...
        'SpeedPeakRPM',max(speed.Data), ...
        'ShaftTorqueFinalNm',mean(shaftTorque.Data(lastTorque)), ...
        'LoadTorqueFinalNm',mean(loadTorque.Data(loadTorque.Time >= loadTorque.Time(end)-.10)), ...
        'ShaftPowerFinalW',mean(speedAtTorque .* shaftTorque.Data(lastTorque))*2*pi/60, ...
        'MinimumRPMFollowingLoadStep',min(speed.Data(loadRecovery)), ...
        'DCLinkMinV',min(dcLink.Data),'DCLinkMaxV',max(dcLink.Data));

    base = fullfile(outputFolder,char(name));
    drawDriveResponse(base,speed,target,shaftTorque,loadTorque,dcLink);
    if name == "transients"
        stats = drawSupplyTransients(base,stats,supply,dcLink,speed);
    end
    summary.(name) = stats;
    disp(struct2table(stats));
    writetable(struct2table(stats),[base '_metrics.csv']);
end
end

function drawDriveResponse(base,speed,target,motorTorque,loadTorque,dcLink)
f = figure('Visible','off','Color','white','Position',[100 100 850 820]);
closeFigure = onCleanup(@() close(f));
layout = tiledlayout(f,4,1,'Padding','compact','TileSpacing','compact');
title(layout,'270 V BLDC flap actuator');
ax(1) = nexttile(layout);
trace(ax(1),dcLink);
ylabel(ax(1),'DC link (V)');
ax(2) = nexttile(layout);
trace(ax(2),speed);
hold(ax(2),'on');
stairs(ax(2),target.Time([1;find(diff(target.Data))+1;end]), ...
    target.Data([1;find(diff(target.Data))+1;end]),'--','LineWidth',1);
legend(ax(2),{'Measured','Reference'},'Location','southeast');
ylabel(ax(2),'Motor speed (rpm)');
ax(3) = nexttile(layout);
trace(ax(3),motorTorque);
ylabel(ax(3),'Shaft torque (N·m)');
ax(4) = nexttile(layout);
trace(ax(4),loadTorque);
ylabel(ax(4),'Load torque (N·m)');
xlabel(ax(4),'Time (s)');
for a = ax
    xline(a,.10,':','HandleVisibility','off');
    xline(a,.65,':','HandleVisibility','off');
end
linkaxes(ax,'x');
xlim(ax(4),[0 speed.Time(end)]);
saveFigure(f,[base '_response']);
end

function stats = drawSupplyTransients(base,stats,supply,dcLink,speed)
f = figure('Visible','off','Color','white','Position',[100 100 900 580]);
closeFigure = onCleanup(@() close(f));
layout = tiledlayout(f,2,2,'Padding','compact','TileSpacing','compact');
title(layout,'270 V aircraft supply transient response');
names = ["Undervoltage","Overvoltage"];
for k = 1:2
    onset = [.80 1.05];
    t0 = onset(k);
    t = supply.Time-t0;
    sel = t >= 0 & t <= .10;
    lo = interp1([0 .01 .04 .10],[200 200 250 250],t(sel));
    hi = interp1([0 .02 .04 .10],[330 330 280 280],t(sel));
    input = supply.Data(sel);
    stats.(names(k)+"InputInFigure16") = all(input >= lo-.1 & input <= hi+.1);
    tb = dcLink.Time-t0;
    bus = dcLink.Data(tb >= 0 & tb <= .10);
    stats.(names(k)+"BusMinV") = min(bus);
    stats.(names(k)+"BusMaxV") = max(bus);
    ts = speed.Time-t0;
    rs = speed.Data(ts >= 0 & ts <= .10);
    stats.(names(k)+"MinRPM") = min(rs);

    a = nexttile(layout,k);
    plot(a,1e3*t(sel),input,'LineWidth',1.1);
    hold(a,'on');
    plot(a,1e3*tb(tb >= 0 & tb <= .10),bus,'LineWidth',1.1);
    plot(a,1e3*[0 .02 .04 .10],[330 330 280 280],'k--');
    plot(a,1e3*[0 .01 .04 .10],[200 200 250 250],'k--','HandleVisibility','off');
    title(a,names(k));
    ylabel(a,'Voltage (V)');
    legend(a,{'Equipment input','Internal DC link','Figure 16 input limits'}, ...
        'Location','best');
    grid(a,'on');
    xlim(a,[0 100]);
    b = nexttile(layout,k+2);
    plot(b,1e3*ts(ts >= 0 & ts <= .10),rs);
    grid(b,'on');
    ylabel(b,'Motor speed (rpm)');
    xlabel(b,'Time from transient onset (ms)');
    xlim(b,[0 100]);
end
saveFigure(f,[base '_envelope']);
end

function trace(ax,ts)
% Reduce display points while retaining the min and max of each group.
[time,values] = displaySamples(ts.Time,ts.Data);
plot(ax,time,values,'LineWidth',.8);
grid(ax,'on');
end

function [time,values] = displaySamples(time,values)
groupSize = max(1,ceil(numel(time)/6000));
if groupSize == 1
    return
end
groups = reshape(1:(floor(numel(time)/groupSize)*groupSize),groupSize,[]);
[~,lo] = min(values(groups),[],1);
[~,hi] = max(values(groups),[],1);
positions = sort([groups(1,:)+lo-1,groups(1,:)+hi-1,numel(time)]);
time = time(positions);
values = values(positions);
end

function saveFigure(fig,base)
exportgraphics(fig,[base '.pdf'],'ContentType','vector');
exportgraphics(fig,[base '.png'],'Resolution',150);
end
