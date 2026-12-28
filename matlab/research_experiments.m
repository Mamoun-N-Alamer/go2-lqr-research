function research_experiments(which)
%RESEARCH_EXPERIMENTS Reproduce the first four simulation analysis figures.
% From repo root: addpath('matlab'); research_experiments(1:4)
% Inputs: results/robustness_full.csv; results/go2_response/traces/*.csv
% Outputs: results/{delay_sensitivity,recovery_time,time_response,payload_analysis}.{fig,pdf,png}
% MATLAB R2024b; base MATLAB only. No robot communication.
if nargin==0, which=1:4; end
validateattributes(which,{'numeric'},{'vector','integer','>=',1,'<=',4});
root=fileparts(fileparts(mfilename('fullpath')));
out=fullfile(root,'results');
if ~isfolder(out), mkdir(out); end
traceDir=fullfile(out,'go2_response','traces');
blue=[0 0.447 0.741]; orange=[0.85 0.325 0.098];
T=table();
if any(ismember(which,[1 2 4]))
    p=fullfile(out,'robustness_full.csv');
    assert(isfile(p),'Generate results/robustness_full.csv using simulation.lqr_robustness --full --csv first.');
    T=readtable(p,'TextType','string');
    assert(height(T)==90,'Expected 90 rows in the complete benchmark. See experiments/research_handoff.md.');
    assert(height(unique(T(:,{'name','controller'}),'rows'))==90,'Duplicate benchmark cases.');
end
if any(ismember(which,[1 2]))
    S=T(T.payload_kg==0 & T.direction=="left",:);
    pd=sortrows(S(S.controller=="pd+gravity",:),'delay_ms');
    lqr=sortrows(S(S.controller=="lqr",:),'delay_ms');
    assert(height(pd)==5 && height(lqr)==5,'Expected five delays per controller.');
    disp(S(:,{'controller','delay_ms','peak_deg','recovery_s','status'}));
end
if ismember(1,which)
    f=figure('Color','w','Name','Experiment 1','Position',[100 100 1000 620]);
    hold on; grid on;
    ypd=pd.peak_deg; ylqr=lqr.peak_deg;
    ypd(pd.status~="tilt_recovered")=NaN;
    ylqr(lqr.status~="tilt_recovered")=NaN;
    plot(pd.delay_ms,ypd,'-o','Color',blue,'LineWidth',2,'DisplayName','PD + Gravity (recovered)');
    plot(lqr.delay_ms,ylqr,'-s','Color',orange,'LineWidth',2,'DisplayName','LQR (recovered)');
    F=S(S.status=="fall" & isfinite(S.peak_deg),:);
    if ~isempty(F)
        plot(F.delay_ms,F.peak_deg,'rx','MarkerSize',12,'LineWidth',2,'DisplayName','Fall (truncated peak)');
    end
    F=S(S.status~="fall" & S.status~="tilt_recovered" & isfinite(S.peak_deg),:);
    if ~isempty(F)
        plot(F.delay_ms,F.peak_deg,'kx','MarkerSize',10,'DisplayName','Other non-recovery status');
    end
    xlabel('Control delay (ms)'); ylabel('Peak relative tilt (deg)');
    title('Delay sensitivity: unloaded, 60 N lateral push');
    xticks([0 10 16 20 30]); xlim([-1 31]); legend('Location','best');
    save_all(f,out,'delay_sensitivity');
end
if ismember(2,which)
    f=figure('Color','w','Name','Experiment 2','Position',[100 100 1000 620]);
    hold on; grid on;
    ypd=pd.recovery_s; ylqr=lqr.recovery_s;
    ypd(pd.status~="tilt_recovered")=NaN;
    ylqr(lqr.status~="tilt_recovered")=NaN;
    plot(pd.delay_ms,ypd,'-o','Color',blue,'LineWidth',2);
    plot(lqr.delay_ms,ylqr,'-s','Color',orange,'LineWidth',2);
    xlabel('Control delay (ms)'); ylabel('Recovery time (s)');
    title('Relative tilt recovery (successful runs only)');
    xticks([0 10 16 20 30]); xlim([-1 31]);
    legend('PD + Gravity','LQR','Location','best');
    save_all(f,out,'recovery_time');
end
if ismember(3,which)
    [a,b]=load_pair(traceDir,'nominal');
    f=figure('Color','w','Name','Experiment 3','Position',[100 100 1100 800]);
    tl=tiledlayout(f,2,1,'TileSpacing','compact');
    nexttile(tl); hold on; grid on;
    plot(a.time_s,a.relative_roll_deg,'Color',blue,'LineWidth',2);
    plot(b.time_s,b.relative_roll_deg,'Color',orange,'LineWidth',2);
    yline(1,'k--','+1 deg','HandleVisibility','off');
    yline(-1,'k--','-1 deg','HandleVisibility','off');
    xline(0.1,':','Push ends','HandleVisibility','off');
    ylabel('Relative roll (deg)'); title('Roll response');
    legend('PD + Gravity','LQR','Location','best'); xlim([0 1.5]);
    nexttile(tl); hold on; grid on;
    plot(a.time_s,a.relative_pitch_deg,'Color',blue,'LineWidth',2);
    plot(b.time_s,b.relative_pitch_deg,'Color',orange,'LineWidth',2);
    yline(0,'k:','HandleVisibility','off');
    xline(0.1,':','Push ends','HandleVisibility','off');
    ylabel('Relative pitch (deg)'); xlabel('Time from push onset (s)');
    title('Pitch response'); legend('PD + Gravity','LQR','Location','best'); xlim([0 1.5]);
    title(tl,'Unloaded Go2 | 60 N lateral pulse | 10 ms delay');
    save_all(f,out,'time_response');
end
if ismember(4,which)
    S=T(T.direction=="left" & T.delay_ms==10,:);
    labels={'Unloaded','Centered 5 kg','Rear 5 kg'};
    ctrl=["pd+gravity","lqr"];
    configs={S.payload_kg==0; S.payload_kg==5 & abs(S.payload_x_m)<1e-6; S.payload_kg==5 & S.payload_x_m< -1e-6};
    H=nan(3,2); P=nan(3,2);
    for i=1:3
        for j=1:2
            r=S(configs{i} & S.controller==ctrl(j),:);
            assert(height(r)==1,'Expected one trial for each payload/controller.');
            if r.status=="tilt_recovered"
                H(i,j)=r.final_height_error_mm;
                P(i,j)=r.final_pitch_deg;
            end
        end
    end
    disp(S(:,{'controller','payload_kg','payload_x_m','final_height_error_mm','final_pitch_deg','status'}));
    [a,b]=load_pair(traceDir,'center_payload');
    f=figure('Color','w','Name','Experiment 4','Position',[100 100 1200 850]);
    tl=tiledlayout(f,2,2,'TileSpacing','compact');
    nexttile(tl); h=bar(H,'grouped'); h(1).FaceColor=blue; h(2).FaceColor=orange;
    grid on; xticks(1:3); xticklabels(labels); ylabel('Final height error (mm)');
    title('Body height tracking'); legend('PD + Gravity','LQR','Location','best');
    yline(0,'k--','HandleVisibility','off');
    nexttile(tl); h=bar(P,'grouped'); h(1).FaceColor=blue; h(2).FaceColor=orange;
    grid on; xticks(1:3); xticklabels(labels); ylabel('Final pitch error (deg)');
    title('Pitch tracking'); legend('PD + Gravity','LQR','Location','best');
    yline(0,'k--','HandleVisibility','off');
    nexttile(tl,[1 2]); hold on; grid on;
    plot(a.time_s,a.height_error_mm,'Color',blue,'LineWidth',2);
    plot(b.time_s,b.height_error_mm,'Color',orange,'LineWidth',2);
    yline(0,'k--','Reference height','HandleVisibility','off');
    xline(0,':','Push starts','HandleVisibility','off');
    xlabel('Time from push onset (s)'); ylabel('Height error (mm)');
    title('Centered 5 kg payload'); legend('PD + Gravity','LQR','Location','best');
    xlim([-2 4]);
    title(tl,'Unknown payload analysis | 10 ms delay | lateral pulse');
    save_all(f,out,'payload_analysis');
end
fprintf('Requested research figures saved in %s\n',out);
end

function [a,b]=load_pair(traceDir,name)
aPath=fullfile(traceDir,[name '_pd.csv']); bPath=fullfile(traceDir,[name '_lqr.csv']);
assert(isfile(aPath)&&isfile(bPath),'Generate traces via python3 -m simulation.export_response --output results/go2_response/traces');
a=readtable(aPath); b=readtable(bPath);
end

function save_all(f,out,name)
% Hide optional axes toolbars before export (R2024b).
axesList=findall(f,'Type','axes');
for k=1:numel(axesList)
    if ~isempty(axesList(k).Toolbar), axesList(k).Toolbar.Visible='off'; end
end
drawnow;
exportgraphics(f,fullfile(out,[name '.pdf']),'ContentType','vector');
exportgraphics(f,fullfile(out,[name '.png']),'Resolution',300);
savefig(f,fullfile(out,[name '.fig']));
end
