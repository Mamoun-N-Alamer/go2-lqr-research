function plot_kalman_feedback_results(runDir)
% Read validated plot_data tables made by experiments.plot_kalman_feedback.
% From repository root: addpath('matlab'); plot_kalman_feedback_results;
% Or pass the exact prepared output folder.
if nargin == 0
    D = dir(fullfile("results","final_controller_figures_*"));
    D = D([D.isdir]);
    assert(~isempty(D),"Run the Python preparation command first.");
    [~,order] = sort(string({D.name}));
    runDir = fullfile(D(order(end)).folder,D(order(end)).name);
end
runDir = string(runDir);
assert(isfile(fullfile(runDir,"figure_sources.json")),"Missing prepared figure manifest.");
d = fullfile(runDir,"plot_data");
out = fullfile(runDir,"matlab");
assert(~isfolder(out),"MATLAB output already exists. Choose a new prepared run.");
mkdir(out);
colors = [0.149 0.353 0.608; 0.835 0.400 0.141];
modes = ["dlqi_exact","dlqi_estimated"];
labels = ["Exact DLQI","Estimated DLQI"];
styles = ["-","--"];
loadTable = @(name) readtable(fullfile(d,name),"TextType","string","VariableNamingRule","preserve");

% Observer pre-step body-point displacement, not base height.
f = newFigure(); tl = tiledlayout(f,2,1,"TileSpacing","compact","Padding","compact");
cases = ["unloaded_static","rear_5kg_static"];
heads = ["Unloaded, no push","Rear 5 kg, no push"];
for i=1:2
    T=loadTable("observer_"+cases(i)+".csv");
    ax=nexttile(tl); setup(ax);
    plot(ax,T.time_s,T.true_z_mm,"Color",colors(1,:),"LineWidth",1.6,"DisplayName","True");
    plot(ax,T.time_s,T.estimated_z_mm,"--","Color",colors(2,:),"LineWidth",1.6,"DisplayName","Kalman");
    xline(ax,2,":","Settling ends","HandleVisibility","off");
    xlim(ax,[0 14]); xlabel(ax,"Simulation time (s)"); ylabel(ax,"Body-point \Delta z (mm)");
    title(ax,heads(i)); legend(ax,"Location","best");
end
title(tl,"Height estimation | estimated-body DLQI");
saveAll(f,out,"01_height_estimation");

T=loadTable("observer_rear_5kg_static.csv");
f=newFigure(); tl=tiledlayout(f,2,1,"TileSpacing","compact","Padding","compact");
ax=nexttile(tl); setup(ax);
plot(ax,T.time_s,T.measured_pitch_deg,"Color",[.65 .65 .65],"LineWidth",.5,"DisplayName","Raw IMU");
plot(ax,T.time_s,T.true_pitch_deg,"Color",colors(1,:),"LineWidth",1.6,"DisplayName","True");
plot(ax,T.time_s,T.estimated_pitch_deg,"--","Color",colors(2,:),"LineWidth",1.6,"DisplayName","Kalman");
xlim(ax,[0 14]); ylabel(ax,"Pitch (deg)"); xlabel(ax,"Simulation time (s)");
title(ax,"Pitch from nominal level"); legend(ax,"Location","best");
ax=nexttile(tl); setup(ax);
plot(ax,T.time_s,T.measured_pitch_deg-T.true_pitch_deg,"Color",[.65 .65 .65],"LineWidth",.5,"DisplayName","Raw - true");
plot(ax,T.time_s,T.estimated_pitch_deg-T.true_pitch_deg,"Color",colors(2,:),"LineWidth",1.2,"DisplayName","Kalman - true");
xlim(ax,[2 14]); ylabel(ax,"Pitch error (deg)"); xlabel(ax,"Simulation time (s)");
title(ax,"Post-settling estimation residual"); legend(ax,"Location","best");
title(tl,"Pitch estimation | rear 5 kg, no push");
saveAll(f,out,"02_pitch_estimation");

% Response is after mj_step, relative to push onset, never aligned with observer as same sample.
cases=["unloaded_left_30N","center_5kg_left_30N"];
heads=["Unloaded","Centered 5 kg"];
f=newFigure(); tl=tiledlayout(f,2,2,"TileSpacing","compact","Padding","compact");
for i=1:2
    for j=1:2
        ax=nexttile(tl,(i-1)*2+j); setup(ax);
        for m=1:2
            T=loadTable("response_"+cases(j)+"__"+modes(m)+".csv");
            if i==1, y=T.roll_deg; else, y=T.height_error_mm; end
            plot(ax,T.time_s,y,styles(m),"Color",colors(m,:),"LineWidth",1.6,"DisplayName",labels(m));
        end
        xline(ax,0,":","HandleVisibility","off"); xline(ax,.1,":","HandleVisibility","off");
        yline(ax,0,":","HandleVisibility","off");
        if i==1
            xlim(ax,[-.25 1.5]); ylabel(ax,"Roll from level (deg)");
        else
            xlim(ax,[-2 12]); ylabel(ax,"Base-height error (mm)");
        end
        xlabel(ax,"Time from push onset (s)"); title(ax,heads(j));
        if i==1 && j==1, legend(ax,"Location","best"); end
    end
end
title(tl,"Matched DLQI response | 30 N left push, 0 ms delay");
saveAll(f,out,"03_matched_dlqi_response");

S=loadTable("metrics.csv");
f=newFigure(); tl=tiledlayout(f,1,2,"TileSpacing","compact","Padding","compact");
ax=nexttile(tl); setup(ax);
center=["unloaded_static","center_2kg_static","center_5kg_static"];
z=zeros(3,2);
for i=1:3
    R=S(S.("case")==center(i) & S.mode==modes(2),:);
    assert(height(R)==1);
    z(i,:)=[R.observer_post_z_rmse_mm R.late_abs_height_mm];
end
plot(ax,[0 2 5],z(:,1),"-o","Color",colors(1,:),"LineWidth",1.5,"DisplayName","Body-point RMSE (12 s)");
plot(ax,[0 2 5],z(:,2),"-s","Color",colors(2,:),"LineWidth",1.5,"DisplayName","Base-height MAE (last 2 s)");
xticks(ax,[0 2 5]); xlabel(ax,"Centered payload (kg)"); ylabel(ax,"Error (mm)");
title(ax,"Estimated DLQI, no push"); legend(ax,"Location","best");
ax=nexttile(tl); setup(ax);
cases=["center_2kg_static","center_5kg_static","rear_5kg_static","center_5kg_left_30N"];
z=zeros(4,2);
for i=1:4
    for m=1:2
        R=S(S.("case")==cases(i) & S.mode==modes(m),:);
        assert(height(R)==1);
        z(i,m)=R.late_abs_height_mm;
    end
end
b=bar(ax,z,"grouped");
for m=1:2, b(m).FaceColor=colors(m,:); b(m).DisplayName=labels(m); end
xticks(ax,1:4); xticklabels(ax,["Center 2 kg","Center 5 kg","Rear 5 kg","5 kg + push"]);
xtickangle(ax,18); ylabel(ax,"Base-height MAE (mm)"); title(ax,"Final 2 s, matched loads");
legend(ax,"Location","best");
title(tl,"Payload sensitivity | zero command delay");
saveAll(f,out,"04_payload_rmse_tracking");

R=loadTable("progression.csv");
groups=["original","integral","estimated"];
heads=["60 N left, unloaded | 10 ms","Centered 5 kg | no push | 0 ms","Centered 5 kg | no push | 0 ms"];
ys=["Peak relative tilt (deg)","Absolute final height error (mm)","Base-height MAE, last 2 s (mm)"];
use=ismember(groups,R.study);
f=newFigure(); tl=tiledlayout(f,1,nnz(use),"TileSpacing","compact","Padding","compact");
for i=find(use)
    ax=nexttile(tl); setup(ax); Q=R(R.study==groups(i),:);
    b=bar(ax,Q.value,"FaceColor","flat");
    for j=1:height(Q), b.CData(j,:)=colors(1+mod(j-1,2),:); end
    xticks(ax,1:height(Q)); xticklabels(ax,Q.controller); xtickangle(ax,15);
    ylabel(ax,ys(i)); title(ax,heads(i));
    ylim(ax,[0 max(Q.value)*1.25+1e-9]);
    for j=1:height(Q)
        text(ax,j,Q.value(j),sprintf("%.3g",Q.value(j)),"HorizontalAlignment","center","VerticalAlignment","bottom");
    end
end
title(tl,"Research progression | separate experiments, not a common ranking");
saveAll(f,out,"05_research_progression");
disp("Saved MATLAB PDF, PNG and FIG files: "+out);
end

function f=newFigure()
f=figure("Visible","off","Color","w","Position",[50 50 1400 800]);
end

function setup(ax)
hold(ax,"on"); grid(ax,"on"); box(ax,"off"); ax.FontSize=12;
end

function saveAll(f,out,name)
exportgraphics(f,fullfile(out,name+".pdf"),"ContentType","vector");
exportgraphics(f,fullfile(out,name+".png"),"Resolution",300);
savefig(f,fullfile(out,name+".fig"));
close(f);
end
