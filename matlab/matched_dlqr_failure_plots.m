function matched_dlqr_failure_plots(run, out)
%MATCHED_DLQR_FAILURE_PLOTS Plot the 9 traces of the matched DLQR failure study.
% From the repository root:
%   addpath('matlab'); matched_dlqr_failure_plots('results/failure_study','results/matlab_figures')
% run: folder written by python -m experiments.matched_dlqr_failure_study
% out: folder for the PDF and PNG figures
% Time is measured from the start of the push. A trace ends where the robot fell.
% The figures match experiments/plot_matched_dlqr_failures.py.
% MATLAB R2024b, base MATLAB only. No robot communication.
% If the PNG files are black, start MATLAB with -softwareopengl.
arguments
    run {mustBeFolder}
    out {mustBeTextScalar}
end
if ~isfolder(out), mkdir(out); end
summary = readtable(fullfile(run,'summary.csv'), 'TextType','string', 'Delimiter',',');
assert(height(summary)==9, 'Expected 9 runs in summary.csv.');
S.cases = ["fresh_backward_310N","fresh_right_180N","fresh_rear_low_mu"];
S.titles = ["310 N backward, 20 ms delay","180 N right, 14 ms delay", ...
    "105 N backward, 26 ms delay, 5 kg at the rear, friction 0.28"];
S.side = [false true false];
S.controllers = ["v3_lqr","pole_pd_s1.3_z1.1","dlqr_w1.00_v0.5"];
S.names = ["V3 LQR","Body PD","Tuned DLQR"];
S.colors = [244 114 48; 37 125 224; 0 184 148]/255;
S.window = [-0.1 1.5];
S.push = 0.1;
traces = cell(3,3);
stood = false(3,3);
for c = 1:3
    for k = 1:3
        name = S.cases(c) + "__" + S.controllers(k) + ".csv";
        T = readtable(fullfile(run,name), 'Delimiter',',');
        traces{c,k} = T(T.time_s>=S.window(1) & T.time_s<=S.window(2), :);
        row = summary.name==S.cases(c) & summary.controller==S.controllers(k);
        assert(nnz(row)==1, 'Missing or repeated run: %s', name);
        stood(c,k) = lower(string(summary.standing_again(row)))=="true";
        assert(stood(c,k) || T.time_s(end)<S.window(2), 'Unexpected outcome: %s', name);
    end
end
save_figure(overview(S,traces,stood), out, 'overview');
for c = 1:3
    save_figure(detail(S,c,traces(c,:),stood(c,:)), out, S.cases(c));
end
end

function f = overview(S, traces, stood)
f = figure('Color','w','Visible','off','Position',[50 50 1250 640]);
t = tiledlayout(f,2,3,'TileSpacing','compact','Padding','compact');
title(t, {'Three cases with the archived gains. Grey band: push. Cross: fall.', ...
    'Base margin: distance from the base to the feet on the pushed side. Below zero, the base is past them.'}, ...
    'FontSize',11);
for r = 1:2
    for c = 1:3
        ax = nexttile(t); prepare(ax,S);
        column = 'base_margin_mm';
        if r==1
            column = 'relative_pitch_deg';
            if S.side(c), column = 'relative_roll_deg'; end
        end
        h = gobjects(1,3);
        for k = 1:3
            T = traces{c,k};
            h(k) = plot(ax,T.time_s,T.(column),'Color',S.colors(k,:),'LineWidth',1.6);
            if ~stood(c,k)
                plot(ax,T.time_s(end),T.(column)(end),'x','Color',S.colors(k,:), ...
                    'MarkerSize',10,'LineWidth',2);
                if r==1 && abs(T.(column)(end))<30
                    text(ax,T.time_s(end),T.(column)(end)+2,'fell sideways', ...
                        'HorizontalAlignment','center','FontSize',8.5);
                end
            end
        end
        if r==1
            title(ax,strrep(S.titles(c),", 5 kg",","+newline+"5 kg"),'FontWeight','normal');
            if S.side(c), ylabel(ax,'Roll [deg]'); else, ylabel(ax,'Pitch [deg]'); end
            if c==1, legend(ax,h,S.names,'Location','southwest','Box','off'); end
        else
            yline(ax,0,':','Color',[0.75 0.22 0.17]);
            xlabel(ax,'Time from the start of the push [s]');
            if c==1, ylabel(ax,'Base margin [mm]'); end
        end
    end
end
end

function f = detail(S, c, traces, stood)
if S.side(c)
    axisName = 'y'; moment = 'mx';
    pairs = {["FR","RR"],["FL","RL"]}; pairNames = ["right feet","left feet"];
else
    axisName = 'x'; moment = 'my';
    pairs = {["FR","FL"],["RR","RL"]}; pairNames = ["front feet","rear feet"];
end
ink = [0.1 0.1 0.1]; grey = [0.45 0.45 0.45];
% Each row: axis label, columns, legend, colours, line styles, scale
rows = {
    'Tilt [deg]', ["relative_roll_deg","relative_pitch_deg"], ["roll","pitch"], S.colors([2 1],:), ["-","-"], 1
    'Height error [mm]', "height_error_mm", "", ink, "-", 1
    ['Body velocity ' axisName ' [m/s]'], "body_v"+axisName+"_m_s", "", ink, "-", 1
    'Base margin [mm]', "base_margin_mm", "", ink, "-", 1
    'Foot force [N]', ["pair1","pair2"], pairNames, S.colors([2 1],:), ["-","-"], 1
    'Feet touching', "contacts", "", ink, "-", 1
    ['Moment ' moment ' [N m]'], ["desired_","planned_"]+moment, ["desired","planned"], [grey;ink], ["--","-"], 1
    ['Force f' axisName ' [N]'], ["desired_f","planned_f"]+axisName, ["desired","planned"], [grey;ink], ["--","-"], 1
    'Largest motor use [%]', ["requested","applied"]+"_max_torque_fraction", ["requested","applied"], [grey;ink], ["--","-"], 100
    };
n = size(rows,1);
f = figure('Color','w','Visible','off','Position',[50 50 1150 1600]);
t = tiledlayout(f,n,3,'TileSpacing','compact','Padding','compact');
title(t,{char(S.titles(c)),'Grey band: push. Red line: fall.'},'FontSize',12);
axes_ = gobjects(n,3);
for r = 1:n
    for k = 1:3
        T = traces{k};
        for p = 1:2
            T.("pair"+p) = T.(pairs{p}(1)+"_normal_contact_N") + T.(pairs{p}(2)+"_normal_contact_N");
        end
        ax = nexttile(t); axes_(r,k) = ax; prepare(ax,S);
        [label,columns,names,colors,styles,scale] = rows{r,:};
        for j = 1:numel(columns)
            plot(ax,T.time_s,scale*T.(columns(j)),styles(j),'Color',colors(j,:),'LineWidth',1.2);
        end
        if ~stood(k), xline(ax,T.time_s(end),'Color',[0.75 0.22 0.17],'LineWidth',1.2); end
        if r==1
            if stood(k), note = ": stood again"; else, note = sprintf(": fell at %.2f s",T.time_s(end)); end
            title(ax,S.names(k)+note,'FontWeight','normal'); ax.TitleHorizontalAlignment = 'left';
        end
        if r==4, yline(ax,0,':','Color',[0.75 0.22 0.17]); end
        if k==1
            ylabel(ax,label);
            if names(1)~="", line_key(ax,names,colors,styles); end
        end
        if r==n, xlabel(ax,'Time from the start of the push [s]'); end
    end
    linkaxes(axes_(r,:),'y');
end
ylim(axes_(8,1),[-150 400]);
end

function line_key(ax, names, colors, styles)
% Fixed text above the panel. Automatic legends moved to other panels in the PNG files.
marks = strings(1,numel(names));
for j = 1:numel(names)
    dash = "\bf\_\_\_\rm ";
    if styles(j)=="--", dash = "\bf- - -\rm "; end
    marks(j) = sprintf("\\color[rgb]{%.3f %.3f %.3f}",colors(j,:)) + dash + names(j);
end
text(ax,1,1.02,strjoin(marks,"    "),'Units','normalized','HorizontalAlignment','right', ...
    'VerticalAlignment','bottom','FontSize',7.5);
end

function prepare(ax, S)
hold(ax,'on'); grid(ax,'on');
xregion(ax,0,S.push,'FaceColor',[0.75 0.75 0.75],'FaceAlpha',0.35);
xlim(ax,S.window); set(ax,'FontSize',8.5,'TickDir','out');
end

function save_figure(f, out, name)
exportgraphics(f,fullfile(out,char(name)+".png"),'Resolution',150);
exportgraphics(f,fullfile(out,char(name)+".pdf"),'ContentType','vector');
close(f);
end
