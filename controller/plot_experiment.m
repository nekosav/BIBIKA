function results = plot_experiment(files, varargin)
% PLOT_EXPERIMENT  Графики для отчёта НИР по управлению движением ТС.
% plot_experiment('simulation_test.mat')
% plot_experiment('run10.mat','EndTime',4.8,'Labels',{'10 м/с'})
% plot_experiment({'run5.mat','run7.mat','run10.mat'}, ...
%   'Labels',{'5 м/с','7 м/с','10 м/с'},'EndTime',[Inf Inf 4.8])
% EndTime — время CARLA относительно первого зарегистрированного отсчёта.
% Для каждого заезда создаётся папка с PNG (300 dpi), SVG и FIG.
% Требуется MATLAB с Simulink для загрузки Simulink.SimulationOutput.

if nargin == 0, files = 'simulation_test.mat'; end
files = cellstr(string(files));
p = inputParser;
addParameter(p,'OutputDir','report_figures');
addParameter(p,'Labels',{});
addParameter(p,'EndTime',Inf,@(x)isnumeric(x)&&isvector(x)&&all(x>=0));
addParameter(p,'Visible','on');
addParameter(p,'FontName','DejaVu Serif');
parse(p,varargin{:}); opt=p.Results;
n=numel(files); ends=opt.EndTime;
if isscalar(ends), ends=repmat(ends,1,n); end
assert(numel(ends)==n,'EndTime: одно значение на заезд или скаляр.');
labels=cellstr(string(opt.Labels));
if isempty(opt.Labels), labels=cell(1,n); end
assert(numel(labels)==n,'Labels: одна подпись на заезд.');
if ~exist(opt.OutputDir,'dir'), mkdir(opt.OutputDir); end
% Сдержанная палитра: синий, графитовый, красный, серо-зелёный.
C=[0.12 0.32 0.58; 0.18 0.18 0.18; 0.72 0.16 0.17; 0.30 0.48 0.42];
D=cell(n,1); rows=cell(n,1);
for j=1:n
    S=load(files{j},'out','params');
    assert(isfield(S,'out')&&isfield(S,'params'),'В файле нужны out и params.');
    [~,name]=fileparts(files{j});
    if isempty(labels{j}), labels{j}=name; end
    d=readRun(S,ends(j)); D{j}=d;
    folder=fullfile(opt.OutputDir,sprintf('%02d_%s',j,name));
    if ~exist(folder,'dir'), mkdir(folder); end
    singlePlots(d,folder,opt,C);
    rows{j}=table(string(labels{j}),d.t(end),d.vref(end), ...
        rmsLocal(d.distance),max(d.distance),rmsLocal(d.ev), ...
        max(abs(d.ev)),rmsLocal(d.ey),rmsLocal(d.ew), ...
        any(d.stop>0), 'VariableNames',{'Experiment','Duration_s','TargetSpeed_mps', ...
        'RouteRMSE_m','RouteMax_m','SpeedRMSE_mps','SpeedMaxError_mps', ...
        'YawRMSE_rad','YawRateRMSE_radps','RouteStopSignal'});
end
results=vertcat(rows{:}); disp(results);
writetable(results,fullfile(opt.OutputDir,'metrics.csv'),'Encoding','UTF-8');
if n>1, comparePlots(D,labels,opt,C); end
fprintf('Результаты: %s\n',opt.OutputDir);
end

function d=readRun(S,endTime)
o=S.out; p=S.params;
if isfield(p,'route')
    d.route=double(p.route);
else
    d.route=double(p.points(1:double(p.pointCount),:));
end
assert(size(d.route,2)==2&&size(d.route,1)>=2&&all(isfinite(d.route(:))), ...
    'Маршрут должен быть конечной матрицей N x 2.');
a=getSignal(o,{'sim_time'}); st=double(a.Time(:)); ct=double(a.Data(:));
assert(numel(st)==numel(ct),'Некорректный sim_time.');
% Оставляем последний отсчёт для каждого времени CARLA (повторы пакетов).
valid=isfinite(ct)&isfinite(st);
assert(any(valid),'Нет отсчётов времени.');
st=st(valid); ct=ct(valid);
assert(all(diff(ct)>=0),'Время CARLA сбрасывается: разделите заезды.');
[ct,ix]=unique(ct,'last'); st=st(ix);
% Выравнивание по времени Simulink, а ось X — по времени CARLA.
t=ct-ct(1); keep=t<=endTime;
assert(any(keep),'Нет отсчётов в заданном интервале.');
d.t=t(keep); st=st(keep);
fields={ 'x',{'x_veh'}; 'y',{'y_veh'}; 'v',{'vel'}; ...
    'vref',{'vel_target','v_target'}; 'ev',{'vel_error'}; ...
    'yaw',{'yaw'}; 'yawref',{'yaw_target','yaw_desired'}; 'ey',{'yaw_error'}; ...
    'w',{'yaw_rate'}; 'wref',{'yaw_rate_target','yaw_rate_desired'}; ...
    'ew',{'yaw_rate_error'}; 'gas',{'throttle'}; 'brake',{'brake'}; ...
    'steer',{'steer'}; 'delta',{'dist_to_AB'}; 'idx',{'segment_idx'}; ...
    'stop',{'stop'}};
for k=1:size(fields,1)
    q=getSignal(o,fields{k,2}); d.(fields{k,1})=alignSignal(q,st);
end
% Сопоставимые показатели для всех заездов: расстояние до отрезков,
% а не до бесконечной прямой текущего участка контроллера.
d.distance=polylineDistance([d.x d.y],d.route);
d.wlim=[];
if isfield(p,'yaw_rate_max')&&isfield(p,'yaw_rate_min')
    d.wlim=[double(p.yaw_rate_min) double(p.yaw_rate_max)];
end
end

function q=getSignal(o,names)
% Поддерживаем как плоские сигналы out.sim_time, так и сохранённые
% подсистемы out.general.sim_time, out.longitudinal.vel и т. д.
groups={'general','longitudinal','transverse','route_manager'};
for i=1:numel(names)
    name=names{i};
    % Старый формат: Timeseries непосредственно в SimulationOutput.
    try
        q=o.(name);
        if isa(q,'timeseries'), return; end
    catch
    end
    % Новый формат: сигналы сгруппированы по функциональным блокам.
    for k=1:numel(groups)
        try
            block=o.(groups{k});
            if isstruct(block) && isfield(block,name)
                q=block.(name);
                if isa(q,'timeseries'), return; end
            end
        catch
        end
    end
end
error('Не найден сигнал Timeseries: %s',strjoin(names,' / '));
end

function v=alignSignal(q,t)
a=double(q.Time(:)); b=double(q.Data(:));
assert(numel(a)==numel(b),'Ожидался скалярный сигнал.');
[a,ix]=unique(a,'last'); b=b(ix);
if isequal(a,t), v=b; return; end
% Сигналы контроллера дискретные: удержание последнего отсчёта.
% Не подставляем будущие данные до начала регистрации.
if numel(a)==1
    v=repmat(b,size(t)); v(t<a)=NaN;
else
    v=interp1(a,b,t,'previous',NaN);
end
assert(all(isfinite(v)),'Сигналы имеют несовместимые интервалы регистрации или NaN.');
end

function dist=polylineDistance(P,R)
dist=inf(size(P,1),1);
for k=1:size(R,1)-1
    a=R(k,:); b=R(k+1,:)-a; bb=sum(b.^2);
    if bb==0, H=repmat(a,size(P,1),1);
    else
        u=max(0,min(1,((P-a)*b')/bb)); H=a+u*b;
    end
    dist=min(dist,hypot(P(:,1)-H(:,1),P(:,2)-H(:,2)));
end
end

function r=rmsLocal(x), r=sqrt(mean(x.^2)); end

function [f,ax]=newFig(opt)
f=figure('Color','w','Units','centimeters','Position',[2 2 17 10], ...
    'Visible',opt.Visible,'InvertHardcopy','off');
ax=axes(f,'FontName',opt.FontName,'FontSize',11,'LineWidth',0.65, ...
    'Box','on','TickDir','out','XColor','k','YColor','k', ...
    'GridColor',[0.4 0.4 0.4],'GridAlpha',0.13,'Layer','top');
hold(ax,'on'); grid(ax,'on');
end

function linePlot(ax,x,y,c,style,label)
plot(ax,x,y,'Color',c,'LineStyle',style,'LineWidth',0.75,'DisplayName',label);
end

function finish(f,ax,folder,name,xlab,ylab,showLegend,opt)
xlabel(ax,xlab,'Interpreter','none'); ylabel(ax,ylab,'Interpreter','none');
if showLegend
    legend(ax,'show','Location','best','Interpreter','none','FontName',opt.FontName,'FontSize',10,'Box','off');
end
% Без заголовка: подпись рисунка будет оформлена в Word.
base=fullfile(folder,name); drawnow;
exportgraphics(ax,[base '.png'],'Resolution',300,'BackgroundColor','white');
print(f,[base '.svg'],'-dsvg','-painters');
savefig(f,[base '.fig']);
if strcmpi(opt.Visible,'off'), close(f); end
end

function singlePlots(d,folder,opt,C)
[f,a]=newFig(opt);
plot(a,d.route(:,1),d.route(:,2),'k--o','LineWidth',0.65,'MarkerSize',2.5, ...
    'MarkerFaceColor','w','DisplayName','Заданный маршрут');
linePlot(a,d.x,d.y,C(1,:),'-','Траектория ТС');
plot(a,d.x(1),d.y(1),'s','Color',C(3,:),'MarkerFaceColor',C(3,:),'MarkerSize',4,'DisplayName','Начало движения');
plot(a,d.x(end),d.y(end),'d','Color',C(2,:),'MarkerFaceColor',C(2,:),'MarkerSize',4,'DisplayName','Конец записи');
axis(a,'equal'); finish(f,a,folder,'01_trajectory','x, м','y, м',true,opt);
pair(d.t,d.v,d.vref,'Скорость, м/с','02_speed',folder,opt,C);
% Развёртка устраняет искусственные скачки при переходе через ±pi.
y=unwrap(d.yaw); yr=y+atan2(sin(d.yawref-d.yaw),cos(d.yawref-d.yaw));
pair(d.t,y*180/pi,yr*180/pi,'Угол курса, град.','03_yaw',folder,opt,C);
[f,a]=newFig(opt);
linePlot(a,d.t,d.wref,C(2,:),'--','Заданное значение');
linePlot(a,d.t,d.w,C(1,:),'-','Фактическое значение');
for lim=d.wlim, yline(a,lim,':','Color',[.35 .35 .35],'HandleVisibility','off'); end
finish(f,a,folder,'04_yaw_rate','t, с','Угловая скорость, рад/с',true,opt);
[f,a]=newFig(opt);
linePlot(a,d.t,d.delta,C(2,:),'--','До прямой текущего участка');
linePlot(a,d.t,d.distance,C(1,:),'-','До ломаной маршрута');
finish(f,a,folder,'05_route_error','t, с','Отклонение, м',true,opt);
[f,a]=newFig(opt);
linePlot(a,d.t,d.gas,C(1,:),'-','Акселератор');
linePlot(a,d.t,d.brake,C(2,:),'--','Торможение'); ylim(a,[-.05 1.05]);
finish(f,a,folder,'06_longitudinal_control','t, с','Управляющее воздействие',true,opt);
[f,a]=newFig(opt); linePlot(a,d.t,d.steer,C(1,:),'-',''); ylim(a,[-1.05 1.05]);
finish(f,a,folder,'07_steering','t, с','Управляющее воздействие',false,opt);
single(d.t,d.ev,'Ошибка скорости, м/с','08_speed_error',folder,opt,C);
single(d.t,d.ey*180/pi,'Ошибка угла курса, град.','09_yaw_error',folder,opt,C);
single(d.t,d.ew,'Ошибка угловой скорости, рад/с','10_yaw_rate_error',folder,opt,C);
[f,a]=newFig(opt); stairs(a,d.t,d.idx,'Color',C(1,:),'LineWidth',0.75);
finish(f,a,folder,'11_segment','t, с','Номер участка маршрута',false,opt);
end

function pair(t,v,r,ylab,name,folder,opt,C)
[f,a]=newFig(opt);
linePlot(a,t,v,C(1,:),'-','Фактическое значение');
linePlot(a,t,r,C(2,:),'--','Заданное значение');
finish(f,a,folder,name,'t, с',ylab,true,opt);
end
function single(t,v,ylab,name,folder,opt,C)
[f,a]=newFig(opt); linePlot(a,t,v,C(1,:),'-','');
yline(a,0,':','Color',[.4 .4 .4],'HandleVisibility','off');
finish(f,a,folder,name,'t, с',ylab,false,opt);
end

function comparePlots(D,labels,opt,C)
folder=fullfile(opt.OutputDir,'comparison'); if ~exist(folder,'dir'), mkdir(folder); end
styles={'-','--','-.',':'};
[f,a]=newFig(opt); n=numel(D);
% Сначала все опорные маршруты, затем фактические траектории.
for j=1:n
    d=D{j};
    if j==1 || ~isequal(d.route,D{1}.route)
        h=plot(a,d.route(:,1),d.route(:,2),'Color',[.65 .65 .65], ...
            'LineStyle',':','LineWidth',0.65,'DisplayName','Заданный маршрут');
        if j>1, h.HandleVisibility='off'; end
    end
end
for j=1:n
    d=D{j}; c=C(mod(j-1,size(C,1))+1,:);
    linePlot(a,d.x,d.y,c,styles{mod(j-1,4)+1},labels{j});
end
axis(a,'equal'); finish(f,a,folder,'01_trajectories','x, м','y, м',true,opt);
fields={'distance','Отклонение, м','02_route_error'; 'v','Скорость, м/с','03_speed'; ...
    'steer','Управляющее воздействие','04_steering'};
for k=1:size(fields,1)
    [f,a]=newFig(opt);
    for j=1:n
        d=D{j}; linePlot(a,d.t,d.(fields{k,1}),C(mod(j-1,size(C,1))+1,:),styles{mod(j-1,4)+1},labels{j});
    end
    finish(f,a,folder,fields{k,3},'t, с',fields{k,2},true,opt);
end
end
