function run_deliverable2()
% Runs the instructor test, tunes gains, and exports all simulation evidence.
root = fileparts(mfilename('fullpath'));
old = pwd;
restore = onCleanup(@() cd(old));
cd(root);
out = fullfile(root,'results');
if ~isfolder(out), mkdir(out); end
fetch_course_tests();
transcript = evalc('capture_test');
writelines(string(transcript),fullfile(out,'pid_test.txt'));
disp(transcript);
for term = ["Kp","Ki","Kd"]
    assert(contains(transcript,term+" Test succeeded"),'Instructor test failed.');
end

p = beam_parameters(false);
global K L I_total b_bearing g m_motor lever2motor m_imuss lever2imuss
K=p.K; L=p.L; I_total=p.I; b_bearing=p.b; g=p.g;
m_motor=p.mm; m_imuss=p.mi;
lever2motor=[L p.hm]; lever2imuss=[-L p.hi];
plant = linearizedTF();
s = tf('s');
assert(max(abs(pole(plant)-pole(p.KL/(p.I*s^2+p.b*s-p.kg)))) < 1e-9);
% Sweep bandwidth and phase-margin targets using the PID Tuner algorithm.
% Exclude fast/high-D candidates to keep the raw finite-difference D usable.
time = (0:0.01:30)';
rows = zeros(0,11);
for wc = [1.6 2 2.5 3.2 4 5 6 8 10]
    for pm = [55 65 75 82]
        ctl = pidtune(plant,'PID',wc,pidtuneOptions('PhaseMargin',pm));
        loop = plant*ctl;
        closed = feedback(loop,1);
        if ~isstable(closed) || any([ctl.Kp ctl.Ki ctl.Kd] <= 0) || ctl.Kd > .30
            continue
        end
        y = step(closed,time);
        m = stepinfo(y,time,1);
        [gm,ph] = margin(loop);
        if any(~isfinite([m.RiseTime m.SettlingTime m.Overshoot])) || ph < 45
            continue
        end
        rows(end+1,:) = [wc pm ctl.Kp ctl.Ki ctl.Kd ...
            m.RiseTime m.SettlingTime m.Overshoot max(y) 20*log10(gm) ph]; %#ok<AGROW>
    end
end
assert(size(rows,1)>=3,'Too few viable PID candidates');
[~,iFast]=min(rows(:,6));
idx=setdiff(1:size(rows,1),iFast,'stable');
[~,k]=min(rows(idx,8)); iLow=idx(k);
idx=setdiff(idx,iLow,'stable');
% Score rise and overshoot with equal weight over the retained sweep.
rise=(rows(:,6)-min(rows(:,6)))/max(eps,range(rows(:,6)));
overs=(rows(:,8)-min(rows(:,8)))/max(eps,range(rows(:,8)));
[~,k]=min(rise(idx)+overs(idx)); iMid=idx(k);
selected = rows([iFast iLow iMid],:);
names = ["fast";"low_overshoot";"balanced"];
headers = {'requested_wc','requested_pm','Kp','Ki','Kd','rise_s', ...
    'settle_s','overshoot_pct','peak','gain_margin_db','phase_margin_deg'};
writetable(array2table(rows,'VariableNames',headers),fullfile(out,'tuner_sweep.csv'));
writetable([table(names,'VariableNames',{'set'}) array2table(selected, ...
    'VariableNames',headers)],fullfile(out,'pid_gains.csv'));
disp(readtable(fullfile(out,'pid_gains.csv')));

rng(3200,'twister');
noise = sqrt(deg2rad(.001))*randn(size(time));
force = zeros(size(time));
k = 1;
while k <= numel(time)
    if rand < .01
        last=min(numel(time),k+randi([10,100])-1);
        force(k:last)=.1*randn;
        k=last+1;
    else
        k=k+1;
    end
end
conditions = ["clean","perturbation","noise","angle60"];
for j=1:numel(names)
    for condition=conditions
        theta0=0; f=zeros(size(time)); n=f;
        if condition=="angle60", theta0=pi/3; end
        if condition=="perturbation", f=force; end
        if condition=="noise", n=noise; end
        data=run_case(time,theta0,selected(j,3:5),f,n,p);
        writetable(data,fullfile(out,names(j)+"_"+condition+".csv"));
    end
end
h=beam_parameters(true);
hardwarePlant=h.KL/(h.I*s^2+h.b*s-h.kg);
% Hardware-specific current-space tuning at a deliberately lower bandwidth.
C=pidtune(hardwarePlant,'PID',3,pidtuneOptions('PhaseMargin',70));
assert(isstable(feedback(C*hardwarePlant,1)));
hardwareGains=[C.Kp C.Ki C.Kd];
writetable(array2table(hardwareGains,'VariableNames',{'Kp','Ki','Kd'}), ...
    fullfile(out,'hardware_current_gains.csv'));
tHW=(0:0.02:30)';
writetable(run_case(tHW,deg2rad(5),hardwareGains, ...
    zeros(size(tHW)),zeros(size(tHW)),h,h.ieq),fullfile(out,'hardware_model.csv'));
writelines(jsonencode(struct('simulation',p,'hardware',h,'version',version)), ...
    fullfile(out,'parameters.json'));
disp("DELIVERABLE2_RESULTS_READY");
end

function capture_test()
PIDController_test
end

function data = run_case(t,theta0,gains,force,noise,p,baseline)
if nargin<7, baseline=0; end
dt=t(2)-t(1);
controller=PIDController(gains(1),gains(2),gains(3));
state=[theta0;0];
log=zeros(numel(t),10);
for k=1:numel(t)
    [effort,controller]=controller.computeControl(-(state(1)+noise(k)),dt);
    raw=baseline+effort;
    u=min(3.2,max(0,raw));
    hit=abs(state(1))>=deg2rad(75) && state(1)*state(2)>0;
    log(k,:)=[t(k) state' u raw noise(k) force(k) hit raw~=u controller.integral];
    acceleration=(p.c0*cos(state(1))+p.kg*sin(state(1))-p.b*state(2) ...
        +p.KL*u+p.L*force(k))/p.I;
    state=state+dt*[state(2);acceleration];
    % Match the starter: reverse outward velocity without projecting position.
    if abs(state(1))>deg2rad(75) && state(1)*state(2)>0
        state(2)=-0.6*state(2);
        log(k,8)=1;
    end
end
data=array2table(log,'VariableNames',{'time_s','theta_rad','omega_rad_s', ...
    'current_A','unclipped_A','noise_rad','force_N','collision','saturated','integral'});
end
