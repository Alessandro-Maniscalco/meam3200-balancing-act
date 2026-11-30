function file = BEAM_BALANCE_bench(port, config)
% Run with desktop MATLAB. With the default config, writes idle only.
% Powered use is supervised and requires an explicit enable phrase.
arguments
    port (1,1) string
    config.label (1,1) string = "usb_preflight"
    config.enable (1,1) string = ""
    config.reason (1,1) string = ""
    config.gains (1,3) double = [0 0 0]
    config.baseline (1,1) double = 1050
    config.maxPulse (1,1) double = 1150
    config.seconds (1,1) double = 10
    config.angleSign (1,1) double = 1
    config.gyroSign (1,1) double = 1
end
validateattributes(config.gains,{'double'},{'finite','nonnegative'});
assert(~any(config.gains > [30 150 50]),'Gain exceeds course range (Kp Ki Kd).');
assert(config.baseline>=1050 && config.baseline<=config.maxPulse && config.maxPulse<=1150, ...
    'Baseline and maximum must be within 1050 to 1150 us.');
assert(config.seconds>=2 && config.seconds<=30,'Run duration must be 2 to 30 s.');
assert(all(abs([config.angleSign config.gyroSign])==1),'Sensor signs must be ±1.');
assert(~isempty(regexp(config.label,'^[a-zA-Z0-9_-]+$','once')),'Use a simple run label.');
assert(any(serialportlist("available")==port),'Select the exact Arduino port from serialportlist.');
powered=config.enable=="TA_PRESENT";
assert(powered || config.enable=="",'Enable phrase invalid.');
fprintf('Opening %s. Keep the beam level for calibration.\n',port);
s=serialport(port,115200,'Timeout',0.16);
configureTerminator(s,"LF");
safe=onCleanup(@() idle(s));
pause(5.5); % Nano may reset when serial opens; course ESC initialization takes 5 s.
idle(s);
flush(s,"input");
cal=zeros(200,2);
for k=1:size(cal,1)
    v=read_imu(s);
    cal(k,:)=[atan2(v(1),v(2)),v(3)];
end
assert(std(unwrap(cal(:,1)))<deg2rad(1) && std(cal(:,2))<deg2rad(3), ...
    'Beam moved during zero calibration. Return to idle and recalibrate.');
offset=mean(unwrap(cal(:,1)));
angle=0; bias=config.gyroSign*mean(cal(:,2)); covariance=zeros(2);
dtNominal=.02;
pid=PIDController(config.gains(1),config.gains(2),config.gains(3));
pulse=1000;
outDir = fullfile(fileparts(mfilename('fullpath')), 'logs');
config.powered = powered;
config.offset_deg = rad2deg(offset);
[file, appendSample, finish] = create_run_log(outDir, config);
fprintf('Logging to %s\n',file);
if powered
    fprintf('Release level beam only on TA signal. Ctrl+C stops commands.\n');
else
    fprintf('USB-only sign check. Keep SMPS off. Tilt slowly by hand.\n');
end
clock=tic; previous=0;
while toc(clock)<config.seconds
    pause(max(0,dtNominal-(toc(clock)-previous)));
    % Take a fresh reading rather than work through a backlog of old frames.
    flush(s,'input');
    v=read_imu(s);
    now=toc(clock);
    dt=now-previous;
    if dt>.10, error('Timing gap over 100 ms. Idle requested.'); end
    previous=now;
    acc=atan2(v(1),v(2))-offset;
    acc=config.angleSign*atan2(sin(acc),cos(acc));
    gyro=config.gyroSign*v(3);
    rate=gyro-bias;
    F=[1 -dt;0 1];
    covariance=F*covariance*F'+diag([.001 .003])*(dt/dtNominal);
    kalman=covariance(:,1)/(covariance(1,1)+.03);
    estimate=[angle+dt*rate;bias];
    estimate=estimate+kalman*(acc-estimate(1));
    covariance=(eye(2)-kalman*[1 0])*covariance;
    angle=estimate(1); bias=estimate(2);
    if powered && abs(angle)>deg2rad(30)
        error('Angle exceeded 30 degrees. Idle requested.');
    end
    e=-angle;
    priorIntegral=pid.integral;
    [u,pid]=pid.computeControl(e,dt);
    raw=config.baseline+u;
    lower=max(1000,pulse-750*dt);
    upper=min(config.maxPulse,pulse+750*dt);
    if (raw>upper && e>0) || (raw<lower && e<0)
        u=u-config.gains(2)*(pid.integral-priorIntegral);
        pid.integral=priorIntegral;
        raw=config.baseline+u;
    end
    next = min(upper,max(lower,raw));
    limited = abs(next-raw)>1e-9;
    pulse=1000;
    if powered, pulse=min(config.maxPulse,max(1000,round(next))); end
    writeline(s,string(pulse));
    % Current is intentionally NaN until measured by suitable hardware.
    appendSample([now dt rad2deg(angle) gyro-bias rad2deg(acc) gyro ...
        pulse u raw limited 0 NaN]);
end
clear safe % Request idle before finalizing metadata.
finish();
fprintf('Saved %s. Follow the course power-down sequence.\n',file);
end

function v=read_imu(s)
start=tic;
while toc(start)<.15
    line=readline(s);
    fields=split(strtrim(string(line)),",");
    if numel(fields)==3
        v=str2double(fields);
        if all(isfinite(v)) && hypot(v(1),v(2))>.1
            return;
        end
    end
end
error('No valid IMU frame. Idle requested.');
end

function idle(s)
try
    writeline(s,"1000");
catch
    warning('Idle command could not reach the Arduino. Cut SMPS power at the bench.');
end
end
