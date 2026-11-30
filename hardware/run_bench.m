% Local desktop MATLAB only. Open this folder in a fresh MATLAB session.
disp(serialportlist("available"));
port = input('Exact Arduino port from the list: ','s');
mode = input('Choose usb (SMPS off) or lab (TA present): ','s');
if strcmpi(mode,'usb')
    BEAM_BALANCE_bench(string(port));
elseif strcmpi(mode,'lab')
    label = input('Run label, e.g. initial, damping, integral: ','s');
    reason = input('What changed and why: ','s');
    signs = input('Verified sensor signs [angle gyro], each +1 or -1: ');
    gains = input('TA-approved pulse gains [Kp Ki Kd]: ');
    baseline = input('TA-approved baseline pulse [1050 to 1150 us]: ');
    maxPulse = input('TA-approved upper pulse [baseline to 1150 us]: ');
    duration = input('Duration in seconds (checkout 2 s): ');
    if strcmpi(label,'checkout')
        assert(isequal(duration,2),'Use 2 seconds for checkout.');
    end
    enable = input('Enter TA_PRESENT once TA confirms the rig is ready: ','s');
    BEAM_BALANCE_bench(string(port),label=string(label),enable=string(enable), ...
        reason=string(reason), ...
        gains=gains,baseline=baseline,maxPulse=maxPulse,seconds=duration, ...
        angleSign=signs(1),gyroSign=signs(2));
else
    error('Choose usb or lab.');
end
