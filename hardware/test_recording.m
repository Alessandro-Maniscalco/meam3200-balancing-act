function test_recording()
% Exercise the production log writer and plotter with synthetic samples.
% This test uses a temporary directory and does not access a serial port.
folder = tempname;
mkdir(folder);
cleanup = onCleanup(@() rmdir(folder, 's'));

sets = [12 15 .5; 12 15 .8; 12 13 .8];
labels = ["trial1" "trial2" "trial3" "aborted"];
for j = 1:numel(labels)
    s = struct('label',labels(j), 'powered',true, 'gains',sets(min(j,3),:), ...
        'reason',"Synthetic test only");
    [file, append, finish] = create_run_log(folder, s);
    for k = 1:100
        t = .02*k;
        append([t .02 4*exp(-2*t) -8*exp(-2*t)*pi/180 ...
            4*exp(-2*t) -8*exp(-2*t)*pi/180 1070 20 1070 0 0 NaN]);
    end
    if j <= 3
        finish();
        mustReject(@() append(zeros(1,12)), "already been completed");
    end
    assert(height(readtable(file)) == 100);
end

result = plot_runs(folder);
assert(height(result) == 4 && all(result.samples == 100));
assert(all(result.powered));
assert(sum(result.status == "complete") == 3);
assert(sum(result.status == "incomplete") == 1);
assert(height(unique(result(result.status == "complete", ["Kp","Ki","Kd"]))) == 3);
assert(all(abs(result.stay_within_1deg_s - .70) < 1e-9));
assert(numel(dir(fullfile(folder, '*.png'))) == 4);
second = plot_runs(folder);
assert(height(second) == 4, 'Summary CSV was counted as a run.');
mustReject(@() BEAM_BALANCE_bench("no-port", gains=[31 0 0]), "Gain exceeds");
mustReject(@() BEAM_BALANCE_bench("no-port", maxPulse=1200), "Baseline and maximum");
fprintf('PASS: Three distinct completed trials, one interrupted trial, plots, summary, and bench limits.\n');
end

function mustReject(action, expected)
try
    action();
catch cause
    assert(contains(cause.message, expected), 'Unexpected rejection: %s', cause.message);
    return
end
error('Expected rejection containing: %s', expected);
end
