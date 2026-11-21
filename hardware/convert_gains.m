function gains = convert_gains(usPerA)
% Convert candidate current-space gains using a measured local us/A slope.
validateattributes(usPerA,{'double'},{'scalar','finite','positive'});
p=fileparts(mfilename('fullpath'));
t=readtable(fullfile(p,'..','simulation','results','hardware_current_gains.csv'));
gains=usPerA*[t.Kp(1) t.Ki(1) t.Kd(1)];
assert(all(gains>0 & gains <= [30 150 50]), ...
    'Converted gains exceed course ranges. Ask TA for conservative retuning.');
fprintf('Hardware candidate [Kp Ki Kd] = [%.5g %.5g %.5g] in pulse units.\n',gains);
end
