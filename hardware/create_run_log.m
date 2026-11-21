function [file, appendSample, finish] = create_run_log(folder, settings)
% A partially completed run retains all flushed samples and its metadata.
if ~isfolder(folder)
    mkdir(folder);
end
[~, token] = fileparts(tempname);
stamp = string(datetime("now", "Format", "yyyyMMdd_HHmmss_SSS"));
base = fullfile(folder, stamp + "_" + settings.label + "_" + string(token(1:8)));
file = base + ".csv";
metadataFile = base + ".json";
settings.started_at_utc = char(datetime("now", "TimeZone", "UTC", ...
    "Format", "yyyy-MM-dd'T'HH:mm:ss.SSS'Z'"));
settings.status = "incomplete";
settings.sample_count = 0;
writelines(string(jsonencode(settings, PrettyPrint=true)), metadataFile);
header = "time_s,dt_s,theta_deg,omega_rad_s,accel_theta_deg,gyro_rad_s," + ...
    "throttle_us,pid_output_us,raw_throttle_us,limited,ref_deg,motor_current_A";
writelines(header, file);
appendSample = @append;
finish = @complete;

    function append(values)
        assert(settings.status == "incomplete", "Run log has already been completed.");
        assert(numel(values) == 12, "Expected 12 sample fields.");
        % Close after each sample so an interrupted run keeps its data.
        line = sprintf('%.6f,%.6f,%.6f,%.6f,%.6f,%.6f,%d,%.6f,%.6f,%d,%.6f,%.6f', ...
            values);
        writelines(string(line), file, WriteMode="append");
        settings.sample_count = settings.sample_count + 1;
    end

    function complete()
        assert(settings.sample_count > 0, "No samples recorded.");
        settings.status = "complete";
        writelines(string(jsonencode(settings, PrettyPrint=true)), metadataFile);
    end
end
