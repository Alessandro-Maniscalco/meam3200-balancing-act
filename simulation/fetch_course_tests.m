function fetch_course_tests()
% Fetch the course-provided P-code directly from the pinned public source.
here = fileparts(mfilename('fullpath'));
base = ['https://raw.githubusercontent.com/penn-figueroa-lab/meam3200-project/' ...
    '95e065bf4047d0f12dfd9ecb45c791eac2a19ab8/matlab_sim/Deliverable_2/'];
for name = ["PIDController_test.p","PIDController_sol.p"]
    destination = fullfile(here, name);
    if ~isfile(destination)
        temporary = [tempname(here) '.p'];
        websave(temporary, base + name);
        movefile(temporary, destination);
    end
end
rehash
end
