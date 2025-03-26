addpath("./functions", "./models", "./subsystems", "./visualization", "./parameters", "./functions/FHOCP")

% add casadi path
casadi_win_path = "./libraries/casadi-3.6.7-windows64-matlab2018b/";
casadi_unix_path = "./libraries/casadi-3.6.7-linux64-matlab2018b/";
if isunix
    try
        rmpath(casadi_win_path);
    catch 
    end
    addpath(casadi_unix_path);
elseif ispc
    rmpath(casadi_unix_path);
    addpath(casadi_win_path);
end