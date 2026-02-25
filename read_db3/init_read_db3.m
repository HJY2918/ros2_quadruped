function init_read_db3()
% 只做一次：生成并注册 ROS2 自定义消息（在干净目录，不污染 ws/src）

wsRoot = "/home/hjy/ros2_quadruped";
wsSrc  = wsRoot + "/src";

% ① 准备一个干净目录，仅用于 ros2genmsg（建议放在 read_db3 下）
genRoot = wsRoot + "/read_db3/_matlab_custom_msgs";
if ~exist(genRoot,"dir"), mkdir(genRoot); end

% ② 只把消息包放进去（用 copy 或 symlink 都行）
% 这里你主要关心 quad_msgs；如果 quad_msgs 依赖其它自定义 msg 包，也一并放进来
pkgs = ["quad_msgs"];  % 如有其他自定义 msg 包，在这里加上名字

for p = pkgs
    srcPkg = wsSrc + "/" + p;
    dstPkg = genRoot + "/" + p;
    if exist(dstPkg,"dir"), rmdir(dstPkg,"s"); end
    copyfile(srcPkg, dstPkg);   % 用 copy 最省事；也可以改成系统 ln -s
end

% ③ 在 genRoot 里生成（会在 genRoot 下创建 matlab_msg_gen）
cd(genRoot);
ros2genmsg(genRoot);

% ④ 确保生成物在 MATLAB path 生效（有时必须显式 addpath）
arch = computer("arch");
genInstall = fullfile(genRoot, "matlab_msg_gen", arch, "install");
if exist(genInstall,"dir")
    addpath(genInstall);
    savepath;
end

clear classes
rehash toolboxcache
end
