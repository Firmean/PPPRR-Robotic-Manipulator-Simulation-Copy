clc
clear
close all

artePath = ''; %%replaced with own arte path

%% Question 5
robot = load_ppprr(artePath);

%% Question 6
robot = parameters_tasks6_7();
drawrobot3d(robot, zeros(1,robot.DOF));
axis(robot.axis);

q_pick = [1.2 0 1.15 -pi pi/2];

T_arte = directkinematic(robot, q_pick);
disp('Task 6: Tool transformation from ARTE')
disp(T_arte)

%% Question 7
J_pick = compute_jacobian(robot, q_pick);
disp('Task 7: Jacobian when picking the nut')
disp(J_pick)

q_place = [1.2 0 1.15 -pi/2 pi/2];
J_place = compute_jacobian(robot, q_place);
disp('Task 7: Jacobian when placing on the bolt')
disp(J_place)

robot.graphical.draw_axes = 0;
drawrobot3d(robot, q_pick)
view(3)

%% Question 8
robot = load_ppprr(artePath);

robot.graphical.draw_axes = 0;

close(gcf)

q1 = [1.20  0.00  1.15  -pi/2   0];
q2 = [1.20  1.20  1.15  -pi/2   pi/2];
q3 = [0.60  1.575 0.60  -pi/4   0];
q4 = [0.20  2.50  0.30   0      -pi/2];

Q = [q1;
     q2;
     q3;
     q4];

P_all = zeros(4,3);

global configuration

for i = 1:4

    q = Q(i,:);

    T = directkinematic(robot,q);

    P = T(1:3,4);

    R = T(1:3,1:3);

    n = R(:,1);
    s = R(:,2);
    a = R(:,3);

    P_all(i,:) = P';

    fprintf('\n');
    fprintf('TASK 8 - CONFIGURATION %d\n',i);

    fprintf('\nJoint vector q%d:\n',i);
    disp(q)

    fprintf('Transformation matrix T%d:\n',i);
    disp(T)

    fprintf('Tool-tip position [x y z] (m):\n');
    disp(P')

    fprintf('Tool orientation matrix R%d:\n',i);
    disp(R)

    fprintf('Normal vector n:\n');
    disp(n')

    fprintf('Sliding vector s:\n');
    disp(s')

    fprintf('Approach vector a:\n');
    disp(a')

    h = figure( ...
        'Name',sprintf('Task 8 - Configuration %d',i), ...
        'NumberTitle','off');

    configuration.figure.robot = h.Number;

    drawrobot3d(robot,q);

    hold on

    axisLength = 0.20;

    quiver3(P(1),P(2),P(3), ...
        axisLength*n(1), ...
        axisLength*n(2), ...
        axisLength*n(3), ...
        0,'r','LineWidth',2);

    quiver3(P(1),P(2),P(3), ...
        axisLength*s(1), ...
        axisLength*s(2), ...
        axisLength*s(3), ...
        0,'g','LineWidth',2);

    quiver3(P(1),P(2),P(3), ...
        axisLength*a(1), ...
        axisLength*a(2), ...
        axisLength*a(3), ...
        0,'b','LineWidth',2);

    plot3(P(1),P(2),P(3), ...
        'ko', ...
        'MarkerFaceColor','k', ...
        'MarkerSize',8);

    text(P(1)+0.05, ...
         P(2)+0.05, ...
         P(3)+0.05, ...
         sprintf('Tool-tip P%d',i), ...
         'FontSize',10, ...
         'FontWeight','bold');

    axis(robot.axis)
    axis equal
    grid on

    xlabel('X (m)')
    ylabel('Y (m)')
    zlabel('Z (m)')

    view(135,24)

    title({sprintf('Task 8 - Configuration %d',i), ...
        sprintf('Tool-tip = [%.3f, %.3f, %.3f] m', ...
        P(1),P(2),P(3))});

    hold off

    exportgraphics(h, ...
        sprintf('Task8_Configuration_%d.png',i), ...
        'Resolution',300);

end

fprintf('\n\n');
fprintf('TASK 8 TOOL-TIP POSITION SUMMARY\n');

fprintf('\n');
fprintf('Configuration        X (m)        Y (m)        Z (m)\n');

for i = 1:4
    fprintf('%6d          %8.4f     %8.4f     %8.4f\n', ...
        i,P_all(i,1),P_all(i,2),P_all(i,3));
end

%% Question 9
robot = parameters_task5();
task9_limits = parameters_tasks6_7();
robot.maxangle = task9_limits.maxangle;
robot.graphical.draw_axes = 0;

task9_via = [2.750 0.250 1.300 -pi/2 0;
             2.750 0.250 1.020 -pi/2 0;
             2.750 0.250 1.500 -pi/2 0;
             2.100 1.400 1.500 -pi/2 0;
             2.100 1.400 1.500 -pi   0;
             2.100 3.400 2.400 -pi   0;
             1.650 3.400 2.400 -pi   0;
             1.460 3.400 2.400 -pi   0];

task9_labels = {'Approach nut vertically', 'Lift nut', ...
    'Move clear of feeder', 'Turn towards bolt', ...
    'Align with upper-left bolt', 'Approach bolt', 'Place nut at bolt tip'};

task9_t = [];
task9_q = [];
task9_P = [];
task9_segment = [];
task9_elapsed = 0;

for j = 1:size(task9_via,1)-1
    [q9, dq9, ddq9, p9] = task9_segment_path( ...
        task9_via(j,:), task9_via(j+1,:), linspace(0,1,1001)');
    task9_duration = 1.05 * max([1; ...
        max(abs(dq9),[],1)' ./ robot.velmax; ...
        sqrt(max(abs(ddq9),[],1)' ./ robot.accelmax); ...
        1.875 * norm(task9_via(j+1,1:3)-task9_via(j,1:3)) ...
        / robot.linear_velmax]);
    task9_steps = ceil(task9_duration/0.08);
    task9_u = linspace(0,1,task9_steps+1)';
    [q9, ~, ~, p9] = task9_segment_path( ...
        task9_via(j,:), task9_via(j+1,:), task9_u);
    task9_local_t = task9_elapsed + task9_u * task9_duration;
    if j > 1
        q9 = q9(2:end,:);
        p9 = p9(2:end,:);
        task9_local_t = task9_local_t(2:end);
    end
    task9_t = [task9_t; task9_local_t];
    task9_q = [task9_q; q9];
    task9_P = [task9_P; p9];
    task9_segment = [task9_segment; repmat(j,size(q9,1),1)];
    task9_elapsed = task9_elapsed + task9_duration;
end

assert(all(all(task9_q >= robot.maxangle(:,1)' - 1e-9)) && ...
    all(all(task9_q <= robot.maxangle(:,2)' + 1e-9)), ...
    'Task 9 trajectory exceeds the updated joint limits.');

for k = 1:size(task9_q,1)
    T9 = directkinematic(robot,task9_q(k,:));
    assert(norm(T9(1:3,4)' - task9_P(k,:)) < 1e-9, ...
        'Task 9 trajectory does not match ARTE forward kinematics.');
end

task9_pick_index = find(task9_segment == 1,1,'last');
task9_pick_T = directkinematic(robot,task9_q(task9_pick_index,:));
task9_nut_relative = task9_pick_T \ robot.piece{2}.T0;
task9_playback_speed = 4;
task9_completed = false;

h9 = figure('Name','Task 9 - Nut to upper-left bolt','NumberTitle','off');
configuration.figure.robot = h9.Number;

fprintf('\nTASK 9 - VIA POINTS [x y z theta4 theta5]\n');
disp(task9_via)
fprintf('Planned duration: %.2f s. Playback: %.1fx.\n', ...
    task9_t(end),task9_playback_speed);

for k = 1:size(task9_q,1)
    if ~isgraphics(h9)
        break
    end
    configuration.figure.robot = h9.Number;
    robot.q = task9_q(k,:)';
    T9 = directkinematic(robot,robot.q);
    robot.last_target = T9;
    if k >= task9_pick_index
        robot.piece{2}.T0 = T9 * task9_nut_relative;
    end
    drawrobot3d(robot,robot.q);
    hold on
    plot3(task9_P(:,1),task9_P(:,2),task9_P(:,3), ...
        '--','Color',[0.6 0.6 0.6],'LineWidth',1);
    plot3(task9_P(1:k,1),task9_P(1:k,2),task9_P(1:k,3), ...
        'b','LineWidth',2);
    plot3(task9_via(:,1),task9_via(:,2),task9_via(:,3), ...
        'ko','MarkerFaceColor','y','MarkerSize',5);
    plot3(T9(1,4),T9(2,4),T9(3,4),'ro','MarkerFaceColor','r');
    axis(robot.axis)
    axis equal
    grid on
    view(135,24)
    title({sprintf('Task 9 - %s',task9_labels{task9_segment(k)}), ...
        sprintf('Time %.2f / %.2f s | Playback %.1fx', ...
        task9_t(k),task9_t(end),task9_playback_speed)});
    hold off
    drawnow
    if k < size(task9_q,1)
        pause((task9_t(k+1)-task9_t(k))/task9_playback_speed);
    else
        task9_completed = true;
    end
end

if task9_completed
    fprintf('Task 9 complete: nut positioned at the upper-left bolt tip.\n');
    exportgraphics(h9,fullfile(robot.path,'Task9_Trajectory.png'),'Resolution',300);
else
    fprintf('Task 9 animation stopped before completion.\n');
end

save(fullfile(robot.path,'Task9_Trajectory.mat'), ...
    'task9_via','task9_t','task9_q','task9_P','task9_segment','task9_completed');

%% Question 10
task10_dq = zeros(size(task9_q));
task10_ddq = zeros(size(task9_q));
startTime = task9_t(1);
for j = 1:size(task9_via,1)-1
    rows = find(task9_segment == j);
    assert(~isempty(rows),'Missing Task 9 segment %d.',j);
    endTime = task9_t(rows(end));
    duration = endTime-startTime;
    assert(duration > 0,'Invalid Task 9 segment duration.');
    u = (task9_t(rows)-startTime)/duration;
    [q,dq,ddq,P] = task9_segment_path(task9_via(j,:),task9_via(j+1,:),u);
    assert(max(max(abs(q-task9_q(rows,:)))) < 1e-8, ...
        'Task 9 joint samples do not match the supplied via points.');
    assert(max(max(abs(P-task9_P(rows,:)))) < 1e-8, ...
        'Task 9 Cartesian samples do not match the supplied via points.');
    task10_dq(rows,:) = dq/duration;
    task10_ddq(rows,:) = ddq/duration^2;
    startTime = endTime;
end

task10_peakVelocity = max(abs(task10_dq),[],1)';
task10_velocityTable = table((1:robot.DOF)',task10_peakVelocity, ...
    robot.velmax(:), 'VariableNames',{'Joint','PeakAbsoluteVelocity','Limit'});
fprintf('\nTASK 10 - JOINT VELOCITIES\n');
fprintf('Joints 1-3: m/s. Joints 4-5: rad/s.\n');
disp(task10_velocityTable)
assert(all(task10_peakVelocity <= robot.velmax(:)+1e-8), ...
    'Task 10 sampled velocities exceed the robot velocity limits.');

h10 = figure('Name','Task 10 - Tool trajectory and joint velocities', ...
    'NumberTitle','off');
subplot(3,1,1)
plot3(task9_P(:,1),task9_P(:,2),task9_P(:,3),'b','LineWidth',1.5);
hold on
plot3(task9_via(:,1),task9_via(:,2),task9_via(:,3), ...
    'ko','MarkerFaceColor','y');
hold off
grid on; axis equal; view(135,24)
xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
title('Task 9 tool trajectory evaluated with the ARTE robot model');
subplot(3,1,2)
plot(task9_t,task10_dq(:,1:3),'LineWidth',1.2);
grid on; xlabel('Time (s)'); ylabel('Velocity (m/s)');
legend('dq_1/dt','dq_2/dt','dq_3/dt','Location','best');
title('Prismatic joint velocities');
subplot(3,1,3)
plot(task9_t,task10_dq(:,4:5),'LineWidth',1.2);
grid on; xlabel('Time (s)'); ylabel('Velocity (rad/s)');
legend('dq_4/dt','dq_5/dt','Location','best');
title('Revolute joint velocities');
exportgraphics(h10,fullfile(robot.path,'Task10_Trajectory_Velocities.png'), ...
    'Resolution',300);
save(fullfile(robot.path,'Task10_Results.mat'), ...
    'task9_t','task9_q','task9_P','task10_dq','task10_ddq', ...
    'task10_velocityTable');

%% Question 11
boltTips = [1.460 3.400 2.400; ...
            1.460 2.200 2.400; ...
            1.460 3.400 1.400; ...
            1.460 2.200 1.400];
boltNames = {'Upper-left','Upper-right','Lower-left','Lower-right'};
insertionTravel = 0.026;
washerSpacing = 0.027;
threadPitch = 0.002;
playbackSpeed = 8;
frameStep = 0.12;

robot.piece{1}.T0 = [eye(3) [1.750;0.250;1.007];0 0 0 1];
robot.piece{2}.T0 = [eye(3) [2.750;0.250;1.020];0 0 0 1];
robot.piece = robot.piece(1:2);
feedPosition = [1.750 0.250 1.007;2.750 0.250 1.020];

Q11 = []; P11 = []; t11 = []; carry11 = []; stage11 = [];
stageNames = {}; relativePart = cell(1,10);
elapsed = 0;
currentPose = task9_via(1,:);
for bolt = 1:4
    for part = 1:2
        pieceId = 2 + 2*(bolt-1) + part;
        robot.piece{pieceId} = robot.piece{part};
        robot.piece{pieceId}.graphical.has_graphics = 0;
        pick = [feedPosition(part,:) -pi/2 0];
        if part == 2, pick(5) = -pi; end
        above = pick; above(3) = 1.5;
        tip = [boltTips(bolt,:) -pi pick(5)];
        if part == 1
            tip(1) = tip(1)-washerSpacing;
        end
        seated = tip; seated(1) = seated(1)-insertionTravel;
        if part == 2, seated(1) = seated(1)+threadPitch; end
        clearBolt = tip; clearBolt(1) = 2.100;
        upright = [2.100 1.400 1.500 -pi/2 pick(5)];
        horizontal = upright; horizontal(4) = -pi;
        qPick = task9_segment_path(pick,pick,0);
        TPick = directkinematic(robot,qPick);
        relativePart{pieceId} = TPick \ robot.piece{pieceId}.T0;
        if part == 1, partName = 'washer'; else, partName = 'nut'; end

        targets = [above;pick;above;upright;horizontal;clearBolt;tip;seated];
        carried = [0;0;repmat(pieceId,6,1)];
        names = {'Return above feeder','Pick part','Lift part', ...
            'Move clear of feeder','Turn towards platform', ...
            'Align with bolt','Approach bolt','Insert part'};
        if part == 2
            turnEnd = seated; turnEnd(5) = pi;
            turnEnd(1) = turnEnd(1)-threadPitch;
            targets = [targets;turnEnd];
            carried = [carried;pieceId];
            names = [names {'Tighten one turn'}];
            clearBolt(5) = pi;
        end
        targets = [targets;clearBolt;horizontal;upright];
        carried = [carried;0;0;0];
        names = [names {'Release and retract','Move away','Return vertical'}];
        for s = 1:size(targets,1)
            nextPose = targets(s,:);
            [~,du,ddu] = task9_segment_path(currentPose,nextPose,linspace(0,1,1001)');
            duration = 1.05*max([1; ...
                max(abs(du),[],1)'./robot.velmax(:); ...
                sqrt(max(abs(ddu),[],1)'./robot.accelmax(:)); ...
                1.875*norm(nextPose(1:3)-currentPose(1:3))/robot.linear_velmax]);
            u = linspace(0,1,ceil(duration/frameStep)+1)';
            [q,~,~,P] = task9_segment_path(currentPose,nextPose,u);
            if ~isempty(Q11), q=q(2:end,:); P=P(2:end,:); u=u(2:end); end
            stageNames{end+1} = sprintf('%s | %s | %s', ...
                boltNames{bolt},partName,names{s});
            Q11 = [Q11;q]; P11 = [P11;P];
            t11 = [t11;elapsed+u*duration];
            carry11 = [carry11;repmat(carried(s),size(q,1),1)];
            stage11 = [stage11;repmat(numel(stageNames),size(q,1),1)];
            elapsed = elapsed+duration;
            currentPose = nextPose;
        end
    end
end
assert(all(all(Q11 >= robot.maxangle(:,1)'-1e-8)) && ...
    all(all(Q11 <= robot.maxangle(:,2)'+1e-8)), ...
    'Task 11 exceeds joint limits. Check bolt targets and insertion settings.');
for k = 1:size(Q11,1)
    T = directkinematic(robot,Q11(k,:));
    assert(norm(T(1:3,4)'-P11(k,:)) < 1e-8, ...
        'Task 11 does not match the ARTE forward kinematics.');
end

h11 = figure('Name','Task 11 - Four-bolt assembly','NumberTitle','off');
completed = false;
for k = 1:size(Q11,1)
    if ~isgraphics(h11), break; end
    configuration.figure.robot = h11.Number;
    robot.q = Q11(k,:)';
    T = directkinematic(robot,robot.q);
    robot.last_target = T;
    pieceId = carry11(k);
    if pieceId > 0
        robot.piece{pieceId}.graphical.has_graphics = 1;
        robot.piece{pieceId}.T0 = T*relativePart{pieceId};
    end
    drawrobot3d(robot,robot.q);
    axis(robot.axis); axis equal; grid on; view(135,24)
    xlabel('X (m)'); ylabel('Y (m)'); zlabel('Z (m)');
    title({['Task 11 - ' stageNames{stage11(k)}], ...
        sprintf('Planned time %.1f / %.1f s | Playback %.1fx', ...
        t11(k),t11(end),playbackSpeed)});
    drawnow
    if k < size(Q11,1)
        pause((t11(k+1)-t11(k))/playbackSpeed);
    else
        completed = true;
    end
end
if completed
    exportgraphics(h11,fullfile(robot.path,'Task11_FinalAssembly.png'),'Resolution',300);
    fprintf('Task 11 complete: four washers and four nuts placed; tightening animated.\n');
else
    fprintf('Task 11 animation stopped before completion.\n');
end
save(fullfile(robot.path,'Task11_Results.mat'),'Q11','P11','t11', ...
    'carry11','stage11','stageNames','boltTips','completed', ...
    'insertionTravel','washerSpacing','threadPitch');
results.task10.velocityTable = task10_velocityTable;
results.task10.duration = task9_t(end)-task9_t(1);
results.task11.completed = completed;
results.task11.duration = t11(end);
results.task11.robot = robot;

function robot = load_ppprr(artePath)
if nargin<1 || isempty(artePath)
    artePath=uigetdir(pwd,'Select ARTE root folder (contains init_lib.m)');
    if isequal(artePath,0), robot=[]; return; end
end
assert(isfile(fullfile(artePath,'init_lib.m')), ...
    'Select the ARTE root folder containing init_lib.m.');
modelDir=fileparts(mfilename('fullpath'));
oldDir=pwd; cleanup=onCleanup(@() cd(oldDir));
cd(artePath); init_lib;
addpath(modelDir);
cd(modelDir);
robot=parameters_task5();
global configuration
h=figure('Name','ECTE471 Section 5 - Robot and workcell','NumberTitle','off');
configuration.figure.robot=h.Number;
drawrobot3d(robot,robot.q);
axis(robot.axis);axis equal;view(135,24);grid on;
title('PPPRR robot and workcell - Section 5 model');
drawnow;
end

function robot = parameters_task5()
robot.name = 'ECTE471 PPPRR - Onshape';
robot.DOF = 5;
robot.kind = 'TTTRR';
robot.DH.theta = '[0 pi/2 pi q(4) q(5)]';
robot.DH.d = '[q(1)+0.100 q(2)+0.175 q(3)+0.125 0 0.200]';
robot.DH.a = '[0 0 0.150 0 0]';
robot.DH.alpha = '[pi/2 -pi/2 -pi/2 -pi/2 0]';
robot.T0 = [eye(3) [2.875;3.575;1.250]; 0 0 0 1];
robot.J = [];
robot.maxangle = [0 1.200;0 3.150;0 1.150;-pi/2 0;-pi pi];
robot.velmax = [0.1;0.1;0.1;pi/4;pi];
robot.accelmax = robot.velmax / 0.5;
robot.linear_velmax = 0.1;
robot.has_dynamics = 0;
robot = init_sim_variables(robot);
robot.path = fileparts(mfilename('fullpath'));
robot.graphical.has_graphics = 1;
robot.graphical.color = [0.2 0.5 0.8];
robot.graphical.draw_transparent = 0;
robot.graphical.draw_axes = 1;
robot.graphical.axes_scale = 1;
robot.axis = [0 5 0 5 0 3];
robot = read_graphics(robot);
robot.q = [0;0;0;-pi/2;0];
robot.last_target = directkinematic(robot, robot.q);
[f,v]=stl_read(fullfile(robot.path,'environment.stl'));
equipment.T0=eye(4);
equipment.graphical.has_graphics=1;
equipment.graphical.draw_axes=0;
equipment.graphical.draw_transparent=0;
equipment.graphical.color=[0.72 0.75 0.78];
equipment.graphical.link{1}.f=f;
equipment.graphical.link{1}.v=v;
robot.equipment={equipment};
robot.piece{1}=ppprr_object(robot.path,'washer.stl',[1.750;.250;1.007],[.75 .78 .82]);
robot.piece{2}=ppprr_object(robot.path,'nut.stl',[2.750;.250;1.020],[.85 .65 .20]);
end

function robot = parameters_tasks6_7()

robot.name= 'nutrunner';

robot.DH.theta = '[0 pi/2 pi q(4) q(5)]';
robot.DH.d     = '[q(1)+0.1 q(2)+0.175 q(3)+0.125 0 0.2]';
robot.DH.a     = '[0 0 0.15 0 0]';
robot.DH.alpha = '[pi/2 -pi/2 -pi/2 -pi/2 0]';
robot.J=[];

robot.inversekinematic_fn = 'inversekinematic_nutrunner(robot, T)';
robot.directkinematic_fn = 'directkinematic(robot, q)';

robot.kind=['T' 'T' 'T' 'R' 'R'];

robot.DOF = 5;

robot.maxangle =[0     1.4;
                 0     3.15;
                 0     1.35;
                 -pi   pi;
                 -pi   pi];

robot.velmax = [0.5;
                0.5;
                0.5;
                deg2rad(180);
                deg2rad(180)];

robot.accelmax=robot.velmax/0.1;

robot.linear_velmax = 0.5;

robot.T0 = [1 0 0 2.875;
            0 1 0 3.575;
            0 0 1 1.250;
            0 0 0 1];

robot=init_sim_variables(robot);
robot.path = pwd;

robot.graphical.has_graphics=0;
robot.graphical.color = [25 20 40];
robot.graphical.draw_transparent=0;
robot.graphical.draw_axes=1;
robot.graphical.axes_scale=1;
robot.axis=[0 6 0 6 0 6];

robot.has_dynamics=0;

end

function object = ppprr_object(folder,filename,position,color)
[f,v]=stl_read(fullfile(folder,filename));
object.T0=[eye(3) position(:);0 0 0 1];
object.graphical.has_graphics=1;
object.graphical.draw_axes=0;
object.graphical.draw_transparent=0;
object.graphical.color=color;
object.graphical.link{1}.f=f;
object.graphical.link{1}.v=v;
end

function [q, dq, ddq, P] = task9_segment_path(startPose,endPose,u)
h = 10*u.^3 - 15*u.^4 + 6*u.^5;
dh = 30*u.^2 - 60*u.^3 + 30*u.^4;
ddh = 60*u - 180*u.^2 + 120*u.^3;
delta = endPose - startPose;
pose = startPose + h * delta;
dpose = dh * delta;
ddpose = ddh * delta;
P = pose(:,1:3);
theta = pose(:,4);
dtheta = dpose(:,4);
ddtheta = ddpose(:,4);
q = [pose(:,3)-1.2-0.2*sin(theta), ...
     3.4-pose(:,2), ...
     2.75+0.2*cos(theta)-pose(:,1), theta, pose(:,5)];
dq = [dpose(:,3)-0.2*cos(theta).*dtheta, ...
      -dpose(:,2), ...
      -0.2*sin(theta).*dtheta-dpose(:,1), dtheta, dpose(:,5)];
ddq = [ddpose(:,3)+0.2*sin(theta).*dtheta.^2-0.2*cos(theta).*ddtheta, ...
       -ddpose(:,2), ...
       -0.2*cos(theta).*dtheta.^2-0.2*sin(theta).*ddtheta-ddpose(:,1), ...
       ddtheta, ddpose(:,5)];
end
