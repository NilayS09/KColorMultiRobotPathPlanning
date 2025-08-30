%% Team 8
% main code for k-color robot motion planning problem in this version we
% are only considering translating disc robots and k = 1 case.
%% Initializations
clc,clear;
M = 10;
robot_nodes = [5 3 2];
robot_nodes(robot_nodes == 0) = [];
sum_nodes = 0;
for i = 1:size(robot_nodes,2)
    sum_nodes = [sum_nodes robot_nodes(i)+sum_nodes(end)];
end
robot_radius = 1;
safety_margin = 0.1;
g = 2;                          % # of pumped graphs
q = 500;
mu = 150;                       % maximum # of single robot configurations
start_lim = [-50 -50];
end_lim = [50 50];
[obs_nodes ,obs_node_s] = obstacle_generation([1 0 0],start_lim,end_lim,robot_radius,safety_margin);
Start = Pumped_Configuration(M,start_lim,end_lim,robot_radius,safety_margin,obs_nodes);
Terminal = Pumped_Configuration(M,start_lim,end_lim,robot_radius,safety_margin,obs_nodes);
for i = 1:size(robot_nodes,2)
    robot(i).n = robot_nodes(i);
    robot(i).m = robot_nodes(i);
    robot(i).Start = Start(sum_nodes(i)+1:sum_nodes(i+1),:);
    robot(i).Terminal = Terminal(sum_nodes(i)+1:sum_nodes(i+1),:);
end
robot_shape = robot_generation([1 1 1],robot_radius);
for i = 2:size(robot_shape,2)
    for j = 1:robot_nodes(i)
        obs_nodes = [obs_nodes ;robot_shape(i).shape + Start(sum_nodes(i)+j,:)];
    end
end
ds = numel(min(start_lim):(2*robot_radius+safety_margin):max(end_lim))+1;
un_Roadmap_Graph = struct('Vertices',[],'Edges',[]); % unconnected roadmap
%% Generating Pumped Configuration Graphs
Path = Start;
for i = 1:size(robot_nodes,2)
    [Roadmap_Graph, Pebble_Graph] = Pre_Process(un_Roadmap_Graph,g,q,robot(i).n,mu,robot(i).m,start_lim,end_lim,robot_radius,safety_margin,ds,obs_nodes);
    path = Query(robot(i).Start,robot(i).Terminal,Pebble_Graph,Roadmap_Graph,q,mu,robot(i).m,robot_radius,safety_margin,ds,obs_nodes);
    if(isempty(path))
        break;
    end
    TPath = repmat(Path(:,:,end),1,1,size(path,3));
    TPath(sum_nodes(i)+1:sum_nodes(i+1),:,:) = path;
    Path(:,:,end+1:end+size(TPath,3)) = TPath;
    for k = 1:robot_nodes(i+1)
        obs_nodes = setdiff(obs_nodes,robot_shape(i+1).shape + Start(sum_nodes(i+1)+k,:),'rows');
    end
    obs_nodes = [obs_nodes; path(:,:,end)];
end

%% Trajectory Generation
if(~isempty(TPath))
    disc_steps = 100;
    intervals = size(TPath,3)-1;
    Traj = [];
    for i = 1:intervals
        step_array = (TPath(:,:,i+1)-TPath(:,:,i))/(disc_steps-1);
        j = (i-1)*disc_steps + 1;
        for k = j:j+disc_steps-1
            Traj(:,:,k) = TPath(:,:,i) + (k-j)*step_array;
        end
    end
end
%% Visualization
if(~isempty(TPath))
   animate(TPath,Traj,start_lim,end_lim,robot_radius,m,obs_node_s,robot_shape);
end