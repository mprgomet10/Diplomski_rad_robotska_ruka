%   Model robota u Robotics System Toolboxu (rigidBodyTree)
%   robot = robot_rbt(rob)
%
% Napomena o pomaku kuta zgloba 2:
%   setFixedTransform(...,'dh') ne podržava pomak kuta, pa se toolboxu
%   kutovi predaju kao  q_tb = q + pomak  (pomak = rob.DH(:,4)')
%   Koristi pomoćnu funkciju  q_tb = q_toolbox(q, rob)

function robot = robot_rbt(rob)
robot = rigidBodyTree('DataFormat', 'row', 'MaxNumBodies', 8);
robot.Gravity = [0 0 -rob.g];

roditelj = robot.BaseName;
for i = 1:6
    tijelo = rigidBody(sprintf('clanak%d', i));
    zglob  = rigidBodyJoint(sprintf('zglob%d', i), 'revolute');
    %                         a            alpha        d            theta
    setFixedTransform(zglob, [rob.DH(i,1)  rob.DH(i,2)  rob.DH(i,3)  0], 'dh');
    zglob.PositionLimits = [rob.qmin(i) rob.qmax(i)] + rob.DH(i,4);
    tijelo.Joint = zglob;

    % Masa, težište i tromost (toolbox traži tromost oko ishodišta
    % koordinatnog sustava članka -> Steinerovo pravilo)
    m  = rob.m(i);
    r  = rob.rc(i,:)';
    Ic = rob.I(:,:,i);
    Io = Ic + m*((r'*r)*eye(3) - r*r');
    tijelo.Mass          = m;
    tijelo.CenterOfMass  = r';
    tijelo.Inertia       = [Io(1,1) Io(2,2) Io(3,3) Io(2,3) Io(1,3) Io(1,2)];

    addBody(robot, tijelo, roditelj);
    roditelj = tijelo.Name;
end

% Teret kao točkasta masa u središtu hvata (ishodište sustava 6)
teret = rigidBody('teret');
teret.Joint        = rigidBodyJoint('spoj_tereta', 'fixed');
teret.Mass         = rob.mt;
teret.CenterOfMass = [0 0 0];
teret.Inertia      = [0 0 0 0 0 0];
addBody(robot, teret, 'clanak6');
end
