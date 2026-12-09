%  Pretvara kutove zglobova iz rada u kutove za toolbox
%   q_tb = u_toolbox(q, rob)     (dodaje pomak kuta iz DH tablice)

function q_tb = q_toolbox(q, rob)
q_tb = q + rob.DH(:,4)';
end
