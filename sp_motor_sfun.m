function sp_motor_sfun(block)
% Level-2 MATLAB S-function: single-phase capacitor-run induction motor.
% Dialog parameter : mp   (vector from sp_motor_params)
% Input  (2)       : [ supply voltage ; load torque ]
% Output (6)       : [ i_main ; i_aux ; i_line ; speed_rpm ; Te ; Vcap ]
setup(block);
end

function setup(block)
block.NumDialogPrms     = 1;
block.NumInputPorts     = 1;
block.NumOutputPorts    = 1;
block.SetPreCompInpPortInfoToDynamic;
block.SetPreCompOutPortInfoToDynamic;

block.InputPort(1).Dimensions        = 2;
block.InputPort(1).DirectFeedthrough = false;
block.OutputPort(1).Dimensions       = 6;

block.NumContStates = 6;
block.SampleTimes   = [0 0];                 % continuous
block.SimStateCompliance = 'DefaultSimState';

block.RegBlockMethod('InitializeConditions', @InitConditions);
block.RegBlockMethod('Outputs',              @Outputs);
block.RegBlockMethod('Derivatives',          @Derivatives);
end

function InitConditions(block)
block.ContStates.Data = zeros(6,1);          % motor at standstill
end

function Outputs(block)
p = block.DialogPrm(1).Data;
[~, y] = sp_motor_dynamics(block.ContStates.Data, [0;0], p(:));
block.OutputPort(1).Data = y;
end

function Derivatives(block)
p  = block.DialogPrm(1).Data;
u  = block.InputPort(1).Data;
dx = sp_motor_dynamics(block.ContStates.Data, u, p(:));
block.Derivative.Data = dx;
end
