function build_sp_motor_model()
% Programmatically builds the Simulink model  SP_IM_DigitalTwin.slx
mdl = 'SP_IM_DigitalTwin';
if bdIsLoaded(mdl), close_system(mdl,0); end
if exist([mdl '.slx'],'file'), delete([mdl '.slx']); end

% default workspace values (overridden by run_sp_digital_twin per condition)
assignin('base','mp',         sp_motor_params());
assignin('base','Vrms',       230);
assignin('base','TL_mean',    2.2);
assignin('base','TL_mod_amp', 0);
assignin('base','TL_mod_freq',12);

new_system(mdl);  open_system(mdl);

% ---------------- sources ------------------------------------------------
add_block('simulink/Sources/Sine Wave',[mdl '/Supply'], ...
    'Amplitude','sqrt(2)*Vrms','Frequency','2*pi*50','SampleTime','0', ...
    'Position',[30 40 80 80]);
add_block('simulink/Sources/Constant',[mdl '/TLmean'], ...
    'Value','TL_mean','Position',[30 130 80 160]);
add_block('simulink/Sources/Sine Wave',[mdl '/BearingMod'], ...
    'Amplitude','TL_mod_amp','Frequency','2*pi*TL_mod_freq','SampleTime','0', ...
    'Position',[30 190 80 230]);
add_block('simulink/Math Operations/Sum',[mdl '/LoadSum'], ...
    'Inputs','++','Position',[130 140 150 180]);

% ---------------- motor --------------------------------------------------
add_block('simulink/Signal Routing/Mux',[mdl '/MuxIn'], ...
    'Inputs','2','Position',[200 70 205 150]);
add_block('simulink/User-Defined Functions/S-Function',[mdl '/SP_IM'], ...
    'FunctionName','sp_motor_sfun','Parameters','mp', ...
    'Position',[260 60 380 160]);
add_block('simulink/Signal Routing/Demux',[mdl '/DemuxOut'], ...
    'Outputs','6','Position',[440 40 445 240]);

% ---------------- sinks --------------------------------------------------
add_block('simulink/Sinks/Scope',[mdl '/Scope_I'], ...
    'NumInputPorts','3','Position',[520 30 550 90]);
add_block('simulink/Sinks/Scope',[mdl '/Scope_N'],  'Position',[520 110 550 140]);
add_block('simulink/Sinks/Scope',[mdl '/Scope_Te'], 'Position',[520 160 550 190]);
add_block('simulink/Sinks/Scope',[mdl '/Scope_Vc'], 'Position',[520 210 550 240]);
add_block('simulink/Sinks/To Workspace',[mdl '/ToWS'], ...
    'VariableName','y','SaveFormat','Timeseries','Position',[440 280 520 310]);

% ---------------- wiring -------------------------------------------------
add_line(mdl,'Supply/1','MuxIn/1');
add_line(mdl,'TLmean/1','LoadSum/1');
add_line(mdl,'BearingMod/1','LoadSum/2');
add_line(mdl,'LoadSum/1','MuxIn/2');
add_line(mdl,'MuxIn/1','SP_IM/1');
add_line(mdl,'SP_IM/1','DemuxOut/1');
add_line(mdl,'SP_IM/1','ToWS/1');
add_line(mdl,'DemuxOut/1','Scope_I/1');   % main-winding current
add_line(mdl,'DemuxOut/2','Scope_I/2');   % auxiliary-winding current
add_line(mdl,'DemuxOut/3','Scope_I/3');   % line current
add_line(mdl,'DemuxOut/4','Scope_N/1');   % speed [rpm]
add_line(mdl,'DemuxOut/5','Scope_Te/1');  % torque [N.m]
add_line(mdl,'DemuxOut/6','Scope_Vc/1');  % capacitor voltage

% ---------------- solver -------------------------------------------------
set_param(mdl,'Solver','ode23tb','MaxStep','4e-4','RelTol','1e-4', ...
              'StopTime','3','SaveTime','off','SaveOutput','off');

save_system(mdl);
fprintf('Simulink model "%s.slx" created.\n', mdl);
end
